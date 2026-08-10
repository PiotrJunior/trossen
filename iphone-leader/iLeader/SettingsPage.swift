import SwiftUI
import Network
import Combine

struct SettingsPage: View {
    @AppStorage("ws_host") private var host = ""
    @AppStorage("ws_port") private var port = ""
    @AppStorage("ws_target_kind") private var targetKind = "manual"
    @AppStorage("ws_bonjour_name") private var bonjourName = ""
    @AppStorage("syncLatchingEnabled") private var syncLatchingEnabled = false
    @Environment(\.dismiss) private var dismiss

    @ObservedObject var manager: ARStreamManager
    @StateObject private var bonjourBrowser = BonjourBrowser()

    @State private var draftHost = ""
    @State private var draftPort = ""
    @State private var interfaces: [InterfaceInfo] = []
    @State private var refreshTimer: Timer?

    var isInitialSetup: Bool = false
    var onSave: ((_ target: ServerTarget) -> Void)?

    var body: some View {
        Form {
            Section {
                if bonjourBrowser.results.isEmpty {
                    Text("Searching for servers…")
                        .foregroundColor(.secondary)
                }
                ForEach(bonjourBrowser.results, id: \.self) { result in
                    let name = bonjourServiceName(result)
                    Button {
                        targetKind = "bonjour"
                        bonjourName = name
                        onSave?(.bonjour(name: name))
                        dismiss()
                    } label: {
                        HStack {
                            Text(name)
                                .foregroundColor(.primary)
                            Spacer()
                            if targetKind == "bonjour" && bonjourName == name {
                                Image(systemName: "checkmark")
                                    .foregroundColor(.accentColor)
                            }
                        }
                    }
                }
            } header: {
                Text("Discovered servers")
            } footer: {
                Text("Servers running IPhoneLeaderServer on the local network. Tap one to connect.")
            }

            Section {
                TextField("Server host (e.g. 192.168.1.10)", text: $draftHost)
                    .keyboardType(.default)
                    .autocapitalization(.none)
                    .disableAutocorrection(true)
                TextField("Port (e.g. 50051)", text: $draftPort)
                    .keyboardType(.numberPad)
            } header: {
                Text("Server configuration")
            } footer: {
                Text("The IP address of the computer running IPhoneLeaderServer.")
            }

            Section {
                Toggle("Sync button latching", isOn: $syncLatchingEnabled)
            } header: {
                Text("Sync mode")
            } footer: {
                Text("When enabled, tap Sync once to start and tap again to stop. When disabled, hold the button to sync.")
            }

            Section("Translation scale") {
                Toggle("Unified", isOn: $manager.translationUnified)
                if manager.translationUnified {
                    scaleControl("All axes", scale: $manager.translationScale)
                } else {
                    scaleControl("X", scale: $manager.translationScaleX)
                    scaleControl("Y", scale: $manager.translationScaleY)
                    scaleControl("Z", scale: $manager.translationScaleZ)
                }
            }

            Section("Rotation scale") {
                Toggle("Unified", isOn: $manager.rotationUnified)
                if manager.rotationUnified {
                    scaleControl("All axes", scale: $manager.rotationScale)
                } else {
                    scaleControl("X", scale: $manager.rotationScaleX)
                    scaleControl("Y", scale: $manager.rotationScaleY)
                    scaleControl("Z", scale: $manager.rotationScaleZ)
                }
            }

            Section("Available network interfaces") {
                if interfaces.isEmpty {
                    Text("No active interfaces")
                        .foregroundColor(.secondary)
                } else {
                    ForEach(interfaces) { iface in
                        HStack {
                            Text("\(iface.type) (\(iface.id))")
                            Spacer()
                            Text(iface.ip)
                                .foregroundColor(.secondary)
                                .monospacedDigit()
                        }
                    }
                }
            }
        }
        .navigationTitle("Settings")
        .navigationBarTitleDisplayMode(.inline)
        .onAppear {
            draftHost = host
            draftPort = port
            interfaces = getAllInterfaces()
            refreshTimer = Timer.scheduledTimer(withTimeInterval: 2, repeats: true) { _ in
                DispatchQueue.main.async { interfaces = getAllInterfaces() }
            }
            bonjourBrowser.start()
        }
        .onDisappear {
            refreshTimer?.invalidate()
            refreshTimer = nil
            bonjourBrowser.stop()
        }
        .toolbar {
            ToolbarItem(placement: .confirmationAction) {
                Button("Save") {
                    let trimmedHost = draftHost.trimmingCharacters(in: .whitespaces)
                    if !trimmedHost.isEmpty && isValidPort(draftPort) {
                        host = trimmedHost
                        port = draftPort
                        targetKind = "manual"
                        onSave?(.manual(host: trimmedHost, port: Int(draftPort) ?? 50051))
                        dismiss()
                    }
                }
            }
        }
    }

    private func scaleControl(_ label: String, scale: Binding<Float>) -> some View {
        HStack {
            Text(label)
                .font(.body)
            Spacer()
            HStack(spacing: 4) {
                Button { scale.wrappedValue = max(0.1, scale.wrappedValue - 0.1) } label: {
                    Image(systemName: "minus")
                        .font(.caption2)
                        .frame(width: 24, height: 24)
                }
                .buttonStyle(.bordered)
                Text(String(format: "%.1fx", scale.wrappedValue))
                    .font(.caption2.monospacedDigit())
                    .frame(width: 36)
                Button { scale.wrappedValue = min(5.0, scale.wrappedValue + 0.1) } label: {
                    Image(systemName: "plus")
                        .font(.caption2)
                        .frame(width: 24, height: 24)
                }
                .buttonStyle(.bordered)
            }
        }
    }

    private func isValidPort(_ port: String) -> Bool {
        guard let portInt = Int(port) else { return false }
        return portInt >= 1 && portInt <= 65535
    }
}

/// Extracts the Bonjour instance name from a browse result, e.g. "Piotr's
/// MacBook" from `._ileader._tcp.local.`. Falls back to a placeholder for
/// endpoint kinds NWBrowser shouldn't actually produce here (it's always
/// configured to browse Bonjour, so `.endpoint` is always `.service`).
private func bonjourServiceName(_ result: NWBrowser.Result) -> String {
    if case let .service(name, _, _, _) = result.endpoint {
        return name
    }
    return "Unknown server"
}

/// Live-updating list of IPhoneLeaderServer instances on the local network.
/// Owns its own NWBrowser; start it when the picker UI appears, stop it when
/// it disappears (browsing continuously otherwise has no reason to run).
final class BonjourBrowser: ObservableObject {
    @Published var results: [NWBrowser.Result] = []
    private var browser: NWBrowser?

    func start() {
        guard browser == nil else { return }
        let b = NWBrowser(for: .bonjour(type: iLeaderBonjourServiceType, domain: nil), using: .tcp)
        b.browseResultsChangedHandler = { [weak self] results, _ in
            DispatchQueue.main.async {
                self?.results = results.sorted { bonjourServiceName($0) < bonjourServiceName($1) }
            }
        }
        b.start(queue: .main)
        browser = b
    }

    func stop() {
        browser?.cancel()
        browser = nil
        results = []
    }
}
