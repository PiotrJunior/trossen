import SwiftUI

struct SettingsPage: View {
    @AppStorage("ws_host") private var host = ""
    @AppStorage("ws_port") private var port = ""
    @AppStorage("syncLatchingEnabled") private var syncLatchingEnabled = false
    @Environment(\.dismiss) private var dismiss

    @ObservedObject var manager: ARStreamManager

    @State private var draftHost = ""
    @State private var draftPort = ""
    @State private var interfaces: [InterfaceInfo] = []
    @State private var refreshTimer: Timer?

    var isInitialSetup: Bool = false
    var onSave: ((_ host: String, _ port: String) -> Void)?

    var body: some View {
        Form {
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
        }
        .onDisappear {
            refreshTimer?.invalidate()
            refreshTimer = nil
        }
        .toolbar {
            ToolbarItem(placement: .confirmationAction) {
                Button("Save") {
                    let trimmedHost = draftHost.trimmingCharacters(in: .whitespaces)
                    if !trimmedHost.isEmpty && isValidPort(draftPort) {
                        host = trimmedHost
                        port = draftPort
                        onSave?(trimmedHost, draftPort)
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
