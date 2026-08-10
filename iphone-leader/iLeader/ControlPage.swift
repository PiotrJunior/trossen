import SwiftUI
import ARKit
import AudioToolbox
import Combine

private var wsPort: Int {
    Int(UserDefaults.standard.string(forKey: "ws_port") ?? "") ?? 50051
}
private var wsHost: String {
    UserDefaults.standard.string(forKey: "ws_host") ?? ""
}
private var wsTargetKind: String {
    UserDefaults.standard.string(forKey: "ws_target_kind") ?? "manual"
}
private var wsBonjourName: String {
    UserDefaults.standard.string(forKey: "ws_bonjour_name") ?? ""
}
/// The currently configured way to find the server, or nil if nothing has
/// been set up yet (neither a manual host nor a discovered Bonjour service).
private var wsTarget: ServerTarget? {
    switch wsTargetKind {
    case "bonjour":
        return wsBonjourName.isEmpty ? nil : .bonjour(name: wsBonjourName)
    default:
        return wsHost.isEmpty ? nil : .manual(host: wsHost, port: wsPort)
    }
}
private let calibHoldDuration: TimeInterval = 0.5

private func targetDescription(_ target: ServerTarget?) -> String {
    switch target {
    case .manual(let host, let port):
        return "\(host):\(port)"
    case .bonjour(let name):
        return "\(name) (Bonjour)"
    case nil:
        return "no server"
    }
}

func trackingStatusLabel(_ state: ARCamera.TrackingState) -> (text: String, isNormal: Bool) {
    switch state {
    case .normal:
        return ("Tracking: normal", true)
    case .notAvailable:
        return ("Tracking: not available", false)
    case .limited(.initializing):
        return ("Tracking limited: initializing", false)
    case .limited(.relocalizing):
        return ("Tracking limited: relocalizing", false)
    case .limited(.excessiveMotion):
        return ("Tracking limited: excessive motion", false)
    case .limited(.insufficientFeatures):
        return ("Tracking limited: insufficient features", false)
    case .limited(_):
        return ("Tracking limited", false)
    }
}

// MARK: - Control page

struct ControlPage: View {
    @Environment(\.scenePhase) var scenePhase
    @StateObject private var manager = ARStreamManager()
    @State private var buttonSync = false
    @State private var toolValue: Float = 0.2
    private enum RecordingState { case idle, recording, discarding }
    @State private var recordingState: RecordingState = .idle
    @State private var recordingButtonCoolingDown = false
    @AppStorage("syncLatchingEnabled") private var syncLatchingEnabled = false
    @State private var syncHapticTimer: Timer?
    @State private var syncReleasedAt: Date? = nil

    @State private var robotCalibProgress: CGFloat = 0
    @State private var robotCalibTimer: Timer?
    @State private var resetEnvProgress: CGFloat = 0
    @State private var resetEnvTimer: Timer?
    @State private var settingsPresented = false

    var body: some View {
        VStack(spacing: 12) {
            // Row 1: connection status (full width)
            HStack {
                if manager.clientConnected {
                    Label(String(format: "Connected · Streaming @ %.1f Hz · AR @ %.1f FPS", manager.sendFps, manager.arFps), systemImage: "network")
                        .font(.caption.monospacedDigit())
                        .foregroundColor(.green)
                } else if wsTarget == nil {
                    Label("No server selected", systemImage: "network")
                        .font(.caption)
                        .foregroundColor(.orange)
                } else if hasNetwork() {
                    Label("Connecting to \(targetDescription(wsTarget))...", systemImage: "network")
                        .font(.caption)
                        .foregroundColor(.orange)
                } else {
                    Label("No network", systemImage: "network.slash")
                        .font(.caption)
                        .foregroundColor(.red)
                }
                Spacer()
            }
            .fixedSize(horizontal: false, vertical: true)

            // Row 1b: ARKit tracking status
            HStack {
                let (text, isNormal) = trackingStatusLabel(manager.trackingState)
                Label(text, systemImage: isNormal ? "viewfinder" : "viewfinder.trianglebadge.exclamationmark")
                    .font(.caption)
                    .foregroundColor(isNormal ? .green : .red)
                Spacer()
            }
            .fixedSize(horizontal: false, vertical: true)

            // Row 2: Set Robot Home + Settings (full width)
            HStack(spacing: 12) {
                calibButton("Set Robot Home",
                            progress: $robotCalibProgress,
                            timer: $robotCalibTimer,
                            isCalibrated: manager.robotHomeCalib != nil) {
                    let Rz90 = simd_float4x4(simd_float4( 0, 1, 0, 0),
                                              simd_float4(-1, 0, 0, 0),
                                              simd_float4( 0, 0, 1, 0),
                                              simd_float4( 0, 0, 0, 1))
                    manager.robotHomeCalib = manager.currentTransform * Rz90
                }

                Button {
                    settingsPresented = true
                } label: {
                    Text("Settings")
                        .font(.caption2.bold())
                        .foregroundColor(.accentColor)
                        .multilineTextAlignment(.center)
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .contentShape(Rectangle())
                }
                .buttonStyle(.plain)
                .background(Color.secondary.opacity(0.15), in: RoundedRectangle(cornerRadius: 10))
            }
            .frame(height: 56)
            .padding(.horizontal, 32)

            // Row 3: Reset Environment button
            calibButton("Reset Environment",
                        progress: $resetEnvProgress,
                        timer: $resetEnvTimer,
                        isCalibrated: false) {
                manager.buttonResetEnv = true
            }
            .frame(height: 56)
            .allowsHitTesting(manager.clientConnected)
            .opacity(manager.clientConnected ? 1.0 : 0.4)
            .padding(.horizontal, 32)

            // Row 4: Recording button
            let ready = manager.clientConnected
                && manager.robotHomeCalib != nil
            recordingButton()
                .frame(height: 144)
                .allowsHitTesting(ready && recordingState != .discarding && !recordingButtonCoolingDown)
                .opacity(ready ? 1.0 : 0.4)
                .padding(.horizontal, 32)

            Spacer()

            // Row 5: Tool slider on left half, Sync on right half
            HStack(spacing: 12) {
                toolSlider(value: $toolValue)
                    .frame(maxWidth: .infinity)
                syncButton()
                    .frame(maxWidth: .infinity)
            }
            .frame(height: 300)
            .allowsHitTesting(ready)
            .opacity(ready ? 1.0 : 0.4)
            .padding(.horizontal, 32)
        }
        .padding(16)
        .navigationBarHidden(true)
        .navigationDestination(isPresented: $settingsPresented) {
            SettingsPage(manager: manager) { target in
                manager.restartClient(target: target)
            }
        }
        .onAppear {
            manager.startARSession()
            manager.onDiscardSent = { recordingState = .idle }
            if wsTarget == nil {
                settingsPresented = true
            }
        }
        .onDisappear {
            manager.pauseARSession()
            UIApplication.shared.isIdleTimerDisabled = false
        }
        .onChange(of: buttonSync) {
            if buttonSync {
                // Reject re-press if less than 100ms since release
                if let released = syncReleasedAt,
                   Date().timeIntervalSince(released) < 0.1 {
                    buttonSync = false
                    return
                }
                manager.buttonSync = true
                manager.leaderHomeCalib = manager.currentTransform
            } else {
                syncReleasedAt = Date()
                manager.buttonSync = false
                manager.leaderHomeCalib = nil
            }
        }
        .onChange(of: toolValue) { manager.toolValue = toolValue }
        .onChange(of: recordingState) {
            manager.buttonRecording = (recordingState != .idle)
        }
        .onChange(of: manager.clientConnected) {
            UIApplication.shared.isIdleTimerDisabled = manager.clientConnected
            if !manager.clientConnected {
                buttonSync = false
                syncHapticTimer?.invalidate()
                syncHapticTimer = nil
            }
        }
        .onChange(of: scenePhase) {
            if scenePhase == .background || scenePhase == .inactive {
                buttonSync = false
                toolValue = 0.5
                recordingState = .idle
                syncHapticTimer?.invalidate()
                syncHapticTimer = nil
                robotCalibTimer?.invalidate()
                robotCalibTimer = nil
                robotCalibProgress = 0
                resetEnvTimer?.invalidate()
                resetEnvTimer = nil
                resetEnvProgress = 0
                manager.sendZeroState()
                manager.stopClient()
            } else if scenePhase == .active {
                if let target = wsTarget {
                    manager.restartClient(target: target)
                } else {
                    settingsPresented = true
                }
            }
        }
    }

    // MARK: - Hold button

    private func holdButton(_ label: String, pressed: Binding<Bool>,
                            onPress: (() -> Void)? = nil, onRelease: (() -> Void)? = nil) -> some View {
        holdButtonContent(pressed: pressed, onPress: onPress, onRelease: onRelease) {
            Text(label).font(.title.bold())
        }
    }

    private func holdButton(icon: String, pressed: Binding<Bool>,
                            onPress: (() -> Void)? = nil, onRelease: (() -> Void)? = nil) -> some View {
        holdButtonContent(pressed: pressed, onPress: onPress, onRelease: onRelease) {
            Image(systemName: icon).font(.largeTitle)
        }
    }

    private func holdButtonContent<Content: View>(pressed: Binding<Bool>,
                                                  onPress: (() -> Void)? = nil,
                                                  onRelease: (() -> Void)? = nil,
                                                  @ViewBuilder content: () -> Content) -> some View {
        content()
            .frame(maxWidth: .infinity, maxHeight: .infinity)
            .background(pressed.wrappedValue ? Color.accentColor : Color.secondary.opacity(0.2),
                        in: RoundedRectangle(cornerRadius: 16))
            .foregroundColor(pressed.wrappedValue ? .white : .primary)
            .simultaneousGesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { _ in
                        if !pressed.wrappedValue { onPress?() }
                        pressed.wrappedValue = true
                    }
                    .onEnded { _ in
                        pressed.wrappedValue = false
                        onRelease?()
                    }
            )
    }

    // MARK: - Tool slider

    private func toolSlider(value: Binding<Float>) -> some View {
        ToolSlider(value: value)
    }

    // MARK: - Sync button

    @ViewBuilder
    private func syncButton() -> some View {
        if syncLatchingEnabled {
            latchingSyncButton()
        } else {
            holdButton("Sync", pressed: $buttonSync,
                       onPress: { UIImpactFeedbackGenerator(style: .rigid).impactOccurred() },
                       onRelease: { UIImpactFeedbackGenerator(style: .rigid).impactOccurred() })
        }
    }

    private func latchingSyncButton() -> some View {
        VStack(spacing: 4) {
            if buttonSync {
                Text("Syncing").font(.title.bold())
            } else {
                Text("Sync").font(.title.bold())
                Label("Latching ON", systemImage: "exclamationmark.triangle.fill")
                    .font(.caption.bold())
                    .foregroundColor(.orange)
            }
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .background(
            buttonSync
                ? Color.accentColor
                : Color.orange.opacity(0.08),
            in: RoundedRectangle(cornerRadius: 16)
        )
        .overlay(
            RoundedRectangle(cornerRadius: 16)
                .strokeBorder(syncLatchingEnabled && !buttonSync ? Color.orange.opacity(0.3) : .clear, lineWidth: 2)
        )
        .foregroundColor(buttonSync ? .white : .primary)
        .onTapGesture {
            if buttonSync {
                // Disengage
                buttonSync = false
                syncHapticTimer?.invalidate()
                syncHapticTimer = nil
                UINotificationFeedbackGenerator().notificationOccurred(.success)
            } else {
                // Engage
                buttonSync = true
                UIImpactFeedbackGenerator(style: .medium).impactOccurred()
                syncHapticTimer = Timer.scheduledTimer(withTimeInterval: 0.5, repeats: true) { _ in
                    UIImpactFeedbackGenerator(style: .light).impactOccurred()
                }
            }
        }
    }

    // MARK: - Recording button

    private func startRecordingCooldown() {
        recordingButtonCoolingDown = true
        DispatchQueue.main.asyncAfter(deadline: .now() + 0.5) {
            recordingButtonCoolingDown = false
        }
    }

    @ViewBuilder
    private func recordingButton() -> some View {
        switch recordingState {
        case .idle:
            Button {
                UIImpactFeedbackGenerator(style: .medium).impactOccurred()
                recordingState = .recording
                startRecordingCooldown()
            } label: {
                Label("Start Recording", systemImage: "record.circle")
                    .font(.title2.bold())
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
                    .contentShape(Rectangle())
            }
            .buttonStyle(.plain)
            .background(Color.secondary.opacity(0.2), in: RoundedRectangle(cornerRadius: 16))
            .foregroundColor(.primary)

        case .recording:
            // Recording state: stop (majority) + discard trash (fixed width)
            HStack(spacing: 12) {
                Button {
                    UINotificationFeedbackGenerator().notificationOccurred(.success)
                    recordingState = .idle
                    startRecordingCooldown()
                } label: {
                    Label("Stop Recording", systemImage: "stop.circle.fill")
                        .font(.title2.bold())
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .contentShape(Rectangle())
                }
                .buttonStyle(.plain)
                .background(Color.red, in: RoundedRectangle(cornerRadius: 16))
                .foregroundColor(.white)

                Button {
                    UINotificationFeedbackGenerator().notificationOccurred(.error)
                    // Set discard signal; AR frame will clear it and then transition to idle
                    manager.buttonDiscard = true
                    recordingState = .discarding
                    startRecordingCooldown()
                } label: {
                    Image(systemName: "trash")
                        .font(.title2.bold())
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .contentShape(Rectangle())
                }
                .buttonStyle(.plain)
                .background(Color.secondary.opacity(0.3), in: RoundedRectangle(cornerRadius: 16))
                .foregroundColor(.primary)
                .frame(maxWidth: 80)
            }

        case .discarding:
            // Transitional state: recording=true + discard=true sent for one frame, then idle
            HStack(spacing: 12) {
                Label("Discarding…", systemImage: "trash")
                    .font(.title2.bold())
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
            }
            .background(Color.secondary.opacity(0.2), in: RoundedRectangle(cornerRadius: 16))
            .foregroundColor(.secondary)
        }
    }

    // MARK: - Calibration button

    private func calibButton(_ label: String,
                             progress: Binding<CGFloat>,
                             timer: Binding<Timer?>,
                             isCalibrated: Bool,
                             onCalibrate: @escaping () -> Void) -> some View {
        let disabled = buttonSync

        return GeometryReader { geo in
            ZStack(alignment: .leading) {
                RoundedRectangle(cornerRadius: 10)
                    .fill(isCalibrated ? Color.green.opacity(0.15) : Color.secondary.opacity(0.15))

                Color.accentColor.opacity(0.4)
                    .frame(width: geo.size.width * progress.wrappedValue)

                VStack(spacing: 2) {
                    if isCalibrated {
                        Image(systemName: "checkmark.circle.fill")
                            .foregroundColor(.green)
                            .font(.caption)
                    }
                    Text(label)
                        .font(.caption2.bold())
                        .multilineTextAlignment(.center)
                }
                .frame(maxWidth: .infinity, maxHeight: .infinity)
            }
            .clipShape(RoundedRectangle(cornerRadius: 10))
        }
        .frame(maxWidth: .infinity)
        .opacity(disabled ? 0.4 : 1.0)
        .allowsHitTesting(!disabled)
        .simultaneousGesture(
            DragGesture(minimumDistance: 0)
                .onChanged { _ in
                    guard timer.wrappedValue == nil else { return }
                    let interval: TimeInterval = 0.05
                    let increment = CGFloat(interval / calibHoldDuration)
                    timer.wrappedValue = Timer.scheduledTimer(withTimeInterval: interval, repeats: true) { t in
                        progress.wrappedValue += increment
                        if progress.wrappedValue >= 1.0 {
                            t.invalidate()
                            timer.wrappedValue = nil
                            progress.wrappedValue = 0
                            UIImpactFeedbackGenerator(style: .heavy).impactOccurred()
                            onCalibrate()
                        }
                    }
                }
                .onEnded { _ in
                    timer.wrappedValue?.invalidate()
                    timer.wrappedValue = nil
                    progress.wrappedValue = 0
                }
        )
    }
}

// MARK: - Tool slider view

private struct ToolSlider: View {
    @Binding var value: Float

    var body: some View {
        GeometryReader { geo in
            let h = geo.size.height
            // Fill rises from the bottom, height = value * h
            let frac = CGFloat(max(0, min(1, value)))
            let fillHeight = frac * h

            ZStack(alignment: .bottomLeading) {
                RoundedRectangle(cornerRadius: 16)
                    .fill(Color.secondary.opacity(0.2))

                Rectangle()
                    .fill(Color.accentColor)
                    .frame(width: geo.size.width, height: fillHeight)

                Text("Tool")
                    .font(.title.bold())
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
            }
            .clipShape(RoundedRectangle(cornerRadius: 16))
            .contentShape(Rectangle())
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { g in
                        // y=0 at top → value=1; y=h → value=0
                        let newValue = Float(1 - g.location.y / h)
                        value = max(0, min(1, newValue))
                    }
            )
        }
    }
}

// MARK: - AR Stream Manager

final class ARStreamManager: NSObject, ObservableObject, ARSessionDelegate {
    @Published var arFps: Double = 0
    @Published var sendFps: Double = 0
    @Published var clientConnected = false
    @Published var trackingState: ARCamera.TrackingState = .notAvailable
    @Published var robotHomeCalib: simd_float4x4? = nil
    @Published var leaderHomeCalib: simd_float4x4? = nil
    @Published var translationUnified: Bool = {
        if UserDefaults.standard.object(forKey: "translationUnified") == nil { return true }
        return UserDefaults.standard.bool(forKey: "translationUnified")
    }() {
        didSet { UserDefaults.standard.set(translationUnified, forKey: "translationUnified") }
    }
    @Published var translationScale: Float = {
        let v = UserDefaults.standard.float(forKey: "translationScale"); return v > 0 ? v : 1.0
    }() {
        didSet { UserDefaults.standard.set(translationScale, forKey: "translationScale") }
    }
    @Published var translationScaleX: Float = {
        let v = UserDefaults.standard.float(forKey: "translationScaleX"); return v > 0 ? v : 1.0
    }() {
        didSet { UserDefaults.standard.set(translationScaleX, forKey: "translationScaleX") }
    }
    @Published var translationScaleY: Float = {
        let v = UserDefaults.standard.float(forKey: "translationScaleY"); return v > 0 ? v : 1.0
    }() {
        didSet { UserDefaults.standard.set(translationScaleY, forKey: "translationScaleY") }
    }
    @Published var translationScaleZ: Float = {
        let v = UserDefaults.standard.float(forKey: "translationScaleZ"); return v > 0 ? v : 1.0
    }() {
        didSet { UserDefaults.standard.set(translationScaleZ, forKey: "translationScaleZ") }
    }
    @Published var rotationUnified: Bool = {
        if UserDefaults.standard.object(forKey: "rotationUnified") == nil { return true }
        return UserDefaults.standard.bool(forKey: "rotationUnified")
    }() {
        didSet { UserDefaults.standard.set(rotationUnified, forKey: "rotationUnified") }
    }
    @Published var rotationScale: Float = {
        let v = UserDefaults.standard.float(forKey: "rotationScale"); return v > 0 ? v : 0.8
    }() {
        didSet { UserDefaults.standard.set(rotationScale, forKey: "rotationScale") }
    }
    @Published var rotationScaleX: Float = {
        let v = UserDefaults.standard.float(forKey: "rotationScaleX"); return v > 0 ? v : 0.8
    }() {
        didSet { UserDefaults.standard.set(rotationScaleX, forKey: "rotationScaleX") }
    }
    @Published var rotationScaleY: Float = {
        let v = UserDefaults.standard.float(forKey: "rotationScaleY"); return v > 0 ? v : 0.8
    }() {
        didSet { UserDefaults.standard.set(rotationScaleY, forKey: "rotationScaleY") }
    }
    @Published var rotationScaleZ: Float = {
        let v = UserDefaults.standard.float(forKey: "rotationScaleZ"); return v > 0 ? v : 0.8
    }() {
        didSet { UserDefaults.standard.set(rotationScaleZ, forKey: "rotationScaleZ") }
    }

    var buttonSync = false
    var toolValue: Float = 0.5
    var buttonRecording = false
    var buttonDiscard = false
    var buttonResetEnv = false
    var onDiscardSent: (() -> Void)?
    var currentTransform: simd_float4x4 = matrix_identity_float4x4
    var serverStreamingEnabled = false

    private let session = ARSession()
    private var wsClient: WebSocketMotionClient!
    private var frameCount = 0
    private var lastFPSTime: TimeInterval = CACurrentMediaTime()
    private var trackingAlertSoundID: SystemSoundID = 0

    // ARKit-source frame-timing diagnostics. Touched only in didUpdate, which
    // ARKit calls serially. Window is flushed every ~2 s and on sync toggle.
    private var lastFrameTime: TimeInterval = 0
    private var arPeriodDeltasMs: [Double] = []
    private var arGapCount = 0
    private var arMaxGapMs: Double = 0
    private var arWindowStart: TimeInterval = 0   // 0 = unset
    private var arWindowSyncOn = false            // sync state of the current window
    private static let expectedFrameMs = 1000.0 / 60.0
    private static let gapThresholdRatio = 1.5
    private static let summaryIntervalS = 2.0

    override init() {
        super.init()
        wsClient = WebSocketMotionClient(target: wsTarget) { [weak self] connected in
            DispatchQueue.main.async {
                self?.clientConnected = connected
            }
        }
        wsClient.onStreamingCommand = { [weak self] enabled in
            DispatchQueue.main.async {
                self?.serverStreamingEnabled = enabled
            }
        }
        wsClient.onFPSUpdate = { [weak self] fps in
            DispatchQueue.main.async { self?.sendFps = fps }
        }
        wsClient.start()
        session.delegate = self
        if let url = Bundle.main.url(forResource: "short_double_low", withExtension: "m4a") {
            AudioServicesCreateSystemSoundID(url as CFURL, &trackingAlertSoundID)
        }
    }

    deinit {
        if trackingAlertSoundID != 0 {
            AudioServicesDisposeSystemSoundID(trackingAlertSoundID)
        }
    }

    func stopClient() {
        wsClient.sendDiagnostics("app left foreground — stopping stream", level: .warn)
        wsClient.stop()
    }

    func restartClient(target: ServerTarget) {
        wsClient.restart(target: target)
    }

    func startARSession() {
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
        config.planeDetection = []
        session.run(config)
    }

    func pauseARSession() {
        session.pause()
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        let newState = camera.trackingState
        let wasNormal: Bool
        if case .normal = trackingState { wasNormal = true } else { wasNormal = false }
        let isNormal: Bool
        if case .normal = newState { isNormal = true } else { isNormal = false }

        DispatchQueue.main.async { self.trackingState = newState }
        wsClient.sendDiagnostics(trackingStatusLabel(newState).text)

        if wasNormal && !isNormal {
            if trackingAlertSoundID != 0 {
                AudioServicesPlaySystemSound(trackingAlertSoundID)
            }
            // Double buzz: the second fires when the first completes.
            AudioServicesPlaySystemSoundWithCompletion(kSystemSoundID_Vibrate) {
                AudioServicesPlaySystemSound(kSystemSoundID_Vibrate)
            }
        }
    }

    func sessionWasInterrupted(_ session: ARSession) {
        wsClient.sendDiagnostics("ARKit session interrupted", level: .warn)
    }

    func sessionInterruptionEnded(_ session: ARSession) {
        wsClient.sendDiagnostics("ARKit session interruption ended")
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        wsClient.sendDiagnostics("ARKit session failed: \(error.localizedDescription)", level: .error)
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let now = CACurrentMediaTime()
        currentTransform = frame.camera.transform
        frameCount += 1
        if now - lastFPSTime >= 2.0 {
            let currentFPS = Double(frameCount) / (now - lastFPSTime)
            DispatchQueue.main.async { self.arFps = currentFPS }
            frameCount = 0
            lastFPSTime = now
        }

        // ARKit-source period diagnostics (independent of the arFps window).
        let syncOn = buttonSync
        // Flush on a sync-state switch so syncing vs. not-syncing periods are separate.
        if arWindowStart > 0 && syncOn != arWindowSyncOn && !arPeriodDeltasMs.isEmpty {
            flushArPeriodSummary(windowS: now - arWindowStart)
            arWindowStart = now
        }
        arWindowSyncOn = syncOn

        if lastFrameTime > 0 {
            let deltaMs = (now - lastFrameTime) * 1000.0
            arPeriodDeltasMs.append(deltaMs - Self.expectedFrameMs)
            arMaxGapMs = max(arMaxGapMs, deltaMs)
            if deltaMs / Self.expectedFrameMs > Self.gapThresholdRatio { arGapCount += 1 }
        }
        lastFrameTime = now

        if arWindowStart == 0 { arWindowStart = now }
        let windowS = now - arWindowStart
        if windowS >= Self.summaryIntervalS && !arPeriodDeltasMs.isEmpty {
            flushArPeriodSummary(windowS: windowS)
            arWindowStart = now
        }

        // Capture main-actor-isolated state before hopping off
        let capturedTransform = currentTransform
        // ARKit capture time of this frame (iOS monotonic boot clock). Forwarded
        // to ROS so source cadence can be compared against wire-arrival cadence.
        let capturedFrameTimestamp = frame.timestamp
        let capturedSync = buttonSync
        let capturedToolValue = toolValue
        let capturedRecording = buttonRecording
        let capturedDiscard = buttonDiscard
        if capturedDiscard {
            buttonDiscard = false  // momentary: clear after capture
            DispatchQueue.main.async { self.onDiscardSent?() }
        }
        let capturedResetEnv = buttonResetEnv
        if capturedResetEnv {
            buttonResetEnv = false  // momentary: clear after capture
        }
        let capturedRobotHome = robotHomeCalib
        let capturedLeaderHome = leaderHomeCalib
        let capturedTranslationUnified = translationUnified
        let capturedTranslationScale = translationScale
        let capturedTranslationScaleX = translationScaleX
        let capturedTranslationScaleY = translationScaleY
        let capturedTranslationScaleZ = translationScaleZ
        let capturedRotationUnified = rotationUnified
        let capturedRotationScale = rotationScale
        let capturedRotationScaleX = rotationScaleX
        let capturedRotationScaleY = rotationScaleY
        let capturedRotationScaleZ = rotationScaleZ
        let capturedStreamingEnabled = serverStreamingEnabled
        let client = wsClient!

        Task.detached {
            guard capturedStreamingEnabled else { return }

            let poseToSendMatrix: simd_float4x4?
            if capturedSync, let robotHome = capturedRobotHome, let leaderHome = capturedLeaderHome {
                let dp = capturedTransform.columns.3 - leaderHome.columns.3
                func rot(_ m: simd_float4x4) -> simd_float3x3 {
                    simd_float3x3(SIMD3(m.columns.0.x, m.columns.0.y, m.columns.0.z),
                                  SIMD3(m.columns.1.x, m.columns.1.y, m.columns.1.z),
                                  SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z))
                }
                let dR = rot(capturedTransform) * rot(leaderHome).inverse
                let R_rh = rot(robotHome)
                let R_rel = R_rh.inverse * dR * R_rh
                let p_rel = R_rh.inverse * SIMD3<Float>(dp.x, dp.y, dp.z)
                // Components are in the robot-home ARKit basis. arkitToROSPose maps
                // ARKit (+Y, ±X, ±Z) -> output (Z, Y, X), so ROS X ↔ ARKit z,
                // ROS Y ↔ ARKit x, ROS Z ↔ ARKit y.
                let sp: SIMD3<Float>
                if capturedTranslationUnified {
                    sp = p_rel * capturedTranslationScale
                } else {
                    sp = SIMD3<Float>(
                        p_rel.x * capturedTranslationScaleY,
                        p_rel.y * capturedTranslationScaleZ,
                        p_rel.z * capturedTranslationScaleX
                    )
                }
                let q = simd_quatf(R_rel)
                let omega = q.axis * q.angle
                let scaledOmega: SIMD3<Float>
                if capturedRotationUnified {
                    scaledOmega = omega * capturedRotationScale
                } else {
                    scaledOmega = SIMD3<Float>(
                        omega.x * capturedRotationScaleY,
                        omega.y * capturedRotationScaleZ,
                        omega.z * capturedRotationScaleX
                    )
                }
                let mag = simd_length(scaledOmega)
                let scaledQ: simd_quatf = (mag < 1e-6)
                    ? simd_quatf(ix: 0, iy: 0, iz: 0, r: 1)
                    : simd_quatf(angle: mag, axis: scaledOmega / mag)
                var target = simd_float4x4(scaledQ)
                target.columns.3 = SIMD4(sp.x, sp.y, sp.z, 1)
                poseToSendMatrix = target
            } else {
                poseToSendMatrix = nil
            }

            client.send(pose: poseToSendMatrix.map(arkitToROSPose),
                        buttonSync: capturedSync, toolValue: capturedToolValue,
                        buttonRecording: capturedRecording, buttonDiscard: capturedDiscard,
                        buttonResetEnv: capturedResetEnv, srcTimestamp: capturedFrameTimestamp)
        }
    }

    func sendZeroState() {
        let client = wsClient!
        Task.detached {
            // No ARFrame here; CACurrentMediaTime() is the same mach monotonic
            // clock as ARFrame.timestamp, so the source timestamp stays comparable.
            client.send(pose: nil,
                        buttonSync: false, toolValue: 0.2,
                        buttonRecording: false, buttonDiscard: false, buttonResetEnv: false,
                        srcTimestamp: CACurrentMediaTime())
        }
    }

    private func flushArPeriodSummary(windowS: Double) {
        wsClient.sendDiagnostics(
            Self.formatPeriodSummary(deltas: arPeriodDeltasMs, windowS: windowS,
                                     gapCount: arGapCount, maxGapMs: arMaxGapMs))
        arPeriodDeltasMs.removeAll(keepingCapacity: true)
        arGapCount = 0
        arMaxGapMs = 0
    }

    private static func formatPeriodSummary(deltas: [Double], windowS: Double,
                                            gapCount: Int, maxGapMs: Double) -> String {
        let sorted = deltas.sorted()
        let n = sorted.count
        func pct(_ p: Double) -> Double {
            var idx = Int((p / 100.0 * Double(n)).rounded(.up))
            if idx > 0 { idx -= 1 }
            if idx >= n { idx = n - 1 }
            return sorted[idx]
        }
        var missed = 0
        for d in deltas {
            let slots = Int(((d + expectedFrameMs) / expectedFrameMs).rounded())
            if slots > 1 { missed += slots - 1 }
        }
        return String(format:
            "ARKit period Δ (vs %.1fms) over %.1fs: N=%ld gaps>%.0f%%=%ld longest=%.1fms ~missed=%ld | p50=%.1f p90=%.1f p95=%.1f p99=%.1f ms",
            expectedFrameMs, windowS, n, gapThresholdRatio * 100, gapCount, maxGapMs,
            missed, pct(50), pct(90), pct(95), pct(99))
    }
}
