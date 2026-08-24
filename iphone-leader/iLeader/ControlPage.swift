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

/// Formats the pose currently being sent over the wire, for the on-screen
/// debug row. Matches the values `WebSocketMotionClient.send` transmits.
private func sentPoseDebugText(_ pose: Pose?) -> String {
    guard let pose else { return "sent pose: — (not syncing)" }
    return String(
        format: "sent pos: %+.3f, %+.3f, %+.3f  quat: %+.3f, %+.3f, %+.3f, %+.3f",
        pose.tx, pose.ty, pose.tz, pose.qx, pose.qy, pose.qz, pose.qw
    )
}

/// Formats the robot's actual reported state, for the on-screen debug row.
private func robotStateDebugText(_ state: RobotState?, mismatch: Int?) -> String {
    if let mismatch {
        return "robot: protocol v\(mismatch) not supported by this build"
    }
    guard let state else { return "robot: — (no data)" }
    let p = state.pose
    return String(
        format: "robot [%@] pos: %+.3f, %+.3f, %+.3f  tool: %.2f",
        state.mode.label, p.tx, p.ty, p.tz, state.gripperPosition
    )
}

/// Resting value of the Tool slider, in slider units (0 = closed, 1 = open).
/// Single source of truth: the UI's initial value, the manager's initial
/// value, the backgrounding reset and the wire value in `sendZeroState` must
/// all agree, or backgrounding leaves the slider and the wire disagreeing and
/// the gripper moves on resume with no user input.
nonisolated private let toolDefault: Float = 0.2

/// Meters; must match GRIPPER_CLOSED_M / GRIPPER_OPEN_M in teleop_control.py,
/// which is what actually reports RobotState.gripperPosition.
private let gripperClosedM: Float = 0.0
private let gripperOpenM: Float = 0.04

/// Normalizes a reported gripper position (meters) to the Tool slider's
/// 0...1 fraction.
private func gripperFraction(_ meters: Float) -> Float {
    guard gripperOpenM > gripperClosedM else { return 0 }
    return max(0, min(1, (meters - gripperClosedM) / (gripperOpenM - gripperClosedM)))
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
    @State private var toolValue: Float = toolDefault
    private enum RecordingState {
        case idle, recording, succeeding, failing, discarding

        var isTransitional: Bool {
            self == .succeeding || self == .failing || self == .discarding
        }

        var transitionalLabel: (text: String, systemImage: String) {
            switch self {
            case .succeeding: return ("Marking success…", "checkmark.circle")
            case .failing: return ("Marking fail…", "xmark.circle")
            case .discarding: return ("Discarding…", "trash")
            case .idle, .recording: return ("", "")
            }
        }
    }
    @State private var recordingState: RecordingState = .idle
    @State private var recordingButtonCoolingDown = false
    @AppStorage("syncLatchingEnabled") private var syncLatchingEnabled = false
    @State private var syncHapticTimer: Timer?
    @State private var syncReleasedAt: Date? = nil

    @State private var robotCalibProgress: CGFloat = 0
    @State private var robotCalibTimer: Timer?
    @State private var freeDriveActive = false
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

            // Row 1c: Debug - pose currently being sent to the robot
            HStack {
                Text(sentPoseDebugText(manager.lastSentPose))
                    .font(.caption2.monospaced())
                    .foregroundColor(.secondary)
                    .lineLimit(1)
                    .minimumScaleFactor(0.7)
                Spacer()
            }
            .fixedSize(horizontal: false, vertical: true)

            // Row 1d: Debug - robot's actual reported position and status
            HStack {
                Text(robotStateDebugText(manager.lastRobotState,
                                         mismatch: manager.robotStateProtocolMismatch))
                    .font(.caption2.monospaced())
                    .foregroundColor(.secondary)
                    .lineLimit(1)
                    .minimumScaleFactor(0.7)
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
                    manager.setRobotHome(manager.currentTransform * Rz90)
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

            // Row 3: Free Drive toggle -- backdrivable/gravity-compensated
            // mode so the arm can be repositioned by hand. Mutually
            // exclusive with Sync (can't position-track and gravity-comp at
            // the same time), enforced by disabling each while the other is on.
            freeDriveButton()
                .frame(height: 56)
                .allowsHitTesting(manager.clientConnected && !buttonSync)
                .opacity(manager.clientConnected && !buttonSync ? 1.0 : 0.4)
                .padding(.horizontal, 32)

            // Row 4: Recording button
            let ready = manager.clientConnected
                && manager.robotHomeCalib != nil
            recordingButton()
                .frame(height: 144)
                .allowsHitTesting(ready && !recordingState.isTransitional && !recordingButtonCoolingDown)
                .opacity(ready ? 1.0 : 0.4)
                .padding(.horizontal, 32)

            Spacer()

            // Row 5: Tool slider on left half, Sync on right half
            HStack(spacing: 12) {
                toolSlider(value: $toolValue, actualValue: manager.lastRobotState.map { gripperFraction($0.gripperPosition) })
                    .frame(maxWidth: .infinity)
                syncButton()
                    .frame(maxWidth: .infinity)
                    .allowsHitTesting(!freeDriveActive)
                    .opacity(freeDriveActive ? 0.4 : 1.0)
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
            manager.onRecordingEnded = { recordingState = .idle }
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
                // Reject re-press if less than 100ms since release, or while
                // Free Drive holds the arm (mutually exclusive control modes)
                if freeDriveActive || (syncReleasedAt.map { Date().timeIntervalSince($0) < 0.1 } ?? false) {
                    buttonSync = false
                    return
                }
                manager.buttonSync = true
                manager.beginSyncEngagement()
            } else {
                syncReleasedAt = Date()
                manager.buttonSync = false
                manager.leaderHomeCalib = nil
            }
        }
        .onChange(of: toolValue) { manager.toolValue = toolValue }
        .onChange(of: freeDriveActive) { manager.buttonFreeDrive = freeDriveActive }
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
                toolValue = toolDefault
                recordingState = .idle
                syncHapticTimer?.invalidate()
                syncHapticTimer = nil
                robotCalibTimer?.invalidate()
                robotCalibTimer = nil
                robotCalibProgress = 0
                freeDriveActive = false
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

    private func toolSlider(value: Binding<Float>, actualValue: Float?) -> some View {
        ToolSlider(value: value, actualValue: actualValue)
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

    // MARK: - Free Drive button

    /// Toggles gravity-compensation mode: the arm goes backdrivable so it
    /// can be repositioned by hand (e.g. resetting the scene between
    /// episodes), same idea as `gravity_compensation.py` on the driver side.
    private func freeDriveButton() -> some View {
        Button {
            UIImpactFeedbackGenerator(style: .medium).impactOccurred()
            freeDriveActive.toggle()
        } label: {
            Label(freeDriveActive ? "Free Drive: ON" : "Free Drive",
                  systemImage: freeDriveActive ? "hand.raised.fill" : "hand.raised")
                .font(.caption2.bold())
                .multilineTextAlignment(.center)
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .background(freeDriveActive ? Color.purple : Color.secondary.opacity(0.15),
                    in: RoundedRectangle(cornerRadius: 10))
        .foregroundColor(freeDriveActive ? .white : .primary)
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
            // Recording state: label the episode's outcome to end it. This is
            // the per-episode success/fail signal HIL-SERL-style data
            // collection needs; Discard drops the episode entirely instead.
            HStack(spacing: 10) {
                Button {
                    UINotificationFeedbackGenerator().notificationOccurred(.success)
                    // Set success signal; AR frame will clear it and then transition to idle
                    manager.buttonSuccess = true
                    recordingState = .succeeding
                    startRecordingCooldown()
                } label: {
                    Label("Success", systemImage: "checkmark.circle.fill")
                        .font(.headline.bold())
                        .frame(maxWidth: .infinity, maxHeight: .infinity)
                        .contentShape(Rectangle())
                }
                .buttonStyle(.plain)
                .background(Color.green, in: RoundedRectangle(cornerRadius: 16))
                .foregroundColor(.white)

                Button {
                    UINotificationFeedbackGenerator().notificationOccurred(.warning)
                    // Set fail signal; AR frame will clear it and then transition to idle
                    manager.buttonFail = true
                    recordingState = .failing
                    startRecordingCooldown()
                } label: {
                    Label("Fail", systemImage: "xmark.circle.fill")
                        .font(.headline.bold())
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
                .frame(maxWidth: 64)
            }

        case .succeeding, .failing, .discarding:
            // Transitional: the outcome flag is sent for one frame, then idle.
            let (text, icon) = recordingState.transitionalLabel
            HStack(spacing: 12) {
                Label(text, systemImage: icon)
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
    /// Actual gripper position reported back by the robot (0...1, already
    /// normalized), drawn as a marker line over the commanded fill. nil
    /// while no robot state has been received yet.
    var actualValue: Float?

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

                if let actualValue {
                    let actualFrac = CGFloat(max(0, min(1, actualValue)))
                    Rectangle()
                        .fill(Color.white)
                        .frame(width: geo.size.width, height: 3)
                        .offset(y: -actualFrac * h)
                }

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
    /// Pose most recently sent over the wire, in the same coordinate frame
    /// and units as `WebSocketMotionClient.send`. nil whenever Sync isn't
    /// engaged (nothing meaningful is being sent).
    @Published var lastSentPose: Pose? = nil
    /// Robot's actual reported state, decoded from the server's robot-state
    /// messages. nil until the first one arrives after connecting.
    @Published var lastRobotState: RobotState? = nil
    /// Non-nil when the host is sending robot-state frames this build can't
    /// read. Display only -- it must never gate streaming, or a telemetry
    /// version bump would silently stop the arm from being driven.
    @Published var robotStateProtocolMismatch: Int? = nil

    /// How long a robot-state frame stays on screen after it stops being
    /// refreshed. Telemetry is optional, so "the host stopped sending" and
    /// "the host never sends any" should read identically -- showing a pose
    /// that stopped being true a while ago is worse than showing nothing.
    private static let robotStateStaleAfterS: TimeInterval = 1.0
    private var lastRobotStateAt: TimeInterval = 0
    private var robotStateStaleTimer: Timer?
    @Published var trackingState: ARCamera.TrackingState = .notAvailable
    @Published var robotHomeCalib: simd_float4x4? = nil
    @Published var leaderHomeCalib: simd_float4x4? = nil
    /// Last commanded offset from `robotHomeCalib`. Updated continuously
    /// while Sync is engaged; holds its last value while Sync is released
    /// (rather than resetting), so re-engaging Sync continues from wherever
    /// the robot was actually left instead of snapping back toward
    /// robotHomeCalib on the first frame of the new engagement.
    private var accumulatedRobotOffset: simd_float4x4 = matrix_identity_float4x4
    /// `accumulatedRobotOffset`, frozen for the duration of the current Sync
    /// engagement. This -- not `accumulatedRobotOffset` directly -- is what
    /// each frame composes onto. Without freezing it, each frame would
    /// compose onto the *previous frame's* already-composed result even
    /// though both frames measure the same still-growing delta since
    /// `leaderHomeCalib`, compounding it every frame instead of applying it
    /// once, causing runaway drift over the course of a single hold.
    private var engagementBaseOffset: simd_float4x4 = matrix_identity_float4x4

    /// Sets the robot-home anchor and resets accumulated state, since an
    /// offset measured from the old anchor has no meaning against a new one.
    func setRobotHome(_ transform: simd_float4x4) {
        robotHomeCalib = transform
        accumulatedRobotOffset = matrix_identity_float4x4
        engagementBaseOffset = matrix_identity_float4x4
    }

    /// Call when Sync is pressed: freezes the leader reference pose and
    /// snapshots the base this engagement's motion will be composed onto.
    func beginSyncEngagement() {
        leaderHomeCalib = currentTransform
        engagementBaseOffset = accumulatedRobotOffset
    }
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
    var toolValue: Float = toolDefault
    var buttonRecording = false
    var buttonDiscard = false
    /// Gravity-compensation ("Free Drive") toggle. Continuous, not momentary
    /// -- sent every frame reflecting the current on/off state, unlike the
    /// discard/success/fail flags below.
    var buttonFreeDrive = false
    var buttonSuccess = false
    var buttonFail = false
    /// Fired once the discard/success/fail flag has actually been sent for
    /// one frame and cleared, so the UI can drop out of its transitional state.
    var onRecordingEnded: (() -> Void)?
    var currentTransform: simd_float4x4 = matrix_identity_float4x4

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
                // Both cleared on every transition so state reported against
                // one host doesn't linger after switching to another.
                self?.robotStateProtocolMismatch = nil
                self?.lastRobotState = nil
            }
        }
        wsClient.onFPSUpdate = { [weak self] fps in
            DispatchQueue.main.async { self?.sendFps = fps }
        }
        wsClient.onRobotStateUpdate = { [weak self] state in
            DispatchQueue.main.async {
                self?.lastRobotState = state
                self?.lastRobotStateAt = CACurrentMediaTime()
            }
        }
        wsClient.onProtocolMismatch = { [weak self] version in
            DispatchQueue.main.async { self?.robotStateProtocolMismatch = version }
        }
        wsClient.start()
        robotStateStaleTimer = Timer.scheduledTimer(withTimeInterval: 0.25, repeats: true) { [weak self] _ in
            DispatchQueue.main.async {
                guard let self, self.lastRobotState != nil else { return }
                if CACurrentMediaTime() - self.lastRobotStateAt > Self.robotStateStaleAfterS {
                    self.lastRobotState = nil
                }
            }
        }
        session.delegate = self
        if let url = Bundle.main.url(forResource: "short_double_low", withExtension: "m4a") {
            AudioServicesCreateSystemSoundID(url as CFURL, &trackingAlertSoundID)
        }
    }

    deinit {
        robotStateStaleTimer?.invalidate()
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
            DispatchQueue.main.async { self.onRecordingEnded?() }
        }
        let capturedFreeDrive = buttonFreeDrive
        let capturedSuccess = buttonSuccess
        if capturedSuccess {
            buttonSuccess = false  // momentary: clear after capture
            DispatchQueue.main.async { self.onRecordingEnded?() }
        }
        let capturedFail = buttonFail
        if capturedFail {
            buttonFail = false  // momentary: clear after capture
            DispatchQueue.main.async { self.onRecordingEnded?() }
        }
        let capturedRobotHome = robotHomeCalib
        let capturedLeaderHome = leaderHomeCalib
        let capturedEngagementBaseOffset = engagementBaseOffset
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
        let client = wsClient!

        Task.detached {
            let poseToSendMatrix: simd_float4x4?
            // Defensive: Free Drive and Sync are mutually exclusive at the UI
            // level already, but never compute a position target while Free
            // Drive is on regardless -- the two are different arm control
            // modes (position vs. external-effort) and must not overlap.
            if capturedSync, !capturedFreeDrive, let robotHome = capturedRobotHome, let leaderHome = capturedLeaderHome {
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
                // Compose onto this engagement's frozen base rather than
                // using `target` directly, so this is relative to wherever
                // the robot currently is, not always relative to
                // robotHomeCalib. The base is frozen (not re-read live) so
                // a single continuous hold doesn't compound itself.
                poseToSendMatrix = capturedEngagementBaseOffset * target
            } else {
                poseToSendMatrix = nil
            }

            let sentPose = poseToSendMatrix.map(arkitToROSPose)
            DispatchQueue.main.async { [weak self] in
                self?.lastSentPose = sentPose
                if let poseToSendMatrix {
                    self?.accumulatedRobotOffset = poseToSendMatrix
                }
            }

            client.send(pose: sentPose,
                        buttonSync: capturedSync, toolValue: capturedToolValue,
                        buttonRecording: capturedRecording, buttonDiscard: capturedDiscard,
                        buttonFreeDrive: capturedFreeDrive, buttonSuccess: capturedSuccess,
                        buttonFail: capturedFail, srcTimestamp: capturedFrameTimestamp)
        }
    }

    func sendZeroState() {
        let client = wsClient!
        DispatchQueue.main.async { [weak self] in self?.lastSentPose = nil }
        Task.detached {
            // No ARFrame here; CACurrentMediaTime() is the same mach monotonic
            // clock as ARFrame.timestamp, so the source timestamp stays comparable.
            client.send(pose: nil,
                        buttonSync: false, toolValue: toolDefault,
                        buttonRecording: false, buttonDiscard: false, buttonFreeDrive: false,
                        buttonSuccess: false, buttonFail: false,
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
