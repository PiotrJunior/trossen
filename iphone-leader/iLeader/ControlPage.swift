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
/// Not private: ARStreamManager.swift reads it too.
var wsTarget: ServerTarget? {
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
// Not private: ARStreamManager.swift reads it too.
nonisolated let toolDefault: Float = 0.2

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
                // No engagement reference to freeze: the host watches the
                // sync flag and snapshots the raw camera pose on the rising
                // edge itself, which also absorbs the frame of latency
                // between the press and the frame carrying it.
                manager.buttonSync = true
            } else {
                syncReleasedAt = Date()
                manager.buttonSync = false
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
