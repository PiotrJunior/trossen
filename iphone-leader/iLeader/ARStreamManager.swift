import SwiftUI
import ARKit
import AudioToolbox
import Combine

// MARK: - AR Stream Manager

/// Everything one ARKit frame needs to carry off the main actor. Captured as a
/// unit so the detached send task has no way to reach back for live state --
/// previously thirteen separate `captured*` locals, which is thirteen chances
/// to add a fourteenth read that isn't captured at all.
nonisolated private struct FrameSnapshot: Sendable {
    let transform: simd_float4x4
    /// ARKit capture time of this frame (iOS monotonic boot clock). Forwarded
    /// to ROS so source cadence can be compared against wire-arrival cadence.
    let frameTimestamp: TimeInterval
    let sync: Bool
    let toolValue: Float
    let recording: Bool
    let discard: Bool
    let freeDrive: Bool
    let success: Bool
    let fail: Bool
    let robotHome: simd_float4x4?
    let leaderHome: simd_float4x4?
    let translation: AxisScale
    let rotation: AxisScale
}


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
    /// The scale settings as the send path wants them. The individual
    /// @Published properties stay because SettingsPage binds to each one.
    var translationAxisScale: AxisScale {
        AxisScale(unified: translationUnified, uniform: translationScale,
                  x: translationScaleX, y: translationScaleY, z: translationScaleZ)
    }
    var rotationAxisScale: AxisScale {
        AxisScale(unified: rotationUnified, uniform: rotationScale,
                  x: rotationScaleX, y: rotationScaleY, z: rotationScaleZ)
    }

    /// Sets the robot-home anchor: the phone pose whose basis the sent
    /// motion is expressed in.
    func setRobotHome(_ transform: simd_float4x4) {
        robotHomeCalib = transform
    }

    /// Call when Sync is pressed: freezes the phone pose that this
    /// engagement's motion is measured from.
    func beginSyncEngagement() {
        leaderHomeCalib = currentTransform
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
        let snapshot = FrameSnapshot(
            transform: currentTransform,
            frameTimestamp: frame.timestamp,
            sync: buttonSync,
            toolValue: toolValue,
            recording: buttonRecording,
            discard: buttonDiscard,
            freeDrive: buttonFreeDrive,
            success: buttonSuccess,
            fail: buttonFail,
            robotHome: robotHomeCalib,
            leaderHome: leaderHomeCalib,
            translation: translationAxisScale,
            rotation: rotationAxisScale
        )
        // Momentary buttons: cleared once captured, so each press is reported
        // on exactly one frame.
        for pressed in [snapshot.discard, snapshot.success, snapshot.fail] where pressed {
            DispatchQueue.main.async { self.onRecordingEnded?() }
        }
        buttonDiscard = false
        buttonSuccess = false
        buttonFail = false
        let client = wsClient!

        Task.detached {
            let sentPose: Pose?
            // Defensive: Free Drive and Sync are mutually exclusive at the UI
            // level already, but never compute a position target while Free
            // Drive is on regardless -- the two are different arm control
            // modes (position vs. external-effort) and must not overlap.
            if snapshot.sync, !snapshot.freeDrive,
               let robotHome = snapshot.robotHome, let leaderHome = snapshot.leaderHome {
                sentPose = leaderMotion(
                    transform: snapshot.transform,
                    leaderHome: leaderHome,
                    robotHome: robotHome,
                    translation: snapshot.translation,
                    rotation: snapshot.rotation
                )
            } else {
                sentPose = nil
            }
            DispatchQueue.main.async { [weak self] in
                self?.lastSentPose = sentPose
            }

            client.send(pose: sentPose,
                        buttonSync: snapshot.sync, toolValue: snapshot.toolValue,
                        buttonRecording: snapshot.recording, buttonDiscard: snapshot.discard,
                        buttonFreeDrive: snapshot.freeDrive, buttonSuccess: snapshot.success,
                        buttonFail: snapshot.fail, srcTimestamp: snapshot.frameTimestamp)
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
