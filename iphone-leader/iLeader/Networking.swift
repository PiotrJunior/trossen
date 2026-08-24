import Foundation
import simd
import Network
import MessagePack
import QuartzCore

// v4 added buttonSuccess/buttonFail (episode outcome labels for HIL-SERL-style
// data collection), extending the wire array from 14 to 16 elements. Also
// replaced buttonResetEnv (momentary, unused/no consumer) with
// buttonFreeDrive (continuous gravity-compensation toggle), same array slot.
private let motionProtocolVersion: Double = 4.0

/// Log level for diagnostics strings relayed to the ROS logs. The prefix is
/// parsed and stripped by the ROS client.
enum DiagLevel {
    case info, warn, error
    var prefix: String {
        switch self {
        case .info:  return ""
        case .warn:  return "WARN: "
        case .error: return "ERROR: "
        }
    }
}

struct Pose: Sendable {
    let tx, ty, tz: Float
    let qx, qy, qz, qw: Float
}

/// Versions the inbound (server -> phone) robot-state array independently of
/// motionProtocolVersion, which versions the outbound one. Must match
/// ROBOT_STATE_PROTOCOL_VERSION in iphone_leader_server.py.
private let robotStateProtocolVersion = 1

/// Fields this app reads out of the robot-state array. Frames are accepted
/// when they carry at least this many, not exactly this many, so a host that
/// appends fields within the same version stays compatible with older builds.
private let robotStateFieldCount = 12

/// Mirrors RobotMode in iphone_leader_server.py.
enum RobotMode: Int, Sendable {
    case initializing = 0
    case idle = 1
    case moving = 2
    case freeDrive = 3
    case error = 4

    var label: String {
        switch self {
        case .initializing: return "Initializing"
        case .idle: return "Idle"
        case .moving: return "Moving"
        case .freeDrive: return "Free Drive"
        case .error: return "Error"
        }
    }
}

/// One inbound frame describing the robot's actual current state, decoded
/// from the server's robot-state array.
///
/// Entirely optional: a host that never sends these is a supported
/// configuration, and the app must stream pose frames normally without them.
/// Nothing on the control path may read this type -- it is display only.
struct RobotState: Sendable {
    let pose: Pose
    let gripperPosition: Float
    let mode: RobotMode
    let streamingEnabled: Bool
    let timestamp: Double
}

/// Bonjour service type both this app and IPhoneLeaderServer advertise/browse
/// under. Shared constant so the two sides can't drift apart.
let iLeaderBonjourServiceType = "_ileader._tcp"
let iLeaderBonjourDomain = "local."

/// How to locate the Python server: either a manually-entered host/port, or
/// a Bonjour service discovered on the local network (identified by its
/// advertised instance name; Network.framework resolves the actual host/port
/// itself when connecting).
enum ServerTarget: Equatable {
    case manual(host: String, port: Int)
    case bonjour(name: String)
}

func arkitToROSPose(_ m: simd_float4x4) -> Pose {
    let tx = -m.columns.3.z
    let ty = -m.columns.3.x
    let tz =  m.columns.3.y

    let r = simd_float3x3(
        SIMD3( m.columns.2.z,  m.columns.2.x, -m.columns.2.y),
        SIMD3( m.columns.0.z,  m.columns.0.x, -m.columns.0.y),
        SIMD3(-m.columns.1.z, -m.columns.1.x,  m.columns.1.y)
    )
    let q = simd_quatf(r)
    return Pose(tx: tx, ty: ty, tz: tz,
                qx: q.vector.x, qy: q.vector.y, qz: q.vector.z, qw: q.vector.w)
}

/// Dials out to the Python-side server (IPhoneLeaderServer) and streams pose
/// frames to it. Retries the connection on a fixed interval until it
/// succeeds, and again after any disconnect, so it's safe to `start()`
/// before the server is up.
final class WebSocketMotionClient: @unchecked Sendable {
    private let onConnectionChange: (@Sendable (Bool) -> Void)?
    /// Fires once per connection when the host's robot-state frames carry a
    /// version this build can't read. Without it the mismatch is invisible:
    /// the link stays up and telemetry just silently stops decoding.
    var onProtocolMismatch: (@Sendable (Int) -> Void)?
    var onFPSUpdate: (@Sendable (Double) -> Void)?
    var onRobotStateUpdate: (@Sendable (RobotState) -> Void)?

    private let queue = DispatchQueue(label: "WebSocketMotionClient.queue")

    private var connection: NWConnection?
    private var currentTarget: ServerTarget?
    private var isRunning = false

    private var reconnectTimer: DispatchSourceTimer?
    private let reconnectInterval: TimeInterval = 2.0

    private var sendFrameCount = 0
    private var lastSendFPSTime: TimeInterval = CACurrentMediaTime()

    private var reportedProtocolMismatch = false
    private var lastMessageTime: TimeInterval = 0
    private var heartbeatWatchdogTimer: DispatchSourceTimer?
    private let heartbeatTimeout: TimeInterval = 2.0

    init(target: ServerTarget?, onConnectionChange: (@Sendable (Bool) -> Void)? = nil) {
        self.currentTarget = target
        self.onConnectionChange = onConnectionChange
    }

    // MARK: - Public API

    nonisolated func start() {
        queue.async { [weak self] in
            self?._start()
        }
    }

    nonisolated func stop() {
        queue.async { [weak self] in
            self?._stop()
        }
    }

    nonisolated func restart(target: ServerTarget) {
        queue.async { [weak self] in
            guard let self else { return }
            self.currentTarget = target
            self._stop {
                self._start()
            }
        }
    }

    nonisolated func send(pose: Pose?, buttonSync: Bool, toolValue: Float, buttonRecording: Bool, buttonDiscard: Bool, buttonFreeDrive: Bool, buttonSuccess: Bool, buttonFail: Bool, srcTimestamp: Double) {
        queue.async { [weak self] in
            self?._send(pose: pose, buttonSync: buttonSync, toolValue: toolValue, buttonRecording: buttonRecording, buttonDiscard: buttonDiscard, buttonFreeDrive: buttonFreeDrive, buttonSuccess: buttonSuccess, buttonFail: buttonFail, srcTimestamp: srcTimestamp)
        }
    }

    /// Sends a human-readable diagnostics line as a msgpack string. The ROS
    /// client distinguishes it from the motion array (which is never a string)
    /// and relays it into its log.
    nonisolated func sendDiagnostics(_ text: String, level: DiagLevel = .info) {
        let payload = level.prefix + text
        queue.async { [weak self] in self?._sendDiagnostics(payload) }
    }

    // MARK: - Internal (must be called on `queue`)

    private func _start() {
        isRunning = true
        _connect()
    }

    private func _connect() {
        guard isRunning else { return }
        guard let target = currentTarget else { return }
        _cancelReconnectTimer()
        reportedProtocolMismatch = false

        let wsOptions = NWProtocolWebSocket.Options()
        wsOptions.autoReplyPing = true

        // Disable Nagle: pose frames are tiny and time-critical, so send each
        // immediately rather than coalescing.
        let tcpOptions = NWProtocolTCP.Options()
        tcpOptions.noDelay = true
        let params = NWParameters(tls: nil, tcp: tcpOptions)
        params.defaultProtocolStack.applicationProtocols.insert(wsOptions, at: 0)

        let endpoint: NWEndpoint
        switch target {
        case .manual(let host, let port):
            guard let nwPort = NWEndpoint.Port(rawValue: UInt16(port)) else { return }
            endpoint = NWEndpoint.hostPort(host: NWEndpoint.Host(host), port: nwPort)
        case .bonjour(let name):
            // Network.framework resolves this to a concrete host/port itself
            // (via SRV/A record lookup) as part of connecting.
            endpoint = NWEndpoint.service(
                name: name, type: iLeaderBonjourServiceType, domain: iLeaderBonjourDomain, interface: nil
            )
        }

        let conn = NWConnection(to: endpoint, using: params)
        connection = conn

        conn.stateUpdateHandler = { [weak self] state in
            self?.queue.async {
                guard let self, self.connection === conn else { return }
                switch state {
                case .ready:
                    self.onConnectionChange?(true)
                    self._startHeartbeatWatchdog(conn)
                    self._receiveLoop(conn)
                case .failed, .cancelled:
                    self._handleDisconnect(conn)
                default:
                    break
                }
            }
        }

        conn.start(queue: queue)
    }

    private func _handleDisconnect(_ conn: NWConnection) {
        guard connection === conn else { return }
        _stopHeartbeatWatchdog()
        connection = nil
        onConnectionChange?(false)
        _scheduleReconnect()
    }

    private func _scheduleReconnect() {
        guard isRunning else { return }
        _cancelReconnectTimer()
        let timer = DispatchSource.makeTimerSource(queue: queue)
        timer.schedule(deadline: .now() + reconnectInterval)
        timer.setEventHandler { [weak self] in
            self?._connect()
        }
        timer.resume()
        reconnectTimer = timer
    }

    private func _cancelReconnectTimer() {
        reconnectTimer?.cancel()
        reconnectTimer = nil
    }

    private func _stop(then completion: (() -> Void)? = nil) {
        isRunning = false
        _cancelReconnectTimer()
        _stopHeartbeatWatchdog()

        guard let conn = connection else {
            completion?()
            return
        }
        connection = nil
        onConnectionChange?(false)

        if let completion {
            conn.stateUpdateHandler = { state in
                if case .cancelled = state {
                    completion()
                }
            }
        }
        conn.cancel()
    }

    private func _receiveLoop(_ conn: NWConnection) {
        conn.receiveMessage { [weak self] content, context, _, error in
            self?.queue.async {
                guard let self, self.connection === conn else { return }

                if let error = error {
                    _ = error  // Connection will transition to failed state
                    return
                }

                if let data = content, let context = context,
                   let wsMetadata = context.protocolMetadata(definition: NWProtocolWebSocket.definition) as? NWProtocolWebSocket.Metadata {
                    switch wsMetadata.opcode {
                    case .binary, .text:
                        self._handleMessage(data)
                    default:
                        break
                    }
                }

                // Continue receiving
                self._receiveLoop(conn)
            }
        }
    }

    private func _handleMessage(_ data: Data) {
        lastMessageTime = CACurrentMediaTime()
        // The server sends only one message shape now: the robot-state
        // array (see RobotState / ROBOT_STATE_PROTOCOL_VERSION in
        // iphone_leader_server.py). It doubles as the heartbeat, so any
        // successfully-decoded frame -- not a distinct message type -- is
        // what resets the watchdog above.
        guard let vals = try? MessagePackDecoder().decode([Double].self, from: data),
              vals.count >= robotStateFieldCount else { return }

        let version = Int(vals[0])
        guard version == robotStateProtocolVersion else {
            // Report once per connection rather than per frame -- at the
            // control loop rate this would otherwise flood both logs.
            if !reportedProtocolMismatch {
                reportedProtocolMismatch = true
                _sendDiagnostics(
                    DiagLevel.error.prefix
                    + "robot-state protocol v\(version); this build reads v\(robotStateProtocolVersion). Telemetry ignored."
                )
                onProtocolMismatch?(version)
            }
            return
        }

        // Decoded and carried through for display, but deliberately not acted
        // on: telemetry is optional enrichment, so nothing on the receive path
        // may decide whether this app streams. See RobotState.streamingEnabled.
        let streaming = vals[10] != 0

        let pose = Pose(tx: Float(vals[1]), ty: Float(vals[2]), tz: Float(vals[3]),
                         qx: Float(vals[4]), qy: Float(vals[5]), qz: Float(vals[6]), qw: Float(vals[7]))
        let mode = RobotMode(rawValue: Int(vals[9])) ?? .error
        onRobotStateUpdate?(RobotState(
            pose: pose, gripperPosition: Float(vals[8]), mode: mode,
            streamingEnabled: streaming, timestamp: vals[11]
        ))
    }

    // MARK: - Heartbeat watchdog

    private func _startHeartbeatWatchdog(_ conn: NWConnection) {
        _stopHeartbeatWatchdog()
        lastMessageTime = CACurrentMediaTime()

        let timer = DispatchSource.makeTimerSource(queue: queue)
        timer.schedule(deadline: .now() + heartbeatTimeout, repeating: 1.0)
        timer.setEventHandler { [weak self] in
            guard let self, self.connection === conn else { return }
            let elapsed = CACurrentMediaTime() - self.lastMessageTime
            if elapsed > self.heartbeatTimeout {
                self._stopHeartbeatWatchdog()
                conn.cancel()
                self.connection = nil
                self.onConnectionChange?(false)
                self._scheduleReconnect()
            }
        }
        timer.resume()
        heartbeatWatchdogTimer = timer
    }

    private func _stopHeartbeatWatchdog() {
        heartbeatWatchdogTimer?.cancel()
        heartbeatWatchdogTimer = nil
    }

    private func _send(pose: Pose?, buttonSync: Bool, toolValue: Float, buttonRecording: Bool, buttonDiscard: Bool, buttonFreeDrive: Bool, buttonSuccess: Bool, buttonFail: Bool, srcTimestamp: Double) {
        guard let conn = connection else { return }

        let p = pose ?? Pose(tx: 0, ty: 0, tz: 0, qx: 0, qy: 0, qz: 0, qw: 1)
        // Homogeneous float64 array (protocol v4): widened from float32 so the
        // absolute ARKit capture timestamp (v[15], seconds since boot) keeps
        // sub-frame precision. ROS/Python decode every element as a double.
        let array: [Double] = [
            motionProtocolVersion,
            Double(p.tx), Double(p.ty), Double(p.tz),
            Double(p.qx), Double(p.qy), Double(p.qz), Double(p.qw),
            buttonSync ? 1.0 : 0.0,
            Double(toolValue),
            buttonRecording ? 1.0 : 0.0,
            buttonDiscard ? 1.0 : 0.0,
            buttonFreeDrive ? 1.0 : 0.0,
            buttonSuccess ? 1.0 : 0.0,
            buttonFail ? 1.0 : 0.0,
            srcTimestamp,
        ]

        guard let data = try? MessagePackEncoder().encode(array) else { return }

        let metadata = NWProtocolWebSocket.Metadata(opcode: .binary)
        let context = NWConnection.ContentContext(identifier: "ws", metadata: [metadata])
        conn.send(content: data, contentContext: context, completion: .idempotent)

        sendFrameCount += 1
        let now = CACurrentMediaTime()
        if now - lastSendFPSTime >= 1.0 {
            let fps = Double(sendFrameCount) / (now - lastSendFPSTime)
            sendFrameCount = 0
            lastSendFPSTime = now
            onFPSUpdate?(fps)
        }
    }

    private func _sendDiagnostics(_ text: String) {
        guard let conn = connection else { return }
        guard let data = try? MessagePackEncoder().encode(text) else { return }
        let metadata = NWProtocolWebSocket.Metadata(opcode: .binary)
        let context = NWConnection.ContentContext(identifier: "ws", metadata: [metadata])
        conn.send(content: data, contentContext: context, completion: .idempotent)
    }
}
