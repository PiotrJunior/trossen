import Foundation
import simd
import Network
import MessagePack
import QuartzCore

private let motionProtocolVersion: Double = 3.0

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

final class WebSocketMotionServer: @unchecked Sendable {
    private let onConnectionChange: (@Sendable (Bool) -> Void)?
    var onStreamingCommand: (@Sendable (Bool) -> Void)?
    var onFPSUpdate: (@Sendable (Double) -> Void)?

    private let queue = DispatchQueue(label: "WebSocketMotionServer.queue")

    private var listener: NWListener?
    private var connection: NWConnection?
    private var currentPort: Int
    private var sendFrameCount = 0
    private var lastSendFPSTime: TimeInterval = CACurrentMediaTime()

    private var lastMessageTime: TimeInterval = 0
    private var heartbeatWatchdogTimer: DispatchSourceTimer?
    private let heartbeatTimeout: TimeInterval = 2.0

    init(port: Int, onConnectionChange: (@Sendable (Bool) -> Void)? = nil) {
        self.currentPort = port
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

    nonisolated func restart(port: Int) {
        queue.async { [weak self] in
            guard let self else { return }
            self.currentPort = port
            self._stop {
                self._start()
            }
        }
    }

    nonisolated func send(pose: Pose?, buttonSync: Bool, toolValue: Float, buttonRecording: Bool, buttonDiscard: Bool, buttonResetEnv: Bool, srcTimestamp: Double) {
        queue.async { [weak self] in
            self?._send(pose: pose, buttonSync: buttonSync, toolValue: toolValue, buttonRecording: buttonRecording, buttonDiscard: buttonDiscard, buttonResetEnv: buttonResetEnv, srcTimestamp: srcTimestamp)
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
        let wsOptions = NWProtocolWebSocket.Options()
        wsOptions.autoReplyPing = true

        // Disable Nagle: pose frames are tiny and time-critical, so send each
        // immediately rather than coalescing.
        let tcpOptions = NWProtocolTCP.Options()
        tcpOptions.noDelay = true
        let params = NWParameters(tls: nil, tcp: tcpOptions)
        params.defaultProtocolStack.applicationProtocols.insert(wsOptions, at: 0)

        do {
            listener = try NWListener(using: params, on: NWEndpoint.Port(rawValue: UInt16(currentPort))!)
        } catch {
            return
        }

        listener?.newConnectionHandler = { [weak self] newConn in
            self?.queue.async {
                self?._handleNewConnection(newConn)
            }
        }

        listener?.stateUpdateHandler = { [weak self] state in
            if case .failed = state {
                self?.queue.async { self?._stop() }
            }
        }

        listener?.start(queue: queue)
    }

    private func _stop(then completion: (() -> Void)? = nil) {
        _stopHeartbeatWatchdog()
        connection?.cancel()
        connection = nil
        onConnectionChange?(false)

        guard let listener = listener else {
            completion?()
            return
        }
        if let completion {
            listener.stateUpdateHandler = { [weak self] state in
                self?.queue.async {
                    if case .cancelled = state {
                        completion()
                    }
                }
            }
        }
        listener.cancel()
        self.listener = nil
    }

    private func _handleNewConnection(_ newConn: NWConnection) {
        if connection != nil {
            sendDiagnostics("rejected a second client connection from \(newConn.endpoint)", level: .warn)
            newConn.cancel()
            return
        }

        connection = newConn

        newConn.stateUpdateHandler = { [weak self] state in
            self?.queue.async {
                guard let self else { return }
                switch state {
                case .ready:
                    self.onConnectionChange?(true)
                    self._startHeartbeatWatchdog(newConn)
                    self._receiveLoop(newConn)
                case .failed, .cancelled:
                    if self.connection === newConn {
                        self._stopHeartbeatWatchdog()
                        self.connection = nil
                        self.onConnectionChange?(false)
                    }
                default:
                    break
                }
            }
        }

        newConn.start(queue: queue)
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
        guard let command = try? MessagePackDecoder().decode(Int.self, from: data) else { return }
        let streaming = command == 1
        if !streaming {
            sendFrameCount = 0
            lastSendFPSTime = CACurrentMediaTime()
            onFPSUpdate?(0)
        }
        onStreamingCommand?(streaming)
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
            }
        }
        timer.resume()
        heartbeatWatchdogTimer = timer
    }

    private func _stopHeartbeatWatchdog() {
        heartbeatWatchdogTimer?.cancel()
        heartbeatWatchdogTimer = nil
    }

    private func _send(pose: Pose?, buttonSync: Bool, toolValue: Float, buttonRecording: Bool, buttonDiscard: Bool, buttonResetEnv: Bool, srcTimestamp: Double) {
        guard let conn = connection else { return }

        let p = pose ?? Pose(tx: 0, ty: 0, tz: 0, qx: 0, qy: 0, qz: 0, qw: 1)
        // Homogeneous float64 array (protocol v3): widened from float32 so the
        // absolute ARKit capture timestamp (v[13], seconds since boot) keeps
        // sub-frame precision. ROS/Python decode every element as a double.
        let array: [Double] = [
            motionProtocolVersion,
            Double(p.tx), Double(p.ty), Double(p.tz),
            Double(p.qx), Double(p.qy), Double(p.qz), Double(p.qw),
            buttonSync ? 1.0 : 0.0,
            Double(toolValue),
            buttonRecording ? 1.0 : 0.0,
            buttonDiscard ? 1.0 : 0.0,
            buttonResetEnv ? 1.0 : 0.0,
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
