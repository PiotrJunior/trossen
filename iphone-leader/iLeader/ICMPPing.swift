import Foundation
import Darwin

struct TestResult {
    let success: Bool
    let message: String
}

// MARK: - ICMP Ping (raw socket)

enum ICMPPing {

    /// Sends a single ICMP echo request and waits for a reply.
    /// Must be called off the main thread.
    static func ping(host: String, timeoutSeconds: Int = 5) -> TestResult {

        // Resolve address
        var hints = addrinfo()
        hints.ai_family = AF_INET
        hints.ai_socktype = SOCK_DGRAM
        var infoPtr: UnsafeMutablePointer<addrinfo>?

        let resolveStatus = getaddrinfo(host, nil, &hints, &infoPtr)
        guard resolveStatus == 0, let info = infoPtr else {
            let errStr = String(cString: gai_strerror(resolveStatus))
            return TestResult(success: false, message: "DNS resolve failed: \(errStr)")
        }
        defer { freeaddrinfo(infoPtr) }

        // Extract sockaddr_in
        var addr = sockaddr_in()
        memcpy(&addr, info.pointee.ai_addr, Int(info.pointee.ai_addrlen))

        // Create DGRAM ICMP socket (doesn't require root on iOS)
        let sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_ICMP)
        guard sock >= 0 else {
            return TestResult(success: false, message: "Failed to create socket: \(String(cString: strerror(errno)))")
        }
        defer { close(sock) }

        // Set receive timeout
        var tv = timeval(tv_sec: timeoutSeconds, tv_usec: 0)
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, socklen_t(MemoryLayout<timeval>.size))

        // Build ICMP echo request
        let identifier = UInt16.random(in: 0...UInt16.max)
        let sequence: UInt16 = 1
        var packet = ICMPEchoHeader(
            type: 8,        // Echo request
            code: 0,
            checksum: 0,
            identifier: identifier.bigEndian,
            sequence: sequence.bigEndian
        )
        // 56 bytes of payload (standard ping size)
        let payloadSize = 56
        var payload = Data(count: payloadSize)
        for i in 0..<payloadSize { payload[i] = UInt8(i & 0xFF) }

        var packetData = Data(bytes: &packet, count: MemoryLayout<ICMPEchoHeader>.size)
        packetData.append(payload)

        // Compute checksum
        let checksum = icmpChecksum(data: packetData)
        packetData[2] = UInt8(checksum & 0xFF)
        packetData[3] = UInt8((checksum >> 8) & 0xFF)

        // Send
        let sendTime = CFAbsoluteTimeGetCurrent()
        let sent = packetData.withUnsafeBytes { ptr in
            withUnsafePointer(to: addr) { addrPtr in
                addrPtr.withMemoryRebound(to: sockaddr.self, capacity: 1) { sa in
                    sendto(sock, ptr.baseAddress, packetData.count, 0, sa, socklen_t(MemoryLayout<sockaddr_in>.size))
                }
            }
        }

        guard sent == packetData.count else {
            return TestResult(success: false, message: "Send failed: \(String(cString: strerror(errno)))")
        }

        // Receive
        var recvBuffer = [UInt8](repeating: 0, count: 256)
        let recvLen = recv(sock, &recvBuffer, recvBuffer.count, 0)

        guard recvLen > 0 else {
            if errno == EAGAIN || errno == EWOULDBLOCK {
                return TestResult(success: false, message: "Ping timed out after \(timeoutSeconds)s — host unreachable.")
            }
            return TestResult(success: false, message: "Receive failed: \(String(cString: strerror(errno)))")
        }

        let elapsed = (CFAbsoluteTimeGetCurrent() - sendTime) * 1000.0

        // Parse response — may or may not include IP header
        let icmpOffset: Int
        if recvLen >= 20 && (recvBuffer[0] >> 4) == 4 {
            // First byte high nibble is 4 → IPv4 header present
            // IP header length is in the low nibble (in 32-bit words)
            let ihl = Int(recvBuffer[0] & 0x0F) * 4
            icmpOffset = ihl
        } else {
            // No IP header — response starts with ICMP
            icmpOffset = 0
        }

        guard recvLen > icmpOffset else {
            return TestResult(success: false, message: "Response too short (\(recvLen) bytes).")
        }

        let icmpType = recvBuffer[icmpOffset]
        let icmpCode = recvBuffer[icmpOffset + 1]

        switch icmpType {
        case 0: // Echo reply
            // Verify it's our reply
            if recvLen >= icmpOffset + 8 {
                let replyId = UInt16(recvBuffer[icmpOffset + 4]) << 8 | UInt16(recvBuffer[icmpOffset + 5])
                if replyId == identifier {
                    return TestResult(
                        success: true,
                        message: String(format: "Reply from %@: time=%.1fms", host, elapsed)
                    )
                }
            }
            return TestResult(
                success: true,
                message: String(format: "Reply from %@: time=%.1fms", host, elapsed)
            )

        case 3: // Destination unreachable
            let reasons: [UInt8: String] = [
                0: "Network unreachable",
                1: "Host unreachable",
                2: "Protocol unreachable",
                3: "Port unreachable",
                4: "Fragmentation needed",
                6: "Destination network unknown",
                7: "Destination host unknown",
                13: "Communication administratively prohibited"
            ]
            let reason = reasons[icmpCode] ?? "Code \(icmpCode)"
            return TestResult(success: false, message: "Destination unreachable: \(reason).")

        case 11: // Time exceeded
            return TestResult(success: false, message: "Time exceeded (TTL expired in transit).")

        default:
            return TestResult(success: false, message: "Unexpected ICMP response: type=\(icmpType), code=\(icmpCode).")
        }
    }

    // MARK: - ICMP packet structure

    private struct ICMPEchoHeader {
        var type: UInt8
        var code: UInt8
        var checksum: UInt16
        var identifier: UInt16
        var sequence: UInt16
    }

    // MARK: - Checksum (RFC 1071)

    private static func icmpChecksum(data: Data) -> UInt16 {
        var sum: UInt32 = 0
        let bytes = [UInt8](data)
        var i = 0

        while i < bytes.count - 1 {
            let word = UInt32(bytes[i]) | (UInt32(bytes[i + 1]) << 8)
            sum += word
            i += 2
        }

        if i < bytes.count {
            sum += UInt32(bytes[i])
        }

        while sum >> 16 != 0 {
            sum = (sum & 0xFFFF) + (sum >> 16)
        }

        return ~UInt16(sum & 0xFFFF)
    }
}
