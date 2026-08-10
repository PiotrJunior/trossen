import Foundation

struct InterfaceInfo: Identifiable {
    let id: String      // interface name, e.g. "en0"
    let ip: String
    let type: String    // "Wi-Fi", "Ethernet", "Cellular"
}

func getAllInterfaces() -> [InterfaceInfo] {
    var results: [InterfaceInfo] = []
    var ifaddr: UnsafeMutablePointer<ifaddrs>?

    guard getifaddrs(&ifaddr) == 0, let firstAddr = ifaddr else {
        return results
    }

    for ptr in sequence(first: firstAddr, next: { $0.pointee.ifa_next }) {
        let interface = ptr.pointee
        let addrFamily = interface.ifa_addr.pointee.sa_family

        if addrFamily == UInt8(AF_INET) {
            let name = String(cString: interface.ifa_name)

            let isEthernet = name.hasPrefix("en") && name != "en0"
            let isWifi = name == "en0"
            let isCellular = name.hasPrefix("pdp_ip")

            if isEthernet || isWifi || isCellular {
                var hostname = [CChar](repeating: 0, count: Int(NI_MAXHOST))
                getnameinfo(interface.ifa_addr, socklen_t(interface.ifa_addr.pointee.sa_len),
                            &hostname, socklen_t(hostname.count),
                            nil, socklen_t(0), NI_NUMERICHOST)

                let ip = String(cString: hostname)
                let type = isEthernet ? "Ethernet" : isWifi ? "Wi-Fi" : "Cellular"
                results.append(InterfaceInfo(id: name, ip: ip, type: type))
            }
        }
    }
    freeifaddrs(ifaddr)
    return results
}

func hasNetwork() -> Bool {
    !getAllInterfaces().isEmpty
}
