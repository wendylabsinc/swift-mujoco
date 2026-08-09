// Sources/go2-observe/main.swift
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// Passive, read-only connectivity check against a real (or loopback) Go2:
// subscribes to LowState and prints a low-rate summary. NEVER constructs or
// publishes a LowCmd — there is no code path here that could command the
// robot, not just "isn't used." This is the first step of the hardware
// bring-up checklist: prove DDS discovery and message decoding work before
// anything is ever sent.

let arguments = Array(CommandLine.arguments.dropFirst())
var domainId: Int = 0
var stateTopic = "lowstate"
var peers: [String] = []
var networkInterface: String?
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--peer": index += 1; if index < arguments.count { peers.append(arguments[index]) }
    case "--interface": index += 1; if index < arguments.count { networkInterface = arguments[index] }
    default:
        print("[go2-observe] unknown argument: \(arguments[index])")
        exit(2)
    }
    index += 1
}

// --peer switches discovery from multicast to explicit unicast — a
// diagnostic/fallback for networks where multicast isn't forwarded between
// WiFi clients. --interface pins which local network interface CycloneDDS
// binds to — a diagnostic/fallback for machines with multiple active
// interfaces (VPNs, Docker/container bridges, etc.) where automatic
// interface selection picks the wrong one. Both are independent of each
// other and default to unchanged (automatic) behavior when omitted.
let config: TransportConfig
if peers.isEmpty && networkInterface == nil {
    config = .ddsMulticast(domainId: domainId)
    print("[go2-observe] connecting (multicast, domain \(domainId), topic '\(stateTopic)')...")
} else if peers.isEmpty {
    config = TransportConfig(type: .dds, domainId: domainId, ddsNetworkInterface: networkInterface)
    print(
        "[go2-observe] connecting (multicast, interface \(networkInterface!), "
            + "domain \(domainId), topic '\(stateTopic)')...")
} else {
    let ddsPeers = peers.map { DDSPeer.peer(address: $0, domainId: domainId) }
    config = TransportConfig(
        type: .dds, domainId: domainId, ddsDiscoveryMode: .unicast, ddsUnicastPeers: ddsPeers,
        ddsNetworkInterface: networkInterface)
    print(
        "[go2-observe] connecting (unicast to \(peers)"
            + (networkInterface.map { ", interface \($0)" } ?? "")
            + ", domain \(domainId), topic '\(stateTopic)')...")
}
let transport = try await ROS2Transport(nodeName: "go2_observe", transport: config)
let states = try await transport.subscribe(LowState.self, topic: stateTopic)

let adapter = Go2Adapter()
var lastPrint: Double = 0
let printInterval: Double = 0.5

for await state in states {
    let now = Date().timeIntervalSinceReferenceDate
    guard now - lastPrint >= printInterval else { continue }
    lastPrint = now

    let observation = adapter.observation(from: state, stamp: RobotTime(seconds: now))
    let positions = observation.joints.map { String(format: "%.3f", $0.position) }.joined(separator: ", ")
    let q = observation.imu.orientation
    let contacts = observation.contacts.filter(\.inContact).count
    print("""
        [go2-observe] joints=[\(positions)] \
        quat=(w:\(String(format: "%.2f", q.0)), x:\(String(format: "%.2f", q.1)), \
        y:\(String(format: "%.2f", q.2)), z:\(String(format: "%.2f", q.3))) \
        contacts=\(contacts)/4
        """)
}

print("[go2-observe] state stream ended.")
await transport.shutdown()
