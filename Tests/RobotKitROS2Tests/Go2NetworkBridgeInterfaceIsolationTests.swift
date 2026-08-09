import SwiftROS2
import Testing

#if canImport(Darwin)
import Darwin
#else
import Glibc
#endif

@testable import RobotKitROS2

// Regression test for a real production incident: go2-network-bridge opens
// two ROS2Transport instances in one process, both on DDS domain 0, one
// pinned to the robot's Ethernet interface and one pinned to a WiFi
// interface. Before the swift-ros2 fix this test pins against (see
// Package.swift's dependency comment), CycloneDDS domain configuration was
// process-global per domain_id, so the second transport's interface pin was
// silently discarded and it joined the first transport's domain — meaning
// traffic meant for WiFi was actually echoed back onto the robot's own
// Ethernet network. This test proves that no longer happens, using this
// repo's own dependency-pinned swift-ros2 (not just the upstream fix's own
// isolated test suite).
@Test func go2NetworkBridgeStyleTransportsDoNotCrossContaminate() async throws {
    guard let robotInterface = loopbackIPv4InterfaceName() else {
        return
    }
    guard let wifiInterface = firstNonLoopbackIPv4InterfaceName(excluding: robotInterface) else {
        return
    }

    // Mirrors go2-network-bridge/main.swift's exact construction: two
    // ROS2Transport instances, same domain, different interfaces, one process.
    let robotSideConfig = TransportConfig(type: .dds, domainId: 81, ddsNetworkInterface: robotInterface)
    let robotSide = try await ROS2Transport(nodeName: "bridge_test_robot", transport: robotSideConfig)

    let wifiSideConfig = TransportConfig(type: .dds, domainId: 81, ddsNetworkInterface: wifiInterface)
    let wifiSide = try await ROS2Transport(nodeName: "bridge_test_wifi", transport: wifiSideConfig)

    // A third transport, pinned ONLY to the robot's interface, simulating
    // something else on the robot's own network (e.g. the robot's own
    // controller) that must never see traffic the bridge publishes on the
    // WiFi side — that cross-contamination is exactly what the real incident
    // was. It also serves as the robot channel's own positive control: if it
    // can't even see genuine robot-side traffic, the "no leak" result below
    // would be vacuous.
    let robotNetworkObserverConfig = TransportConfig(type: .dds, domainId: 81, ddsNetworkInterface: robotInterface)
    let robotNetworkObserver = try await ROS2Transport(
        nodeName: "bridge_test_robot_observer", transport: robotNetworkObserverConfig)

    // A fourth transport, pinned to the WiFi interface, proving the WiFi side
    // can actually deliver traffic.
    let wifiNetworkObserverConfig = TransportConfig(type: .dds, domainId: 81, ddsNetworkInterface: wifiInterface)
    let wifiNetworkObserver = try await ROS2Transport(
        nodeName: "bridge_test_wifi_observer", transport: wifiNetworkObserverConfig)

    do {
        let result = try await runIsolationProbe(
            robotSide: robotSide, wifiSide: wifiSide,
            robotNetworkObserver: robotNetworkObserver, wifiNetworkObserver: wifiNetworkObserver)
        await shutdownAll([robotSide, wifiSide, robotNetworkObserver, wifiNetworkObserver])

        // Positive controls first — if either fails, the leak assertion below
        // would be meaningless (a channel that received nothing "leaked"
        // nothing). These are real assertion failures, not skips: both
        // interfaces were confirmed to exist before any of this ran.
        #expect(
            result.robotObserverSaw.contains("robot-side-message"),
            "robot-side observer never received genuine robot-side traffic — same-interface round trip is broken")
        #expect(
            result.wifiObserverSaw.contains("wifi-side-message"),
            "WiFi-side observer never received genuine WiFi-side traffic — same-interface round trip is broken")
        #expect(
            !result.robotObserverSaw.contains("wifi-side-message"),
            "WiFi-side publish leaked onto the robot-only interface")
    } catch {
        await shutdownAll([robotSide, wifiSide, robotNetworkObserver, wifiNetworkObserver])
        throw error
    }
}

private struct IsolationProbeResult {
    var robotObserverSaw: Set<String>
    var wifiObserverSaw: Set<String>
}

private func runIsolationProbe(
    robotSide: ROS2Transport, wifiSide: ROS2Transport,
    robotNetworkObserver: ROS2Transport, wifiNetworkObserver: ROS2Transport
) async throws -> IsolationProbeResult {
    let robotObserverStream = try await robotNetworkObserver.subscribe(
        StringMsg.self, topic: "bridge_isolation_probe")
    let wifiObserverStream = try await wifiNetworkObserver.subscribe(
        StringMsg.self, topic: "bridge_isolation_probe")
    try await Task.sleep(for: .milliseconds(500))

    let robotObserverSaw = Collector()
    let wifiObserverSaw = Collector()

    // Two observer tasks run indefinitely (until cancelled) collecting
    // whatever they see; two publisher tasks and a timer task are the only
    // ones guaranteed to complete on their own. Waiting for exactly those 3
    // completions, then cancelling the rest, avoids ever blocking forever on
    // an observer that (correctly, in the no-leak case) never receives
    // anything.
    await withTaskGroup(of: Void.self) { group -> Void in
        defer { group.cancelAll() }
        group.addTask {
            for await msg in robotObserverStream { await robotObserverSaw.insert(msg.data) }
        }
        group.addTask {
            for await msg in wifiObserverStream { await wifiObserverSaw.insert(msg.data) }
        }
        group.addTask {
            for _ in 0..<40 {
                try? await robotSide.publish(StringMsg(data: "robot-side-message"), topic: "bridge_isolation_probe")
                try? await Task.sleep(for: .milliseconds(50))
            }
        }
        group.addTask {
            for _ in 0..<40 {
                try? await wifiSide.publish(StringMsg(data: "wifi-side-message"), topic: "bridge_isolation_probe")
                try? await Task.sleep(for: .milliseconds(50))
            }
        }
        group.addTask {
            // Generous grace period beyond the ~2s publish loops above, so a
            // real leak has time to arrive before the negative control is
            // trusted.
            try? await Task.sleep(for: .seconds(5))
        }

        var completed = 0
        while completed < 3 {
            _ = await group.next()
            completed += 1
        }
    }

    return await IsolationProbeResult(
        robotObserverSaw: robotObserverSaw.snapshot, wifiObserverSaw: wifiObserverSaw.snapshot)
}

private actor Collector {
    private var seen: Set<String> = []
    func insert(_ value: String) { seen.insert(value) }
    var snapshot: Set<String> { seen }
}

private func shutdownAll(_ transports: [ROS2Transport]) async {
    await withTaskGroup(of: Void.self) { group in
        for transport in transports {
            group.addTask { await transport.shutdown() }
        }
    }
}

/// Names of UP interfaces that carry an IPv4 address. CycloneDDS can only pin
/// to such an interface; anything else makes domain construction fail.
private func ipv4InterfaceNames() -> Set<String> {
    var head: UnsafeMutablePointer<ifaddrs>?
    guard getifaddrs(&head) == 0 else { return [] }
    defer { freeifaddrs(head) }
    var names = Set<String>()
    var cursor = head
    while let entry = cursor {
        let ifa = entry.pointee
        if let sa = ifa.ifa_addr, sa.pointee.sa_family == UInt8(AF_INET),
            (ifa.ifa_flags & UInt32(IFF_UP)) != 0
        {
            names.insert(String(cString: ifa.ifa_name))
        }
        cursor = ifa.ifa_next
    }
    return names
}

private func loopbackIPv4InterfaceName() -> String? {
    let available = ipv4InterfaceNames()
    for candidate in ["lo0", "lo"] where available.contains(candidate) {
        return candidate
    }
    return nil
}

private func firstNonLoopbackIPv4InterfaceName(excluding loopback: String) -> String? {
    let available = ipv4InterfaceNames()
    for preferred in ["en0", "en1", "eth0", "eth1"] where available.contains(preferred) {
        return preferred
    }
    return available.sorted().first {
        $0 != loopback && !$0.hasPrefix("lo") && !$0.hasPrefix("utun")
            && !$0.hasPrefix("awdl") && !$0.hasPrefix("llw")
    }
}
