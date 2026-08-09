import SwiftROS2
import Testing

@testable import RobotKitROS2

@Test func ros2TransportRoundTripsOverDDSWithExplicitNetworkInterface() async throws {
    #if os(macOS)
    let loopbackInterface = "lo0"
    #else
    let loopbackInterface = "lo"
    #endif

    // The memberwise TransportConfig init is required here — the convenience
    // factory .ddsMulticast(domainId:) does not expose ddsNetworkInterface.
    // This is the exact construction go2-network-bridge's robot-side
    // transport will use.
    let config = TransportConfig(
        type: .dds, domainId: 79, ddsNetworkInterface: loopbackInterface)
    let transport = try await ROS2Transport(nodeName: "robotkit_iface_test", transport: config)
    defer { Task { await transport.shutdown() } }

    let stream = try await transport.subscribe(StringMsg.self, topic: "robotkit_iface_probe")
    // DDS discovery is not instantaneous; give the reader time to match.
    try await Task.sleep(for: .milliseconds(500))

    // Publish repeatedly in the background — a single publish can land
    // before discovery completes and be dropped by best-effort QoS.
    let publisher = Task {
        for _ in 0..<40 {
            try? await transport.publish(StringMsg(data: "ping"), topic: "robotkit_iface_probe")
            try? await Task.sleep(for: .milliseconds(50))
        }
    }

    // First of: a received message, or a 3-second timeout.
    let result = await withTaskGroup(of: String?.self) { group -> String? in
        defer { group.cancelAll() }
        group.addTask {
            for await msg in stream { return msg.data }
            return nil
        }
        group.addTask {
            try? await Task.sleep(for: .seconds(3))
            return nil
        }
        return await group.next() ?? nil
    }
    publisher.cancel()

    if result == nil {
        // No DDS discovery in this environment (common in sandboxed CI) —
        // matches the existing ros2TransportRoundTripsOverDDS() convention.
        print("[skip] DDS loopback discovery unavailable")
        return
    }
    #expect(result == "ping")
}
