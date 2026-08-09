// Sources/go2-network-bridge/main.swift
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// Relays real LowState from the Go2's native DDS network (reachable only on
// the robot's own Ethernet interface) onto a WiFi-reachable network, so
// off-robot tooling (go2-observe, go2-hardware-bringup) can see genuine
// robot telemetry. State-only: there is no LowCmd code path anywhere in
// this binary, in either direction — the capability to command the robot
// must not exist here, matching go2-observe's own established principle.
// Runs continuously as a long-lived service, not a one-shot tool.

let arguments = Array(CommandLine.arguments.dropFirst())
var robotInterface: String?
var stateTopic = "lowstate"
var domainId = 0
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--robot-interface": index += 1; if index < arguments.count { robotInterface = arguments[index] }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    default: break
    }
    index += 1
}

guard let robotInterface else {
    print(
        "[go2-network-bridge] --robot-interface is required (e.g. --robot-interface enP8p1s0). "
            + "Usage: go2-network-bridge --robot-interface <name> [--topic-state lowstate] [--domain 0]")
    exit(2)
}

print("[go2-network-bridge] robot side: interface \(robotInterface), domain \(domainId), topic '\(stateTopic)'")
let robotSideConfig = TransportConfig(type: .dds, domainId: domainId, ddsNetworkInterface: robotInterface)
let robotSide = try await ROS2Transport(nodeName: "go2_bridge_robot", transport: robotSideConfig)

print("[go2-network-bridge] wifi side: default interface, domain \(domainId), topic '\(stateTopic)'")
let wifiSide = try await ROS2Transport(nodeName: "go2_bridge_wifi", transport: .ddsMulticast(domainId: domainId))

let states = try await robotSide.subscribe(LowState.self, topic: stateTopic)

print("[go2-network-bridge] relaying \(stateTopic) — Ctrl-C to stop.")

var didLogPublishFailure = false
var relayedCount = 0

for await state in states {
    do {
        try await wifiSide.publish(state, topic: stateTopic)
        didLogPublishFailure = false
        relayedCount += 1
        if relayedCount % 500 == 0 {
            print("[go2-network-bridge] relayed \(relayedCount) messages so far")
        }
    } catch {
        // Log only the first failure (or the first after a successful
        // publish) so a publish failure is distinguishable from silence —
        // without flooding the log if every publish keeps failing. A
        // dropped telemetry sample isn't safety-relevant the way a dropped
        // *command* would be, since this binary never sends commands.
        if !didLogPublishFailure {
            print("[go2-network-bridge] publish to \(stateTopic) (wifi side) failed: \(error)")
            didLogPublishFailure = true
        }
    }
}

// The robot-side subscribe stream ending means that transport gave up —
// fail loudly and exit non-zero rather than hang forever doing nothing, so
// the container's restart policy can retry.
print("[go2-network-bridge] robot-side state stream ended — exiting.")
await robotSide.shutdown()
await wifiSide.shutdown()
exit(1)
