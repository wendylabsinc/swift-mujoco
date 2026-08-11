// Sources/go2-walk-policy-real/Go2WalkPolicyRealIO.swift
import Foundation
import Go2WalkPolicy
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

/// Set from the SIGINT handler; read once per control tick.
final class StopFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var value = false
    func set() { lock.lock(); value = true; lock.unlock() }
    func isSet() -> Bool { lock.lock(); defer { lock.unlock() }; return value }
}

/// Set by the background motion-control watch when a service takes the
/// motors back mid-run. Read once per control tick, like `StopFlag`.
final class ReclaimFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var serviceName: String?
    func set(_ name: String) { lock.lock(); if serviceName == nil { serviceName = name }; lock.unlock() }
    func reclaimedBy() -> String? { lock.lock(); defer { lock.unlock() }; return serviceName }
}

actor LatestState {
    private var value: LowState?
    func store(_ state: LowState) { value = state }
    func current() -> LowState? { value }
}

/// Plumbs a real Go2 -- a DDS `LowState` subscription in, a DDS `LowCmd`
/// publication out -- into `Go2WalkPolicyControlLoop` as its I/O source.
///
/// This is the hardware half of "one control loop, two I/O sources". Like
/// the sim half, it contains no control logic: no phases, no gains, no
/// transitions. What it does own are the hazards that exist only when the
/// robot is real -- the `LowState` staleness watchdog, the Ctrl-C flag, the
/// motion-control reclaim watch, and publish failure -- each of which it
/// reports as a `Go2WalkPolicyControlAbort`, so the loop never has to know
/// they can occur.
///
/// Every abort path here stops publishing and sends nothing further. Not a
/// zero-torque command, not a safe pose; see
/// `docs/go2-walk-policy-real-checklist.md`.
final class Go2WalkPolicyRealIO: Go2WalkPolicyControlIO {
    /// ~0.5s at 50Hz: long enough to absorb a transient publish hiccup
    /// without bailing, short enough that an operator watching a robot that
    /// never moves isn't left staring at a terminal that looks healthy but
    /// has actually given up.
    static let maxConsecutivePublishFailures = 25

    private let transport: ROS2Transport
    private let commandTopic: String
    private let adapter: Go2Adapter
    private let latestState: LatestState
    private let watchdog: Watchdog
    private let stopFlag: StopFlag
    private let reclaimFlag: ReclaimFlag
    private let connectDeadline: Double
    private let controlPeriodSeconds: Double
    private let monotonicSeconds: @Sendable () -> Double

    private let connectStart: Double
    private var consecutivePublishFailures = 0

    init(
        transport: ROS2Transport, commandTopic: String, adapter: Go2Adapter,
        latestState: LatestState, watchdog: Watchdog, stopFlag: StopFlag, reclaimFlag: ReclaimFlag,
        connectDeadline: Double, controlPeriodSeconds: Double,
        monotonicSeconds: @escaping @Sendable () -> Double
    ) {
        self.transport = transport
        self.commandTopic = commandTopic
        self.adapter = adapter
        self.latestState = latestState
        self.watchdog = watchdog
        self.stopFlag = stopFlag
        self.reclaimFlag = reclaimFlag
        self.connectDeadline = connectDeadline
        self.controlPeriodSeconds = controlPeriodSeconds
        self.monotonicSeconds = monotonicSeconds
        self.connectStart = monotonicSeconds()
    }

    func nextObservation() async -> Go2WalkPolicyIOEvent {
        while true {
            if stopFlag.isSet() { return .abort(.operatorInterrupt) }
            // Something took the motors back. Stop publishing rather than
            // compete for them -- a robot with two controllers is the hazard
            // the startup release exists to prevent.
            if let reclaimedBy = reclaimFlag.reclaimedBy() {
                return .abort(.motionControlReclaimed(serviceName: reclaimedBy))
            }
            if let state = await latestState.current() {
                if watchdog.isStale { return .abort(.stateStale) }
                let now = monotonicSeconds()
                return .observation(
                    adapter.observation(from: state, stamp: RobotTime(seconds: now)), now: now)
            }
            if monotonicSeconds() - connectStart > connectDeadline {
                return .abort(
                    .stateUnavailable(
                        "never received a LowState within \(Int(connectDeadline))s"))
            }
            try? await Task.sleep(for: .milliseconds(20))
        }
    }

    func send(_ command: Go2WalkPolicyControlCommand) async -> Go2WalkPolicySendOutcome {
        do {
            try await transport.publish(
                adapter.lowCmd(from: command.robotCommand), topic: commandTopic)
            consecutivePublishFailures = 0
            return .delivered
        } catch {
            consecutivePublishFailures += 1
            if consecutivePublishFailures == 1 {
                print("[go2-walk-policy-real] publish to \(commandTopic) failed: \(error)")
            }
            if consecutivePublishFailures >= Self.maxConsecutivePublishFailures {
                return .abort(.publishFailures(count: consecutivePublishFailures))
            }
            return .dropped
        }
    }

    func waitForNextTick() async {
        try? await Task.sleep(for: .seconds(controlPeriodSeconds))
    }
}
