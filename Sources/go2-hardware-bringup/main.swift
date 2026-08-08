// Sources/go2-hardware-bringup/main.swift
import Dispatch
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// The one and only real-hardware motion this bring-up performs: read the
// robot's actual current pose from its first real LowState, then softly
// ramp to Go2JointMap.defaultStandPose over rampDuration seconds (position
// AND kp both ramped — see SoftStartRamp's doc comment for why), clamp
// every commanded position through JointLimitClamp regardless of what the
// ramp computes, and stop publishing (rather than send one more command) the
// instant Ctrl-C is pressed or LowState goes stale. This is deliberately
// the ONLY behavior this binary has — no mode flag, no other controller.

let arguments = Array(CommandLine.arguments.dropFirst())
var domainId: Int = 0
var stateTopic = "lowstate"
var commandTopic = "lowcmd"
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--topic-command": index += 1; if index < arguments.count { commandTopic = arguments[index] }
    default: break
    }
    index += 1
}

let rampDuration = 3.0
let startKp = 2.0
let targetKp = 20.0
let kd = 0.5
let watchdogTimeout = 0.25
let connectDeadline = 10.0

// A monotonic time source shared by the ramp's elapsed-time computation and
// the Watchdog's staleness check, so a wall-clock step (e.g. an NTP
// correction while joining the robot's WiFi network) can't jump `elapsed`
// past `rampDuration` on the next tick (collapsing the soft-start ramp into
// an instant full-gain jump) or perturb watchdog staleness detection.
// `ContinuousClock` doesn't stop across sleep either, which is irrelevant
// here but harmless.
let monotonicClock = ContinuousClock()
let monotonicClockStart = monotonicClock.now
func monotonicSeconds() -> Double {
    let elapsed = monotonicClock.now - monotonicClockStart
    return Double(elapsed.components.seconds)
        + Double(elapsed.components.attoseconds) / 1e18
}

/// Set by the SIGINT handler; checked once per main-loop tick so Ctrl-C
/// stops publishing and exits cleanly instead of killing the process
/// mid-command. A plain `NSLock`-guarded flag rather than an `actor`,
/// because a raw C signal handler (via `DispatchSource`, below) can't
/// `await` — it needs synchronous, immediate mutation.
final class StopFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var value = false
    func set() { lock.lock(); value = true; lock.unlock() }
    func isSet() -> Bool { lock.lock(); defer { lock.unlock() }; return value }
}
let stopFlag = StopFlag()

// `signal(SIGINT, SIG_IGN)` first, so the default disposition (immediate
// process termination) never fires before DispatchSource gets a chance to
// run its handler — a well-known gotcha with Swift's Dispatch-based signal
// handling. The dispatch source's handler runs on the main queue, safely
// able to call into `stopFlag` without any of the async-signal-safety
// restrictions a raw `signal()` callback would be under.
signal(SIGINT, SIG_IGN)
let sigintSource = DispatchSource.makeSignalSource(signal: SIGINT, queue: .main)
sigintSource.setEventHandler {
    print("\n[go2-hardware-bringup] Ctrl-C received — stopping.")
    stopFlag.set()
}
sigintSource.resume()

print("[go2-hardware-bringup] connecting (domain \(domainId))...")
let transport = try await ROS2Transport(
    nodeName: "go2_hardware_bringup", transport: .ddsMulticast(domainId: domainId))
let states = try await transport.subscribe(LowState.self, topic: stateTopic)

/// Holds the most recently received state. An actor because the reader
/// task and the main loop below are different concurrency domains — a
/// plain `var` would be a data race Swift 6 rejects. Mirrors the
/// `LatestCommand` pattern `go2-demo`'s own `loopback` mode already uses.
actor LatestState {
    private var value: LowState?
    func store(_ state: LowState) { value = state }
    func current() -> LowState? { value }
}
let latestState = LatestState()
let adapter = Go2Adapter()
let watchdog = Watchdog(timeout: watchdogTimeout, now: monotonicSeconds)

let readerTask = Task {
    for await state in states {
        await latestState.store(state)
        watchdog.heartbeat()
    }
}

print("[go2-hardware-bringup] waiting for LowState — Ctrl-C to stop at any time.")

var ramp: SoftStartRamp?
var rampStart: Double = 0
let connectStart = monotonicSeconds()
var didLogPublishFailure = false

while !stopFlag.isSet() {
    guard let state = await latestState.current() else {
        // No LowState has ever arrived yet. DDS discovery over real WiFi
        // routinely takes longer than the watchdog's 250ms staleness
        // timeout, so — unlike the post-connect phase below — we do NOT
        // consult `watchdog.isStale` here; that would (and did) fire
        // before discovery could possibly complete. Instead we give
        // discovery a much more generous, separate deadline.
        if monotonicSeconds() - connectStart > connectDeadline {
            print(
                "[go2-hardware-bringup] never received a LowState within \(Int(connectDeadline))s — "
                    + "DDS discovery did not complete. Check --domain and --topic-state match the "
                    + "robot's actual configuration.")
            break
        }
        try? await Task.sleep(for: .milliseconds(20))
        continue
    }
    // Only now — after at least one LowState has actually been received —
    // does the watchdog's staleness check apply, for detecting a stream
    // that goes stale mid-ramp. By this point `watchdog.heartbeat()` has
    // already fired at least once (the reader task calls it immediately
    // after storing this very state), so `isStale` is meaningful here.
    if watchdog.isStale {
        print(
            "[go2-hardware-bringup] no LowState received in over \(watchdogTimeout)s — "
                + "stream went stale mid-run — stopping.")
        break
    }

    let now = monotonicSeconds()
    let observation = adapter.observation(from: state, stamp: RobotTime(seconds: now))

    let activeRamp: SoftStartRamp
    if let existing = ramp {
        activeRamp = existing
    } else {
        let startPose = observation.joints.map(\.position)
        print("[go2-hardware-bringup] starting pose: \(startPose)")
        activeRamp = SoftStartRamp(
            startPose: startPose, targetPose: Go2JointMap.defaultStandPose, rampDuration: rampDuration,
            startKp: startKp, targetKp: targetKp, kd: kd)
        ramp = activeRamp
        rampStart = now
        print("[go2-hardware-bringup] ramping to stand pose over \(rampDuration)s.")
    }

    let elapsed = now - rampStart
    let (rawPositions, kp) = activeRamp.command(elapsed: elapsed)
    let positions = JointLimitClamp.clamp(rawPositions)
    let targets = positions.map { JointTarget(position: $0, kp: kp, kd: kd) }
    let command = RobotCommand(stamp: RobotTime(seconds: now), joints: targets)
    let lowCmd = adapter.lowCmd(from: command)
    do {
        try await transport.publish(lowCmd, topic: commandTopic)
        didLogPublishFailure = false
    } catch {
        // Log only the first failure (or the first after a successful
        // publish) so a publish failure is distinguishable from "robot is
        // ignoring us" or "wrong topic" — without flooding the terminal at
        // 50Hz if every publish keeps failing.
        if !didLogPublishFailure {
            print("[go2-hardware-bringup] publish to \(commandTopic) failed: \(error)")
            didLogPublishFailure = true
        }
    }
    try? await Task.sleep(for: .milliseconds(20))  // 50 Hz
}

readerTask.cancel()
print("[go2-hardware-bringup] stopped publishing. Exiting.")
await transport.shutdown()
