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

// Release the robot's onboard motion control (which otherwise still owns
// the motors even while this tool publishes LowCmd) and bring it up from
// lying flat, BEFORE any part of the ramp/watchdog loop below ever runs.
// Refusing to proceed unless the robot is already confirmed in damping
// mode (rather than assuming an operator did this) is exactly the gap
// whose absence caused the ~10s vibration incident this tool now exists
// to prevent -- see docs/superpowers/specs/2026-08-09-go2-release-motion-control-design.md.
let motionSwitcher = MotionSwitcherClient(transport: transport)
print("[go2-hardware-bringup] checking robot's current motion-control mode...")
let (form, modeName) = try await motionSwitcher.checkMode()
guard modeName == "damping" else {
    print(
        "[go2-hardware-bringup] refusing to start: robot is not in damping mode "
            + "(currently: form='\(form)', name='\(modeName)'). Put the robot in damping mode "
            + "(L2+B on the physical remote) before running this tool.")
    exit(2)
}
print("[go2-hardware-bringup] confirmed damping mode -- releasing motion control...")
try await motionSwitcher.releaseMode()

print("[go2-hardware-bringup] running stand-up sequence...")
let standUpSequence = Go2StandUpSequence()
let standUpStart = monotonicSeconds()
while monotonicSeconds() - standUpStart < standUpSequence.totalDuration {
    let (positions, kp, kd) = standUpSequence.command(elapsed: monotonicSeconds() - standUpStart)
    let clamped = JointLimitClamp.clamp(positions)
    let targets = clamped.map { JointTarget(position: $0, kp: kp, kd: kd) }
    let command = RobotCommand(stamp: RobotTime(seconds: monotonicSeconds()), joints: targets)
    try? await transport.publish(adapter.lowCmd(from: command), topic: commandTopic)
    try? await Task.sleep(for: .milliseconds(20))
}
print("[go2-hardware-bringup] stand-up sequence complete -- handing off to the soft-start ramp.")

let readerTask = Task {
    for await state in states {
        // Heartbeat first, then store — so the invariant "by the time
        // `latestState` is non-nil, the watchdog has already fired" holds by
        // program order (this line always runs before the next), not by an
        // unenforced assumption about MainActor job scheduling. Reversed,
        // a scheduler that didn't happen to run these in FIFO order could
        // let the main loop observe a fresh state with a stale
        // `lastHeartbeat`, tripping the "stream went stale" exit path.
        watchdog.heartbeat()
        await latestState.store(state)
    }
}

print("[go2-hardware-bringup] waiting for LowState — Ctrl-C to stop at any time.")

/// Returns every joint in `pose` that isn't a finite value within
/// `JointLimitClamp.limits`' range for its index, with why. Used only to
/// validate the ramp's very first target — the measured starting pose —
/// before it's ever trusted, since `JointLimitClamp.clamp` deliberately
/// pulls out-of-range values back into range rather than flag them, which
/// would otherwise let a garbage first reading (wrong topic, partial init,
/// an all-zero `motorState`) be silently accepted as the ramp's origin.
func invalidStartPoseJoints(_ pose: [Double]) -> [(index: Int, position: Double, reason: String)] {
    zip(pose, JointLimitClamp.limits).enumerated().compactMap { index, pair in
        let (position, limit) = pair
        guard position.isFinite else { return (index, position, "not finite") }
        guard position >= limit.min && position <= limit.max else {
            return (index, position, "outside [\(limit.min), \(limit.max)]")
        }
        return nil
    }
}

var ramp: SoftStartRamp?
// `nil` until the first *successful* publish — see below for why this is
// deliberately not set at the moment the first state is received.
var rampStart: Double?
let connectStart = monotonicSeconds()
var consecutivePublishFailures = 0
// ~0.5s at 50Hz: long enough to absorb a transient publish hiccup without
// bailing, short enough that an operator watching a robot that never moves
// isn't left staring at a terminal that looks healthy but has actually
// given up.
let maxConsecutivePublishFailures = 25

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
        let invalidJoints = invalidStartPoseJoints(startPose)
        guard invalidJoints.isEmpty else {
            print(
                "[go2-hardware-bringup] measured starting pose failed validation — refusing to "
                    + "start the ramp. No command will be sent.")
            for joint in invalidJoints {
                print("  joint \(joint.index): \(joint.position) (\(joint.reason))")
            }
            break
        }
        print("[go2-hardware-bringup] starting pose: \(startPose)")
        activeRamp = SoftStartRamp(
            startPose: startPose, targetPose: Go2JointMap.defaultStandPose, rampDuration: rampDuration,
            startKp: startKp, targetKp: targetKp, kd: kd)
        ramp = activeRamp
        print("[go2-hardware-bringup] ramping to stand pose over \(rampDuration)s.")
    }

    // `rampStart` is `nil` until the first successful publish (see below),
    // so every tick before that publishes the ramp's t=0 command (measured
    // start pose, `startKp`) — correct and safe to repeat while waiting for
    // DDS discovery to match `lowcmd`'s subscriber.
    let elapsed = rampStart.map { now - $0 } ?? 0
    let (rawPositions, kp) = activeRamp.command(elapsed: elapsed)
    let positions = JointLimitClamp.clamp(rawPositions)
    let targets = positions.map { JointTarget(position: $0, kp: kp, kd: kd) }
    let command = RobotCommand(stamp: RobotTime(seconds: now), joints: targets)
    let lowCmd = adapter.lowCmd(from: command)
    do {
        try await transport.publish(lowCmd, topic: commandTopic)
        consecutivePublishFailures = 0
        // `ROS2Transport.publish` creates its DDS publisher lazily on first
        // call, so `lowcmd`'s discovery/matching only begins once this line
        // has actually run once. With best-effort QoS, anything published
        // before a subscriber has matched is simply dropped — so the ramp's
        // elapsed-time clock must not start until we know a publish has
        // actually gone out, or that unmatched window is silently burned
        // off the front of the ramp.
        if rampStart == nil {
            rampStart = now
            print("[go2-hardware-bringup] first publish succeeded — ramp clock started.")
        }
    } catch {
        consecutivePublishFailures += 1
        // Log only the first failure (or the first after a successful
        // publish) so a publish failure is distinguishable from "robot is
        // ignoring us" or "wrong topic" — without flooding the terminal at
        // 50Hz if every publish keeps failing.
        if consecutivePublishFailures == 1 {
            print("[go2-hardware-bringup] publish to \(commandTopic) failed: \(error)")
        }
        if consecutivePublishFailures >= maxConsecutivePublishFailures {
            print(
                "[go2-hardware-bringup] \(consecutivePublishFailures) consecutive publish "
                    + "failures to \(commandTopic) — giving up and exiting.")
            break
        }
    }
    try? await Task.sleep(for: .milliseconds(20))  // 50 Hz
}

readerTask.cancel()
print("[go2-hardware-bringup] stopped publishing. Exiting.")
await transport.shutdown()
