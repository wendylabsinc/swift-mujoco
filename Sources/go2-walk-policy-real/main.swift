// Sources/go2-walk-policy-real/main.swift
import Dispatch
import Foundation
import Go2WalkPolicy
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// Runs the ported walk-these-ways-go2 policy against the real robot. This
// is a NEW capability class (autonomous walking commands, not a fixed
// stand pose) -- it refuses to publish any LowCmd without an explicit
// --confirm-real-motion flag, on top of go2-hardware-bringup's existing
// safety layers (soft-start ramp, joint-limit clamp, watchdog, no-final-
// command e-stop on SIGINT), plus a fall detector this policy specifically
// needs (a stand pose can't fall over the way a walking gait can).

let arguments = Array(CommandLine.arguments.dropFirst())
var domainId: Int = 0
var stateTopic = "lowstate"
var commandTopic = "lowcmd"
// Also checked via the CONFIRM_REAL_MOTION=1 environment variable (see
// below) -- some container runtimes/orchestrators pass extra CLI args by
// replacing the image's ENTRYPOINT outright rather than appending to it,
// which would silently prevent --confirm-real-motion from ever reaching
// this parser. An environment variable is a separate part of the
// container's config and isn't subject to that failure mode. Either path
// requires the SAME thing: a human supplying it live at each invocation,
// not baked into the image -- do not set this as a standing default in any
// Dockerfile/Stagefile/deployment manifest.
var confirmedRealMotion = ProcessInfo.processInfo.environment["CONFIRM_REAL_MOTION"] == "1"
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--topic-command": index += 1; if index < arguments.count { commandTopic = arguments[index] }
    case "--confirm-real-motion": confirmedRealMotion = true
    default:
        print("[go2-walk-policy-real] unknown argument: \(arguments[index])")
        exit(2)
    }
    index += 1
}

guard confirmedRealMotion else {
    print(
        "[go2-walk-policy-real] refusing to start: this executable commands the robot to walk "
            + "autonomously. Re-run with --confirm-real-motion (or CONFIRM_REAL_MOTION=1 in the "
            + "environment) only when a human is present, the robot has clear space in front of "
            + "it, and you are ready to intervene.")
    exit(2)
}

let rampDuration = 3.0
// matches the ported policy's own PD gain, not go2-hardware-bringup's 20.0
let targetKp = Go2WalkPolicyAction.pdGainKp
let kd = Go2WalkPolicyAction.pdGainKd
let watchdogTimeout = 0.25
let connectDeadline = 10.0
let controlPeriodSeconds = Go2WalkPolicyAction.controlPeriodSeconds  // 50 Hz, the policy's trained control rate

let monotonicClock = ContinuousClock()
let monotonicClockStart = monotonicClock.now
func monotonicSeconds() -> Double {
    let elapsed = monotonicClock.now - monotonicClockStart
    return Double(elapsed.components.seconds) + Double(elapsed.components.attoseconds) / 1e18
}

final class StopFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var value = false
    func set() { lock.lock(); value = true; lock.unlock() }
    func isSet() -> Bool { lock.lock(); defer { lock.unlock() }; return value }
}
let stopFlag = StopFlag()

signal(SIGINT, SIG_IGN)
let sigintSource = DispatchSource.makeSignalSource(signal: SIGINT, queue: .main)
sigintSource.setEventHandler {
    print("\n[go2-walk-policy-real] Ctrl-C received — stopping.")
    stopFlag.set()
}
sigintSource.resume()

print("[go2-walk-policy-real] connecting (domain \(domainId))...")
let transport = try await ROS2Transport(
    nodeName: "go2_walk_policy_real", transport: .ddsMulticast(domainId: domainId))
let states = try await transport.subscribe(LowState.self, topic: stateTopic)

actor LatestState {
    private var value: LowState?
    func store(_ state: LowState) { value = state }
    func current() -> LowState? { value }
}
let latestState = LatestState()
let adapter = Go2Adapter()
let watchdog = Watchdog(timeout: watchdogTimeout, now: monotonicSeconds)

// Started BEFORE the pre-flight-check/release/stand-up sequence below (not
// after), so the stand-up loop's own post-completion check -- "did we
// actually receive any LowState back?" -- has an already-running reader to
// consult. Without this, "stand-up complete" would be printed on faith
// alone, whether or not any command was ever actually delivered to the
// robot (see the `ROS2Transport.publish` lazy-publisher/best-effort-QoS
// note on the main loop's own publish call, further down).
let readerTask = Task {
    for await state in states {
        watchdog.heartbeat()
        await latestState.store(state)
    }
}

// Resolved the same way as Task 4's Go2WalkPolicySimRunner.fixturesDirectory():
// relative to this source file, up to the repo root, then into the checked-in
// fixtures. Valid both for a plain source checkout and for a container image
// built with `COPY . /app/` (go2-network-bridge's Dockerfile pattern), since
// the relative layout is preserved either way.
let fixturesDirectory = URL(fileURLWithPath: #filePath)
    .deletingLastPathComponent()
    .deletingLastPathComponent()
    .deletingLastPathComponent()
    .appendingPathComponent("Tests/Go2WalkPolicyTests/Fixtures/go2-walk-policy")
let network: Go2WalkPolicyNetwork
do {
    network = try Go2WalkPolicyNetwork.load(fixturesDirectory: fixturesDirectory)
} catch {
    // `readerTask` is already running by this point (started above, before
    // this can throw) -- clean it up and shut the transport down the same
    // way every other early-exit path in this file does, rather than
    // letting this uncaught error propagate past a live reader task and an
    // open transport.
    print("[go2-walk-policy-real] failed to load the walk policy network: \(error)")
    readerTask.cancel()
    await transport.shutdown()
    exit(1)
}

// Release the robot's onboard motion control and bring it up from lying
// flat, BEFORE any part of the ramp/policy loop below ever runs -- same
// pre-flight-check + release + stand-up sequence as go2-hardware-bringup;
// see that file's identical block for the incident this prevents.
let motionSwitcher = MotionSwitcherClient(transport: transport)
print("[go2-walk-policy-real] checking robot's current motion-control mode...")
let form: String
let modeName: String
do {
    (form, modeName) = try await motionSwitcher.checkMode()
} catch {
    print("[go2-walk-policy-real] damping-mode check failed: \(error)")
    readerTask.cancel()
    await transport.shutdown()
    exit(1)
}
guard modeName == "damping" else {
    print(
        "[go2-walk-policy-real] refusing to start: robot is not in damping mode "
            + "(currently: form='\(form)', name='\(modeName)'). Put the robot in damping mode "
            + "(L2+B on the physical remote) before running this tool.")
    readerTask.cancel()
    await transport.shutdown()
    exit(2)
}
print("[go2-walk-policy-real] confirmed damping mode -- releasing motion control...")
do {
    try await motionSwitcher.releaseMode()
} catch {
    print(
        "[go2-walk-policy-real] release RPC failed -- robot's onboard motion control state is "
            + "now unknown; it may be released and uncommanded: \(error)")
    readerTask.cancel()
    await transport.shutdown()
    exit(1)
}

print("[go2-walk-policy-real] running stand-up sequence...")
let standUpSequence = Go2StandUpSequence()
let standUpStart = monotonicSeconds()
// `!stopFlag.isSet() &&` matches every other loop in this file -- this is
// the most dynamically active motion this binary performs, so it must be
// just as interruptible by Ctrl-C as the main loop below, not a 2-second
// window where the documented "press Ctrl-C immediately" instruction does
// nothing.
while !stopFlag.isSet() && monotonicSeconds() - standUpStart < standUpSequence.totalDuration {
    let (positions, standUpKp, standUpKd) = standUpSequence.command(
        elapsed: monotonicSeconds() - standUpStart)
    let clamped = JointLimitClamp.clamp(positions)
    let targets = clamped.map { JointTarget(position: $0, kp: standUpKp, kd: standUpKd) }
    let command = RobotCommand(stamp: RobotTime(seconds: monotonicSeconds()), joints: targets)
    try? await transport.publish(adapter.lowCmd(from: command), topic: commandTopic)
    try? await Task.sleep(for: .milliseconds(20))
}
if stopFlag.isSet() {
    print(
        "[go2-walk-policy-real] stand-up interrupted by Ctrl-C -- stopping without entering the "
            + "main control loop.")
    readerTask.cancel()
    await transport.shutdown()
    exit(0)
}
// `ROS2Transport.publish` creates its DDS publisher lazily on first call,
// so with best-effort QoS a wrong topic name or an unmatched subscriber
// would silently drop every command the stand-up loop just sent -- with
// `try?` swallowing any raised error too. Confirming at least one real
// LowState actually arrived is the only way to know the publish path
// (and the read path) are both actually alive, rather than declaring
// victory on faith.
guard await latestState.current() != nil else {
    print(
        "[go2-walk-policy-real] stand-up sequence published commands but never received any "
            + "LowState in response -- refusing to proceed; check topic names and connectivity.")
    readerTask.cancel()
    await transport.shutdown()
    exit(1)
}
print("[go2-walk-policy-real] stand-up sequence complete -- handing off to the soft-start ramp.")

print("[go2-walk-policy-real] waiting for LowState — Ctrl-C to stop at any time.")

/// Returns every joint in `pose` that isn't a finite value within
/// `JointLimitClamp.limits`' range for its index, with why. Used only to
/// validate the ramp's very first target — the measured starting pose —
/// before it's ever trusted, since `JointLimitClamp.clamp` deliberately
/// pulls out-of-range values back into range rather than flag them, which
/// would otherwise let a garbage first reading (wrong topic, partial init,
/// an all-zero `motorState`) be silently accepted as the ramp's origin.
/// Mirrors go2-hardware-bringup's identical check.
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

var history = Go2WalkPolicyObservationHistory()
var lastClipped = [Float](repeating: 0, count: 12)
var secondToLastClipped = [Float](repeating: 0, count: 12)
var ramp: SoftStartRamp?
var rampStart: Double?
var episodeStart: Double?
let connectStart = monotonicSeconds()
var consecutivePublishFailures = 0
let maxConsecutivePublishFailures = 25

while !stopFlag.isSet() {
    guard let state = await latestState.current() else {
        if monotonicSeconds() - connectStart > connectDeadline {
            print("[go2-walk-policy-real] never received a LowState within \(Int(connectDeadline))s.")
            break
        }
        try? await Task.sleep(for: .milliseconds(20))
        continue
    }
    if watchdog.isStale {
        print("[go2-walk-policy-real] LowState went stale mid-run — stopping.")
        break
    }

    let now = monotonicSeconds()
    let observation = adapter.observation(from: state, stamp: RobotTime(seconds: now))
    let orientation = observation.imu.orientation
    let gravity = projectedGravity(orientation: orientation)

    if Go2WalkPolicyFallDetector.isFallen(projectedGravity: gravity) {
        print("[go2-walk-policy-real] fall detected (orientation past 45 degrees) — stopping.")
        break
    }

    let activeRamp: SoftStartRamp
    if let existing = ramp {
        activeRamp = existing
    } else {
        let startPose = observation.joints.map(\.position)  // unitree order
        let invalidJoints = invalidStartPoseJoints(startPose)
        guard invalidJoints.isEmpty else {
            print(
                "[go2-walk-policy-real] measured starting pose failed validation — refusing to "
                    + "start the ramp. No command will be sent.")
            for joint in invalidJoints {
                print("  joint \(joint.index): \(joint.position) (\(joint.reason))")
            }
            break
        }
        // `startKp: Go2StandUpSequence.kp` (60.0), not this file's own low
        // "limp robot" startKp -- the stand-up sequence above already
        // leaves the robot holding its final pose at that gain,
        // weight-bearing. Starting the ramp at a low gain here would cause
        // an instantaneous gain drop on a standing, weight-bearing robot
        // in one control tick, exactly the "robot drops unexpectedly"
        // failure this whole plan exists to prevent. Only *position*
        // still needs ramping, from the stand-up sequence's final pose to
        // the policy's own default pose -- the two poses aren't identical.
        //
        // `kd: Go2StandUpSequence.kd` here only keeps this struct's own
        // stored `kd` property consistent with what's actually published
        // during the ramp -- `SoftStartRamp.command(elapsed:)` does NOT
        // read or return this property (kd is held fixed by design, but
        // that just means this struct doesn't ramp it, not that the
        // caller gets it for free). The kd actually published during the
        // ramp is computed explicitly below, at `publishedKd`.
        activeRamp = SoftStartRamp(
            startPose: startPose,
            targetPose: Go2WalkPolicyJointOrder.toUnitreeOrder(Go2WalkPolicyAction.defaultJointPositions)
                .map { Double($0) },
            rampDuration: rampDuration, startKp: Go2StandUpSequence.kp, targetKp: targetKp,
            kd: Go2StandUpSequence.kd)
        ramp = activeRamp
        print("[go2-walk-policy-real] ramping to the policy's default pose over \(rampDuration)s.")
    }

    let elapsed = rampStart.map { now - $0 } ?? 0
    let positions: [Double]
    let kp: Double
    // `SoftStartRamp.command(elapsed:)` only returns `(positions, kp)` --
    // it does not ramp or return `kd` at all (kd is held fixed for the
    // whole struct's lifetime, by design). So the kd actually published
    // below has to be computed explicitly here, alongside `kp`, rather
    // than read off the ramp. While `elapsed < rampDuration`, `kp` is
    // still elevated (ramping down from `Go2StandUpSequence.kp` = 60
    // toward `targetKp`), so `kd` stays paired with it at
    // `Go2StandUpSequence.kd` (5.0) -- matching what the stand-up
    // sequence just finished holding the robot at. Only once the ramp
    // completes (the `else` branch, where `kp` has also finished dropping
    // to `targetKp`) does kd drop to this file's own steady-state `kd`
    // (the policy's own trained PD gain). Without this, kd would drop
    // immediately at the start of the ramp while kp was still near 60 --
    // a stiffness/damping pairing that never existed before this plan.
    let publishedKd: Double
    if elapsed < rampDuration {
        (positions, kp) = activeRamp.command(elapsed: elapsed)
        publishedKd = Go2StandUpSequence.kd
    } else {
        // Ramp complete -- hand control to the policy.
        if episodeStart == nil { episodeStart = now }
        let unitreeQ = observation.joints.map { Float($0.position) }
        let unitreeDq = observation.joints.map { Float($0.velocity) }
        let mujocoQ = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeQ)
        let mujocoDq = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeDq)

        let step = Go2WalkPolicyObservationBuilder.buildStep(
            projectedGravity: gravity, jointPositions: mujocoQ, jointVelocities: mujocoDq,
            lastClippedAction: lastClipped, secondToLastClippedAction: secondToLastClipped,
            elapsedSeconds: now - (episodeStart ?? now))
        history.append(step)

        let rawActions = network.act(observationHistory: history.flattened)
        let clipped = Go2WalkPolicyAction.clipped(rawActions)
        let mujocoTargets = Go2WalkPolicyAction.jointTargets(clippedActions: clipped)
        let unitreeTargets = Go2WalkPolicyJointOrder.toUnitreeOrder(mujocoTargets).map { Double($0) }

        secondToLastClipped = lastClipped
        lastClipped = clipped
        positions = unitreeTargets
        kp = targetKp
        publishedKd = kd
    }

    let clampedPositions = JointLimitClamp.clamp(positions)
    let targets = clampedPositions.map { JointTarget(position: $0, kp: kp, kd: publishedKd) }
    let command = RobotCommand(stamp: RobotTime(seconds: now), joints: targets)
    let lowCmd = adapter.lowCmd(from: command)
    do {
        try await transport.publish(lowCmd, topic: commandTopic)
        consecutivePublishFailures = 0
        if rampStart == nil {
            rampStart = now
            print("[go2-walk-policy-real] first publish succeeded — ramp clock started.")
        }
    } catch {
        consecutivePublishFailures += 1
        if consecutivePublishFailures == 1 {
            print("[go2-walk-policy-real] publish to \(commandTopic) failed: \(error)")
        }
        if consecutivePublishFailures >= maxConsecutivePublishFailures {
            print("[go2-walk-policy-real] too many consecutive publish failures — giving up.")
            break
        }
    }
    try? await Task.sleep(for: .seconds(controlPeriodSeconds))
}

readerTask.cancel()
print("[go2-walk-policy-real] stopped publishing. Exiting.")
await transport.shutdown()
