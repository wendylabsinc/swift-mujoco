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

/// Forward speed the policy *actually* reaches in sim, measured -- not the
/// 1.5 m/s at index 0 of `Go2WalkPolicyGaitCommand.raw`, which is an input
/// the policy was trained with, not a setpoint it achieves. Measured
/// against `Go2WalkPolicySimRunner` on 2026-08-10: displacement is linear
/// in time once the gait settles (~2s in), at 0.678-0.687 m/s across
/// 2-10s episodes; 110 steps (2.20s) travels 1.497m. Shorter runs
/// undershoot this slightly because spin-up occupies a larger fraction of
/// them.
///
/// **This is a sim number.** The real robot's effective speed is not known
/// and is exactly what a lidar-odometry measurement would establish, so
/// `--walk-distance` on hardware is an open-loop estimate, not a measured
/// distance -- the robot has no odometry to close that loop with.
let measuredSimSpeedMetersPerSecond = 0.681
var walkDistanceMeters: Double? = 1.5
var walkSecondsOverride: Double?
/// Forward velocity commanded to the policy. `nil` means the gait
/// command's own trained value (1.5). Lower is calmer; ZERO makes the
/// robot hold a stationary stand for the whole budget, which is the
/// lowest-risk hardware test available -- the full stand-up, policy,
/// deceleration and fold sequence with no ground covered.
///
/// This is a command the policy was TRAINED across, not an override
/// bolted onto its output, so a lower value produces a genuinely slower
/// gait rather than a degraded one.
var commandedSpeedOverride: Float?

var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--topic-command": index += 1; if index < arguments.count { commandTopic = arguments[index] }
    case "--confirm-real-motion": confirmedRealMotion = true
    case "--walk-distance":
        index += 1
        if index < arguments.count { walkDistanceMeters = Double(arguments[index]) }
    case "--walk-seconds":
        index += 1
        if index < arguments.count { walkSecondsOverride = Double(arguments[index]) }
    case "--speed":
        index += 1
        guard index < arguments.count, let value = Float(arguments[index]), value.isFinite,
            value >= 0, value <= Go2WalkPolicyGaitCommand.cruiseXVelocity
        else {
            print(
                "[go2-walk-policy-real] --speed expects a number in "
                    + "0...\(Go2WalkPolicyGaitCommand.cruiseXVelocity) m/s "
                    + "(0 stands in place), got "
                    + "'\(index < arguments.count ? arguments[index] : "")'")
            exit(2)
        }
        commandedSpeedOverride = value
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

// How long the policy is allowed to walk, measured from the moment it
// actually takes over (after the stand-up and the soft-start ramp), so
// start-up time never eats the budget. When it expires the robot lies
// down under `Go2LieDownSequence` rather than freezing mid-stride.
//
// `--walk-seconds` wins over `--walk-distance` when both are given: it is
// the directly-specified quantity, while distance is derived.
let commandedSpeed = commandedSpeedOverride ?? Go2WalkPolicyGaitCommand.cruiseXVelocity
let walkDuration: Double
if let seconds = walkSecondsOverride {
    walkDuration = seconds
    print(String(format: "[go2-walk-policy-real] walk budget: %.2fs (explicit).", seconds))
} else if commandedSpeed == 0 {
    // A distance target at zero commanded velocity has no meaning, and
    // silently converting one would produce a budget the robot cannot
    // satisfy by standing still. Make the operator say what they meant.
    print(
        "[go2-walk-policy-real] refusing to start: --speed 0 stands in place, so --walk-distance "
            + "has nothing to convert. Use --walk-seconds to say how long to stand.")
    exit(2)
} else {
    let distance = walkDistanceMeters ?? 1.5
    walkDuration = distance / measuredSimSpeedMetersPerSecond
    print(
        String(
            format:
                "[go2-walk-policy-real] walk budget: %.2fs for ~%.2fm, assuming the %.3f m/s "
                + "measured in SIM at the default commanded speed. This is open-loop -- the robot "
                + "has no odometry and cannot confirm the distance travelled. MEASURED ON REAL "
                + "HARDWARE 2026-08-11: the robot covered roughly TWICE the sim-derived estimate, "
                + "so expect materially more travel than the figure above and give it room.",
            walkDuration, distance, measuredSimSpeedMetersPerSecond))
}
if commandedSpeed == 0 {
    print(
        String(
            format: "[go2-walk-policy-real] commanded speed 0 m/s -- holding a stationary stand "
                + "for %.2fs, then lying down. No forward travel.", walkDuration))
} else if commandedSpeedOverride != nil {
    print(
        String(
            format: "[go2-walk-policy-real] commanded speed %.2f m/s (default is %.2f). Sim's "
                + "distance conversion above was measured at the DEFAULT speed and does not apply "
                + "here -- prefer --walk-seconds when overriding speed.",
            commandedSpeed, Go2WalkPolicyGaitCommand.cruiseXVelocity))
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

/// Set by the background motion-control watch when a service takes the
/// motors back mid-run. Read once per control tick, like `stopFlag`.
final class ReclaimFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var serviceName: String?
    func set(_ name: String) { lock.lock(); if serviceName == nil { serviceName = name }; lock.unlock() }
    func reclaimedBy() -> String? { lock.lock(); defer { lock.unlock() }; return serviceName }
}
let reclaimFlag = ReclaimFlag()

/// How often the run re-asks the switcher whether anything has taken the
/// motors back. A cheap read, and 1s is far tighter than the seconds-long
/// window in which a contested run does visible damage, while adding
/// negligible traffic next to a 50Hz LowCmd stream.
let motionRecheckInterval: Duration = .seconds(1)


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

/// Returns every joint in a MEASURED pose that isn't believable, with why.
/// Guards every pose this tool trusts as an interpolation origin -- the
/// stand-up sequence's, and later the ramp's -- against a garbage first
/// reading (wrong topic, partial init, an all-zero `motorState`), which
/// `JointLimitClamp.clamp` alone would silently pull into range rather
/// than flag.
/// Mirrors go2-hardware-bringup's identical check.
// Validates a pose READ BACK from the robot, not one about to be
// commanded. Those are different questions: the real Go2 rests with its
// calves ~0.05 rad beyond the Menagerie model's declared lower limit
// (measured 2026-08-11 on woof.local), so checking an observation against
// the command limits refused to start a robot sitting in an ordinary
// folded resting pose. Commands are still clamped to the unwidened limits
// wherever they are published -- see JointLimitClamp.
func invalidStartPoseJoints(_ pose: [Double]) -> [(index: Int, position: Double, reason: String)] {
    JointLimitClamp.implausibleMeasuredJoints(pose)
}

// ~0.5s at 50Hz: long enough to absorb a transient publish hiccup without
// bailing, short enough that an operator watching a robot that never moves
// isn't left staring at a terminal that looks healthy but has actually
// given up. Shared by the stand-up loop and the main control loop.
let maxConsecutivePublishFailures = 25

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
// The pre-release gate used to be `checkMode() == "damping"`, which could
// never pass: CheckMode names the loaded motion *service* and answers
// identically whether it is standing the robot up or limp after L2+B
// (verified against a real Go2 -- form='0', name='mcf' in both). Posture
// is read from LowState instead; see Go2WeightBearingCheck and
// MotionSwitcherClient.checkMode.
let motionSwitcher = MotionSwitcherClient(transport: transport)

print("[go2-walk-policy-real] waiting for a LowState to check the robot's posture...")
let postureWaitStart = monotonicSeconds()
var preReleaseState: LowState?
while !stopFlag.isSet() {
    if let state = await latestState.current() {
        preReleaseState = state
        break
    }
    if monotonicSeconds() - postureWaitStart > connectDeadline {
        print(
            "[go2-walk-policy-real] no LowState within \(Int(connectDeadline))s -- nothing has been "
                + "released and the robot is untouched. Check --domain/--topic-state match the "
                + "robot's actual configuration, and that go2-observe sees state.")
        readerTask.cancel()
        await transport.shutdown()
        exit(1)
    }
    try? await Task.sleep(for: .milliseconds(20))
}
guard let preReleaseState else {
    print("[go2-walk-policy-real] interrupted by Ctrl-C before anything was released.")
    readerTask.cancel()
    await transport.shutdown()
    exit(0)
}
guard
    !Go2WeightBearingCheck.isBearingWeight(
        adapter.observation(from: preReleaseState, stamp: RobotTime(seconds: monotonicSeconds())))
else {
    print(
        "[go2-walk-policy-real] refusing to start: the robot looks like it is standing under its "
            + "own weight (feet loaded, legs extended). Releasing motion control drops all motor "
            + "torque immediately, so it would collapse from standing height. Put it in damping "
            + "mode (L2+B on the physical remote) so it settles to the ground, then re-run.")
    readerTask.cancel()
    await transport.shutdown()
    exit(2)
}

print("[go2-walk-policy-real] checking robot's current motion-control mode...")
let form: String
let modeName: String
do {
    (form, modeName) = try await motionSwitcher.checkMode()
} catch {
    print("[go2-walk-policy-real] motion-control mode check failed: \(error)")
    readerTask.cancel()
    await transport.shutdown()
    exit(1)
}
if modeName.isEmpty {
    // Already released -- e.g. a previous run was Ctrl-C'd after its own
    // release. Calling ReleaseMode again would be a second release against
    // a switcher that has nothing to release.
    print("[go2-walk-policy-real] no motion-control service active -- already released.")
} else {
    print(
        "[go2-walk-policy-real] motion-control service '\(modeName)' (form '\(form)') is active "
            + "-- releasing...")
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

    // A code==0 reply says the switcher accepted the request, not that the
    // service is gone. Confirm it actually went inactive before publishing
    // LowCmd, the same way go2_stand_example.cpp re-queries rather than
    // trusting the reply. Deliberately no automatic second release on
    // failure: ReleaseMode is "not known to be safely re-entrant" (see
    // MotionSwitcherClient.retryInterval), so an unverified state is
    // reported to the operator rather than papered over with another RPC.
    let releaseVerifyDeadline = monotonicSeconds() + 10.0
    var releasedModeName = modeName
    while monotonicSeconds() < releaseVerifyDeadline {
        try? await Task.sleep(for: .milliseconds(500))
        guard let mode = try? await motionSwitcher.checkMode() else { continue }
        releasedModeName = mode.name
        if releasedModeName.isEmpty { break }
    }
    guard releasedModeName.isEmpty else {
        print(
            "[go2-walk-policy-real] release was accepted but motion_switcher still reports "
                + "'\(releasedModeName)' active after 10s -- the robot's onboard controller may "
                + "still own the motors, so this tool will not publish LowCmd on top of it.")
        readerTask.cancel()
        await transport.shutdown()
        exit(1)
    }
    print("[go2-walk-policy-real] motion control released.")
}

// From here until the run ends, keep asking whether anything has taken the
// motors back. Startup releases whatever was active and verifies it went
// away -- but that only establishes exclusivity at t=0, and a release is
// not permanent. Observed on a real Go2: a run that started clean ended up
// contesting the motors with something else and published LowCmd into that
// contest for its whole duration, silently.
//
// Deliberately concurrent with the control loop, never inline in it: a
// checkMode() round trip can take seconds (it retries on a 250ms interval
// against a 10s deadline), and blocking a 50Hz control tick on a DDS RPC
// would be its own hazard. The loop only reads a flag.
let motionWatchTask = Task {
    while !stopFlag.isSet(), reclaimFlag.reclaimedBy() == nil {
        try? await Task.sleep(for: motionRecheckInterval)
        guard !stopFlag.isSet() else { return }
        let result: Result<(form: String, name: String), any Error>
        do {
            result = .success(try await motionSwitcher.checkMode())
        } catch {
            result = .failure(error)
        }
        if case .reclaimed(let serviceName) = MotionControlWatch.decide(result) {
            reclaimFlag.set(serviceName)
            return
        }
    }
}

print("[go2-walk-policy-real] waiting for the robot's first LowState to read its actual starting pose...")
let poseWaitStart = monotonicSeconds()
var standUpStartState: LowState?
while !stopFlag.isSet() {
    if let state = await latestState.current() {
        standUpStartState = state
        break
    }
    if monotonicSeconds() - poseWaitStart > connectDeadline {
        print(
            "[go2-walk-policy-real] never received a LowState within \(Int(connectDeadline))s after "
                + "releasing motion control -- the robot is now uncommanded and limp. Check "
                + "--domain/--topic-state match the robot's actual configuration.")
        readerTask.cancel()
        motionWatchTask.cancel()
        await transport.shutdown()
        exit(1)
    }
    try? await Task.sleep(for: .milliseconds(20))
}
guard let standUpStartState else {
    print(
        "[go2-walk-policy-real] interrupted by Ctrl-C while waiting for the first LowState -- the "
            + "robot is now released and uncommanded (limp).")
    readerTask.cancel()
    motionWatchTask.cancel()
    await transport.shutdown()
    exit(0)
}

let standUpObservation = adapter.observation(
    from: standUpStartState, stamp: RobotTime(seconds: monotonicSeconds()))
// Clamped into the command range before use: the measured pose may
// legitimately sit outside it (see invalidStartPoseJoints), but this
// value becomes the stand-up sequence's interpolation ORIGIN, and every
// position on the way to a motor must be commandable. Costs ~0.05 rad of
// fidelity at the origin, which the first phase interpolates away.
let standUpStartPose = JointLimitClamp.clamp(standUpObservation.joints.map(\.position))
let invalidStandUpJoints = invalidStartPoseJoints(standUpStartPose)
guard invalidStandUpJoints.isEmpty else {
    print(
        "[go2-walk-policy-real] measured starting pose failed validation -- refusing to run the "
            + "stand-up sequence. No command will be sent.")
    for joint in invalidStandUpJoints {
        print("  joint \(joint.index): \(joint.position) (\(joint.reason))")
    }
    readerTask.cancel()
    motionWatchTask.cancel()
    await transport.shutdown()
    exit(1)
}
print("[go2-walk-policy-real] stand-up starting pose: \(standUpStartPose)")

print("[go2-walk-policy-real] running stand-up sequence...")
let standUpSequence = Go2StandUpSequence(startPose: standUpStartPose)
// `nil` until the first *successful* publish -- same reasoning as the main
// loop's own `rampStart` below: `ROS2Transport.publish` creates its DDS
// publisher lazily on first call, and with best-effort QoS anything
// published before a subscriber matches is silently dropped. Gating the
// clock on actual publish success (rather than a fixed wall-clock window)
// means a slow-to-match `lowcmd` subscriber doesn't truncate the sequence
// -- it just delays its start, exactly like the ramp below already does.
var standUpStart: Double?
var standUpPublishFailures = 0
while !stopFlag.isSet() {
    // Something took the motors back. Stop publishing rather than
    // compete for them -- same no-final-command philosophy as Ctrl-C and
    // the watchdog, because a robot with two controllers is the hazard the
    // startup release exists to prevent.
    if let reclaimedBy = reclaimFlag.reclaimedBy() {
        print(
            "[go2-walk-policy-real] motion-control service '\(reclaimedBy)' became active again "
                + "mid-run -- stopping rather than contesting the motors. The robot will hold "
                + "its last commanded targets until its own firmware timeout.")
        break
    }
    let elapsed = standUpStart.map { monotonicSeconds() - $0 } ?? 0
    if elapsed >= standUpSequence.totalDuration { break }
    let (positions, standUpKp, standUpKd) = standUpSequence.command(elapsed: elapsed)
    let clamped = JointLimitClamp.clamp(positions)
    let targets = clamped.map { JointTarget(position: $0, kp: standUpKp, kd: standUpKd) }
    let command = RobotCommand(stamp: RobotTime(seconds: monotonicSeconds()), joints: targets)
    do {
        try await transport.publish(adapter.lowCmd(from: command), topic: commandTopic)
        standUpPublishFailures = 0
        if standUpStart == nil {
            standUpStart = monotonicSeconds()
            print("[go2-walk-policy-real] first stand-up publish succeeded -- stand-up clock started.")
        }
    } catch {
        standUpPublishFailures += 1
        if standUpPublishFailures == 1 {
            print("[go2-walk-policy-real] publish to \(commandTopic) failed during stand-up: \(error)")
        }
        if standUpPublishFailures >= maxConsecutivePublishFailures {
            print(
                "[go2-walk-policy-real] \(standUpPublishFailures) consecutive publish failures "
                    + "during stand-up -- giving up. The robot is released and uncommanded.")
            readerTask.cancel()
            motionWatchTask.cancel()
            await transport.shutdown()
            exit(1)
        }
    }
    try? await Task.sleep(for: .milliseconds(20))
}
if stopFlag.isSet() {
    print(
        "[go2-walk-policy-real] stand-up interrupted by Ctrl-C -- stopping without entering the "
            + "main control loop. The robot is now released and uncommanded (limp).")
    readerTask.cancel()
    motionWatchTask.cancel()
    await transport.shutdown()
    exit(0)
}
print("[go2-walk-policy-real] stand-up sequence complete -- handing off to the soft-start ramp.")

print("[go2-walk-policy-real] waiting for LowState — Ctrl-C to stop at any time.")

var history = Go2WalkPolicyObservationHistory()
var lastClipped = [Float](repeating: 0, count: 12)
var secondToLastClipped = [Float](repeating: 0, count: 12)
var ramp: SoftStartRamp?
var rampStart: Double?
var episodeStart: Double?
/// Set once the walk budget expires. The policy stays in control through
/// this phase -- it is being commanded to slow down, not overridden --
/// which is what makes the handover to `lieDown` safe. See
/// `Go2WalkPolicyStopRamp`: folding straight out of a trot toppled the
/// robot in 35% of sim runs; decelerating first dropped that to 0.
let stopRamp = Go2WalkPolicyStopRamp(cruiseXVelocity: commandedSpeed)
var stopRampStart: Double?
/// Set once the robot is stationary, and driven to completion from there.
/// Non-nil means the policy is no longer in control.
var lieDown: Go2LieDownSequence?
var lieDownStart: Double?
let connectStart = monotonicSeconds()
var consecutivePublishFailures = 0

while !stopFlag.isSet() {
    // Something took the motors back. Stop publishing rather than
    // compete for them -- same no-final-command philosophy as Ctrl-C and
    // the watchdog, because a robot with two controllers is the hazard the
    // startup release exists to prevent.
    if let reclaimedBy = reclaimFlag.reclaimedBy() {
        print(
            "[go2-walk-policy-real] motion-control service '\(reclaimedBy)' became active again "
                + "mid-run -- stopping rather than contesting the motors. The robot will hold "
                + "its last commanded targets until its own firmware timeout.")
        break
    }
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
        let startPose = JointLimitClamp.clamp(observation.joints.map(\.position))  // unitree order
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
    if let sequence = lieDown {
        // The walk budget expired: the policy is no longer in control, and
        // this sequence runs to completion regardless of what the policy
        // would have wanted. Its own first tick reproduces the last pose
        // and gains the policy commanded, so takeover is not a step input.
        let lieDownElapsed = now - (lieDownStart ?? now)
        if lieDownElapsed >= sequence.totalDuration {
            print(
                "[go2-walk-policy-real] lie-down complete — robot is folded on the ground. "
                    + "Stopping.")
            break
        }
        (positions, kp, publishedKd) = sequence.command(elapsed: lieDownElapsed)
    } else if elapsed < rampDuration {
        (positions, kp) = activeRamp.command(elapsed: elapsed)
        publishedKd = Go2StandUpSequence.kd
    } else {
        // Ramp complete -- hand control to the policy.
        if episodeStart == nil { episodeStart = now }
        let unitreeQ = observation.joints.map { Float($0.position) }
        let unitreeDq = observation.joints.map { Float($0.velocity) }
        let mujocoQ = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeQ)
        let mujocoDq = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeDq)

        let stopRampElapsed = stopRampStart.map { now - $0 }
        let step = Go2WalkPolicyObservationBuilder.buildStep(
            projectedGravity: gravity, jointPositions: mujocoQ, jointVelocities: mujocoDq,
            lastClippedAction: lastClipped, secondToLastClippedAction: secondToLastClipped,
            elapsedSeconds: now - (episodeStart ?? now),
            commandedXVelocity: stopRampElapsed.map { stopRamp.commandedXVelocity(elapsed: $0) }
                ?? commandedSpeed)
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

        // Walk budget. Checked *after* this tick's action is computed, so
        // the lie-down starts from exactly the pose and gains this tick
        // publishes -- the next iteration takes the branch above with
        // ~one control period elapsed, which reproduces them.
        if let elapsed = stopRampElapsed {
            // Already decelerating -- fold only once the policy has brought
            // the robot to a stationary stand.
            if stopRamp.isComplete(elapsed: elapsed) {
                let sequence = Go2LieDownSequence(
                    startPose: positions, startKp: kp, startKd: publishedKd)
                lieDown = sequence
                lieDownStart = now
                print(
                    String(
                        format: "[go2-walk-policy-real] stopped — lying down over %.1fs.",
                        sequence.totalDuration))
            }
        } else if let walkStart = episodeStart, now - walkStart >= walkDuration {
            stopRampStart = now
            print(
                String(
                    format:
                        "[go2-walk-policy-real] walk budget reached (%.2fs) — decelerating to a "
                        + "stop over %.1fs before lying down.",
                    now - walkStart, stopRamp.totalDuration))
        }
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
motionWatchTask.cancel()
print("[go2-walk-policy-real] stopped publishing. Exiting.")
await transport.shutdown()
