// Sources/go2-hardware-bringup/main.swift
import Dispatch
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// The real-hardware motion this bring-up performs, in order: refuse to
// start without --confirm-real-motion (or CONFIRM_REAL_MOTION=1); confirm
// the robot is in damping mode and release its onboard motion control
// (MotionSwitcherClient); run Go2StandUpSequence to bring it up from lying
// flat; then read the robot's actual current pose from its first real
// LowState and softly ramp to Go2JointMap.defaultStandPose over
// rampDuration seconds (position AND kp both ramped — see SoftStartRamp's
// doc comment for why). Every commanded position is clamped through
// JointLimitClamp regardless of what the ramp (or the stand-up sequence)
// computes, and publishing stops (rather than sending one more command)
// the instant Ctrl-C is pressed or LowState goes stale. This is
// deliberately the ONLY behavior this binary has beyond that release +
// stand-up + ramp sequence — no walking, no other controller.

let arguments = Array(CommandLine.arguments.dropFirst())
var domainId: Int = 0
var stateTopic = "lowstate"
var commandTopic = "lowcmd"
// Same rationale as go2-walk-policy-real's identical gate (also checked via
// CONFIRM_REAL_MOTION=1 for the same reason -- see that file's own comment
// on this variable): now that this tool also releases the robot's onboard
// motion control and runs a stand-up sequence from lying flat -- not just
// a soft-start ramp assuming an already-standing robot -- it needs the
// same live, per-invocation human confirmation. Do not set this as a
// standing default in any Dockerfile/Stagefile/deployment manifest.
var confirmedRealMotion = ProcessInfo.processInfo.environment["CONFIRM_REAL_MOTION"] == "1"
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--topic-command": index += 1; if index < arguments.count { commandTopic = arguments[index] }
    case "--confirm-real-motion": confirmedRealMotion = true
    default:
        print("[go2-hardware-bringup] unknown argument: \(arguments[index])")
        exit(2)
    }
    index += 1
}

guard confirmedRealMotion else {
    print(
        "[go2-hardware-bringup] refusing to start: this executable releases the robot's onboard "
            + "motion control, stands it up from damping mode, and then commands a fixed stand "
            + "pose -- real motion on real hardware. Re-run with --confirm-real-motion (or "
            + "CONFIRM_REAL_MOTION=1 in the environment) only when a human is present, the robot "
            + "is set up per docs/go2-hardware-bringup-checklist.md, and you are ready to "
            + "intervene.")
    exit(2)
}

let rampDuration = 3.0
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

// Started BEFORE the pre-flight-check/release/stand-up sequence below (not
// after), so the stand-up loop's own post-completion check -- "did we
// actually receive any LowState back?" -- has an already-running reader to
// consult. Without this, "stand-up complete" would be printed on faith
// alone, whether or not any command was ever actually delivered to the
// robot (see the `ROS2Transport.publish` lazy-publisher/best-effort-QoS
// note on the main loop's own publish call, further down).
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

/// Returns every joint in a MEASURED pose that isn't believable, with why.
/// Guards every pose this tool trusts as an interpolation origin -- the
/// stand-up sequence's, and later the ramp's -- against a garbage first
/// reading (wrong topic, partial init, an all-zero `motorState`), which
/// `JointLimitClamp.clamp` alone would silently pull into range rather
/// than flag.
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

// Release the robot's onboard motion control (which otherwise still owns
// the motors even while this tool publishes LowCmd) and bring it up from
// lying flat, BEFORE any part of the ramp/watchdog loop below ever runs.
// Refusing to proceed unless the robot is in a state where losing all
// torque is harmless (rather than assuming an operator arranged that) is
// exactly the gap whose absence caused the ~10s vibration incident this
// tool now exists to prevent -- see
// docs/superpowers/specs/2026-08-09-go2-release-motion-control-design.md.
//
// That gate used to be `checkMode() == "damping"`, which could never pass:
// CheckMode names the loaded motion *service* and answers identically
// whether it is standing the robot up or limp after L2+B (verified against
// a real Go2 -- form='0', name='mcf' in both). Posture is read from
// LowState instead; see Go2WeightBearingCheck and
// MotionSwitcherClient.checkMode.
let motionSwitcher = MotionSwitcherClient(transport: transport)

print("[go2-hardware-bringup] waiting for a LowState to check the robot's posture...")
let postureWaitStart = monotonicSeconds()
var preReleaseState: LowState?
while !stopFlag.isSet() {
    if let state = await latestState.current() {
        preReleaseState = state
        break
    }
    if monotonicSeconds() - postureWaitStart > connectDeadline {
        print(
            "[go2-hardware-bringup] no LowState within \(Int(connectDeadline))s -- nothing has been "
                + "released and the robot is untouched. Check --domain/--topic-state match the "
                + "robot's actual configuration, and that go2-observe sees state.")
        readerTask.cancel()
        await transport.shutdown()
        exit(1)
    }
    try? await Task.sleep(for: .milliseconds(20))
}
guard let preReleaseState else {
    print("[go2-hardware-bringup] interrupted by Ctrl-C before anything was released.")
    readerTask.cancel()
    await transport.shutdown()
    exit(0)
}
guard
    !Go2WeightBearingCheck.isBearingWeight(
        adapter.observation(from: preReleaseState, stamp: RobotTime(seconds: monotonicSeconds())))
else {
    print(
        "[go2-hardware-bringup] refusing to start: the robot looks like it is standing under its "
            + "own weight (feet loaded, legs extended). Releasing motion control drops all motor "
            + "torque immediately, so it would collapse from standing height. Put it in damping "
            + "mode (L2+B on the physical remote) so it settles to the ground, or hang it on a "
            + "stand with all four feet clear, then re-run.")
    readerTask.cancel()
    await transport.shutdown()
    exit(2)
}

print("[go2-hardware-bringup] checking robot's current motion-control mode...")
let form: String
let modeName: String
do {
    (form, modeName) = try await motionSwitcher.checkMode()
} catch {
    print("[go2-hardware-bringup] motion-control mode check failed: \(error)")
    readerTask.cancel()
    await transport.shutdown()
    exit(1)
}
if modeName.isEmpty {
    // Already released -- e.g. a previous run of this tool was Ctrl-C'd
    // after its own release. Calling ReleaseMode again would be a second
    // release against a switcher that has nothing to release.
    print("[go2-hardware-bringup] no motion-control service active -- already released.")
} else {
    print(
        "[go2-hardware-bringup] motion-control service '\(modeName)' (form '\(form)') is active "
            + "-- releasing...")
    do {
        try await motionSwitcher.releaseMode()
    } catch {
        print(
            "[go2-hardware-bringup] release RPC failed -- robot's onboard motion control state is "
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
            "[go2-hardware-bringup] release was accepted but motion_switcher still reports "
                + "'\(releasedModeName)' active after 10s -- the robot's onboard controller may "
                + "still own the motors, so this tool will not publish LowCmd on top of it.")
        readerTask.cancel()
        await transport.shutdown()
        exit(1)
    }
    print("[go2-hardware-bringup] motion control released.")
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

print("[go2-hardware-bringup] waiting for the robot's first LowState to read its actual starting pose...")
let poseWaitStart = monotonicSeconds()
var standUpStartState: LowState?
while !stopFlag.isSet() {
    if let state = await latestState.current() {
        standUpStartState = state
        break
    }
    if monotonicSeconds() - poseWaitStart > connectDeadline {
        print(
            "[go2-hardware-bringup] never received a LowState within \(Int(connectDeadline))s after "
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
        "[go2-hardware-bringup] interrupted by Ctrl-C while waiting for the first LowState -- the "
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
// Validate the MEASURED pose, then clamp -- never the reverse. Clamping
// pulls every joint into range by construction, so validating a clamped
// pose can never fail: measured across 4812 finite single-joint
// perturbations spanning +/-50 rad, exactly zero were rejectable after
// clamping. An all-zero LowState would have been accepted as a stand-up
// origin and interpolated away from a pose the robot is not in.
let measuredStandUpPose = standUpObservation.joints.map(\.position)
let invalidStandUpJoints = invalidStartPoseJoints(measuredStandUpPose)
guard invalidStandUpJoints.isEmpty else {
    print(
        "[go2-hardware-bringup] measured starting pose failed validation -- refusing to run the "
            + "stand-up sequence. No command will be sent.")
    for joint in invalidStandUpJoints {
        print("  joint \(joint.index): \(joint.position) (\(joint.reason))")
    }
    readerTask.cancel()
    motionWatchTask.cancel()
    await transport.shutdown()
    exit(1)
}
let standUpStartPose = JointLimitClamp.clamp(measuredStandUpPose)
print("[go2-hardware-bringup] stand-up starting pose: \(standUpStartPose)")

print("[go2-hardware-bringup] running stand-up sequence...")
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
            "[go2-hardware-bringup] motion-control service '\(reclaimedBy)' became active again "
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
            print("[go2-hardware-bringup] first stand-up publish succeeded -- stand-up clock started.")
        }
    } catch {
        standUpPublishFailures += 1
        if standUpPublishFailures == 1 {
            print("[go2-hardware-bringup] publish to \(commandTopic) failed during stand-up: \(error)")
        }
        if standUpPublishFailures >= maxConsecutivePublishFailures {
            print(
                "[go2-hardware-bringup] \(standUpPublishFailures) consecutive publish failures "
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
        "[go2-hardware-bringup] stand-up interrupted by Ctrl-C -- stopping without entering the "
            + "main control loop. The robot is now released and uncommanded (limp).")
    readerTask.cancel()
    motionWatchTask.cancel()
    await transport.shutdown()
    exit(0)
}
print("[go2-hardware-bringup] stand-up sequence complete -- handing off to the soft-start ramp.")

print("[go2-hardware-bringup] waiting for LowState — Ctrl-C to stop at any time.")

var ramp: SoftStartRamp?
// `nil` until the first *successful* publish — see below for why this is
// deliberately not set at the moment the first state is received.
var rampStart: Double?
let connectStart = monotonicSeconds()
var consecutivePublishFailures = 0

while !stopFlag.isSet() {
    // Something took the motors back. Stop publishing rather than
    // compete for them -- same no-final-command philosophy as Ctrl-C and
    // the watchdog, because a robot with two controllers is the hazard the
    // startup release exists to prevent.
    if let reclaimedBy = reclaimFlag.reclaimedBy() {
        print(
            "[go2-hardware-bringup] motion-control service '\(reclaimedBy)' became active again "
                + "mid-run -- stopping rather than contesting the motors. The robot will hold "
                + "its last commanded targets until its own firmware timeout.")
        break
    }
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
        // Validate the measured pose before clamping, for the same
        // reason as the stand-up origin above.
        let measuredStartPose = observation.joints.map(\.position)
        let invalidJoints = invalidStartPoseJoints(measuredStartPose)
        guard invalidJoints.isEmpty else {
            print(
                "[go2-hardware-bringup] measured starting pose failed validation — refusing to "
                    + "start the ramp. No command will be sent.")
            for joint in invalidJoints {
                print("  joint \(joint.index): \(joint.position) (\(joint.reason))")
            }
            break
        }
        // Clamped only now, after validation, and used as the ramp's
        // interpolation origin so every commanded value stays in range.
        let startPose = JointLimitClamp.clamp(measuredStartPose)
        print("[go2-hardware-bringup] starting pose: \(startPose)")
        // `startKp: Go2StandUpSequence.kp` (60.0), not this file's own low
        // "limp robot" `targetKp`-relative startKp -- the stand-up
        // sequence above already leaves the robot actively holding this
        // pose at that gain. Starting the ramp at a low gain here would
        // cause an instantaneous gain drop, in one control tick, on a
        // robot that is holding a stand pose -- and if it happens to be
        // bearing its own weight at the time (which it is NOT during
        // docs/go2-hardware-bringup-checklist.md's own run, where the
        // robot stays hung up with its feet clear the whole time, but IS
        // the case for the later, separately-authorized on-the-ground
        // steps of this plan's staged testing), that is exactly the
        // "robot drops unexpectedly" failure this whole plan exists to
        // prevent. Only *position* still needs ramping, from the stand-up
        // sequence's final pose (targetPos2) to this tool's own target
        // (defaultStandPose) -- the two poses aren't identical.
        //
        // `kd: Go2StandUpSequence.kd` here only keeps this struct's own
        // stored `kd` property consistent with what's actually published
        // during the ramp -- `SoftStartRamp.command(elapsed:)` does NOT
        // read or return this property (see its own doc comment: kd is
        // held fixed by design, but that just means *this* struct doesn't
        // ramp it, not that the caller gets it for free). The kd this
        // tool actually publishes during the ramp is computed explicitly
        // below, at `publishedKd`.
        activeRamp = SoftStartRamp(
            startPose: startPose, targetPose: Go2JointMap.defaultStandPose, rampDuration: rampDuration,
            startKp: Go2StandUpSequence.kp, targetKp: targetKp, kd: Go2StandUpSequence.kd)
        ramp = activeRamp
        print("[go2-hardware-bringup] ramping to stand pose over \(rampDuration)s.")
    }

    // `rampStart` is `nil` until the first successful publish (see below),
    // so every tick before that publishes the ramp's t=0 command (measured
    // start pose, the ramp's `startKp` argument -- `Go2StandUpSequence.kp`
    // above) — correct and safe to repeat while waiting for DDS discovery
    // to match `lowcmd`'s subscriber.
    let elapsed = rampStart.map { now - $0 } ?? 0
    let (rawPositions, kp) = activeRamp.command(elapsed: elapsed)
    let positions = JointLimitClamp.clamp(rawPositions)
    // `SoftStartRamp.command(elapsed:)` only returns `(positions, kp)` --
    // it does not ramp or return `kd` at all (kd is held fixed for the
    // whole struct's lifetime, by design). So the kd actually published
    // here has to be computed explicitly, not read off the ramp. While
    // `elapsed < rampDuration`, `kp` above is still elevated (ramping down
    // from `Go2StandUpSequence.kp` = 60 toward `targetKp`), so `kd` stays
    // paired with it at `Go2StandUpSequence.kd` (5.0) -- matching what the
    // stand-up sequence just finished holding the robot at. Only once
    // `elapsed >= rampDuration` (kp has also finished ramping down to
    // `targetKp`) does kd drop to this file's own steady-state `kd`
    // (0.5). Without this, kd would drop to 0.5 immediately at the start
    // of the ramp while kp was still near 60 -- a stiffness/damping
    // pairing that never existed before this plan.
    let publishedKd = elapsed < rampDuration ? Go2StandUpSequence.kd : kd
    let targets = positions.map { JointTarget(position: $0, kp: kp, kd: publishedKd) }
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
motionWatchTask.cancel()
print("[go2-hardware-bringup] stopped publishing. Exiting.")
await transport.shutdown()
