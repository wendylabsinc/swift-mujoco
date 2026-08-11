// Sources/go2-walk-policy-real/main.swift
import Dispatch
import Foundation
import Go2WalkPolicy
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// Runs the ported walk-these-ways-go2 policy against the real robot.
//
// The control sequence itself -- stand-up, soft-start ramp, policy
// inference, deceleration, lie-down, fall detection, joint clamping, and
// every transition between them -- is NOT in this file. It is
// `Go2WalkPolicyControlLoop`, the same code `Go2WalkPolicySimRunner` runs in
// simulation, driven by the same `Go2WalkPolicyControlDriver`. The only
// thing that differs is what supplies observations and consumes commands:
// `Go2WalkPolicyRealIO` here, `Go2WalkPolicySimIO` there.
//
// What this file owns is everything that cannot exist in simulation: the
// explicit human confirmation gate, the weight-bearing posture check before
// releasing motion control, the `motion_switcher` release and its
// verification, the reclaim watch, and the `LowState` staleness watchdog.
// Those are composed AROUND the shared loop -- as pre-flight, or as an abort
// signal the I/O source reports -- never branched into it.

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

// Environment fallbacks for the run's shape. Same reasoning as
// CONFIRM_REAL_MOTION's, and demonstrated rather than theorised: passing
// `--user-args --walk-seconds --user-args 1.0` to `wendy run` REPLACED
// the image's entrypoint, so the container tried to exec "--walk-seconds"
// as its binary and never started. An environment variable is a separate
// part of the container's config and survives that.
//
// Unlike CONFIRM_REAL_MOTION these are ordinary settings, not a safety
// gate -- they shape a run a human has already authorised. An explicit
// CLI flag still wins over the environment.
if walkSecondsOverride == nil,
    let raw = ProcessInfo.processInfo.environment["WALK_SECONDS"], let value = Double(raw),
    value.isFinite, value > 0
{
    walkSecondsOverride = value
}
if let raw = ProcessInfo.processInfo.environment["WALK_DISTANCE"], let value = Double(raw),
    value.isFinite, value > 0
{
    walkDistanceMeters = value
}
if let raw = ProcessInfo.processInfo.environment["WALK_SPEED"], let value = Float(raw),
    value.isFinite, value >= 0, value <= Go2WalkPolicyGaitCommand.cruiseXVelocity
{
    commandedSpeedOverride = value
}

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
let watchdogTimeout = 0.25
let connectDeadline = 10.0
let controlPeriodSeconds = Go2WalkPolicyAction.controlPeriodSeconds  // 50 Hz, the policy's trained control rate

let monotonicClock = ContinuousClock()
let monotonicClockStart = monotonicClock.now
@Sendable func monotonicSeconds() -> Double {
    let elapsed = monotonicClock.now - monotonicClockStart
    return Double(elapsed.components.seconds) + Double(elapsed.components.attoseconds) / 1e18
}

let stopFlag = StopFlag()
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

let latestState = LatestState()
let adapter = Go2Adapter()
let watchdog = Watchdog(timeout: watchdogTimeout, now: monotonicSeconds)

// Started BEFORE the pre-flight-check/release/stand-up sequence below (not
// after), so every later step -- the posture gate, and the control loop's
// own first observation -- has an already-running reader to consult.
let readerTask = Task {
    for await state in states {
        watchdog.heartbeat()
        await latestState.store(state)
    }
}

/// Stops publishing and exits. Every early return in this file goes through
/// here: nothing further is ever sent to the robot.
func shutDown(_ code: Int32, motionWatch: Task<Void, Never>? = nil) async -> Never {
    readerTask.cancel()
    motionWatch?.cancel()
    await transport.shutdown()
    exit(code)
}

// Resolved the same way as Go2WalkPolicySimRunner.fixturesDirectory():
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
    print("[go2-walk-policy-real] failed to load the walk policy network: \(error)")
    await shutDown(1)
}

// Release the robot's onboard motion control, BEFORE any part of the
// control loop below ever runs -- same pre-flight-check + release sequence
// as go2-hardware-bringup; see that file's identical block for the incident
// this prevents. The pre-release gate used to be `checkMode() == "damping"`,
// which could never pass: CheckMode names the loaded motion *service* and
// answers identically whether it is standing the robot up or limp after
// L2+B (verified against a real Go2 -- form='0', name='mcf' in both).
// Posture is read from LowState instead; see Go2WeightBearingCheck and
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
        await shutDown(1)
    }
    try? await Task.sleep(for: .milliseconds(20))
}
guard let preReleaseState else {
    print("[go2-walk-policy-real] interrupted by Ctrl-C before anything was released.")
    await shutDown(0)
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
    await shutDown(2)
}

print("[go2-walk-policy-real] checking robot's current motion-control mode...")
let form: String
let modeName: String
do {
    (form, modeName) = try await motionSwitcher.checkMode()
} catch {
    print("[go2-walk-policy-real] motion-control mode check failed: \(error)")
    await shutDown(1)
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
        await shutDown(1)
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
        await shutDown(1)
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
// would be its own hazard. The loop only reads a flag, via
// Go2WalkPolicyRealIO.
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

// --- The shared control loop. Everything above this point is hardware-only
// pre-flight; everything below is the same code the simulator runs. ---

let loop = Go2WalkPolicyControlLoop(
    network: network,
    configuration: Go2WalkPolicyControlConfiguration(
        preamble: .standUpThenSoftStart(rampDuration: rampDuration),
        commandedSpeed: commandedSpeed,
        walkDuration: walkDuration))

loop.onEvent = { event in
    switch event {
    case .standUpOriginCaptured(let pose):
        // Wording kept verbatim: docs/go2-walk-policy-real-checklist.md
        // tells the operator to look for "stand-up starting pose".
        print("[go2-walk-policy-real] stand-up starting pose: \(pose)")
        print("[go2-walk-policy-real] running stand-up sequence...")
    case .softStartOriginCaptured:
        print(
            "[go2-walk-policy-real] stand-up complete — ramping to the policy's default pose over "
                + "\(rampDuration)s.")
    case .phaseClockStarted(let phase, _):
        print("[go2-walk-policy-real] first \(phase.rawValue) publish succeeded — clock started.")
    case .walkBudgetReached(let elapsed):
        print(
            String(
                format:
                    "[go2-walk-policy-real] walk budget reached (%.2fs) — decelerating to a stop "
                    + "over %.1fs before lying down.", elapsed, loop.decelerationDuration))
    case .phaseEntered(.policy, _):
        print("[go2-walk-policy-real] ramp complete — the policy is now in control.")
    case .phaseEntered(.lyingDown, _):
        print(
            String(
                format: "[go2-walk-policy-real] stopped — lying down over %.1fs.",
                loop.lieDownDuration ?? 0))
    case .phaseEntered:
        break
    }
}

let io = Go2WalkPolicyRealIO(
    transport: transport, commandTopic: commandTopic, adapter: adapter, latestState: latestState,
    watchdog: watchdog, stopFlag: stopFlag, reclaimFlag: reclaimFlag,
    connectDeadline: connectDeadline, controlPeriodSeconds: controlPeriodSeconds,
    monotonicSeconds: monotonicSeconds)

print("[go2-walk-policy-real] waiting for LowState — Ctrl-C to stop at any time.")
let result = await Go2WalkPolicyControlDriver.run(io: io, loop: loop)

// Whatever ended the run, publishing has already stopped and nothing
// further is sent -- no zero-torque command, no safe pose. This block only
// explains what happened.
var exitCode: Int32 = 0
switch result.reason {
case .stopped(.lieDownComplete):
    print("[go2-walk-policy-real] lie-down complete — robot is folded on the ground. Stopping.")
case .stopped(.fell):
    print("[go2-walk-policy-real] fall detected (orientation past 45 degrees) — stopping.")
    exitCode = 1
case .stopped(.implausibleMeasuredPose(let phase, let joints)):
    print(
        "[go2-walk-policy-real] measured pose failed validation before the \(phase.rawValue) "
            + "phase — refusing to use it as an interpolation origin. No further command sent.")
    for joint in joints {
        print("  joint \(joint.index): \(joint.position) (\(joint.reason))")
    }
    exitCode = 1
case .aborted(.operatorInterrupt):
    print(
        "[go2-walk-policy-real] stopped by Ctrl-C during the \(result.finalPhase.rawValue) phase. "
            + "The robot holds its last commanded targets until its own firmware timeout.")
case .aborted(.motionControlReclaimed(let serviceName)):
    print(
        "[go2-walk-policy-real] motion-control service '\(serviceName)' became active again "
            + "mid-run — stopping rather than contesting the motors. The robot will hold its last "
            + "commanded targets until its own firmware timeout.")
    exitCode = 1
case .aborted(.stateStale):
    print("[go2-walk-policy-real] LowState went stale mid-run — stopping.")
    exitCode = 1
case .aborted(.stateUnavailable(let detail)):
    print(
        "[go2-walk-policy-real] \(detail) — the robot is released and uncommanded (limp). Check "
            + "--domain/--topic-state match the robot's actual configuration.")
    exitCode = 1
case .aborted(.publishFailures(let count)):
    print(
        "[go2-walk-policy-real] \(count) consecutive publish failures during the "
            + "\(result.finalPhase.rawValue) phase — giving up. The robot is released and "
            + "uncommanded.")
    exitCode = 1
case .aborted(.episodeBudgetExhausted):
    // Simulation-only; a hardware run has no step budget.
    print("[go2-walk-policy-real] control loop reported a step budget — stopping.")
    exitCode = 1
}

print("[go2-walk-policy-real] stopped publishing after \(result.ticksExecuted) ticks. Exiting.")
await shutDown(exitCode, motionWatch: motionWatchTask)
