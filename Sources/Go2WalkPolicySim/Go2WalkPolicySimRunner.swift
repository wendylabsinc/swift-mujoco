// Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift
import Foundation
import Go2WalkPolicy
import RobotKit
import RobotKitGo2
import RobotKitSim
import SimHarness

public struct Go2WalkPolicySimResult {
    public let forwardDisplacementMeters: Double
    public let fell: Bool
    public let stepsRun: Int
    /// Height of the robot's base at the end of the episode. Distinguishes
    /// "still standing/walking" (~0.3m) from "folded on the ground" after a
    /// lie-down, which is otherwise invisible in displacement alone.
    public let finalBaseHeightMeters: Double
    /// The full recorded episode. The scalars above are retained because
    /// existing tests and `go2-walk-policy-demo` read them; new questions
    /// should be asked of this instead.
    public let trace: Trace
}

/// Runs the ported walk-these-ways-go2 policy against `Go2Simulator` -- the
/// automated proof that the port actually walks forward, not just that the
/// network loads.
///
/// **This is a wrapper, not a controller.** Every decision about what the
/// robot does -- phase sequencing, gain blending, fall detection, joint
/// clamping, the deceleration, the fold -- lives in
/// `Go2WalkPolicyControlLoop`, which `go2-walk-policy-real` drives with the
/// exact same code. All this type does is reset the simulator, plumb it in
/// as the loop's I/O source (`Go2WalkPolicySimIO`), and reduce the recorded
/// episode to the scalars the existing tests read.
///
/// The one configured difference from hardware is
/// `Go2WalkPolicyPreamble.none`: a simulator can be reset directly into the
/// policy's own default pose, so it has nothing to stand up from and nothing
/// to ramp into.
public final class Go2WalkPolicySimRunner {
    private let simulator: Go2Simulator
    private let network: Go2WalkPolicyNetwork
    private static let controlPeriodSeconds = Go2WalkPolicyAction.controlPeriodSeconds

    public init(modelXMLPath: String) throws {
        simulator = try Go2Simulator(modelXMLPath: modelXMLPath)
        network = try Go2WalkPolicyNetwork.load(fixturesDirectory: Go2WalkPolicySimRunner.fixturesDirectory())
    }

    /// The same fixture directory Task 2's test uses — this runner is a
    /// second consumer of the same committed weights, not a re-extraction.
    /// Resolved relative to this source file (`Sources/Go2WalkPolicySim/
    /// Go2WalkPolicySimRunner.swift`): up two path components reaches the
    /// repo root (`Sources/Go2WalkPolicySim/` -> `Sources/` -> repo root),
    /// then down into the checked-in fixtures. Valid for any source
    /// checkout, including a container image built with `COPY . /app/`
    /// (same pattern `go2-network-bridge`'s Dockerfile already uses) —
    /// the relative layout between this file and the fixtures directory is
    /// preserved either way.
    private static func fixturesDirectory() -> URL {
        URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent()
            .deletingLastPathComponent()
            .deletingLastPathComponent()
            .appendingPathComponent("Tests/Go2WalkPolicyTests/Fixtures/go2-walk-policy")
    }

    /// - Parameters:
    ///   - maxSteps: hard cap on control steps, lie-down included.
    ///   - walkSteps: how many steps the policy drives before handing over
    ///     to the deceleration and then `Go2LieDownSequence`. `nil` (the
    ///     default) means no budget -- the policy walks for the whole
    ///     episode, which is what the forward-walking proof needs. This is
    ///     the same knob `go2-walk-policy-real` turns with
    ///     `--walk-distance`/`--walk-seconds`, expressed in control steps
    ///     rather than seconds, so the fold can be exercised in sim before
    ///     it ever runs on hardware.
    /// - Parameter commandedSpeed: forward velocity commanded to the
    ///   policy while cruising. `nil` uses the gait command's own trained
    ///   value. Zero holds a stationary stand. This is the same knob
    ///   `go2-walk-policy-real --speed` turns, so a sim sweep over it
    ///   measures what that flag actually does.
    public func runEpisode(
        maxSteps: Int, walkSteps: Int? = nil,
        conditions: Conditions = Conditions.derive(seed: 0, axes: [:], bounds: .none),
        commandedSpeed: Float? = nil
    ) async -> Go2WalkPolicySimResult {
        // Go2Simulator.reset(jointPositions:) takes unitreeOrder (it indexes
        // qposAddressForJoint, itself built in unitreeOrder — see
        // Go2Simulator.swift:52-72); the ported policy's default pose is in
        // mujocoOrder, so start from THAT pose permuted into unitreeOrder,
        // rather than the stand-controller's own defaultStandPose (a
        // different pose entirely).
        let startPoseUnitree = Go2WalkPolicyJointOrder.toUnitreeOrder(Go2WalkPolicyAction.defaultJointPositions)
            .map { Double($0) }
        // 0.32m matches every other real-Go2 reset call site in this repo
        // (Go2TrainingEnv.spawnHeight) -- not re-deriving it via a new
        // RobotKitTraining dependency just for one constant, since the
        // joint pose here is deliberately this policy's own stance, not
        // Go2TrainingEnv.defaultPose.
        //
        // The offsets are applied directly, not re-drawn from a
        // seeded generator here: `Conditions.derive` is the single source of
        // randomness. Re-seeding a generator from `conditions.seed` in this
        // runner would replay the exact stream `derive` already consumed,
        // correlating these offsets with the other axes it draws.
        precondition(
            conditions.jointPoseOffsets.count == 12,
            "Conditions.jointPoseOffsets must have 12 entries (Go2JointMap.unitreeOrder), got \(conditions.jointPoseOffsets.count)"
        )
        let jitteredPose = zip(startPoseUnitree, conditions.jointPoseOffsets).map(+)
        simulator.reset(
            baseHeight: 0.32 + conditions.baseHeightJitter, jointPositions: jitteredPose,
            yaw: conditions.yawJitter)

        let startX = simulator.baseHorizontalPosition.x

        let io = Go2WalkPolicySimIO(simulator: simulator, maxSteps: maxSteps)
        let loop = Go2WalkPolicyControlLoop(
            network: network,
            configuration: Go2WalkPolicyControlConfiguration(
                preamble: .none,
                commandedSpeed: commandedSpeed ?? Go2WalkPolicyGaitCommand.cruiseXVelocity,
                // `walkSteps` counts the policy ticks that run before the
                // deceleration; the loop's budget is the policy-elapsed time
                // of the LAST of them, because it evaluates the transition
                // after that tick's command. Step k runs at
                // `k * controlPeriodSeconds`, so step `walkSteps - 1` is
                // exactly this value -- computed the same way on both sides,
                // so the comparison is exact rather than within a tolerance.
                walkDuration: walkSteps.map { Double($0 - 1) * Self.controlPeriodSeconds }))

        let result = await Go2WalkPolicyControlDriver.run(io: io, loop: loop)
        io.finish()

        // Read immediately after `finish()`, with nothing in between, so the
        // terminal tick's `basePosition` and these two scalars are the same
        // instant bit-for-bit.
        let endX = simulator.baseHorizontalPosition.x
        let finalBaseHeight = simulator.baseHeight

        return Go2WalkPolicySimResult(
            forwardDisplacementMeters: endX - startX,
            fell: result.fell,
            stepsRun: result.ticksExecuted,
            finalBaseHeightMeters: finalBaseHeight,
            // A completed fold also ends before the step budget but is not a
            // fall, so only the fall detector sets this -- `Metric.fell`
            // reads it directly.
            trace: Trace(ticks: io.ticks, conditions: conditions, terminatedEarly: result.fell))
    }
}
