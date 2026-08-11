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

/// Runs the ported walk-these-ways-go2 policy against `Go2Simulator` --
/// the automated proof that the port actually walks forward, not just that
/// the network loads. Joint arrays cross the mujocoOrder <-> unitreeOrder
/// boundary explicitly at each read/write, since the policy's native order
/// (mujocoOrder) differs from `Go2Simulator`'s wire-format order
/// (unitreeOrder, matching real `LowState`/`LowCmd`).
///
/// Commands go through `Go2Adapter.lowCmd(from:)` -- the same single place
/// vendor semantics live for `go2-walk-policy-real` -- rather than
/// hand-building a `LowCmd`, so this sim proof is exercised against the
/// same `JointLimitClamp`-gated command stream real hardware would see,
/// not an ungated shortcut that happens to also drive the simulator.
public final class Go2WalkPolicySimRunner {
    private let simulator: Go2Simulator
    private let network: Go2WalkPolicyNetwork
    private let adapter = Go2Adapter()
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
    ///     to `Go2LieDownSequence`. `nil` (the default) means no budget --
    ///     the policy walks for the whole episode, which is what the
    ///     forward-walking proof needs. This mirrors what
    ///     `go2-walk-policy-real` does with `--walk-distance`/
    ///     `--walk-seconds`, so the fold can be exercised in sim before it
    ///     ever runs on hardware.
    /// - Parameter commandedSpeed: forward velocity commanded to the
    ///   policy while cruising. `nil` uses the gait command's own trained
    ///   value. Zero holds a stationary stand. This is the same knob
    ///   `go2-walk-policy-real --speed` turns, so a sim sweep over it
    ///   measures what that flag actually does.
    public func runEpisode(
        maxSteps: Int, walkSteps: Int? = nil,
        conditions: Conditions = Conditions.derive(seed: 0, axes: [:], bounds: .none),
        commandedSpeed: Float? = nil
    ) -> Go2WalkPolicySimResult {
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

        var history = Go2WalkPolicyObservationHistory()
        var lastClipped = [Float](repeating: 0, count: 12)
        var secondToLastClipped = [Float](repeating: 0, count: 12)
        let startX = simulator.baseHorizontalPosition.x

        var ticks: [Trace.Tick] = []
        func trace(terminatedEarly: Bool) -> Trace {
            Trace(ticks: ticks, conditions: conditions, terminatedEarly: terminatedEarly)
        }

        // Tracks the PD target most recently sent to the simulator, so the
        // terminal tick appended at each return site (`appendTerminalTick`
        // below) can report the command still in effect when the episode
        // ended -- a PD target holds until superseded, so repeating it is
        // physically true, not a guess.
        var lastCommandedPositions: [Double]?
        var lastCommandedKp: Double = 0
        var lastCommandedKd: Double = 0

        // N executed control steps produce N+1 recorded state boundaries:
        // state_0 straight out of reset, state_1 after the first physics
        // step, ..., state_N after the last. The loop body below appends
        // one tick per iteration using the PRE-step boundary (state_0
        // through state_{N-1} for an N-iteration episode) -- see the
        // `basePositionBeforeStep` comment further down. This function
        // appends the missing final boundary (state_N, or wherever an
        // early return lands) at each of the three return sites, so
        // `trace.startBasePosition`/`trace.endBasePosition` land on
        // exactly the same instants `startX`/`endX`/`finalBaseHeightMeters`
        // do -- with N+1 ticks total, both ends match by construction
        // rather than by coincidence.
        func appendTerminalTick(
            time: Double, state: LowState, gravity: (Double, Double, Double),
            basePosition: [3 of Double]
        ) {
            ticks.append(
                Trace.Tick(
                    time: time,
                    jointPositions: (0..<12).map { Double(state.motorState[$0].q) },
                    jointVelocities: (0..<12).map { Double(state.motorState[$0].dq) },
                    // Repeats the last PD target actually applied -- see
                    // the comment on `lastCommandedPositions` above. The
                    // `commandedKp == 0 && commandedKd == 0` sentinel this
                    // falls back to when no command was EVER applied is
                    // documented on `Trace.Tick` itself.
                    commandedPositions: lastCommandedPositions
                        ?? (0..<12).map { Double(state.motorState[$0].q) },
                    commandedKp: lastCommandedPositions == nil ? 0 : lastCommandedKp,
                    commandedKd: lastCommandedPositions == nil ? 0 : lastCommandedKd,
                    basePosition: basePosition,
                    projectedGravity: [gravity.0, gravity.1, gravity.2],
                    orientation: [
                        Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                        Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])],
                    angularVelocity: [
                        Double(state.imuState.gyroscope[0]), Double(state.imuState.gyroscope[1]),
                        Double(state.imuState.gyroscope[2])],
                    footContacts: (0..<4).map { state.footForce[$0] > 1 },
                    footForces: state.footForce.map { Double($0) }))
        }

        var lieDown: Go2LieDownSequence?
        var lieDownStartStep = 0
        // Deceleration runs *through* the policy: it keeps producing joint
        // targets, just under a shrinking velocity command. Only once it
        // has settled to a stationary stand does the lie-down take over.
        // Eases down from whatever this episode cruises at, not the gait
        // command's fixed value -- otherwise a slow episode would speed UP
        // to 1.5 before stopping.
        let cruiseSpeed = commandedSpeed ?? Go2WalkPolicyGaitCommand.cruiseXVelocity
        let stopRamp = Go2WalkPolicyStopRamp(cruiseXVelocity: cruiseSpeed)
        var stopRampStartStep: Int?

        for step in 0..<maxSteps {
            let state = simulator.lowState()
            let orientation = (
                Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])
            )
            let gravity = projectedGravity(orientation: orientation)

            if Go2WalkPolicyFallDetector.isFallen(projectedGravity: gravity) {
                let endX = simulator.baseHorizontalPosition.x
                appendTerminalTick(
                    time: Double(step) * Self.controlPeriodSeconds, state: state, gravity: gravity,
                    basePosition: [endX, simulator.baseHorizontalPosition.y, simulator.baseHeight])
                return Go2WalkPolicySimResult(
                    forwardDisplacementMeters: endX - startX, fell: true, stepsRun: step,
                    finalBaseHeightMeters: simulator.baseHeight,
                    trace: trace(terminatedEarly: true))
            }

            // Walk budget expired: the policy is out of the loop and the
            // lie-down runs to completion, exactly as in
            // go2-walk-policy-real's control loop.
            if let sequence = lieDown {
                let elapsed = Double(step - lieDownStartStep) * Self.controlPeriodSeconds
                if elapsed >= sequence.totalDuration {
                    let endX = simulator.baseHorizontalPosition.x
                    appendTerminalTick(
                        time: Double(step) * Self.controlPeriodSeconds, state: state, gravity: gravity,
                        basePosition: [
                            endX, simulator.baseHorizontalPosition.y, simulator.baseHeight])
                    return Go2WalkPolicySimResult(
                        forwardDisplacementMeters: endX - startX, fell: false, stepsRun: step,
                        finalBaseHeightMeters: simulator.baseHeight,
                        trace: trace(terminatedEarly: false))
                }
                let (positions, kp, kd) = sequence.command(elapsed: elapsed)
                let clampedPositions = JointLimitClamp.clamp(positions)
                let targets = clampedPositions.map {
                    JointTarget(position: $0, kp: kp, kd: kd)
                }
                let command = RobotCommand(
                    stamp: RobotTime(seconds: Double(step) * Self.controlPeriodSeconds),
                    joints: targets)
                simulator.applyLowCmd(adapter.lowCmd(from: command))
                lastCommandedPositions = clampedPositions
                lastCommandedKp = kp
                lastCommandedKd = kd
                // Base position captured here, before this iteration's
                // decimation loop runs below, so it's the PRE-step boundary
                // (state at time `step`) -- the same convention the policy
                // branch uses (see `basePositionBeforeStep` there), so a
                // walk-to-lie-down handover records two genuinely different
                // instants rather than the same one twice.
                ticks.append(
                    Trace.Tick(
                        time: Double(step) * Self.controlPeriodSeconds,
                        jointPositions: (0..<12).map { Double(state.motorState[$0].q) },
                        jointVelocities: (0..<12).map { Double(state.motorState[$0].dq) },
                        commandedPositions: clampedPositions,
                        commandedKp: kp, commandedKd: kd,
                        basePosition: [
                            simulator.baseHorizontalPosition.x,
                            simulator.baseHorizontalPosition.y, simulator.baseHeight],
                        projectedGravity: [gravity.0, gravity.1, gravity.2],
                        orientation: [
                            Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                            Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])],
                        angularVelocity: [
                            Double(state.imuState.gyroscope[0]), Double(state.imuState.gyroscope[1]),
                            Double(state.imuState.gyroscope[2])],
                        footContacts: (0..<4).map { state.footForce[$0] > 1 },
                        footForces: state.footForce.map { Double($0) }))
                for _ in 0..<Go2Simulator.controlDecimation {
                    simulator.step()
                }
                continue
            }

            let unitreeQ = (0..<12).map { Float(state.motorState[$0].q) }
            let unitreeDq = (0..<12).map { Float(state.motorState[$0].dq) }
            let mujocoQ = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeQ)
            let mujocoDq = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeDq)

            let stopRampElapsed = stopRampStartStep.map {
                Double(step - $0) * Self.controlPeriodSeconds
            }
            let observation = Go2WalkPolicyObservationBuilder.buildStep(
                projectedGravity: gravity, jointPositions: mujocoQ, jointVelocities: mujocoDq,
                lastClippedAction: lastClipped, secondToLastClippedAction: secondToLastClipped,
                elapsedSeconds: Double(step) * Self.controlPeriodSeconds,
                commandedXVelocity: stopRampElapsed.map { stopRamp.commandedXVelocity(elapsed: $0) }
                    ?? cruiseSpeed)
            history.append(observation)

            let rawActions = network.act(observationHistory: history.flattened)
            let clipped = Go2WalkPolicyAction.clipped(rawActions)
            let mujocoTargets = Go2WalkPolicyAction.jointTargets(clippedActions: clipped)
            let unitreeTargets = Go2WalkPolicyJointOrder.toUnitreeOrder(mujocoTargets)
                .map { Double($0) }
            let clampedTargets = JointLimitClamp.clamp(unitreeTargets)

            let targets = clampedTargets.map {
                JointTarget(
                    position: $0, kp: Go2WalkPolicyAction.pdGainKp, kd: Go2WalkPolicyAction.pdGainKd)
            }
            let command = RobotCommand(
                stamp: RobotTime(seconds: Double(step) * Self.controlPeriodSeconds), joints: targets)
            let cmd = adapter.lowCmd(from: command)
            // Captured before this step's physics runs, matching every
            // other field in this tick (`state`, `gravity`, `unitreeQ`,
            // ...): every tick is a coherent snapshot of the whole robot at
            // `time = step * controlPeriodSeconds`, taken before that
            // step's command has had any physical effect. For step 0 this
            // is exactly the reset pose `startX` was measured from, so
            // `trace.startBasePosition == startX` falls out with no special
            // case. The boundary one step later (and wherever the episode
            // actually ends) is captured separately by
            // `appendTerminalTick`, matching the lie-down branch's own
            // pre-step convention above so a walk-to-lie-down handover
            // records two different instants, not the same one twice.
            // Explicit type: a bare array literal would infer `[Double]`
            // (a heap Array), not the fixed-size inline storage.
            let basePositionBeforeStep: [3 of Double] = [
                simulator.baseHorizontalPosition.x, simulator.baseHorizontalPosition.y,
                simulator.baseHeight]
            simulator.applyLowCmd(cmd)
            lastCommandedPositions = clampedTargets
            lastCommandedKp = Go2WalkPolicyAction.pdGainKp
            lastCommandedKd = Go2WalkPolicyAction.pdGainKd
            for _ in 0..<Go2Simulator.controlDecimation {
                simulator.step()
            }
            ticks.append(
                Trace.Tick(
                    time: Double(step) * Self.controlPeriodSeconds,
                    jointPositions: unitreeQ.map { Double($0) },
                    jointVelocities: unitreeDq.map { Double($0) },
                    commandedPositions: clampedTargets,
                    commandedKp: Go2WalkPolicyAction.pdGainKp,
                    commandedKd: Go2WalkPolicyAction.pdGainKd,
                    basePosition: basePositionBeforeStep,
                    projectedGravity: [gravity.0, gravity.1, gravity.2],
                    orientation: [
                        Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                        Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])],
                    angularVelocity: [
                        Double(state.imuState.gyroscope[0]), Double(state.imuState.gyroscope[1]),
                        Double(state.imuState.gyroscope[2])],
                    footContacts: (0..<4).map { state.footForce[$0] > 1 },
                    footForces: state.footForce.map { Double($0) }))

            secondToLastClipped = lastClipped
            lastClipped = clipped

            // Checked after this step's command is applied, so whichever
            // phase starts next begins from exactly the pose and gains just
            // commanded.
            if let elapsed = stopRampElapsed {
                // Decelerating already -- fold only once stationary.
                if stopRamp.isComplete(elapsed: elapsed) {
                    lieDown = Go2LieDownSequence(
                        startPose: clampedTargets,
                        startKp: Go2WalkPolicyAction.pdGainKp,
                        startKd: Go2WalkPolicyAction.pdGainKd)
                    lieDownStartStep = step + 1
                }
            } else if let budget = walkSteps, step + 1 >= budget {
                stopRampStartStep = step + 1
            }
        }

        // All maxSteps iterations completed; the last one appended its tick
        // using the PRE-step boundary (state_{maxSteps-1}), so a fresh read
        // here captures the POST-step boundary (state_maxSteps) the loop
        // never recorded -- matching endX/finalBaseHeightMeters exactly,
        // since nothing runs between this read and those two.
        let endX = simulator.baseHorizontalPosition.x
        let finalState = simulator.lowState()
        let finalOrientation = (
            Double(finalState.imuState.quaternion[0]), Double(finalState.imuState.quaternion[1]),
            Double(finalState.imuState.quaternion[2]), Double(finalState.imuState.quaternion[3])
        )
        appendTerminalTick(
            time: Double(maxSteps) * Self.controlPeriodSeconds, state: finalState,
            gravity: projectedGravity(orientation: finalOrientation),
            basePosition: [endX, simulator.baseHorizontalPosition.y, simulator.baseHeight])
        return Go2WalkPolicySimResult(
            forwardDisplacementMeters: endX - startX, fell: false, stepsRun: maxSteps,
            finalBaseHeightMeters: simulator.baseHeight,
            trace: trace(terminatedEarly: false))
    }
}
