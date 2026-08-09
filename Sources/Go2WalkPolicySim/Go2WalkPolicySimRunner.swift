// Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift
import Foundation
import Go2WalkPolicy
import RobotKitGo2
import RobotKitSim

public struct Go2WalkPolicySimResult {
    public let forwardDisplacementMeters: Double
    public let fell: Bool
    public let stepsRun: Int
}

/// Runs the ported walk-these-ways-go2 policy against `Go2Simulator` --
/// the automated proof that the port actually walks forward, not just that
/// the network loads. Joint arrays cross the mujocoOrder <-> unitreeOrder
/// boundary explicitly at each read/write, since the policy's native order
/// (mujocoOrder) differs from `Go2Simulator`'s wire-format order
/// (unitreeOrder, matching real `LowState`/`LowCmd`).
public final class Go2WalkPolicySimRunner {
    private let simulator: Go2Simulator
    private let network: Go2WalkPolicyNetwork
    private static let controlPeriodSeconds = 0.02  // 50 Hz, matches Go2Simulator.controlDecimation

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

    public func runEpisode(maxSteps: Int) -> Go2WalkPolicySimResult {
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
        simulator.reset(baseHeight: 0.32, jointPositions: startPoseUnitree)

        var history = Go2WalkPolicyObservationHistory()
        var lastClipped = [Float](repeating: 0, count: 12)
        var secondToLastClipped = [Float](repeating: 0, count: 12)
        let startX = simulator.baseHorizontalPosition.x

        for step in 0..<maxSteps {
            let state = simulator.lowState()
            let orientation = (
                Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])
            )
            let gravity = projectedGravity(orientation: orientation)

            if Go2WalkPolicyFallDetector.isFallen(projectedGravity: gravity) {
                let endX = simulator.baseHorizontalPosition.x
                return Go2WalkPolicySimResult(
                    forwardDisplacementMeters: endX - startX, fell: true, stepsRun: step)
            }

            let unitreeQ = (0..<12).map { Float(state.motorState[$0].q) }
            let unitreeDq = (0..<12).map { Float(state.motorState[$0].dq) }
            let mujocoQ = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeQ)
            let mujocoDq = Go2WalkPolicyJointOrder.toMujocoOrder(unitreeDq)

            let observation = Go2WalkPolicyObservationBuilder.buildStep(
                projectedGravity: gravity, jointPositions: mujocoQ, jointVelocities: mujocoDq,
                lastClippedAction: lastClipped, secondToLastClippedAction: secondToLastClipped,
                elapsedSeconds: Double(step) * Self.controlPeriodSeconds)
            history.append(observation)

            let rawActions = network.act(observationHistory: history.flattened)
            let clipped = Go2WalkPolicyAction.clipped(rawActions)
            let mujocoTargets = Go2WalkPolicyAction.jointTargets(clippedActions: clipped)
            let unitreeTargets = Go2WalkPolicyJointOrder.toUnitreeOrder(mujocoTargets)

            var cmd = LowCmd()
            cmd.head = [0xFE, 0xEF]
            for c in 0..<12 {
                cmd.motorCmd[c].q = unitreeTargets[c]
                cmd.motorCmd[c].kp = 22
                cmd.motorCmd[c].kd = 0.5
            }
            cmd.crc = UnitreeCRC.crc(for: cmd)
            simulator.applyLowCmd(cmd)
            for _ in 0..<Go2Simulator.controlDecimation {
                simulator.step()
            }

            secondToLastClipped = lastClipped
            lastClipped = clipped
        }

        let endX = simulator.baseHorizontalPosition.x
        return Go2WalkPolicySimResult(forwardDisplacementMeters: endX - startX, fell: false, stepsRun: maxSteps)
    }
}
