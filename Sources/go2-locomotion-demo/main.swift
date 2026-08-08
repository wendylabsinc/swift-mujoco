// Sources/go2-locomotion-demo/main.swift
//
// Wires RobotKit + MuJoCoRLEnv + MLXPolicyTraining + RobotKitTraining into a
// runnable demo: `--learn` trains a Go2 locomotion policy via PPO and
// checkpoints it to disk; without `--learn`, it loads the checkpoint and
// runs the policy live, streaming the sim into the Sim tab via the same
// WorldSimServerCore/WorldSimRecorder machinery mujoco-live-demo uses.
import Foundation
import MuJoCo
import MuJoCoRLEnv
import MLXPolicyTraining
import RobotKitTraining
import RobotKit
import WendyMuJoCo

let observationDimensions = 45
let actionDimensions = 12
let hiddenDimensions = 64
let gamma: Float = 0.99
let episodesPerBatch = 16
let iterations = 500
let maxStepsPerEpisode = 1000
let checkpointURL = URL(fileURLWithPath: "go2-policy-checkpoint.json")

/// Negative squared tracking error between the robot's actual base velocity
/// (x/y linear, plus yaw rate) and whatever `commandedVelocity` the
/// environment was constructed with — `Go2TrainingEnv()`'s default is zero
/// on all three, so by default this rewards standing still and penalizes
/// any linear drift or yaw spin, matching the earlier `Go2Kit` stack's
/// `go2Reward` shape (which tracked `baseAngularVelocity` against a
/// `velocityCommand.wz`) now that `Go2TrainingObservation` carries both
/// `baseAngularVelocity` and `commandedVelocity`. Plus a small per-step
/// alive bonus.
func go2Reward(_ obs: Go2TrainingObservation) -> Float {
    let vxError = Float(obs.baseLinearVelocity.0 - obs.commandedVelocity.0)
    let vyError = Float(obs.baseLinearVelocity.1 - obs.commandedVelocity.1)
    let wzError = Float(obs.baseAngularVelocity.2 - obs.commandedVelocity.2)
    let trackingPenalty = vxError * vxError + vyError * vyError + wzError * wzError
    let aliveBonus: Float = 0.1
    return aliveBonus - trackingPenalty
}

func meanReturn(_ trajectories: [Trajectory]) -> Float {
    let totals = trajectories.map { $0.rewards.reduce(0, +) }
    return totals.reduce(0, +) / Float(totals.count)
}

func saveCheckpoint(_ weights: PolicyWeights) throws {
    struct Checkpoint: Codable {
        let w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float]
        let inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
    }
    let checkpoint = Checkpoint(
        w1: weights.w1, b1: weights.b1, w2: weights.w2, b2: weights.b2, logStd: weights.logStd,
        inputDimensions: weights.inputDimensions, hiddenDimensions: weights.hiddenDimensions,
        actionDimensions: weights.actionDimensions
    )
    try JSONEncoder().encode(checkpoint).write(to: checkpointURL)
}

func loadCheckpoint() throws -> PolicyWeights {
    struct Checkpoint: Codable {
        let w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float]
        let inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
    }
    let checkpoint = try JSONDecoder().decode(Checkpoint.self, from: Data(contentsOf: checkpointURL))
    return PolicyWeights(
        w1: checkpoint.w1, b1: checkpoint.b1, w2: checkpoint.w2, b2: checkpoint.b2, logStd: checkpoint.logStd,
        inputDimensions: checkpoint.inputDimensions, hiddenDimensions: checkpoint.hiddenDimensions,
        actionDimensions: checkpoint.actionDimensions
    )
}

let learn = CommandLine.arguments.contains("--learn")

await RunModeKey.$current.withValue(learn ? .learn : .infer) {
    switch RunModeKey.current {
    case .learn:
        let trainer = PPOTrainer(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions,
            actionDimensions: actionDimensions, policyLearningRate: 3e-4, valueLearningRate: 1e-3,
            gamma: gamma, clipEpsilon: 0.2, epochs: 4
        )
        print("Training Go2 locomotion via PPO (\(iterations) iterations, \(episodesPerBatch) episodes/batch)")
        for iteration in 0..<iterations {
            let weights = trainer.policy.snapshot()
            let trajectories = await collectBatch(
                makeEnvironment: { try! Go2TrainingEnv() }, weights: weights, episodeCount: episodesPerBatch,
                reward: go2Reward, maxSteps: maxStepsPerEpisode, baseSeed: UInt64(iteration) &* 1_000_003
            )
            let (policyLoss, valueLoss) = trainer.trainStep(trajectories: trajectories)
            print("iter \(iteration): mean return \(meanReturn(trajectories))  (policy loss \(policyLoss), value loss \(valueLoss))")
            if iteration % 20 == 0 {
                try? saveCheckpoint(trainer.policy.snapshot())
            }
        }
        try? saveCheckpoint(trainer.policy.snapshot())
    case .infer:
        guard let weights = try? loadCheckpoint() else {
            print("No checkpoint at \(checkpointURL.path) — run with --learn first.")
            return
        }
        let env = try! Go2TrainingEnv()
        var recorder = WorldSimRecorder()
        var observation = env.reset()
        var frame = 0
        let stepNanos: UInt64 = 20_000_000  // 50 Hz, matching Go2Simulator.controlDecimation
        while true {
            let (mean, _) = policyForward(weights, observation: observation.asArray)
            observation = env.act(mean)
            recorder.record(
                model: env.mjModel, data: env.mjData,
                title: "go2-locomotion-demo: Go2 quadruped inference", frame: frame
            )
            frame += 1
            if env.isTerminated {
                print("fell at frame \(frame), resetting")
                observation = env.reset()
            }
            try? await Task.sleep(nanoseconds: stepNanos)
        }
    }
}
