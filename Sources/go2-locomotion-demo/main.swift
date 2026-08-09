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
/// A modest forward walk, no strafe, no turning. `Go2TrainingEnv()`'s own
/// default is zero on all three — a "stand still" task the untrained policy
/// already nearly maxes out (no headroom to learn from). Tracking a nonzero
/// target gives the reward real signal: standing still now costs the full
/// `vxError²` tracking penalty every step.
let commandedVelocity: (Double, Double, Double) = (0.3, 0, 0)

/// Negative squared tracking error between the robot's actual base velocity
/// (x/y linear, plus yaw rate) and `commandedVelocity` above, matching the
/// earlier `Go2Kit` stack's `go2Reward` shape (which tracked
/// `baseAngularVelocity` against a `velocityCommand.wz`) now that
/// `Go2TrainingObservation` carries both `baseAngularVelocity` and
/// `commandedVelocity`. Plus a small per-step alive bonus.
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

/// Steps in the per-iteration recorded demo episode. Deliberately shorter than
/// `maxStepsPerEpisode`: this episode runs *serially*, after the batch the
/// `TaskGroup` already ran in parallel, so its cost lands directly on each
/// iteration's wall clock instead of being amortised across cores.
let demoEpisodeSteps = 300

/// Runs one episode with the policy's *mean* action and records every step into
/// the WorldSim slot, so a `--learn` run is watchable in the Sim tab — which it
/// otherwise is not, since the training branch owns no recorder.
///
/// Deliberately NOT folded into `collectBatch`: its rollout workers run
/// concurrently, each owning its own `Go2TrainingEnv`, so recording from inside
/// them would put `episodesPerBatch` writers on one slot directory. One extra
/// serial episode here keeps a single writer, and lets the demo use the
/// deterministic mean action — what the policy will actually do at inference
/// time — rather than the sampled action training explores with.
///
/// Frames are recorded as fast as physics computes, with no real-time pacing, so
/// the Sim tab shows a fast-forward rather than a 6-second playback. Pacing it
/// would add ~6 s of wall clock to every iteration.
///
/// Returns the frame counter to resume from: `WorldSimRecorder` writes `frame`
/// into each state, and the Sim tab expects it to advance monotonically, so it
/// has to carry across episodes rather than restarting at 0 each iteration.
func recordDemoEpisode(
    env: Go2TrainingEnv, recorder: inout WorldSimRecorder, weights: PolicyWeights,
    iteration: Int, meanReturn: Float, startingFrame: Int
) -> Int {
    var observation = env.reset()
    var frame = startingFrame
    for step in 0..<demoEpisodeSteps {
        let (mean, _) = policyForward(weights, observation: observation.asArray)
        observation = env.act(mean)
        recorder.record(
            model: env.mjModel, data: env.mjData,
            // Constant across iterations on purpose: `WorldSimRecorder` writes
            // scene.json only on its first `record` call, so the title is fixed
            // at iteration 0 regardless. Per-iteration values go in the HUD,
            // which is written with every frame.
            title: "go2-locomotion-demo: Go2 quadruped training",
            frame: frame,
            hud: [
                "iter": .number(Double(iteration)),
                "mean return": .number(Double(meanReturn)),
                "step": .number(Double(step)),
            ]
        )
        frame += 1
        if env.isTerminated { break }
    }
    return frame
}

let learn = CommandLine.arguments.contains("--learn")

try await RunModeKey.$current.withValue(learn ? .learn : .infer) {
    switch RunModeKey.current {
    case .learn:
        let trainer = PPOTrainer(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions,
            actionDimensions: actionDimensions, policyLearningRate: 3e-4, valueLearningRate: 1e-3,
            gamma: gamma, clipEpsilon: 0.2, epochs: 4
        )
        print("Training Go2 locomotion via PPO (\(iterations) iterations, \(episodesPerBatch) episodes/batch)")
        // One environment and one recorder reused across every iteration's demo
        // episode. Reused rather than rebuilt per iteration because constructing
        // a `Go2TrainingEnv` compiles the Go2 model, and because a single
        // `WorldSimRecorder` writes scene.json exactly once (its `sceneWritten`
        // flag) instead of re-emitting several MB of mesh data every iteration.
        // Recording is best-effort: if the environment can't be built, training
        // still runs, it just isn't watchable.
        let demoEnvironment = try? Go2TrainingEnv(commandedVelocity: commandedVelocity)
        var demoRecorder = WorldSimRecorder()
        var demoFrame = 0
        if demoEnvironment == nil {
            print("warning: could not build the demo environment — training will not stream to the Sim tab")
        }
        for iteration in 0..<iterations {
            let weights = trainer.policy.snapshot()
            let trajectories = await collectBatch(
                makeEnvironment: { try! Go2TrainingEnv(commandedVelocity: commandedVelocity) },
                weights: weights, episodeCount: episodesPerBatch,
                reward: go2Reward, maxSteps: maxStepsPerEpisode, baseSeed: UInt64(iteration) &* 1_000_003
            )
            let (policyLoss, valueLoss) = trainer.trainStep(trajectories: trajectories)
            let batchReturn = meanReturn(trajectories)
            print("iter \(iteration): mean return \(batchReturn)  (policy loss \(policyLoss), value loss \(valueLoss))")
            // After `trainStep`, so the recorded episode shows the policy as of
            // *this* iteration's update rather than the weights the batch was
            // collected with.
            if let demoEnvironment {
                demoFrame = recordDemoEpisode(
                    env: demoEnvironment, recorder: &demoRecorder,
                    weights: trainer.policy.snapshot(), iteration: iteration,
                    meanReturn: batchReturn, startingFrame: demoFrame
                )
            }
            if iteration % 20 == 0 {
                try? saveCheckpoint(trainer.policy.snapshot(), to: checkpointURL)
            }
        }
        try? saveCheckpoint(trainer.policy.snapshot(), to: checkpointURL)
    case .infer:
        guard let weights = try? loadCheckpoint(from: checkpointURL) else {
            print("No checkpoint at \(checkpointURL.path) — run with --learn first.")
            return
        }
        let env = try Go2TrainingEnv(commandedVelocity: commandedVelocity)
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
            try await Task.sleep(nanoseconds: stepNanos)
        }
    }
}
