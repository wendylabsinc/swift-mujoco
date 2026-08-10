import Foundation
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2
import RobotKitSim
import Testing

@testable import RobotKitTraining

@Test func actProducesATwelveValueAction() {
    let weights = PolicyWeights(
        w1: [Float](repeating: 0.1, count: 8 * 45),
        b1: [Float](repeating: 0, count: 8),
        w2: [Float](repeating: 0.1, count: 12 * 8),
        b2: [Float](repeating: 0, count: 12),
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: 8, actionDimensions: 12
    )
    var controller = Go2PolicyController(weights: weights)
    let action = controller.act(observation: [Float](repeating: 0, count: 45))
    #expect(action.count == 12)
}

@Test func actIsDeterministicForFixedWeightsAndObservation() {
    let weights = PolicyWeights(
        w1: [Float](repeating: 0.2, count: 8 * 45),
        b1: [Float](repeating: 0.1, count: 8),
        w2: [Float](repeating: 0.3, count: 12 * 8),
        b2: [Float](repeating: 0, count: 12),
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: 8, actionDimensions: 12
    )
    var a = Go2PolicyController(weights: weights)
    var b = Go2PolicyController(weights: weights)
    let observation = (0..<45).map { Float($0) * 0.01 }
    #expect(a.act(observation: observation) == b.act(observation: observation))
}

@Test func actReturnsTheRawPolicyMeanUnscaled() {
    // Per-joint action scaling now lives entirely in `ActionDecoder` (see
    // `EncoderDecoderTests.decoderAppliesADistinctScalePerJointWhenGivenAnArray`),
    // not in `Go2PolicyController` — a `Controller` always returns its raw
    // output, so `RobotRuntime.tick` can hand that same value to both
    // `ActionDecoder.decode` (which scales it) and `ObservationEncoder.noteAction`
    // (which must NOT scale it, matching `Go2TrainingEnv.act`'s own convention).
    // Zero weights except a bias on action 0 and 1 — with w1=w2=0,
    // policyForward's hidden layer is exactly 0 regardless of the
    // observation, so mean == b2 exactly.
    var b2 = [Float](repeating: 0, count: 12)
    b2[0] = 4.0
    b2[1] = 4.0
    let weights = PolicyWeights(
        w1: [Float](repeating: 0, count: 8 * 45),
        b1: [Float](repeating: 0, count: 8),
        w2: [Float](repeating: 0, count: 12 * 8),
        b2: b2,
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: 8, actionDimensions: 12
    )
    var controller = Go2PolicyController(weights: weights)
    let action = controller.act(observation: [Float](repeating: 0, count: 45))
    #expect(abs(action[0] - 4.0) < 1e-6)
    #expect(abs(action[1] - 4.0) < 1e-6)
}

// Pins the training-path/inference-path equivalence that every other test in
// this file (and in Go2PolicyScalingTests) is structurally unable to catch,
// since they all stop at a pure-function or single-tick boundary: nothing
// there can observe a *between-tick* state divergence. Both
// `RobotRuntime.tick` and `Go2TrainingEnv.act` now note the same *raw*
// policy mean into the "previous action" observation segment (`33..<45`) —
// `ActionDecoder`'s per-joint `scale` is what turns that raw value into an
// actual commanded position, in both paths identically. (Earlier, before
// per-joint scaling moved into `ActionDecoder`, `Go2PolicyController` had to
// splice its own tracked raw action into the observation to work around
// `RobotRuntime.tick` storing a scaled value instead — this test predates
// that fix and is kept because it's still the only test exercising the
// between-tick, multi-step equivalence end to end.)
//
// This test isolates the effect precisely: the weights below wire hidden
// unit `h` to read *only* observation index `33 + h` (the previous action's
// `h`th element) with a nonzero bias, and action `a` to read only hidden
// unit `a` — every other observation segment (base angular velocity,
// gravity, commanded velocity, joint position/velocity, all real,
// physically-varying values from a live `Go2Simulator`) is multiplied by
// zero and so cannot influence the result. That makes each returned mean
// action a pure, directly-invertible function of the previous tick's noted
// action alone (`mean = tanh(1 + previousAction)`), so recovering
// `mean = (decodedPosition - defaultPose) / actionScale` from
// `RobotRuntime`'s decoded command and comparing it against
// `Go2TrainingEnv`'s own same-tick `policyForward` mean is exactly a
// comparison of "what previous-action content fed the policy" — without
// needing new test-only API surface on `Go2PolicyController`, and without
// needing the two independently-constructed simulators to track identical
// physical trajectories (they don't have to, since physical state is
// deliberately weighted to zero).
@Test func previousActionSegmentMatchesGo2TrainingEnvAcrossTicks() throws {
    let inputDimensions = 45
    let hiddenDimensions = 12
    let actionDimensions = 12

    // hidden[h] reads only observation[33 + h] (previous action element h).
    var w1 = [Float](repeating: 0, count: hiddenDimensions * inputDimensions)
    for h in 0..<hiddenDimensions {
        w1[h * inputDimensions + (33 + h)] = 1.0
    }
    let b1 = [Float](repeating: 1.0, count: hiddenDimensions)  // nonzero bias seeds a nonzero trajectory

    // action[a] reads only hidden[a] — an identity map, so every joint
    // follows the same tanh(1 + previousAction) recursion regardless of its
    // own action scale, keeping the "expected" trajectory joint-independent.
    var w2 = [Float](repeating: 0, count: actionDimensions * hiddenDimensions)
    for a in 0..<actionDimensions {
        w2[a * hiddenDimensions + a] = 1.0
    }
    let b2 = [Float](repeating: 0, count: actionDimensions)
    let logStd = [Float](repeating: 0, count: actionDimensions)

    let weights = PolicyWeights(
        w1: w1, b1: b1, w2: w2, b2: b2, logStd: logStd,
        inputDimensions: inputDimensions, hiddenDimensions: hiddenDimensions,
        actionDimensions: actionDimensions
    )

    // Reference path: Go2TrainingEnv, run by hand the same way collectEpisode
    // does — mean straight from policyForward, no exploration noise, exactly
    // matching Go2PolicyController's own "no exploration noise" inference
    // behavior.
    let env = try Go2TrainingEnv()
    var trainingObservation = env.reset()

    // RobotRuntime path: wired exactly like go2-policy-demo/main.swift's
    // makeRuntime(), against a real Go2Simulator built from the same fetched
    // Menagerie model Go2TrainingEnvTests already depends on.
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README before running this test")
        return
    }
    let wrapper = try Go2SimModel.writeWrapper(besideScene: scene)
    let sim = try Go2Simulator(modelXMLPath: wrapper)
    sim.reset(baseHeight: Go2TrainingEnv.spawnHeight, jointPositions: Go2TrainingEnv.defaultPose)

    let adapter = Go2Adapter()
    var runtime = RobotRuntime(
        controller: Go2PolicyController(weights: weights),
        encoder: ObservationEncoder(defaultPose: Go2TrainingEnv.defaultPose, jointCount: Go2Adapter.jointCount),
        decoder: ActionDecoder(
            defaultPose: Go2TrainingEnv.defaultPose, scale: Go2TrainingEnv.actionScale, kp: 20, kd: 0.5),
        commandedVelocity: (0, 0, 0)
    )

    for tick in 0..<4 {
        let (trainingMean, _) = policyForward(weights, observation: trainingObservation.asArray)
        trainingObservation = env.act(trainingMean)

        let robotObservation = adapter.observation(
            from: sim.lowState(), stamp: RobotTime(seconds: sim.time))
        let command = runtime.tick(observation: robotObservation)
        let lowCmd = adapter.lowCmd(from: command)
        for _ in 0..<Go2Simulator.controlDecimation {
            sim.applyLowCmd(lowCmd)
            sim.step()
        }

        // Recover the runtime controller's mean from the decoded command:
        // position = defaultPose[i] + actionScale[i] * mean[i].
        for i in 0..<actionDimensions {
            let decodedAction = Float(command.joints[i].position - Go2TrainingEnv.defaultPose[i])
            let runtimeMean = decodedAction / Float(Go2TrainingEnv.actionScale[i])
            #expect(
                abs(runtimeMean - trainingMean[i]) < 1e-4,
                "tick \(tick) joint \(i): runtime mean \(runtimeMean) != training mean \(trainingMean[i])")
        }
    }
}
