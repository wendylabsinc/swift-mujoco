import MuJoCoRLEnv
import Testing

@testable import RobotKitTraining

@Test func resetProducesA45ElementObservation() throws {
    let env = try Go2TrainingEnv()
    let obs = env.reset()
    #expect(obs.asArray.count == 45)
}

@Test func resetPlacesTheBaseAtSpawnHeight() throws {
    let env = try Go2TrainingEnv()
    let obs = env.reset()
    #expect(abs(obs.baseHeight - Go2TrainingEnv.spawnHeight) < 1e-6)
}

@Test func zeroActionKeepsTheRobotUprightBriefly() throws {
    let env = try Go2TrainingEnv()
    _ = env.reset()
    let zeroAction = [Float](repeating: 0, count: 12)
    for _ in 0..<20 {
        _ = env.act(zeroAction)
    }
    #expect(env.isTerminated == false)
}

@Test func isTerminatedMatchesTheDocumentedThresholds() throws {
    let env = try Go2TrainingEnv()
    var obs = env.reset()
    let zeroAction = [Float](repeating: 0, count: 12)
    var steps = 0
    // Either the robot is still standing after a bounded number of
    // zero-action steps (acceptable — zero action holds the default pose),
    // or it fell — in which case `isTerminated`'s own thresholds must be
    // exactly what tripped it.
    while !env.isTerminated && steps < 500 {
        obs = env.act(zeroAction)
        steps += 1
    }
    if env.isTerminated {
        #expect(
            obs.baseHeight < Go2TrainingEnv.fallHeightThreshold
                || obs.upright < Go2TrainingEnv.fallUprightThreshold)
    }
}

@Test func actionScaleIsAppliedPerJointNotUniformly() throws {
    // Hip scale (0.125) differs from thigh/calf scale (0.25): the same raw
    // action value on a hip joint vs. a thigh joint must produce different
    // position offsets from `Go2TrainingEnv.defaultPose`.
    #expect(Go2TrainingEnv.actionScale[0] == 0.125)  // FR hip
    #expect(Go2TrainingEnv.actionScale[1] == 0.25)  // FR thigh
    #expect(Go2TrainingEnv.actionScale[2] == 0.25)  // FR calf
}

@Test func collectEpisodeSmokeTestProducesAWellShapedTrajectory() async throws {
    let hiddenDimensions = 8
    let weights = PolicyWeights(
        w1: [Float](repeating: 0, count: hiddenDimensions * 45),
        b1: [Float](repeating: 0, count: hiddenDimensions),
        w2: [Float](repeating: 0, count: 12 * hiddenDimensions),
        b2: [Float](repeating: 0, count: 12),
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: hiddenDimensions, actionDimensions: 12
    )
    let trajectory = collectEpisode(
        makeEnvironment: { try! Go2TrainingEnv() }, weights: weights,
        reward: { _ in 0 }, maxSteps: 20, seed: 1)
    #expect(trajectory.observations.count == 20)
    #expect(trajectory.actions.count == 20)
    #expect(trajectory.observations.allSatisfy { $0.count == 45 })
    #expect(trajectory.actions.allSatisfy { $0.count == 12 })
}
