import MuJoCoRLEnv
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

@Test func actAppliesThePerJointActionScale() {
    // Zero weights except a bias on action 0 (hip, Go2TrainingEnv.actionScale
    // 0.125) and action 1 (thigh, scale 0.25) — with w1=w2=0, policyForward's
    // hidden layer is exactly 0 regardless of the observation, so mean == b2
    // exactly, isolating the per-joint action-scale multiply this test checks.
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
    #expect(abs(action[0] - 0.5) < 1e-6)  // 4.0 * 0.125 (hip)
    #expect(abs(action[1] - 1.0) < 1e-6)  // 4.0 * 0.25 (thigh)
}
