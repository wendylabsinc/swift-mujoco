import Testing

@testable import RobotKitTraining

@Test func asArrayHasFortyFiveValues() {
    let raw = [Float](repeating: 0, count: 45)
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0),
        baseAngularVelocity: (0, 0, 0), commandedVelocity: (0, 0, 0))
    #expect(obs.asArray.count == 45)
}

@Test func angularVelocitySegmentIsScaledByAQuarter() {
    var raw = [Float](repeating: 0, count: 45)
    raw[0] = 4.0
    raw[1] = -4.0
    raw[2] = 8.0
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0),
        baseAngularVelocity: (0, 0, 0), commandedVelocity: (0, 0, 0))
    #expect(obs.asArray[0] == 1.0)
    #expect(obs.asArray[1] == -1.0)
    #expect(obs.asArray[2] == 2.0)
}

@Test func jointVelocitySegmentIsScaledByOneTwentieth() {
    var raw = [Float](repeating: 0, count: 45)
    for i in 21..<33 { raw[i] = 2.0 }
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0),
        baseAngularVelocity: (0, 0, 0), commandedVelocity: (0, 0, 0))
    for i in 21..<33 {
        #expect(abs(obs.asArray[i] - 0.1) < 1e-6)
    }
}

@Test func remainingSegmentsPassThroughUnscaled() {
    var raw = [Float](repeating: 0, count: 45)
    for i in 3..<21 { raw[i] = 7.0 }
    for i in 33..<45 { raw[i] = 7.0 }
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0),
        baseAngularVelocity: (0, 0, 0), commandedVelocity: (0, 0, 0))
    for i in 3..<21 {
        #expect(obs.asArray[i] == 7.0)
    }
    for i in 33..<45 {
        #expect(obs.asArray[i] == 7.0)
    }
}

@Test func rewardRelevantFieldsAreStoredVerbatim() {
    let raw = [Float](repeating: 0, count: 45)
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.27, upright: 0.83, baseLinearVelocity: (1.1, -2.2, 3.3),
        baseAngularVelocity: (4.4, -5.5, 6.6), commandedVelocity: (0.5, -0.1, 0.2))
    #expect(obs.baseHeight == 0.27)
    #expect(obs.upright == 0.83)
    #expect(obs.baseLinearVelocity.0 == 1.1)
    #expect(obs.baseLinearVelocity.1 == -2.2)
    #expect(obs.baseLinearVelocity.2 == 3.3)
    #expect(obs.baseAngularVelocity.0 == 4.4)
    #expect(obs.baseAngularVelocity.1 == -5.5)
    #expect(obs.baseAngularVelocity.2 == 6.6)
    #expect(obs.commandedVelocity.0 == 0.5)
    #expect(obs.commandedVelocity.1 == -0.1)
    #expect(obs.commandedVelocity.2 == 0.2)
}
