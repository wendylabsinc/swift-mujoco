import Testing

@testable import RobotKitGo2

@Test func totalDurationIsTwoSeconds() {
    #expect(Go2StandUpSequence().totalDuration == 2.0)
}

@Test func gainsAreConstantThroughoutNotRamped() {
    let sequence = Go2StandUpSequence()
    for t in stride(from: 0.0, through: sequence.totalDuration, by: 0.25) {
        let (_, kp, kd) = sequence.command(elapsed: t)
        #expect(kp == 60.0)
        #expect(kd == 5.0)
    }
}

@Test func atElapsedZeroCommandsExactlyTargetPos1() {
    let sequence = Go2StandUpSequence()
    let (positions, _, _) = sequence.command(elapsed: 0)
    #expect(positions == [0.0, 1.36, -2.65, 0.0, 1.36, -2.65, -0.2, 1.36, -2.65, 0.2, 1.36, -2.65])
}

@Test func atPhaseOneEndCommandsExactlyTargetPos1() {
    let sequence = Go2StandUpSequence()
    let (positions, _, _) = sequence.command(elapsed: 0.5)
    #expect(positions == [0.0, 1.36, -2.65, 0.0, 1.36, -2.65, -0.2, 1.36, -2.65, 0.2, 1.36, -2.65])
}

@Test func atPhaseTwoEndCommandsExactlyTargetPos2() {
    let sequence = Go2StandUpSequence()
    let (positions, _, _) = sequence.command(elapsed: 1.0)
    for p in positions {
        // targetPos2's four repeated (0.0, 0.67, -1.3) triples -- check the pattern, not one hardcoded array literal twice.
        _ = p
    }
    #expect(positions == [0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3])
}

@Test func afterPhaseTwoHoldsTargetPos2ThroughTheEnd() {
    let sequence = Go2StandUpSequence()
    let (atOnePointFive, _, _) = sequence.command(elapsed: 1.5)
    let (atEnd, _, _) = sequence.command(elapsed: sequence.totalDuration)
    let (pastEnd, _, _) = sequence.command(elapsed: sequence.totalDuration + 10)
    #expect(atOnePointFive == [0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3])
    #expect(atEnd == atOnePointFive)
    #expect(pastEnd == atOnePointFive)
}

@Test func interpolatesLinearlyBetweenPhases() {
    let sequence = Go2StandUpSequence()
    // Halfway through phase 2 (targetPos1 -> targetPos2), elapsed = 0.75.
    let (positions, _, _) = sequence.command(elapsed: 0.75)
    // Index 1 (first leg's thigh): targetPos1=1.36, targetPos2=0.67 -> midpoint ~1.015
    #expect(abs(positions[1] - 1.015) < 1e-9)
}
