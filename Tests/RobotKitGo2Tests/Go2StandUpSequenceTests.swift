import Testing

@testable import RobotKitGo2

/// A plausible "hung up on a stand, legs hanging limp" starting pose --
/// deliberately far from `targetPos1` on every joint so a broken (or
/// missing) phase-1 interpolation can't look correct by accident.
private let hangingStartPose: [Double] = [
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
    0.0, 0.0, 0.0,
]
private let targetPos1 = [0.0, 1.36, -2.65, 0.0, 1.36, -2.65, -0.2, 1.36, -2.65, 0.2, 1.36, -2.65]
private let targetPos2 = [0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3]

@Test func totalDurationIsFourSeconds() {
    // 1.0s (phase 1) + 1.0s (phase 2) + 2.0s (phase 3 hold) -- the real
    // durations of go2_stand_example.cpp's 500/500/1000 iteration counts at
    // its 2ms LowCmdWrite period.
    #expect(Go2StandUpSequence(startPose: hangingStartPose).totalDuration == 4.0)
}

@Test func gainsAreConstantThroughoutNotRamped() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    for t in stride(from: 0.0, through: sequence.totalDuration, by: 0.25) {
        let (_, kp, kd) = sequence.command(elapsed: t)
        #expect(kp == 60.0)
        #expect(kd == 5.0)
    }
}

@Test func atElapsedZeroCommandsExactlyTheMeasuredStartPose() {
    let startPose = [0.1, 1.2, -2.7, -0.1, 1.25, -2.6, 0.05, 1.1, -2.5, -0.05, 1.15, -2.55]
    let sequence = Go2StandUpSequence(startPose: startPose)
    let (positions, _, _) = sequence.command(elapsed: 0)
    #expect(positions == startPose)
}

@Test func phaseOneInterpolatesFromTheMeasuredStartPoseTowardTargetPos1() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    // Halfway through phase 1: every joint should be the exact midpoint of
    // startPose and targetPos1 -- not either endpoint. This is the behavior
    // that was missing before (the sequence used to command targetPos1
    // outright for all of phase 1, an unramped full-gain position step).
    let (positions, _, _) = sequence.command(elapsed: 0.5)
    #expect(positions != hangingStartPose)
    #expect(positions != targetPos1)
    for index in 0..<12 {
        let expected = hangingStartPose[index] + (targetPos1[index] - hangingStartPose[index]) * 0.5
        #expect(abs(positions[index] - expected) < 1e-9)
    }

    // And a second, non-symmetric point, so a "return the average of the
    // endpoints" bug wouldn't pass either.
    let (quarter, _, _) = sequence.command(elapsed: 0.25)
    for index in 0..<12 {
        let expected = hangingStartPose[index] + (targetPos1[index] - hangingStartPose[index]) * 0.25
        #expect(abs(quarter[index] - expected) < 1e-9)
    }
}

@Test func atPhaseOneEndCommandsExactlyTargetPos1() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    let (positions, _, _) = sequence.command(elapsed: 1.0)
    #expect(positions == targetPos1)
}

@Test func atPhaseTwoEndCommandsExactlyTargetPos2() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    let (positions, _, _) = sequence.command(elapsed: 2.0)
    #expect(positions == targetPos2)
}

@Test func afterPhaseTwoHoldsTargetPos2ThroughTheEnd() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    let (atThreeSeconds, _, _) = sequence.command(elapsed: 3.0)
    let (atEnd, _, _) = sequence.command(elapsed: sequence.totalDuration)
    let (pastEnd, _, _) = sequence.command(elapsed: sequence.totalDuration + 10)
    #expect(atThreeSeconds == targetPos2)
    #expect(atEnd == atThreeSeconds)
    #expect(pastEnd == atThreeSeconds)
}

@Test func interpolatesLinearlyBetweenPhases() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    // Halfway through phase 2 (targetPos1 -> targetPos2), elapsed = 1.5.
    let (positions, _, _) = sequence.command(elapsed: 1.5)
    // Index 1 (first leg's thigh): targetPos1=1.36, targetPos2=0.67 -> midpoint ~1.015
    #expect(abs(positions[1] - 1.015) < 1e-9)
}

@Test func negativeElapsedIsClampedToTheStartPose() {
    let sequence = Go2StandUpSequence(startPose: hangingStartPose)
    let (positions, _, _) = sequence.command(elapsed: -5)
    #expect(positions == hangingStartPose)
}
