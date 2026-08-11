// Tests/RobotKitGo2Tests/Go2LieDownSequenceTests.swift
import Testing

@testable import RobotKitGo2

/// A mid-stride walking pose -- what the policy is actually holding when a
/// walk budget expires, and so what phase 1 has to interpolate away from.
private let walkingPose: [Double] = [
    0.1, 0.7, -1.4,
    -0.1, 1.0, -1.6,
    0.1, 0.8, -1.5,
    -0.1, 0.9, -1.55,
]
private let policyKp = 22.0
private let policyKd = 0.5

/// The handoff must be seamless: at the instant the sequence takes over it
/// has to command exactly what the policy was already commanding, gains
/// included. Anything else is a step input at the moment of takeover --
/// the same class of discontinuity two earlier fixes removed from the
/// stand-up handoff.
@Test func lieDownStartsFromThePolicysOwnPoseAndGains() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    let (positions, kp, kd) = sequence.command(elapsed: 0)

    #expect(positions == walkingPose)
    #expect(kp == policyKp)
    #expect(kd == policyKd)
}

@Test func lieDownReachesTheStandPoseAndStandGainsAfterPhaseOne() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    let (positions, kp, kd) = sequence.command(elapsed: 1.0)

    for (actual, expected) in zip(positions, Go2StandUpSequence.targetPos2) {
        #expect(abs(actual - expected) < 1e-9)
    }
    #expect(abs(kp - Go2StandUpSequence.kp) < 1e-9)
    #expect(abs(kd - Go2StandUpSequence.kd) < 1e-9)
}

/// Gains blend across phase 1 only. A jump partway through the fold would
/// be exactly the discontinuity this design exists to avoid.
@Test func lieDownGainsBlendMonotonicallyThroughPhaseOneThenStayFixed() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)

    var previousKp = policyKp
    var previousKd = policyKd
    for step in 1...10 {
        let (_, kp, kd) = sequence.command(elapsed: Double(step) / 10.0)
        #expect(kp >= previousKp)
        #expect(kd >= previousKd)
        previousKp = kp
        previousKd = kd
    }

    for elapsed in [1.5, 2.0, 2.5, 3.0, 3.5] {
        let (_, kp, kd) = sequence.command(elapsed: elapsed)
        #expect(abs(kp - Go2StandUpSequence.kp) < 1e-9)
        #expect(abs(kd - Go2StandUpSequence.kd) < 1e-9)
    }
}

/// Phase 2 holds the stand so the gait's momentum settles before folding.
@Test func lieDownHoldsTheStandThroughPhaseTwo() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    let (positions, _, _) = sequence.command(elapsed: 1.4)

    for (actual, expected) in zip(positions, Go2StandUpSequence.targetPos2) {
        #expect(abs(actual - expected) < 1e-9)
    }
}

/// The floor pose is the one Unitree's own stand-up passes through on its
/// way up from lying -- this retraces that path downward.
@Test func lieDownEndsFoldedAtTheStandUpSequencesOwnGroundPose() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    let (positions, _, _) = sequence.command(elapsed: sequence.totalDuration)

    for (actual, expected) in zip(positions, Go2StandUpSequence.targetPos1) {
        #expect(abs(actual - expected) < 1e-9)
    }
}

@Test func lieDownFoldsGraduallyRatherThanDroppingStraightToTheFloorPose() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    // Halfway through the fold phase (1.5s hold ends at 1.5, fold runs to 3.0).
    let (positions, _, _) = sequence.command(elapsed: 2.25)

    let calf = positions[2]
    #expect(calf < Go2StandUpSequence.targetPos2[2])  // past the stand...
    #expect(calf > Go2StandUpSequence.targetPos1[2])  // ...but not yet folded
}

/// Overrunning the sequence must keep holding the folded pose, not wrap or
/// drift -- the caller stops publishing shortly after, and whatever is
/// commanded in between is what the robot holds.
@Test func lieDownHoldsTheFoldedPosePastItsEnd() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    let (positions, _, _) = sequence.command(elapsed: sequence.totalDuration + 5.0)

    for (actual, expected) in zip(positions, Go2StandUpSequence.targetPos1) {
        #expect(abs(actual - expected) < 1e-9)
    }
}

@Test func lieDownClampsNegativeElapsedToTheStartPose() {
    let sequence = Go2LieDownSequence(startPose: walkingPose, startKp: policyKp, startKd: policyKd)
    let (positions, kp, kd) = sequence.command(elapsed: -1.0)

    #expect(positions == walkingPose)
    #expect(kp == policyKp)
    #expect(kd == policyKd)
}
