// Tests/Go2WalkPolicyTests/Go2WalkPolicyStopRampTests.swift
import Testing

@testable import Go2WalkPolicy

/// The policy is asked to stop the way it was trained to stop -- by being
/// commanded a lower forward velocity -- rather than having control yanked
/// away from it mid-stride. Measured in sim: folding straight out of a trot
/// toppled the robot in 6 of 17 budgets (35%), because the body keeps
/// moving over its planted feet. Commanding zero velocity first is inside
/// walk-these-ways' training distribution; an abrupt takeover is not.
@Test func stopRampBeginsAtTheCruisingCommand() {
    let ramp = Go2WalkPolicyStopRamp()
    #expect(ramp.commandedXVelocity(elapsed: 0) == Go2WalkPolicyGaitCommand.cruiseXVelocity)
}

@Test func stopRampReachesZeroByTheEndOfTheDecelerationPhase() {
    let ramp = Go2WalkPolicyStopRamp()
    #expect(abs(ramp.commandedXVelocity(elapsed: Go2WalkPolicyStopRamp.decelerationDuration)) < 1e-6)
}

@Test func stopRampDecreasesMonotonically() {
    let ramp = Go2WalkPolicyStopRamp()
    var previous = Float.greatestFiniteMagnitude
    for step in 0...20 {
        let elapsed = Double(step) / 20.0 * Go2WalkPolicyStopRamp.decelerationDuration
        let velocity = ramp.commandedXVelocity(elapsed: elapsed)
        #expect(velocity <= previous)
        previous = velocity
    }
}

/// After decelerating, the policy is held at zero velocity so it can settle
/// into a stationary stand before anything takes over from it.
@Test func stopRampHoldsZeroThroughTheSettlePhase() {
    let ramp = Go2WalkPolicyStopRamp()
    let midSettle = Go2WalkPolicyStopRamp.decelerationDuration
        + Go2WalkPolicyStopRamp.settleDuration / 2
    #expect(abs(ramp.commandedXVelocity(elapsed: midSettle)) < 1e-6)
    #expect(!ramp.isComplete(elapsed: midSettle))
}

@Test func stopRampIsCompleteOnlyAfterBothPhases() {
    let ramp = Go2WalkPolicyStopRamp()
    #expect(!ramp.isComplete(elapsed: 0))
    #expect(!ramp.isComplete(elapsed: Go2WalkPolicyStopRamp.decelerationDuration))
    #expect(ramp.isComplete(elapsed: ramp.totalDuration))
    #expect(ramp.isComplete(elapsed: ramp.totalDuration + 1.0))
}

@Test func stopRampClampsNegativeElapsedToTheCruisingCommand() {
    let ramp = Go2WalkPolicyStopRamp()
    #expect(ramp.commandedXVelocity(elapsed: -1.0) == Go2WalkPolicyGaitCommand.cruiseXVelocity)
}

/// The observation the policy actually sees has to carry the ramped
/// velocity, scaled the same way the fixed command always was -- otherwise
/// the deceleration never reaches the network.
@Test func scaledCommandReflectsTheOverriddenVelocity() {
    let scaled = Go2WalkPolicyGaitCommand.scaled(xVelocity: 0)
    #expect(scaled[0] == 0)
    // Every other entry is untouched.
    for index in 1..<scaled.count {
        #expect(scaled[index] == Go2WalkPolicyGaitCommand.scaled[index])
    }
}

@Test func scaledCommandAppliesTheSameScaleFactorAsTheFixedCommand() {
    let scaled = Go2WalkPolicyGaitCommand.scaled(xVelocity: Go2WalkPolicyGaitCommand.cruiseXVelocity)
    #expect(scaled == Go2WalkPolicyGaitCommand.scaled)
}
