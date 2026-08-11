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

// MARK: - Parameterised cruise velocity

/// The ramp must ease down from whatever the run is actually cruising at.
/// Reading the fixed 1.5 while the run cruises at 0.5 would make the
/// "deceleration" *accelerate* the robot to 1.5 first -- the opposite of
/// what a stop is for, and most dangerous in exactly the calm-walk case
/// the override exists to serve.
@Test func stopRampBeginsAtAnOverriddenCruiseVelocity() {
    let ramp = Go2WalkPolicyStopRamp(cruiseXVelocity: 0.5)
    #expect(ramp.commandedXVelocity(elapsed: 0) == 0.5)
}

@Test func anOverriddenRampStillReachesZeroAndStaysThere() {
    let ramp = Go2WalkPolicyStopRamp(cruiseXVelocity: 0.5)
    #expect(abs(ramp.commandedXVelocity(elapsed: Go2WalkPolicyStopRamp.decelerationDuration)) < 1e-6)
    #expect(abs(ramp.commandedXVelocity(elapsed: ramp.totalDuration)) < 1e-6)
}

@Test func anOverriddenRampDecreasesMonotonically() {
    let ramp = Go2WalkPolicyStopRamp(cruiseXVelocity: 0.5)
    var previous = Float.greatestFiniteMagnitude
    for step in 0...20 {
        let elapsed = Double(step) / 20.0 * Go2WalkPolicyStopRamp.decelerationDuration
        let velocity = ramp.commandedXVelocity(elapsed: elapsed)
        #expect(velocity <= previous)
        previous = velocity
    }
}

/// Standing still: the run cruises at zero, so the deceleration phase has
/// nothing to decelerate and must be a no-op rather than a step change.
@Test func aZeroCruiseRampIsFlatAtZeroThroughout() {
    let ramp = Go2WalkPolicyStopRamp(cruiseXVelocity: 0)
    for elapsed in [0.0, 0.25, 0.5, 1.0, 1.5] {
        #expect(ramp.commandedXVelocity(elapsed: elapsed) == 0)
    }
}

/// The no-argument initialiser must keep meaning what it meant, so every
/// existing caller and the default run are unaffected.
@Test func theDefaultRampStillUsesTheGaitCommandsOwnCruiseVelocity() {
    #expect(
        Go2WalkPolicyStopRamp().commandedXVelocity(elapsed: 0)
            == Go2WalkPolicyGaitCommand.cruiseXVelocity)
}
