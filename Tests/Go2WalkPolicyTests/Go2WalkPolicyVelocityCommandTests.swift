import Testing

@testable import Go2WalkPolicy

@Test func trotForwardMatchesTheOriginalHardcodedValues() {
    // Go2WalkPolicyGaitCommand.raw[0...2] before this change was
    // [1.5, 0.0, 0.0] -- this is the literal cross-check that the new
    // default reproduces it, not an assertion taken on faith.
    #expect(Go2WalkPolicyVelocityCommand.trotForward.forwardVelocity == 1.5)
    #expect(Go2WalkPolicyVelocityCommand.trotForward.lateralVelocity == 0.0)
    #expect(Go2WalkPolicyVelocityCommand.trotForward.yawVelocity == 0.0)
}
