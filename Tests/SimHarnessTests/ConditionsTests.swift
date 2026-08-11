import Testing

@testable import SimHarness

/// The property the whole harness rests on: a failing episode is
/// reproducible from its seed alone. If derivation is not pure, a red
/// sweep reports a seed that cannot be re-run.
@Test func derivingTwiceFromTheSameSeedGivesIdenticalConditions() {
    let first = Conditions.derive(seed: 99, axes: ["walkSteps": 110], bounds: .default)
    let second = Conditions.derive(seed: 99, axes: ["walkSteps": 110], bounds: .default)
    #expect(first == second)
}

@Test func differentSeedsGiveDifferentJitter() {
    let first = Conditions.derive(seed: 1, axes: [:], bounds: .default)
    let second = Conditions.derive(seed: 2, axes: [:], bounds: .default)
    #expect(
        first.jointPoseJitter != second.jointPoseJitter
            || first.baseHeightJitter != second.baseHeightJitter
            || first.yawJitter != second.yawJitter)
}

@Test func derivedConditionsCarryTheirSeedAndAxes() {
    let conditions = Conditions.derive(seed: 7, axes: ["walkSteps": 110], bounds: .default)
    #expect(conditions.seed == 7)
    #expect(conditions.axes["walkSteps"] == 110)
}

@Test func jitterStaysWithinTheDeclaredBounds() {
    let bounds = JitterBounds(jointPose: 0.05, baseHeight: 0.02, yaw: 0.10)
    for seed in UInt64(0)..<50 {
        let conditions = Conditions.derive(seed: seed, axes: [:], bounds: bounds)
        #expect(abs(conditions.jointPoseJitter) <= 0.05)
        #expect(abs(conditions.baseHeightJitter) <= 0.02)
        #expect(abs(conditions.yawJitter) <= 0.10)
    }
}

/// `.none` is what the walk-only sweep uses to reproduce the original
/// deterministic measurements exactly.
@Test func noneBoundsProduceNoJitter() {
    let conditions = Conditions.derive(seed: 12345, axes: [:], bounds: .none)
    #expect(conditions.jointPoseJitter == 0)
    #expect(conditions.baseHeightJitter == 0)
    #expect(conditions.yawJitter == 0)
}
