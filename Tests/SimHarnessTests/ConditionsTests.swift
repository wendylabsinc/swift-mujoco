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
    // Asserted per field, not OR'd together: an OR passes as long as ANY
    // one field differs, so a bug that hard-codes (or otherwise fails to
    // vary) one or two of the three fields across seeds would still pass.
    #expect(first.jointPoseJitter != second.jointPoseJitter)
    #expect(first.baseHeightJitter != second.baseHeightJitter)
    #expect(first.yawJitter != second.yawJitter)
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

@Test func jointPoseOffsetsHasTwelveEntries() {
    let conditions = Conditions.derive(seed: 1, axes: [:], bounds: .default)
    #expect(conditions.jointPoseOffsets.count == 12)
}

@Test func jointPoseOffsetsStayWithinTheDeclaredBound() {
    let bounds = JitterBounds(jointPose: 0.05, baseHeight: 0.02, yaw: 0.10)
    for seed in UInt64(0)..<50 {
        let conditions = Conditions.derive(seed: seed, axes: [:], bounds: bounds)
        for offset in conditions.jointPoseOffsets {
            #expect(abs(offset) <= 0.05)
        }
    }
}

@Test func noneBoundsGiveTwelveZeroOffsets() {
    let conditions = Conditions.derive(seed: 12345, axes: [:], bounds: .none)
    #expect(conditions.jointPoseOffsets == [Double](repeating: 0, count: 12))
}

@Test func theSameSeedReproducesIdenticalOffsets() {
    let first = Conditions.derive(seed: 42, axes: [:], bounds: .default)
    let second = Conditions.derive(seed: 42, axes: [:], bounds: .default)
    #expect(first.jointPoseOffsets == second.jointPoseOffsets)
}

/// The finding that motivated `jointPoseOffsets`: a single per-episode
/// amplitude meant every joint moved by the same amount, so asymmetric
/// starts -- the ones most likely to induce a fall -- were never explored.
/// Twelve independent draws must actually vary against each other, and must
/// not be a deterministic function of the other three `Conditions` fields
/// (the bug this replaces: re-seeding a generator from `seed` inside a
/// runner replayed the same stream `derive` already consumed).
@Test func theTwelveOffsetsAreNotAllEqualAndNotDerivedFromTheOtherFields() {
    let conditions = Conditions.derive(seed: 1, axes: [:], bounds: .default)
    let offsets = conditions.jointPoseOffsets
    #expect(Set(offsets).count > 1)

    // If a runner re-seeded a generator from `conditions.seed` and drew
    // three values before consuming the "joint offsets", it would
    // reproduce exactly `jointPoseJitter`, `baseHeightJitter`,
    // `yawJitter` as the first three offsets. None of the twelve real
    // offsets may equal any of those three fields.
    let derivable: Set<Double> = [
        conditions.jointPoseJitter, conditions.baseHeightJitter, conditions.yawJitter,
    ]
    for offset in offsets {
        #expect(!derivable.contains(offset))
    }
}
