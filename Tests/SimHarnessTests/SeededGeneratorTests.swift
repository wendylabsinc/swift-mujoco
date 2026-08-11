import Testing

@testable import SimHarness

@Test func sameSeedProducesTheSameSequence() {
    var a = SeededGenerator(seed: 42)
    var b = SeededGenerator(seed: 42)
    for _ in 0..<10 {
        #expect(a.next() == b.next())
    }
}

@Test func differentSeedsProduceDifferentSequences() {
    var a = SeededGenerator(seed: 1)
    var b = SeededGenerator(seed: 2)
    let aValues = (0..<10).map { _ in a.next() }
    let bValues = (0..<10).map { _ in b.next() }
    #expect(aValues != bValues)
}

/// A seed of 0 must not degenerate into a constant stream -- SplitMix64's
/// increment is what prevents that, and getting it wrong silently makes
/// seed 0 useless.
@Test func seedZeroStillProducesAVaryingSequence() {
    var generator = SeededGenerator(seed: 0)
    let values = Set((0..<10).map { _ in generator.next() })
    #expect(values.count == 10)
}

@Test func symmetricJitterStaysWithinItsMagnitude() {
    var generator = SeededGenerator(seed: 7)
    for _ in 0..<100 {
        let value = generator.symmetricJitter(magnitude: 0.05)
        #expect(value >= -0.05)
        #expect(value <= 0.05)
    }
}

@Test func symmetricJitterOfZeroMagnitudeIsAlwaysZero() {
    var generator = SeededGenerator(seed: 7)
    for _ in 0..<10 {
        #expect(generator.symmetricJitter(magnitude: 0) == 0)
    }
}
