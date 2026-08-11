// Tests/SimHarnessTests/ScenarioDeclarationOverridingTests.swift
import Testing

@testable import SimHarness

private struct StubScenario: SimScenario {
    let name = "stub"
    func run(conditions: Conditions) throws -> Trace {
        Trace(ticks: [], conditions: conditions, terminatedEarly: false)
    }
}

private func declaration(
    axes: [String: AxisRange], seeds: ClosedRange<UInt64>
) -> ScenarioDeclaration {
    ScenarioDeclaration(
        name: "test", executor: StubScenario(), axes: axes, seeds: seeds,
        jitter: .default, metrics: [.forwardDistance])
}

// Covers the sim CLI's --seeds / --from/--to/--by overrides: the bug this
// was written to catch was overriding one silently discarding the other
// (or discarding nothing at all when the flag failed to parse). These
// tests pin `overriding(seeds:axis:)`'s behavior directly, where the
// executable itself has no test target to catch a regression.

@Test func overridingSeedsAloneLeavesAxesUntouched() {
    let base = declaration(axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...5)
    let overridden = base.overriding(seeds: 20...22)
    #expect(overridden.seeds == 20...22)
    #expect(overridden.axes == base.axes)
}

@Test func overridingAnAxisAloneLeavesSeedsUntouched() {
    let base = declaration(axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...5)
    let overridden = base.overriding(axis: (name: "walkSteps", range: .range(50...60, by: 10)))
    #expect(overridden.seeds == base.seeds)
    #expect(overridden.axes["walkSteps"] == .range(50...60, by: 10))
}

@Test func overridingBothSeedsAndAnAxisAppliesBoth() {
    let base = declaration(axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...5)
    let overridden = base.overriding(
        seeds: 100...101, axis: (name: "walkSteps", range: .values([110, 112])))
    #expect(overridden.seeds == 100...101)
    #expect(overridden.axes["walkSteps"] == .values([110, 112]))
    #expect(overridden.expand().count == 4)  // 2 values x 2 seeds
}

@Test func overridingNeitherReturnsAnEquivalentDeclaration() {
    let base = declaration(axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...5)
    let overridden = base.overriding()
    #expect(overridden.seeds == base.seeds)
    #expect(overridden.axes == base.axes)
}

/// A name absent from `axes` is added rather than rejected: `axes` is
/// already a `[String: AxisRange]`, so "set the value for this key" is
/// the dictionary's own semantics, and it keeps `overriding` simple and
/// non-throwing. Every caller in this codebase (the `sim` CLI) passes a
/// fixed, known axis name, so this only matters for a genuinely new axis
/// -- which crosses into the sweep like any other axis.
@Test func overridingAnUnknownAxisNameAddsItRatherThanRejectingIt() {
    let base = declaration(axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...1)
    let overridden = base.overriding(axis: (name: "friction", range: .values([1, 2])))
    #expect(overridden.axes["walkSteps"] == base.axes["walkSteps"])
    #expect(overridden.axes["friction"] == .values([1, 2]))
    #expect(overridden.expand().count == 8)  // 4 walkSteps values x 2 friction values x 1 seed
}
