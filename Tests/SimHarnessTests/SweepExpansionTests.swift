// Tests/SimHarnessTests/SweepExpansionTests.swift
import Testing

@testable import SimHarness

private struct StubScenario: SimScenario {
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

@Test func rangeAxisExpandsInclusiveOfItsUpperBound() {
    #expect(AxisRange.range(108...114, by: 2).values == [108, 110, 112, 114])
}

@Test func rangeAxisThatDoesNotDivideEvenlyStopsBeforeOvershooting() {
    #expect(AxisRange.range(108...115, by: 2).values == [108, 110, 112, 114])
}

@Test func explicitValuesAxisIsUsedAsGiven() {
    #expect(AxisRange.values([1, 5, 20]).values == [1, 5, 20])
}

/// Accumulating the step by repeated `+=` drifts: `0.1 + 0.1 + ... `
/// (ten times) lands on 0.9999999999999999, one step short of the
/// declared upper bound of 1.0, and that drifted value would then key a
/// baseline in `Conditions.axes`. Computing each value directly from
/// `lowerBound + i * step` does not have this failure mode.
@Test func fractionalStepReachesItsUpperBoundExactly() {
    let values = AxisRange.range(0...1, by: 0.1).values
    #expect(values.count == 11)
    #expect(values.last == 1.0)
}

@Test func expansionIsTheProductOfAxisValuesAndSeeds() {
    let expanded = declaration(
        axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...10
    ).expand()
    #expect(expanded.count == 40)  // 4 budgets x 10 seeds
}

@Test func expansionWithNoAxesIsOneEpisodePerSeed() {
    #expect(declaration(axes: [:], seeds: 1...5).expand().count == 5)
}

@Test func expandedConditionsCarryTheirAxisValue() {
    let expanded = declaration(
        axes: ["walkSteps": .values([110])], seeds: 1...3
    ).expand()
    #expect(expanded.allSatisfy { $0.axes["walkSteps"] == 110 })
    #expect(Set(expanded.map(\.seed)) == Set([1, 2, 3]))
}

/// Two axes multiply. Sub-project 3 sweeps friction alongside a budget,
/// so this cannot be special-cased to one axis.
@Test func twoAxesProduceTheirCartesianProduct() {
    let expanded = declaration(
        axes: ["a": .values([1, 2]), "b": .values([10, 20, 30])], seeds: 1...1
    ).expand()
    #expect(expanded.count == 6)
}

/// Expansion must be deterministic in order as well as content, or a
/// sweep's Nth episode means something different between runs.
@Test func expansionOrderIsStableAcrossCalls() {
    let declared = declaration(
        axes: ["a": .values([1, 2]), "b": .values([10, 20])], seeds: 1...2)
    #expect(declared.expand() == declared.expand())
}

/// Pins the actual order, not merely that two calls agree. Swift's
/// Dictionary iteration order is stable within a process, so a
/// same-process A/B comparison passes with or without the sort in
/// `expand()` -- only an explicit expected sequence catches its removal.
@Test func expansionOrdersAxesAlphabeticallyByName() {
    let expanded = declaration(
        axes: ["b": .values([10, 20]), "a": .values([1, 2])], seeds: 1...1
    ).expand()

    #expect(expanded.count == 4)
    #expect(expanded.map { $0.axes["a"] } == [1, 1, 2, 2])
    #expect(expanded.map { $0.axes["b"] } == [10, 20, 10, 20])
}
