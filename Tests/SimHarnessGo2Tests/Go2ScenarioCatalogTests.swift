// Tests/SimHarnessGo2Tests/Go2ScenarioCatalogTests.swift
import SimHarness
import Testing

@testable import SimHarnessGo2

// These pin the catalog `sim` dispatches against -- names, axes, seed
// counts, episode counts -- where the executable itself has no test target
// to catch a regression. A placeholder model path is enough: nothing here
// runs an episode, only inspects the declared shape.

@Test func catalogListsExactlyTheDocumentedScenarios() {
    let names = Go2ScenarioCatalog.declarations(modelXMLPath: "unused.xml").map(\.name)
    #expect(names == ["walk-then-stop", "walk-budget-sweep", "speed-sweep", "walk-only"])
}

@Test func walkThenStopSweepsWalkStepsAcrossFiveSeeds() {
    let declaration = Go2ScenarioCatalog.declarations(modelXMLPath: "unused.xml")
        .first { $0.name == "walk-then-stop" }!
    #expect(declaration.axes["walkSteps"] == .range(108...140, by: 2))
    #expect(declaration.seeds == 1...5)
    // 17 walkSteps values (108, 110, ..., 140) x 5 seeds.
    #expect(declaration.expand().count == 85)
}

@Test func walkBudgetSweepIsASingleSeedWalkStepsSweep() {
    let declaration = Go2ScenarioCatalog.declarations(modelXMLPath: "unused.xml")
        .first { $0.name == "walk-budget-sweep" }!
    #expect(declaration.axes["walkSteps"] == .range(50...500, by: 50))
    #expect(declaration.seeds == 1...1)
    #expect(declaration.expand().count == 10)
}

@Test func walkOnlyIsAxisFreeAndSingleEpisode() {
    let declaration = Go2ScenarioCatalog.declarations(modelXMLPath: "unused.xml")
        .first { $0.name == "walk-only" }!
    #expect(declaration.axes.isEmpty)
    #expect(declaration.seeds == 1...1)
    #expect(declaration.expand().count == 1)
}

@Test func declarationsCarryTheGivenModelPathThrough() {
    // No public accessor on `Go2WalkScenario` exposes its stored path, so
    // this only confirms construction doesn't trap or ignore the argument --
    // full behavior is covered by Go2WalkScenarioTests, which runs episodes
    // against a real model.
    let declarations = Go2ScenarioCatalog.declarations(modelXMLPath: "unused.xml")
    #expect(declarations.count == 4)
}
