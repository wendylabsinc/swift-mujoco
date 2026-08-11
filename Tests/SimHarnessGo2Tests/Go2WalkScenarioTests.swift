// Tests/SimHarnessGo2Tests/Go2WalkScenarioTests.swift
import Foundation
import RobotKitSim
import SimHarness
import Testing

@testable import SimHarnessGo2

private func modelPath() throws -> String? {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README")
        return nil
    }
    return try Go2SimModel.writeWrapper(besideScene: scene)
}

@Test func scenarioRunsAnEpisodeAndReturnsAPopulatedTrace() throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let conditions = Conditions.derive(seed: 1, axes: ["walkSteps": 30], bounds: .none)

    let trace = try scenario.run(conditions: conditions)

    #expect(!trace.ticks.isEmpty)
    #expect(trace.conditions.seed == 1)
}

/// Jitter has to actually reach the simulator. If it is dropped, every
/// seed produces an identical episode and the fall rate is meaningless.
@Test func differentSeedsProduceDifferentTrajectories() throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let axes = ["walkSteps": 40.0]

    let first = try scenario.run(
        conditions: Conditions.derive(seed: 1, axes: axes, bounds: .default))
    let second = try scenario.run(
        conditions: Conditions.derive(seed: 2, axes: axes, bounds: .default))

    let firstX = first.endBasePosition?.x ?? 0
    let secondX = second.endBasePosition?.x ?? 0
    #expect(firstX != secondX)
}

@Test func noJitterReproducesTheSameTrajectory() throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let axes = ["walkSteps": 40.0]

    let first = try scenario.run(conditions: Conditions.derive(seed: 1, axes: axes, bounds: .none))
    let second = try scenario.run(conditions: Conditions.derive(seed: 2, axes: axes, bounds: .none))

    #expect(first.endBasePosition?.x == second.endBasePosition?.x)
}
