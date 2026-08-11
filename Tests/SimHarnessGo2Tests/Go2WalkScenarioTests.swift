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

@Test func scenarioRunsAnEpisodeAndReturnsAPopulatedTrace() async throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let conditions = Conditions.derive(seed: 1, axes: ["walkSteps": 30], bounds: .none)

    let trace = try await scenario.run(conditions: conditions)

    #expect(!trace.ticks.isEmpty)
    #expect(trace.conditions.seed == 1)
}

/// Jitter has to actually reach the simulator. If it is dropped, every
/// seed produces an identical episode and the fall rate is meaningless.
@Test func differentSeedsProduceDifferentTrajectories() async throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let axes = ["walkSteps": 40.0]

    let first = try await scenario.run(
        conditions: Conditions.derive(seed: 1, axes: axes, bounds: .default))
    let second = try await scenario.run(
        conditions: Conditions.derive(seed: 2, axes: axes, bounds: .default))

    let firstX = first.endBasePosition?[0] ?? 0
    let secondX = second.endBasePosition?[0] ?? 0
    #expect(firstX != secondX)
}

@Test func noJitterReproducesTheSameTrajectory() async throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let axes = ["walkSteps": 40.0]

    let first = try await scenario.run(
        conditions: Conditions.derive(seed: 1, axes: axes, bounds: .none))
    let second = try await scenario.run(
        conditions: Conditions.derive(seed: 2, axes: axes, bounds: .none))

    #expect(first.endBasePosition?[0] == second.endBasePosition?[0])
}

/// `Conditions.yawJitter` reaching `Go2Simulator.reset`'s `yaw:` parameter
/// (via `Go2WalkPolicySimRunner`) is the simulator surface this closes:
/// previously the value was drawn and reported but never applied. Checked
/// at tick 0 -- captured at reset, before any physics step -- against the
/// exact quaternion a pure yaw rotation produces, not merely "differs from
/// identity".
@Test func yawJitterRotatesTheRecordedBaseOrientationAtTickZero() async throws {
    guard let path = try modelPath() else { return }
    // maxStepsWithoutWalkBudget: 1 keeps the episode to its minimum
    // length -- only tick 0 is being checked here.
    let scenario = Go2WalkScenario(modelXMLPath: path, maxStepsWithoutWalkBudget: 1)
    let conditions = Conditions(
        seed: 1, axes: [:], jointPoseJitter: 0, baseHeightJitter: 0,
        yawJitter: .pi / 2, jointPoseOffsets: [Double](repeating: 0, count: 12))

    let trace = try await scenario.run(conditions: conditions)

    let orientation = trace.ticks[0].orientation
    // A pure yaw of pi/2 about +z, in (w, x, y, z) order: w = cos(pi/4),
    // z = sin(pi/4), x = y = 0.
    #expect(abs(orientation[0] - cos(Double.pi / 4)) < 1e-6)
    #expect(abs(orientation[1]) < 1e-6)
    #expect(abs(orientation[2]) < 1e-6)
    #expect(abs(orientation[3] - sin(Double.pi / 4)) < 1e-6)
}
