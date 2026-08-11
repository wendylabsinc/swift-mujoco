// Tests/Go2WalkPolicySimTests/Go2WalkPolicyLieDownSimTests.swift
import Foundation
import RobotKitSim
import Testing

@testable import Go2WalkPolicySim

private func resolvedModelPath() throws -> String? {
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

/// The whole point of ending a bounded walk with a lie-down instead of
/// simply ceasing to publish: the robot has to still be upright and
/// controlled when the commands stop, not toppled by a mid-stride freeze.
///
/// 110 walk steps is 2.20s at the 50Hz control rate -- the measured 1.5m
/// point (reproduce with `swift run -c release sim run --scenario
/// walk-budget-sweep`) -- and the budget after it is generous enough to
/// cover the full 3.5s lie-down.
@Test func walkBudgetEndsWithTheRobotFoldedOnTheGroundAndNotFallen() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = await runner.runEpisode(maxSteps: 350, walkSteps: 110)

    #expect(!result.fell, "robot fell (after \(result.stepsRun) steps)")
    // Deliberately loose. The stop maneuver's own displacement is not
    // repeatable: across walk budgets from 2.16s to 2.80s the net distance
    // after decelerating and folding ranged 0.854m to 1.884m, because how
    // far the robot travels while braking depends on where in the gait
    // cycle the budget expired. Walking distance alone IS repeatable
    // (~0.68 m/s, reproduce with `swift run -c release sim run --scenario
    // walk-only`); the stop is not, and asserting a tight band here would
    // be asserting a precision this open-loop approach does not have.
    #expect(
        result.forwardDisplacementMeters >= 0.8,
        "expected to end up meaningfully ahead of the start, got \(result.forwardDisplacementMeters)m")
    // A standing Go2 carries its base around 0.32m (the spawn height every
    // reset in this repo uses). Folded on the ground is far below that.
    #expect(
        result.finalBaseHeightMeters < 0.20,
        "expected the robot folded on the ground, base height was \(result.finalBaseHeightMeters)m")
}

/// Without a walk budget the runner must behave exactly as before -- the
/// existing forward-walking proof depends on it.
@Test func omittingTheWalkBudgetLeavesTheEpisodeWalkingThroughout() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = await runner.runEpisode(maxSteps: 110)

    #expect(!result.fell)
    // Still walking at the end, so still up around standing height.
    #expect(result.finalBaseHeightMeters > 0.20)
}
