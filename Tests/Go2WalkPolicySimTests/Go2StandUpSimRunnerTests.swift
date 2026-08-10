// Tests/Go2WalkPolicySimTests/Go2StandUpSimRunnerTests.swift
import Foundation
import RobotKitSim
import Testing

@testable import Go2WalkPolicySim

@Test func standUpSequenceEndsStandingWithoutFalling() throws {
    // Mirrors go2-policy-demo's own model-path resolution
    // (Sources/go2-policy-demo/main.swift:54-71) exactly -- same
    // convention Go2WalkPolicySimRunnerTests already uses.
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        // Same convention as Go2WalkPolicySimRunnerTests.swift's identical
        // Menagerie-dependent test: record a visible failure rather than
        // silently reporting a pass with zero assertions executed.
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README before running this test")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)

    let runner = try Go2StandUpSimRunner(modelXMLPath: modelXMLPath)
    let result = runner.run()

    #expect(!result.fell, "robot fell during the stand-up sequence")
    #expect(result.endedStanding, "robot did not end up standing")
}
