// Tests/Go2WalkPolicySimTests/Go2WalkPolicySimRunnerTests.swift
import Foundation
import RobotKitSim
import Testing

@testable import Go2WalkPolicySim

@Test func portedPolicyWalksForwardAtLeastOneMeterWithoutFalling() async throws {
    // Mirrors go2-policy-demo's own model-path resolution
    // (Sources/go2-policy-demo/main.swift:54-71) exactly.
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        // Same convention as Go2PolicyControllerTests.swift's
        // Menagerie-dependent test: record a visible failure rather than
        // silently reporting a pass with zero assertions executed.
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README before running this test")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)

    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    // 50 Hz control rate, 10 seconds -- generous for 1.5 m/s forward
    // command to cover 1m (needs well under 1 second at full speed; this
    // budget absorbs the policy's own ramp-up and imperfect tracking).
    let result = await runner.runEpisode(maxSteps: 500)

    #expect(!result.fell, "robot fell before completing the episode (after \(result.stepsRun) steps)")
    #expect(
        result.forwardDisplacementMeters >= 1.0,
        "only travelled \(result.forwardDisplacementMeters)m forward, wanted >= 1.0m")
}
