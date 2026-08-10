// Tests/Go2WalkPolicySimTests/Go2WalkPolicySimRunnerTests.swift
import Foundation
import Go2WalkPolicy
import RobotKitSim
import Testing

@testable import Go2WalkPolicySim

@Test func portedPolicyWalksForwardAtLeastOneMeterWithoutFalling() throws {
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
    let result = runner.runEpisode(maxSteps: 500)

    #expect(!result.fell, "robot fell before completing the episode (after \(result.stepsRun) steps)")
    #expect(
        result.forwardDisplacementMeters >= 1.0,
        "only travelled \(result.forwardDisplacementMeters)m forward, wanted >= 1.0m")
}

@Test func nonZeroYawVelocityCurvesTheTrajectory() throws {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README before running this test")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)

    // Two fresh runners, not one runner run twice: reset() alone is not
    // proven equivalent to a freshly constructed simulator, and this test
    // should not depend on that.
    let straight = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
    let turning = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    // 200 steps (4s of sim time at 50Hz) -- short enough to run quickly,
    // long enough for a sustained yaw command to visibly curve the path.
    _ = straight.runEpisode(maxSteps: 200)
    _ = turning.runEpisode(
        maxSteps: 200,
        velocity: Go2WalkPolicyVelocityCommand(forwardVelocity: 1.0, yawVelocity: 0.8))

    // Go2WalkPolicySimResult only reports forward (x) displacement; lateral
    // curving shows up in y, which needs the simulator's own accessor.
    // Both runners started at the same origin (Go2Simulator's own reset
    // pose), so comparing final y positions directly is valid.
    let straightY = abs(straight.simulatorForTesting.baseHorizontalPosition.y)
    let turningY = abs(turning.simulatorForTesting.baseHorizontalPosition.y)

    #expect(
        turningY > straightY + 0.05,
        "yaw command did not measurably curve the path: straight |y|=\(straightY), turning |y|=\(turningY)"
    )
}
