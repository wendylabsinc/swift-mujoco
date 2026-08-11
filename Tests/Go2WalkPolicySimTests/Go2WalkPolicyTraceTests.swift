// Tests/Go2WalkPolicySimTests/Go2WalkPolicyTraceTests.swift
import Foundation
import RobotKitSim
import SimHarness
import Testing

@testable import Go2WalkPolicySim

@Test func episodeRecordsOneTickPerControlStep() throws {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = runner.runEpisode(maxSteps: 50)

    #expect(result.trace.ticks.count == 50)
    #expect(result.trace.ticks[0].jointPositions.count == 12)
    #expect(result.trace.ticks[0].footContacts.count == 4)
    // The trace must agree with the scalar the existing tests assert on,
    // or metrics computed from it would silently disagree with the suite.
    let traced = (result.trace.endBasePosition?.x ?? 0) - (result.trace.startBasePosition?.x ?? 0)
    #expect(abs(traced - result.forwardDisplacementMeters) < 1e-9)
}
