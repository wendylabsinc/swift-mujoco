// Tests/Go2WalkPolicySimTests/Go2WalkPolicyTraceTests.swift
import Foundation
import RobotKitSim
import SimHarness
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

@Test func episodeTraceRecordsMaxStepsPlusOneStateBoundaries() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let maxSteps = 50
    let result = await runner.runEpisode(maxSteps: maxSteps)

    // N executed control steps produce N+1 recorded state boundaries --
    // state_0 straight out of reset, through state_N after the last
    // physics step -- not N. A trace with only N ticks cannot pin both
    // `startBasePosition` and `endBasePosition` to the instants the
    // scalars below were measured at; see the exactness assertion beneath.
    #expect(result.trace.ticks.count == maxSteps + 1)
    #expect(result.trace.ticks[0].jointPositions.count == 12)
    #expect(result.trace.ticks[0].footContacts.count == 4)
    // The trace must agree with the scalar the existing tests assert on,
    // or metrics computed from it would silently disagree with the suite.
    let traced = (result.trace.endBasePosition?[0] ?? 0) - (result.trace.startBasePosition?[0] ?? 0)
    #expect(abs(traced - result.forwardDisplacementMeters) < 1e-9)
}

/// `footContacts` thresholds away magnitude; a metric like peak impact
/// force or left/right load asymmetry needs the raw per-leg signal
/// instead. This is the test that would catch `footForces` silently going
/// unrecorded (all zero) or collapsing to a single repeated value.
@Test func walkingEpisodeRecordsNonTrivialFootForces() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = await runner.runEpisode(maxSteps: 60)

    let allForces = result.trace.ticks.flatMap { $0.footForces }
    #expect(allForces.contains { $0 > 0 }, "expected at least one nonzero foot-force reading")
    #expect(Set(allForces).count > 1, "expected foot forces to vary, not read as one repeated value")
}

/// `maxSteps: 0` never enters the control loop, so `appendTerminalTick`
/// fires with `lastCommandedPositions` still nil -- the only path that
/// exercises the `commandedKp == 0 && commandedKd == 0` "no command was
/// ever applied" sentinel documented on `Trace.Tick`. Every other test in
/// this file runs at least one control step first.
@Test func zeroStepEpisodeRecordsTheNoCommandSentinel() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = await runner.runEpisode(maxSteps: 0)

    #expect(result.trace.ticks.count == 1)
    #expect(result.trace.ticks[0].commandedKp == 0)
    #expect(result.trace.ticks[0].commandedKd == 0)
}

/// The walk-to-lie-down handover is where trace/scalar agreement
/// previously broke silently (a 1.95mm displacement and 2.35mm final-height
/// disagreement, via the normal end-of-loop return -- this episode never
/// reaches the lie-down-complete early return, see
/// `traceAgreesWithScalarsWhenTheLieDownCompletesEarly` for that path).
@Test func traceAgreesWithScalarsAcrossAWalkToLieDownHandover() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = await runner.runEpisode(maxSteps: 350, walkSteps: 110)

    let tracedDisplacement =
        (result.trace.endBasePosition?[0] ?? 0) - (result.trace.startBasePosition?[0] ?? 0)
    #expect(abs(tracedDisplacement - result.forwardDisplacementMeters) < 1e-9)
    #expect(abs((result.trace.endBasePosition?[2] ?? 0) - result.finalBaseHeightMeters) < 1e-9)
}

/// `maxSteps: 350, walkSteps: 110` (above) never actually reaches the
/// lie-down-complete early return -- the fold starts around step 186 and
/// needs ~175 more steps, so that episode ends via the normal end-of-loop
/// return with `stepsRun == 350`. This gives the fold enough headroom to
/// finish and exercises the OTHER early return, whose terminal tick is
/// built from different values (`state`/`gravity` already in hand at the
/// top of the loop, not a fresh `lowState()` read).
@Test func traceAgreesWithScalarsWhenTheLieDownCompletesEarly() async throws {
    guard let modelXMLPath = try resolvedModelPath() else { return }
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = await runner.runEpisode(maxSteps: 400, walkSteps: 110)

    #expect(result.stepsRun < 400, "expected the lie-down-complete return to fire before the cap")
    #expect(!result.fell)
    let tracedDisplacement =
        (result.trace.endBasePosition?[0] ?? 0) - (result.trace.startBasePosition?[0] ?? 0)
    #expect(abs(tracedDisplacement - result.forwardDisplacementMeters) < 1e-9)
    #expect(abs((result.trace.endBasePosition?[2] ?? 0) - result.finalBaseHeightMeters) < 1e-9)
}
