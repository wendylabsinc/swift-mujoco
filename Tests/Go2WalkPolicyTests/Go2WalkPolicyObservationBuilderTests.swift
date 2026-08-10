import Testing

@testable import Go2WalkPolicy

/// Guards against a segment-transposition bug in `buildStep` -- e.g. joint
/// velocities landing where joint-position deltas belong -- which no other
/// test in this target would catch, since every other Task 3 test exercises
/// each piece (gait clock, action postprocessing, ...) in isolation, never
/// the assembled 70-dim vector `buildStep` produces.
///
/// Each input uses a distinguishable, distinct-magnitude sentinel value so a
/// transposed segment reads as an obviously wrong number at its offset,
/// rather than a plausible-looking coincidence.
@Test func buildStepPlacesEverySegmentAtItsDocumentedOffset() {
    let gravity = (100.0, 101.0, 102.0)
    let jointPositions = [Float](repeating: 200, count: 12)
    let jointVelocities = [Float](repeating: 300, count: 12)
    let lastClippedAction = [Float](repeating: 400, count: 12)
    let secondToLastClippedAction = [Float](repeating: 500, count: 12)

    let step = Go2WalkPolicyObservationBuilder.buildStep(
        projectedGravity: gravity, jointPositions: jointPositions, jointVelocities: jointVelocities,
        lastClippedAction: lastClippedAction, secondToLastClippedAction: secondToLastClippedAction,
        elapsedSeconds: 0)

    #expect(step.count == 70)

    // [0, 3): projected gravity, passed through unscaled.
    #expect(step[0] == 100)
    #expect(step[1] == 101)
    #expect(step[2] == 102)

    // [3, 18): commands * commands_scale -- independent of every input
    // parameter above, so the whole 15-dim segment should equal
    // Go2WalkPolicyGaitCommand.scaled exactly, at this exact offset.
    #expect(Array(step[3..<18]) == Go2WalkPolicyGaitCommand.scaled)

    // [18, 30): (dof_pos - default_dof_pos) * obs_scale_dof_pos (1.0).
    // jointPositions is uniformly 200, so each entry is 200 - default[i].
    #expect(abs(step[18] - (200 - Go2WalkPolicyAction.defaultJointPositions[0])) < 1e-4)
    #expect(abs(step[29] - (200 - Go2WalkPolicyAction.defaultJointPositions[11])) < 1e-4)

    // [30, 42): dof_vel * obs_scale_dof_vel (0.05). jointVelocities is
    // uniformly 300, so every entry should be 300 * 0.05 = 15.
    #expect(abs(step[30] - 15) < 1e-4)
    #expect(abs(step[41] - 15) < 1e-4)

    // [42, 54): the last applied (clipped) action, passed through unscaled.
    #expect(step[42] == 400)
    #expect(step[53] == 400)

    // [54, 66): the action before that, passed through unscaled.
    #expect(step[54] == 500)
    #expect(step[65] == 500)

    // [66, 70): clock_inputs -- computed the same way
    // Go2WalkPolicyGaitClockTests already verifies in isolation; re-deriving
    // it here and checking it lands at the documented offset is the point
    // of this test, not re-proving the gait-clock math itself.
    let expectedClockInputs = Go2WalkPolicyGaitClock.clockInputs(
        elapsedSeconds: 0, gaitFrequencyHz: Go2WalkPolicyGaitCommand.gaitFrequencyHz)
    #expect(Array(step[66..<70]) == expectedClockInputs)
}

@Test func buildStepSplicesTheVelocityCommandIntoTheFirstThreeCommandSlots() {
    let velocity = Go2WalkPolicyVelocityCommand(
        forwardVelocity: 1.0, lateralVelocity: 0.5, yawVelocity: 0.8)

    let step = Go2WalkPolicyObservationBuilder.buildStep(
        projectedGravity: (0, 0, 0),
        jointPositions: [Float](repeating: 0, count: 12),
        jointVelocities: [Float](repeating: 0, count: 12),
        lastClippedAction: [Float](repeating: 0, count: 12),
        secondToLastClippedAction: [Float](repeating: 0, count: 12),
        elapsedSeconds: 0,
        velocity: velocity)

    // scale[0..3] is [2.0, 2.0, 0.25] -- see Go2WalkPolicyGaitCommand.swift.
    #expect(abs(step[3] - 2.0) < 1e-4)  // 1.0 * 2.0
    #expect(abs(step[4] - 1.0) < 1e-4)  // 0.5 * 2.0
    #expect(abs(step[5] - 0.2) < 1e-4)  // 0.8 * 0.25

    // The remaining 12 command dims (gait shape) are untouched by velocity.
    let expectedTail = Array(Go2WalkPolicyGaitCommand.scaled[3...])
    #expect(Array(step[6..<18]) == expectedTail)
}
