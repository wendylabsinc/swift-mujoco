// Tests/SimHarnessTests/TraceTests.swift
import Testing

@testable import SimHarness

private func tick(
    time: Double, x: Double, z: Double,
    orientation: [4 of Double] = [1, 0, 0, 0],
    angularVelocity: [3 of Double] = [0, 0, 0]
) -> Trace.Tick {
    Trace.Tick(
        time: time,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: [x, 0, z],
        projectedGravity: [0, 0, -1],
        orientation: orientation,
        angularVelocity: angularVelocity,
        footContacts: [true, true, true, true],
        footForces: [Double](repeating: 0, count: 4))
}

@Test func traceDurationIsElapsedTimeAcrossItsTicks() {
    let trace = Trace(
        ticks: [tick(time: 0, x: 0, z: 0.3), tick(time: 0.5, x: 1, z: 0.3)],
        conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.duration == 0.5)
}

@Test func traceDurationIsElapsedTimeWhenStartingAtNonZeroTime() {
    let trace = Trace(
        ticks: [tick(time: 10.0, x: 0, z: 0.3), tick(time: 11.5, x: 1, z: 0.3)],
        conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.duration == 1.5)
}

@Test func emptyTraceHasZeroDurationAndNoEndpoints() {
    let trace = Trace(
        ticks: [], conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.duration == 0)
    #expect(trace.startBasePosition == nil)
    #expect(trace.endBasePosition == nil)
}

@Test func traceExposesItsFirstAndLastBasePositions() {
    let trace = Trace(
        ticks: [tick(time: 0, x: 0.5, z: 0.3), tick(time: 1, x: 2.0, z: 0.1)],
        conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.startBasePosition?[0] == 0.5)
    #expect(trace.endBasePosition?[0] == 2.0)
}

@Test func tickRoundTripsOrientationAndAngularVelocity() {
    // Explicit types: a bare array literal infers `[Double]`, the heap
    // Array, not the fixed-size inline storage these fields hold.
    let quaternion: [4 of Double] = [0.7071, 0, 0.7071, 0]
    let angVel: [3 of Double] = [0.1, 0.2, 0.3]
    let tick = Trace.Tick(
        time: 1.0,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: [0, 0, 0],
        projectedGravity: [0, 0, -1],
        orientation: quaternion,
        angularVelocity: angVel,
        footContacts: [true, true, true, true],
        footForces: [Double](repeating: 0, count: 4))
    // `InlineArray` is not `Equatable` in this toolchain, so these compare
    // element-wise rather than with `==`. That is the one real cost of
    // holding these as inline storage instead of SIMD vectors.
    for index in 0..<4 { #expect(tick.orientation[index] == quaternion[index]) }
    for index in 0..<3 { #expect(tick.angularVelocity[index] == angVel[index]) }
}
