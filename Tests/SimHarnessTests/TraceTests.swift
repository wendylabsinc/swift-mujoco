// Tests/SimHarnessTests/TraceTests.swift
import Testing

@testable import SimHarness

private func tick(
    time: Double, x: Double, z: Double,
    orientation: SIMD4<Double> = SIMD4(1, 0, 0, 0),
    angularVelocity: SIMD3<Double> = SIMD3(0, 0, 0)
) -> Trace.Tick {
    Trace.Tick(
        time: time,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: SIMD3(x, 0, z),
        projectedGravity: SIMD3(0, 0, -1),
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
    #expect(trace.startBasePosition?.x == 0.5)
    #expect(trace.endBasePosition?.x == 2.0)
}

@Test func tickRoundTripsOrientationAndAngularVelocity() {
    let quaternion = SIMD4(0.7071, 0, 0.7071, 0)
    let angVel = SIMD3(0.1, 0.2, 0.3)
    let tick = Trace.Tick(
        time: 1.0,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: SIMD3(0, 0, 0),
        projectedGravity: SIMD3(0, 0, -1),
        orientation: quaternion,
        angularVelocity: angVel,
        footContacts: [true, true, true, true],
        footForces: [Double](repeating: 0, count: 4))
    #expect(tick.orientation == quaternion)
    #expect(tick.angularVelocity == angVel)
}
