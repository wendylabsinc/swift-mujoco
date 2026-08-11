// Tests/SimHarnessTests/TraceTests.swift
import Testing

@testable import SimHarness

private func tick(time: Double, x: Double, z: Double) -> Trace.Tick {
    Trace.Tick(
        time: time,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: SIMD3(x, 0, z),
        projectedGravity: SIMD3(0, 0, -1),
        footContacts: [true, true, true, true])
}

@Test func traceDurationIsTheLastTicksTime() {
    let trace = Trace(
        ticks: [tick(time: 0, x: 0, z: 0.3), tick(time: 0.5, x: 1, z: 0.3)],
        conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.duration == 0.5)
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
