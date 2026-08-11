import Testing

@testable import SimHarness

private func trace(
    positions: [(x: Double, z: Double)], velocities: [[Double]] = [],
    terminatedEarly: Bool = false
) -> Trace {
    let ticks = positions.enumerated().map { index, position in
        Trace.Tick(
            time: Double(index) * 0.02,
            jointPositions: [Double](repeating: 0, count: 12),
            jointVelocities: index < velocities.count
                ? velocities[index] : [Double](repeating: 0, count: 12),
            commandedPositions: [Double](repeating: 0, count: 12),
            commandedKp: 20, commandedKd: 0.5,
            basePosition: SIMD3(position.x, 0, position.z),
            projectedGravity: SIMD3(0, 0, -1),
            orientation: SIMD4(1, 0, 0, 0),
            angularVelocity: SIMD3(0, 0, 0),
            footContacts: [true, true, true, true],
            footForces: [Double](repeating: 0, count: 4))
    }
    return Trace(
        ticks: ticks, conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: terminatedEarly)
}

@Test func forwardDistanceIsTheChangeInBaseX() {
    let value = Metric.forwardDistance.reduce(trace(positions: [(0.5, 0.3), (2.0, 0.3)]))
    #expect(value == .scalar(1.5))
}

/// Walking backwards is a real outcome (the stop maneuver has produced
/// it), so this must be signed rather than a magnitude.
@Test func forwardDistanceIsNegativeWhenTheRobotEndsBehindItsStart() {
    let value = Metric.forwardDistance.reduce(trace(positions: [(1.0, 0.3), (0.4, 0.3)]))
    #expect(value == .scalar(-0.6))
}

@Test func forwardDistanceOfAnEmptyTraceIsZero() {
    let value = Metric.forwardDistance.reduce(trace(positions: []))
    #expect(value == .scalar(0))
}

@Test func fellReflectsEarlyTermination() {
    #expect(Metric.fell.reduce(trace(positions: [(0, 0.3)], terminatedEarly: true)) == .flag(true))
    #expect(Metric.fell.reduce(trace(positions: [(0, 0.3)], terminatedEarly: false)) == .flag(false))
}

@Test func finalBaseHeightIsTheLastTicksZ() {
    let value = Metric.finalBaseHeight.reduce(trace(positions: [(0, 0.3), (1, 0.09)]))
    #expect(value == .scalar(0.09))
}

/// The peak is placed in the FIRST tick, not the last: a reduction that
/// only ever looked at the most recent tick (e.g. `ticks.last`) would still
/// pass if the fast tick came last, so this is the case that actually
/// forces scanning every tick.
@Test func peakJointVelocityIsTheLargestAbsoluteAcrossAllTicksAndJoints() {
    let fast = [Double](repeating: 0.5, count: 12).enumerated().map { $0.offset == 7 ? -9.0 : $0.element }
    let slow = [Double](repeating: 0.5, count: 12)
    let value = Metric.peakJointVelocity.reduce(
        trace(positions: [(0, 0.3), (1, 0.3)], velocities: [fast, slow]))
    #expect(value == .scalar(9.0))
}

@Test func episodeDurationIsTheTraceDuration() {
    let value = Metric.episodeDuration.reduce(trace(positions: [(0, 0.3), (1, 0.3), (2, 0.3)]))
    #expect(value == .scalar(0.04))
}
