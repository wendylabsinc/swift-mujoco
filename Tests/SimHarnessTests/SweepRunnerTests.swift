// Tests/SimHarnessTests/SweepRunnerTests.swift
import Testing

@testable import SimHarness

private struct FixedDistanceScenario: SimScenario {
    let distance: Double
    func run(conditions: Conditions) async throws -> Trace {
        func tick(time: Double, x: Double) -> Trace.Tick {
            Trace.Tick(
                time: time,
                jointPositions: [Double](repeating: 0, count: 12),
                jointVelocities: [Double](repeating: 0, count: 12),
                commandedPositions: [Double](repeating: 0, count: 12),
                commandedKp: 20, commandedKd: 0.5,
                basePosition: SIMD3(x, 0, 0.3),
                projectedGravity: SIMD3(0, 0, -1),
                orientation: SIMD4(1, 0, 0, 0),
                angularVelocity: SIMD3(0, 0, 0),
                footContacts: [true, true, true, true],
                footForces: [Double](repeating: 0, count: 4))
        }
        return Trace(
            ticks: [tick(time: 0, x: 0), tick(time: 1, x: distance)],
            conditions: conditions, terminatedEarly: false)
    }
}

private struct ThrowingOnOneSeedScenario: SimScenario {
    let badSeed: UInt64
    struct Boom: Error, CustomStringConvertible { let description = "boom" }
    func run(conditions: Conditions) async throws -> Trace {
        if conditions.seed == badSeed { throw Boom() }
        return Trace(ticks: [], conditions: conditions, terminatedEarly: false)
    }
}

@Test func runnerProducesOneOutcomePerExpandedEpisode() async {
    let report = await SweepRunner.run(
        ScenarioDeclaration(
            name: "s", executor: FixedDistanceScenario(distance: 1.5), axes: [:],
            seeds: 1...5, jitter: .none, metrics: [.forwardDistance]))
    #expect(report.episodeCount == 5)
}

@Test func runnerAppliesEveryDeclaredMetric() async {
    let report = await SweepRunner.run(
        ScenarioDeclaration(
            name: "s", executor: FixedDistanceScenario(distance: 1.5), axes: [:],
            seeds: 1...3, jitter: .none, metrics: [.forwardDistance, .fell]))
    // `!= nil` alone would pass even if only one of three episodes reported
    // a metric -- this is also the only end-to-end exercise of
    // `sampleCounts`, so pin it against the actual episode count.
    #expect(report.summaries["forwardDistance"] != nil)
    #expect(report.summaries["fell"] != nil)
    #expect(report.sampleCounts["forwardDistance"] == 3)
    #expect(report.sampleCounts["fell"] == 3)
}

/// One bad episode must not discard the other 169.
@Test func aThrowingEpisodeIsRecordedAndTheSweepContinues() async {
    let report = await SweepRunner.run(
        ScenarioDeclaration(
            name: "s", executor: ThrowingOnOneSeedScenario(badSeed: 3), axes: [:],
            seeds: 1...5, jitter: .none, metrics: [.forwardDistance]))
    #expect(report.episodeCount == 5)
    #expect(report.failedEpisodes.count == 1)
    #expect(report.failedEpisodes.first?.seed == 3)
}
