// Tests/SimHarnessTests/ReportTests.swift
import Testing

@testable import SimHarness

private func outcome(seed: UInt64, distance: Double, fell: Bool) -> EpisodeOutcome {
    EpisodeOutcome(
        conditions: Conditions.derive(seed: seed, axes: [:], bounds: .none),
        values: ["forwardDistance": .scalar(distance), "fell": .flag(fell)],
        failure: nil)
}

@Test func percentileOfASingleValueIsThatValue() {
    #expect(percentile([1.5], 0.5) == 1.5)
}

@Test func percentileInterpolatesBetweenNeighbours() {
    // p50 of [0, 10] sits exactly between them.
    #expect(percentile([0, 10], 0.5) == 5)
}

@Test func percentileAtTheExtremesIsMinAndMax() {
    let values = [1.0, 2.0, 3.0, 4.0]
    #expect(percentile(values, 0) == 1.0)
    #expect(percentile(values, 1) == 4.0)
}

@Test func percentileOfAnEmptySetIsZero() {
    #expect(percentile([], 0.5) == 0)
}

@Test func scalarMetricsSummariseAsPercentiles() {
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [
            outcome(seed: 1, distance: 1.0, fell: false),
            outcome(seed: 2, distance: 2.0, fell: false),
            outcome(seed: 3, distance: 3.0, fell: false),
        ])
    guard case .percentiles(let min, _, let p50, _, let max) = report.summaries["forwardDistance"]
    else {
        Issue.record("expected percentiles")
        return
    }
    #expect(min == 1.0)
    #expect(p50 == 2.0)
    #expect(max == 3.0)
}

@Test func flagMetricsSummariseAsARate() {
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [
            outcome(seed: 1, distance: 1, fell: true),
            outcome(seed: 2, distance: 1, fell: false),
            outcome(seed: 3, distance: 1, fell: false),
            outcome(seed: 4, distance: 1, fell: true),
        ])
    #expect(report.summaries["fell"] == .rate(0.5))
}

@Test func failedEpisodesAreListedWithTheirSeedsAndExcludedFromSummaries() {
    let failed = EpisodeOutcome(
        conditions: Conditions.derive(seed: 9, axes: [:], bounds: .none),
        values: [:], failure: "model exploded")
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [outcome(seed: 1, distance: 2.0, fell: false), failed])

    #expect(report.failedEpisodes.count == 1)
    #expect(report.failedEpisodes.first?.seed == 9)
    #expect(report.episodeCount == 2)
    guard case .percentiles(let min, _, _, _, let max) = report.summaries["forwardDistance"] else {
        Issue.record("expected percentiles")
        return
    }
    #expect(min == 2.0)
    #expect(max == 2.0)
}

/// A red sweep is only actionable if the report says which seed to re-run.
@Test func renderedTextNamesTheSeedsOfFailedEpisodes() {
    let failed = EpisodeOutcome(
        conditions: Conditions.derive(seed: 4242, axes: [:], bounds: .none),
        values: [:], failure: "boom")
    let text = ScenarioReport(scenarioName: "s", outcomes: [failed]).renderText()
    #expect(text.contains("4242"))
    #expect(text.contains("boom"))
}

@Test func renderedTextIncludesEveryMetricName() {
    let text = ScenarioReport(
        scenarioName: "s", outcomes: [outcome(seed: 1, distance: 1, fell: false)]
    ).renderText()
    #expect(text.contains("forwardDistance"))
    #expect(text.contains("fell"))
}
