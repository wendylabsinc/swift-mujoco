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
    #expect(percentileOfSorted([1.5], 0.5) == 1.5)
}

@Test func percentileInterpolatesBetweenNeighbours() {
    // p50 of [0, 10] sits exactly between them.
    #expect(percentileOfSorted([0, 10], 0.5) == 5)
}

@Test func percentileAtTheExtremesIsMinAndMax() {
    let values = [1.0, 2.0, 3.0, 4.0]
    #expect(percentileOfSorted(values, 0) == 1.0)
    #expect(percentileOfSorted(values, 1) == 4.0)
}

@Test func percentileOfAnEmptySetIsZero() {
    #expect(percentileOfSorted([], 0.5) == 0)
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

@Test func allEpisodesReportingAMetricShowsNoSampleCountSuffix() {
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [
            outcome(seed: 1, distance: 1.0, fell: false),
            outcome(seed: 2, distance: 2.0, fell: false),
            outcome(seed: 3, distance: 3.0, fell: false),
        ])
    // All 3 measured episodes reported forwardDistance and fell
    #expect(report.sampleCounts["forwardDistance"] == 3)
    #expect(report.sampleCounts["fell"] == 3)
    let text = report.renderText()
    // When all measured episodes report a metric, renderText() should NOT contain "of"
    #expect(!text.contains(" of "))
}

@Test func metricMissingFromSomeEpisodesShowsSampleCountAndExcludesFromSummaries() {
    let episodeWithoutDistance = EpisodeOutcome(
        conditions: Conditions.derive(seed: 2, axes: [:], bounds: .none),
        values: ["fell": .flag(false)],
        failure: nil)
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [
            outcome(seed: 1, distance: 5.0, fell: false),
            episodeWithoutDistance,
            outcome(seed: 3, distance: 15.0, fell: false),
        ])
    // forwardDistance reported by only 2 of 3 measured episodes
    #expect(report.sampleCounts["forwardDistance"] == 2)
    #expect(report.sampleCounts["fell"] == 3)
    // Percentiles computed over 2 episodes: [5.0, 15.0]
    guard case .percentiles(let min, _, let p50, _, let max) = report.summaries["forwardDistance"] else {
        Issue.record("expected percentiles")
        return
    }
    #expect(min == 5.0)
    #expect(p50 == 10.0)
    #expect(max == 15.0)
    // renderText() includes the suffix for forwardDistance
    let text = report.renderText()
    #expect(text.contains("from 2 of 3 episodes"))
    // renderText() does NOT include suffix for fell (all 3 reported it)
    let fellLine = text.split(separator: "\n").first(where: { $0.contains("fell") }) ?? ""
    #expect(!fellLine.contains(" of "))
}

@Test func percentilePreconditionAcceptsSortedInput() {
    // Verify that the sorted precondition doesn't break normal, sorted input
    #expect(percentileOfSorted([1.0, 2.0, 3.0], 0.5) == 2.0)
    #expect(percentileOfSorted([0.0, 5.0, 10.0, 15.0], 0.25) == 3.75)
}

private func singleEpisodeOutcome(seed: UInt64, value: Double) -> EpisodeOutcome {
    EpisodeOutcome(
        conditions: Conditions.derive(seed: seed, axes: [:], bounds: .none),
        values: ["forwardDistance": .scalar(value)],
        failure: nil)
}

// A one-episode ScenarioReport (the `--seed <n>` single-run path) puts a
// single value straight through the percentile fields without going
// through `percentileOfSorted`'s multi-element interpolation, so a
// non-finite metric reaches renderText() unguarded by that function's
// sorted-precondition. `renderText()` must render such values as text
// rather than trapping.
@Test func renderTextRendersNaNMetricInsteadOfCrashing() {
    let text = ScenarioReport(
        scenarioName: "s", outcomes: [singleEpisodeOutcome(seed: 1, value: Double.nan)]
    ).renderText()
    #expect(text.contains("nan"))
}

@Test func renderTextRendersPositiveInfinityMetricInsteadOfCrashing() {
    let text = ScenarioReport(
        scenarioName: "s", outcomes: [singleEpisodeOutcome(seed: 1, value: Double.infinity)]
    ).renderText()
    #expect(text.contains("inf"))
}

@Test func renderTextRendersNegativeInfinityMetricInsteadOfCrashing() {
    let text = ScenarioReport(
        scenarioName: "s", outcomes: [singleEpisodeOutcome(seed: 1, value: -Double.infinity)]
    ).renderText()
    #expect(text.contains("-inf"))
}

// Above roughly Int.max / 1000 (~9.2e15 at the 3-decimal-place formatting
// renderText() uses), the old Int-based scaling overflowed and trapped.
@Test func renderTextRendersMagnitudeAboveNineQuintillionWithoutOverflow() {
    let text = ScenarioReport(
        scenarioName: "s", outcomes: [singleEpisodeOutcome(seed: 1, value: 1.0e16)]
    ).renderText()
    #expect(text.contains("1e+16"))
}
