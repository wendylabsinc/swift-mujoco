// Sources/SimHarness/Report.swift
import Foundation

/// One episode's measured values, or the reason it could not be measured.
public struct EpisodeOutcome: Sendable {
    public let conditions: Conditions
    public let values: [String: MetricValue]
    /// Non-nil when the scenario threw. The episode is excluded from
    /// summaries and reported separately -- one bad episode must not
    /// discard the rest of the sweep.
    public let failure: String?

    public init(conditions: Conditions, values: [String: MetricValue], failure: String?) {
        self.conditions = conditions
        self.values = values
        self.failure = failure
    }
}

public enum MetricSummary: Sendable, Equatable {
    case percentiles(min: Double, p10: Double, p50: Double, p90: Double, max: Double)
    case rate(Double)
}

/// Linear-interpolated percentile over an already-sorted array.
public func percentile(_ sorted: [Double], _ fraction: Double) -> Double {
    precondition(
        zip(sorted, sorted.dropFirst()).allSatisfy(<=),
        "percentile(_:_:) requires a pre-sorted array; got an unsorted one")
    guard !sorted.isEmpty else { return 0 }
    guard sorted.count > 1 else { return sorted[0] }
    let position = fraction * Double(sorted.count - 1)
    let lower = Int(position.rounded(.down))
    let upper = Int(position.rounded(.up))
    guard lower != upper else { return sorted[lower] }
    return sorted[lower] + (sorted[upper] - sorted[lower]) * (position - Double(lower))
}

public struct ScenarioReport: Sendable {
    public let scenarioName: String
    public let episodeCount: Int
    public let failedEpisodes: [(seed: UInt64, reason: String)]
    public let summaries: [String: MetricSummary]
    /// For each metric name, how many measured episodes contributed a value.
    /// When a value differs from (episodeCount - failedEpisodes.count), the
    /// metric was not reported by all measured episodes.
    public let sampleCounts: [String: Int]

    public init(scenarioName: String, outcomes: [EpisodeOutcome]) {
        self.scenarioName = scenarioName
        self.episodeCount = outcomes.count
        self.failedEpisodes = outcomes.compactMap { outcome in
            outcome.failure.map { (seed: outcome.conditions.seed, reason: $0) }
        }

        let measured = outcomes.filter { $0.failure == nil }
        var scalars: [String: [Double]] = [:]
        var flags: [String: [Bool]] = [:]
        for outcome in measured {
            for (name, value) in outcome.values {
                switch value {
                case .scalar(let number): scalars[name, default: []].append(number)
                case .flag(let flag): flags[name, default: []].append(flag)
                }
            }
        }

        var summaries: [String: MetricSummary] = [:]
        var sampleCounts: [String: Int] = [:]
        for (name, values) in scalars {
            sampleCounts[name] = values.count
            let sorted = values.sorted()
            summaries[name] = .percentiles(
                min: sorted.first ?? 0,
                p10: percentile(sorted, 0.10),
                p50: percentile(sorted, 0.50),
                p90: percentile(sorted, 0.90),
                max: sorted.last ?? 0)
        }
        for (name, values) in flags {
            sampleCounts[name] = values.count
            let rate = values.isEmpty
                ? 0 : Double(values.filter { $0 }.count) / Double(values.count)
            summaries[name] = .rate(rate)
        }
        self.summaries = summaries
        self.sampleCounts = sampleCounts
    }

    public func renderText() -> String {
        var lines = ["scenario: \(scenarioName)", "episodes: \(episodeCount)"]
        let measuredCount = episodeCount - failedEpisodes.count
        for name in summaries.keys.sorted() {
            let sampleCount = sampleCounts[name] ?? 0
            let suffix = sampleCount < measuredCount
                ? "  (from \(sampleCount) of \(measuredCount) episodes)"
                : ""
            switch summaries[name] {
            case .percentiles(let min, let p10, let p50, let p90, let max):
                lines.append(
                    String(
                        format: "  %-20@  min %.3f  p10 %.3f  p50 %.3f  p90 %.3f  max %.3f",
                        name as NSString, min, p10, p50, p90, max) + suffix)
            case .rate(let rate):
                lines.append(String(format: "  %-20@  rate %.1f%%", name as NSString, rate * 100) + suffix)
            case nil:
                continue
            }
        }
        if !failedEpisodes.isEmpty {
            lines.append("failed episodes (re-run with --seeds <seed>):")
            for failure in failedEpisodes {
                lines.append("  seed \(failure.seed): \(failure.reason)")
            }
        }
        return lines.joined(separator: "\n")
    }
}
