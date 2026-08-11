// Sources/SimHarness/Report.swift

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

/// Linear-interpolated percentile over an already-sorted array. The name
/// says so, since the precondition it enforces otherwise reads as an
/// unmotivated restriction on an unqualified global.
public func percentileOfSorted(_ sorted: [Double], _ fraction: Double) -> Double {
    precondition(
        zip(sorted, sorted.dropFirst()).allSatisfy(<=),
        "percentileOfSorted(_:_:) requires a pre-sorted array; got an unsorted one")
    guard !sorted.isEmpty else { return 0 }
    guard sorted.count > 1 else { return sorted[0] }
    let position = fraction * Double(sorted.count - 1)
    let lower = Int(position.rounded(.down))
    let upper = Int(position.rounded(.up))
    guard lower != upper else { return sorted[lower] }
    return sorted[lower] + (sorted[upper] - sorted[lower]) * (position - Double(lower))
}

/// Right-pads `string` with spaces to `width`, or returns it unchanged if
/// already at or beyond that length. A local helper rather than
/// Foundation's `String.padding(toLength:withPad:startingAt:)`: that call
/// is itself a Foundation API, so using it would keep the import this fix
/// exists to drop, and `String(format: "%-20@", _ as NSString)` -- the
/// previous approach -- silently does not pad at all on Darwin.
private func rightPadded(_ string: String, toWidth width: Int) -> String {
    let deficit = width - string.count
    guard deficit > 0 else { return string }
    return string + String(repeating: " ", count: deficit)
}

/// Formats `value` with exactly `places` digits after the decimal point,
/// without `String(format:)` -- also a Foundation API, and this file has no
/// other reason to import it once the two helpers above replace the `%-20@`
/// rendering. Built from integer arithmetic rather than `pow` for the same
/// reason: `pow` lives in `Darwin`/`Glibc`, imported today only by way of
/// `Foundation` re-exporting it.
private func fixedDecimal(_ value: Double, places: Int) -> String {
    // NaN/inf have no fixed-decimal rendering -- `Int(...)` below traps on
    // them ("Double value cannot be converted to Int because it is either
    // infinite or NaN"). Render as plain text instead, as this helper did
    // before Int-based formatting replaced String(format:).
    guard value.isFinite else { return "\(value)" }
    var scale = 1.0
    for _ in 0..<places { scale *= 10 }
    let scaledMagnitude = abs(value) * scale
    // Above roughly Int.max / scale (~9.2e15 at 3 decimal places),
    // `Int(scaledMagnitude.rounded())` would overflow and trap. Double has
    // less than one unit of precision left at that magnitude anyway, so
    // fall back to its own description rather than doing integer
    // arithmetic that can't represent the value.
    guard scaledMagnitude < Double(Int.max) else { return "\(value)" }
    let scaledMagnitudeInt = Int(scaledMagnitude.rounded())
    let scaleInt = Int(scale)
    let whole = scaledMagnitudeInt / scaleInt
    let fractionDigits = String(scaledMagnitudeInt % scaleInt)
    let sign = value < 0 && scaledMagnitudeInt != 0 ? "-" : ""
    guard places > 0 else { return "\(sign)\(whole)" }
    let leadingZeros = String(repeating: "0", count: max(0, places - fractionDigits.count))
    return "\(sign)\(whole).\(leadingZeros)\(fractionDigits)"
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
                p10: percentileOfSorted(sorted, 0.10),
                p50: percentileOfSorted(sorted, 0.50),
                p90: percentileOfSorted(sorted, 0.90),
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
            let paddedName = rightPadded(name, toWidth: 20)
            switch summaries[name] {
            case .percentiles(let min, let p10, let p50, let p90, let max):
                let f = { fixedDecimal($0, places: 3) }
                lines.append(
                    "  \(paddedName)  min \(f(min))  p10 \(f(p10))"
                        + "  p50 \(f(p50))  p90 \(f(p90))  max \(f(max))"
                        + suffix)
            case .rate(let rate):
                lines.append("  \(paddedName)  rate \(fixedDecimal(rate * 100, places: 1))%" + suffix)
            case nil:
                continue
            }
        }
        if !failedEpisodes.isEmpty {
            lines.append("failed episodes (re-run with --seed <seed>):")
            for failure in failedEpisodes {
                lines.append("  seed \(failure.seed): \(failure.reason)")
            }
        }
        return lines.joined(separator: "\n")
    }
}
