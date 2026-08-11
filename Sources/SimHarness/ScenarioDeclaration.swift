// Sources/SimHarness/ScenarioDeclaration.swift

/// The values one sweep axis takes.
public struct AxisRange: Sendable, Equatable {
    public let values: [Double]

    private init(values: [Double]) {
        self.values = values
    }

    public static func values(_ values: [Double]) -> AxisRange {
        AxisRange(values: values)
    }

    /// Inclusive of `bounds.upperBound` when it lands exactly on a step;
    /// otherwise stops at the last value that does not overshoot.
    public static func range(_ bounds: ClosedRange<Double>, by step: Double) -> AxisRange {
        precondition(step > 0, "axis step must be positive, got \(step)")
        // A non-finite bound (`--to inf`) would otherwise loop forever,
        // allocating -- guarded here too, not only in the `sim` CLI's own
        // flag parsing, so any other caller of this public API (a test, a
        // future second CLI) gets the same protection.
        precondition(
            bounds.lowerBound.isFinite && bounds.upperBound.isFinite && step.isFinite,
            "axis bounds and step must be finite, got \(bounds.lowerBound)...\(bounds.upperBound) by \(step)"
        )
        var values: [Double] = []
        var i = 0
        while true {
            // Computed from `lowerBound` and `i` directly, not by repeated
            // `+=`: accumulating the step (as `0.1, 0.2, 0.3, ...`) drifts
            // with floating-point error -- `.range(0...1, by: 0.1)` used to
            // stop at 0.9999999999999999, one step short of 1.0, and that
            // drifted value would then land in `Conditions.axes` and key a
            // baseline.
            let value = bounds.lowerBound + Double(i) * step
            if value > bounds.upperBound { break }
            values.append(value)
            i += 1
        }
        return AxisRange(values: values)
    }
}

/// Binds an executor to a sweep and a metric list. This is data; the
/// `SimScenario` protocol is behavior. Keeping them separate is what stops
/// sweep configuration leaking into every conformer.
public struct ScenarioDeclaration: Sendable {
    /// Human-readable, stable across runs -- it keys baselines in
    /// sub-project 2. (`SimScenario.run`'s executor has no `name` of its
    /// own; this is the only place one is declared.)
    public let name: String
    public let executor: any SimScenario
    public let axes: [String: AxisRange]
    public let seeds: ClosedRange<UInt64>
    public let jitter: JitterBounds
    public let metrics: [Metric]

    public init(
        name: String, executor: any SimScenario, axes: [String: AxisRange],
        seeds: ClosedRange<UInt64>, jitter: JitterBounds, metrics: [Metric]
    ) {
        self.name = name
        self.executor = executor
        self.axes = axes
        self.seeds = seeds
        self.jitter = jitter
        self.metrics = metrics
    }

    /// Cartesian product of every axis's values, crossed with every seed.
    ///
    /// Axis names are sorted before combining so expansion order is stable
    /// across runs -- `axes` is a Dictionary, whose iteration order is not.
    /// Without this the Nth episode of a sweep would mean something
    /// different between runs, and a reported seed would be the only
    /// reliable way back to an episode.
    public func expand() -> [Conditions] {
        var combinations: [[String: Double]] = [[:]]
        for axisName in axes.keys.sorted() {
            guard let axis = axes[axisName] else { continue }
            combinations = combinations.flatMap { partial in
                axis.values.map { value in
                    var extended = partial
                    extended[axisName] = value
                    return extended
                }
            }
        }
        return combinations.flatMap { axisValues in
            seeds.map { seed in
                Conditions.derive(seed: seed, axes: axisValues, bounds: jitter)
            }
        }
    }
}

extension ScenarioDeclaration {
    /// Returns a copy with the seed range and/or a named axis replaced.
    /// Passing `nil` for either leaves that part of the declaration alone,
    /// so overriding one never discards the other -- this is the piece a
    /// CLI's flag parsing needs to get right and could not be unit-tested
    /// where it previously lived, in an executable target with no tests.
    ///
    /// An axis name not already present in `axes` is added rather than
    /// rejected: `axes` is already a `[String: AxisRange]`, so "set the
    /// value for this key" is just the dictionary's own semantics, and it
    /// keeps this non-throwing. Every caller passes a fixed, known axis
    /// name (the `sim` CLI always overrides "walkSteps"), so this only
    /// matters for a genuinely new axis, which then crosses into the sweep
    /// like any other.
    public func overriding(
        seeds: ClosedRange<UInt64>? = nil,
        axis: (name: String, range: AxisRange)? = nil
    ) -> ScenarioDeclaration {
        var newAxes = axes
        if let axis {
            newAxes[axis.name] = axis.range
        }
        return ScenarioDeclaration(
            name: name, executor: executor, axes: newAxes,
            seeds: seeds ?? self.seeds, jitter: jitter, metrics: metrics)
    }
}
