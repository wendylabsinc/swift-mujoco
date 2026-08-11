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
        var values: [Double] = []
        var value = bounds.lowerBound
        while value <= bounds.upperBound {
            values.append(value)
            value += step
        }
        return AxisRange(values: values)
    }
}

/// Binds an executor to a sweep and a metric list. This is data; the
/// `SimScenario` protocol is behavior. Keeping them separate is what stops
/// sweep configuration leaking into every conformer.
public struct ScenarioDeclaration: Sendable {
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
