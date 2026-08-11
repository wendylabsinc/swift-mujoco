/// Deliberately a closed enum rather than a generic parameter: the fixed
/// part of this design is how each kind aggregates across episodes
/// (percentiles for scalars, a rate for flags), and a heterogeneous
/// `[Metric]` cannot hold `Metric<Double>` and `Metric<Bool>`. A metric
/// whose value is neither is a signal to extend this deliberately, with
/// its aggregation defined.
public enum MetricValue: Sendable, Equatable {
    case scalar(Double)
    case flag(Bool)
}

/// A named pure reduction over a recorded episode.
public struct Metric: Sendable {
    public let name: String
    public let reduce: @Sendable (Trace) -> MetricValue

    public init(name: String, reduce: @escaping @Sendable (Trace) -> MetricValue) {
        self.name = name
        self.reduce = reduce
    }
}

extension Metric {
    /// Signed: the stop maneuver has been measured moving the robot
    /// backwards, and a magnitude would hide that.
    public static let forwardDistance = Metric(name: "forwardDistance") { trace in
        guard let start = trace.startBasePosition, let end = trace.endBasePosition else {
            return .scalar(0)
        }
        return .scalar(end[0] - start[0])
    }

    /// Reads the flag the runner set via `Go2WalkPolicyFallDetector`
    /// rather than recomputing a threshold here -- sim and hardware share
    /// one definition of "fallen", and duplicating it would let them
    /// drift.
    public static let fell = Metric(name: "fell") { trace in
        .flag(trace.terminatedEarly)
    }

    public static let finalBaseHeight = Metric(name: "finalBaseHeight") { trace in
        .scalar(trace.endBasePosition?[2] ?? 0)
    }

    public static let peakJointVelocity = Metric(name: "peakJointVelocity") { trace in
        .scalar(trace.ticks.reduce(0.0) { peak, tick in
            max(peak, tick.jointVelocities.reduce(0.0) { max($0, abs($1)) })
        })
    }

    public static let episodeDuration = Metric(name: "episodeDuration") { trace in
        .scalar(trace.duration)
    }
}
