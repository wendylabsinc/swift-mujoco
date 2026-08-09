/// Sliding window of the most recent 30 single-step observations (70-dim
/// each), flattened oldest-first — the exact input `Go2WalkPolicyNetwork`
/// expects. Starts zero-filled (matches the source implementation's
/// zero-initialized history buffer at episode start).
public struct Go2WalkPolicyObservationHistory {
    public static let stepDimension = 70
    public static let historyLength = 30
    public static let flattenedDimension = stepDimension * historyLength  // 2100

    private var buffer: [Float]

    public init() {
        buffer = [Float](repeating: 0, count: Self.flattenedDimension)
    }

    /// Appends one new 70-dim observation, dropping the oldest step.
    public mutating func append(_ step: [Float]) {
        precondition(
            step.count == Self.stepDimension,
            "Go2WalkPolicyObservationHistory.append: expected a \(Self.stepDimension)-dim step, "
                + "got \(step.count)")
        buffer.removeFirst(Self.stepDimension)
        buffer.append(contentsOf: step)
    }

    public var flattened: [Float] { buffer }
}
