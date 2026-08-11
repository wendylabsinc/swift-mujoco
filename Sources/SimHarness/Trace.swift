// Sources/SimHarness/Trace.swift

/// A recorded episode.
///
/// The whole point of recording ticks rather than returning a fixed
/// result struct: one episode is expensive and questions are cheap, so a
/// question thought of *after* a sweep should be answerable without
/// re-running it, and adding a metric must never edit a runner.
public struct Trace: Sendable {
    public struct Tick: Sendable {
        public var time: Double
        /// All joint arrays are `Go2JointMap.unitreeOrder`, 12 entries.
        public var jointPositions: [Double]
        public var jointVelocities: [Double]
        public var commandedPositions: [Double]
        public var commandedKp: Double
        public var commandedKd: Double
        public var basePosition: SIMD3<Double>
        public var projectedGravity: SIMD3<Double>
        public var footContacts: [Bool]

        public init(
            time: Double, jointPositions: [Double], jointVelocities: [Double],
            commandedPositions: [Double], commandedKp: Double, commandedKd: Double,
            basePosition: SIMD3<Double>, projectedGravity: SIMD3<Double>, footContacts: [Bool]
        ) {
            self.time = time
            self.jointPositions = jointPositions
            self.jointVelocities = jointVelocities
            self.commandedPositions = commandedPositions
            self.commandedKp = commandedKp
            self.commandedKd = commandedKd
            self.basePosition = basePosition
            self.projectedGravity = projectedGravity
            self.footContacts = footContacts
        }
    }

    public var ticks: [Tick]
    public var conditions: Conditions
    /// True when the episode ended before its step budget -- e.g. the fall
    /// detector triggered. A *result*, not an error.
    public var terminatedEarly: Bool

    public init(ticks: [Tick], conditions: Conditions, terminatedEarly: Bool) {
        self.ticks = ticks
        self.conditions = conditions
        self.terminatedEarly = terminatedEarly
    }

    public var duration: Double { ticks.last?.time ?? 0 }
    public var startBasePosition: SIMD3<Double>? { ticks.first?.basePosition }
    public var endBasePosition: SIMD3<Double>? { ticks.last?.basePosition }
}
