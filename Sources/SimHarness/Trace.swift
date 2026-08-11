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
        public var basePosition: [3 of Double]
        public var projectedGravity: [3 of Double]
        /// Base orientation as a quaternion, (w, x, y, z) — matching the
        /// order `unitree_go/IMUState.quaternion` uses.
        public var orientation: [4 of Double]
        /// Base angular velocity (rad/s), body frame.
        public var angularVelocity: [3 of Double]
        /// Foot contact states, 4 entries (FR, FL, RR, RL) in `Go2JointMap.unitreeOrder`.
        /// A convenience derived from `footForces` at a threshold of 1.0 N --
        /// not a second, independently-recorded signal. A metric that needs
        /// magnitude (peak impact force, left/right load asymmetry) cannot be
        /// written against this field; use `footForces` instead.
        public var footContacts: [Bool]
        /// Per-leg contact-normal-force magnitude (newtons), 4 entries, same
        /// order as `footContacts`. The unreduced signal `footContacts`
        /// thresholds away -- recorded so a magnitude-based metric can be
        /// added later as a pure reduction over `Trace`, without editing
        /// whatever runner produced it.
        public var footForces: [Double]

        /// `commandedKp == 0 && commandedKd == 0` is the sentinel for "no
        /// command was ever applied" (e.g. the fall detector triggered at
        /// step 0, before the first control command) -- not a real
        /// zero-gain command. `commandedPositions` in that case repeats the
        /// robot's own resting joint positions rather than a fabricated
        /// target. A metric reducing over commanded effort must treat this
        /// tick as "no active control", not as a genuine zero.
        public init(
            time: Double, jointPositions: [Double], jointVelocities: [Double],
            commandedPositions: [Double], commandedKp: Double, commandedKd: Double,
            basePosition: [3 of Double], projectedGravity: [3 of Double],
            orientation: [4 of Double], angularVelocity: [3 of Double], footContacts: [Bool],
            footForces: [Double]
        ) {
            self.time = time
            self.jointPositions = jointPositions
            self.jointVelocities = jointVelocities
            self.commandedPositions = commandedPositions
            self.commandedKp = commandedKp
            self.commandedKd = commandedKd
            self.basePosition = basePosition
            self.projectedGravity = projectedGravity
            self.orientation = orientation
            self.angularVelocity = angularVelocity
            self.footContacts = footContacts
            self.footForces = footForces
        }
    }

    public var ticks: [Tick]
    public var conditions: Conditions
    /// True when the fall detector triggered. A successful lie-down also
    /// ends before the step budget but is not a fall, so this is `false`
    /// there -- `Metric.fell` reads this directly, so a completed fold
    /// must not read as a phantom fall. A *result*, not an error.
    public var terminatedEarly: Bool

    public init(ticks: [Tick], conditions: Conditions, terminatedEarly: Bool) {
        self.ticks = ticks
        self.conditions = conditions
        self.terminatedEarly = terminatedEarly
    }

    public var duration: Double {
        guard let first = ticks.first, let last = ticks.last else { return 0 }
        return last.time - first.time
    }
    public var startBasePosition: [3 of Double]? { ticks.first?.basePosition }
    public var endBasePosition: [3 of Double]? { ticks.last?.basePosition }
}
