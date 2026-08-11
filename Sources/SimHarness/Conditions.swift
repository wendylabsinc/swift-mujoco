/// How far each initial-condition axis may be perturbed. Sub-projects 3
/// and 4 add dynamics and noise bounds alongside these.
public struct JitterBounds: Sendable, Codable, Equatable {
    public var jointPose: Double   // radians
    public var baseHeight: Double  // metres
    public var yaw: Double         // radians

    public init(jointPose: Double, baseHeight: Double, yaw: Double) {
        self.jointPose = jointPose
        self.baseHeight = baseHeight
        self.yaw = yaw
    }

    /// Fully deterministic -- reproduces the original single-trajectory
    /// measurements, where every episode starts from the identical pose.
    public static let none = JitterBounds(jointPose: 0, baseHeight: 0, yaw: 0)

    /// Small enough that the policy is still being asked to do the task it
    /// was trained for, large enough that a fall rate means something.
    public static let `default` = JitterBounds(jointPose: 0.05, baseHeight: 0.02, yaw: 0.10)
}

/// Everything a seed perturbs for one episode.
///
/// Sub-projects 3 and 4 add fields here (frictionScale, massScale,
/// dampingScale; observationNoise, actionDelayTicks, tickJitter).
/// Scenarios that ignore new fields keep compiling.
public struct Conditions: Sendable, Codable, Equatable {
    public var seed: UInt64
    public var axes: [String: Double]
    public var jointPoseJitter: Double
    public var baseHeightJitter: Double
    public var yawJitter: Double

    public init(
        seed: UInt64, axes: [String: Double], jointPoseJitter: Double,
        baseHeightJitter: Double, yawJitter: Double
    ) {
        self.seed = seed
        self.axes = axes
        self.jointPoseJitter = jointPoseJitter
        self.baseHeightJitter = baseHeightJitter
        self.yawJitter = yawJitter
    }

    /// Pure: the same (seed, axes, bounds) always yields the same value.
    /// Nothing here may read a clock, a global RNG, or the environment.
    public static func derive(
        seed: UInt64, axes: [String: Double], bounds: JitterBounds
    ) -> Conditions {
        var generator = SeededGenerator(seed: seed)
        return Conditions(
            seed: seed,
            axes: axes,
            jointPoseJitter: generator.symmetricJitter(magnitude: bounds.jointPose),
            baseHeightJitter: generator.symmetricJitter(magnitude: bounds.baseHeight),
            yawJitter: generator.symmetricJitter(magnitude: bounds.yaw))
    }
}
