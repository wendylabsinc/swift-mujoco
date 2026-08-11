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
    /// A per-episode summary of the joint-pose jitter magnitude actually
    /// drawn -- descriptive only. The perturbation itself is
    /// `jointPoseOffsets`; a runner must not re-derive jitter from this
    /// field (or from `seed`), since doing so replays the exact RNG stream
    /// `derive` already consumed and correlates the offsets with the other
    /// axes.
    public var jointPoseJitter: Double
    public var baseHeightJitter: Double
    public var yawJitter: Double
    /// Per-joint starting-pose offsets (radians, 12, `Go2JointMap.unitreeOrder`).
    /// Drawn here rather than in a runner so that `derive` remains the single
    /// source of randomness -- a runner re-seeding from `seed` would replay the
    /// stream these were drawn from, correlating the first joints with the
    /// other axes.
    public var jointPoseOffsets: [Double]

    public init(
        seed: UInt64, axes: [String: Double], jointPoseJitter: Double,
        baseHeightJitter: Double, yawJitter: Double, jointPoseOffsets: [Double]
    ) {
        self.seed = seed
        self.axes = axes
        self.jointPoseJitter = jointPoseJitter
        self.baseHeightJitter = baseHeightJitter
        self.yawJitter = yawJitter
        self.jointPoseOffsets = jointPoseOffsets
    }

    /// Pure: the same (seed, axes, bounds) always yields the same value.
    /// Nothing here may read a clock, a global RNG, or the environment.
    public static func derive(
        seed: UInt64, axes: [String: Double], bounds: JitterBounds
    ) -> Conditions {
        var generator = SeededGenerator(seed: seed)
        let jointPoseJitter = generator.symmetricJitter(magnitude: bounds.jointPose)
        let baseHeightJitter = generator.symmetricJitter(magnitude: bounds.baseHeight)
        let yawJitter = generator.symmetricJitter(magnitude: bounds.yaw)
        // Twelve independent draws, continuing the same stream -- this is
        // why the offsets must be drawn here and not in a runner that
        // re-seeds from `seed`: re-seeding would restart the stream at
        // index 0 and reproduce exactly the three draws above.
        let jointPoseOffsets = (0..<12).map { _ in
            generator.symmetricJitter(magnitude: bounds.jointPose)
        }
        return Conditions(
            seed: seed,
            axes: axes,
            jointPoseJitter: jointPoseJitter,
            baseHeightJitter: baseHeightJitter,
            yawJitter: yawJitter,
            jointPoseOffsets: jointPoseOffsets)
    }
}
