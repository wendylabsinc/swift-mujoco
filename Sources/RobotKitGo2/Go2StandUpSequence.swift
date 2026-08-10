/// Brings the robot from lying flat (after MotionSwitcherClient.releaseMode())
/// to a stable, relaxed standing pose -- mirroring Unitree's own official
/// go2_stand_example.cpp exactly (same target poses, gains, and phase
/// timing), not a from-scratch design. Unlike SoftStartRamp, gains are
/// constant throughout (not ramped) and there are two intermediate target
/// poses, not one -- this matches what Unitree's own tested firmware
/// examples do for this specific, dynamically delicate motion.
///
/// All positions are in Go2JointMap.unitreeOrder (FR, FL, RR, RL x
/// hip/thigh/calf).
public struct Go2StandUpSequence {
    /// Extended-leg stand -- phase 1's target.
    public static let targetPos1: [Double] = [
        0.0, 1.36, -2.65,
        0.0, 1.36, -2.65,
        -0.2, 1.36, -2.65,
        0.2, 1.36, -2.65,
    ]
    /// Bent-knee relaxed stand -- phase 2's target, held through the end.
    public static let targetPos2: [Double] = [
        0.0, 0.67, -1.3,
        0.0, 0.67, -1.3,
        0.0, 0.67, -1.3,
        0.0, 0.67, -1.3,
    ]
    public static let kp: Double = 60.0
    public static let kd: Double = 5.0
    private static let phase1Duration: Double = 0.5
    private static let phase2Duration: Double = 0.5
    private static let phase3Duration: Double = 1.0

    public var totalDuration: Double { Self.phase1Duration + Self.phase2Duration + Self.phase3Duration }

    public init() {}

    /// - Returns: joint positions (12, unitreeOrder), and the constant
    ///   kp/kd to use for this whole sequence.
    public func command(elapsed: Double) -> (positions: [Double], kp: Double, kd: Double) {
        let clampedElapsed = max(0, elapsed)
        let positions: [Double]
        if clampedElapsed < Self.phase1Duration {
            positions = Self.targetPos1
        } else if clampedElapsed < Self.phase1Duration + Self.phase2Duration {
            let progress = (clampedElapsed - Self.phase1Duration) / Self.phase2Duration
            positions = zip(Self.targetPos1, Self.targetPos2).map { start, end in
                start + (end - start) * progress
            }
        } else {
            positions = Self.targetPos2
        }
        return (positions, Self.kp, Self.kd)
    }
}
