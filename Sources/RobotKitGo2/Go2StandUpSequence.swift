/// Brings the robot from lying flat (after MotionSwitcherClient.releaseMode())
/// to a stable, relaxed standing pose -- mirroring Unitree's own official
/// go2_stand_example.cpp exactly (same target poses, gains, and phase
/// timing -- confirmed against the actual example source, including its
/// LowCmdWrite thread period of 2ms, which is what its _duration_* fields
/// (iteration counts, not milliseconds) actually convert to), not a
/// from-scratch design. Unlike SoftStartRamp, gains are constant throughout
/// (not ramped) and there are two intermediate target poses, not one --
/// this matches what Unitree's own tested firmware examples do for this
/// specific, dynamically delicate motion.
///
/// Phase 1 interpolates from the robot's actual measured starting pose
/// (captured once, before release, and passed in at construction) to
/// targetPos1 -- mirroring go2_stand_example.cpp's own
/// `_startPos[i] = low_state.motor_state()[i].q()` capture. It does NOT
/// jump straight to targetPos1: doing so would command an instantaneous,
/// full-gain (kp=60) position step from whatever pose the robot actually
/// started in, which for a robot hung up with legs hanging free (this
/// plan's own first staged real-hardware test) could be a large step,
/// applied all at once.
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
    // go2_stand_example.cpp's _duration_1/_duration_2/_duration_3 (500,
    // 500, 1000) are iteration counts of its LowCmdWrite thread, which
    // runs every 2ms (CreateRecurrentThreadEx's period argument is
    // microseconds -- 2000us -- matching the class's own `dt = 0.002`
    // declaration). So the real durations are 500*2ms=1.0s, 500*2ms=1.0s,
    // 1000*2ms=2.0s -- not 500ms/500ms/1000ms. (Its _duration_4/_percent_4
    // phase, transitioning to _targetPos_3, is intentionally not ported --
    // see this plan's design non-goals.)
    private static let phase1Duration: Double = 1.0
    private static let phase2Duration: Double = 1.0
    private static let phase3Duration: Double = 2.0

    private let startPose: [Double]

    public var totalDuration: Double { Self.phase1Duration + Self.phase2Duration + Self.phase3Duration }

    /// - Parameter startPose: the robot's actual measured joint positions
    ///   (12, unitreeOrder) at the moment this sequence begins -- phase 1
    ///   interpolates from this pose, not from `targetPos1` directly.
    public init(startPose: [Double]) {
        precondition(
            startPose.count == 12,
            "startPose must have 12 entries (Go2JointMap.unitreeOrder), got \(startPose.count)")
        self.startPose = startPose
    }

    /// - Returns: joint positions (12, unitreeOrder), and the constant
    ///   kp/kd to use for this whole sequence.
    public func command(elapsed: Double) -> (positions: [Double], kp: Double, kd: Double) {
        let clampedElapsed = max(0, elapsed)
        let positions: [Double]
        if clampedElapsed < Self.phase1Duration {
            let progress = clampedElapsed / Self.phase1Duration
            positions = zip(startPose, Self.targetPos1).map { start, end in
                start + (end - start) * progress
            }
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
