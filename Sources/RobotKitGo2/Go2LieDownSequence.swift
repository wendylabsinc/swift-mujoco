/// Brings the robot from a walking gait down to resting folded on the
/// ground -- `Go2StandUpSequence` run backwards, with the gain change the
/// reverse direction needs.
///
/// This exists so a bounded walk can end itself in a state where losing
/// torque costs nothing. Simply ceasing to publish (what the fall detector
/// and Ctrl-C do) leaves the robot holding whatever mid-stride pose the
/// gait was in until the firmware's command timeout, which from a dynamic
/// trot is likely to topple it. Ending folded on the floor means the
/// eventual torque loss is a non-event.
///
/// Phase 1 also blends the PD gains from whatever the policy was running
/// (kp=22, kd=0.5 for the ported walk policy) to the stand-up sequence's
/// much stiffer kp=60, kd=5. Stepping straight from one to the other at
/// takeover is a 10x jump in damping applied in a single control tick --
/// the same class of discontinuity that had to be removed from the
/// stand-up handoff twice (see the kd-discontinuity fixes in this
/// directory's history). Positions and gains therefore start at exactly
/// what the caller was already commanding.
///
/// The floor pose is `Go2StandUpSequence.targetPos1`, i.e. the tucked
/// configuration Unitree's own `go2_stand_example.cpp` passes *through* on
/// the way up from lying. Retracing their tested path downward beats
/// inventing a lie-down posture.
///
/// All positions are in `Go2JointMap.unitreeOrder` (FR, FL, RR, RL x
/// hip/thigh/calf).
public struct Go2LieDownSequence {
    /// Blend the walking pose into the stand, and the policy's gains into
    /// the stand-up gains.
    private static let settleDuration: Double = 1.0
    /// Hold the stand, letting the gait's momentum bleed off before the
    /// legs start folding underneath it.
    private static let holdStandDuration: Double = 0.5
    /// Fold from the stand down to the floor. The longest phase: this is
    /// the one lowering the robot's mass.
    private static let foldDuration: Double = 1.5
    /// Hold folded, so the robot is settled before the caller stops
    /// publishing.
    private static let holdFoldedDuration: Double = 0.5

    private let startPose: [Double]
    private let startKp: Double
    private let startKd: Double

    public var totalDuration: Double {
        Self.settleDuration + Self.holdStandDuration + Self.foldDuration + Self.holdFoldedDuration
    }

    /// - Parameters:
    ///   - startPose: the joint positions the caller is currently
    ///     commanding (12, `Go2JointMap.unitreeOrder`) -- not a measured
    ///     pose. Interpolating away from the commanded pose is what makes
    ///     the handoff free of a step input.
    ///   - startKp: the kp the caller is currently commanding.
    ///   - startKd: the kd the caller is currently commanding.
    public init(startPose: [Double], startKp: Double, startKd: Double) {
        precondition(
            startPose.count == 12,
            "startPose must have 12 entries (Go2JointMap.unitreeOrder), got \(startPose.count)")
        self.startPose = startPose
        self.startKp = startKp
        self.startKd = startKd
    }

    /// - Returns: joint positions (12, `unitreeOrder`) and the kp/kd to
    ///   publish with them. Elapsed times past `totalDuration` keep
    ///   returning the folded pose.
    public func command(elapsed: Double) -> (positions: [Double], kp: Double, kd: Double) {
        let clampedElapsed = max(0, elapsed)
        let standPose = Go2StandUpSequence.targetPos2
        let floorPose = Go2StandUpSequence.targetPos1

        if clampedElapsed < Self.settleDuration {
            let progress = clampedElapsed / Self.settleDuration
            let positions = zip(startPose, standPose).map { start, end in
                start + (end - start) * progress
            }
            return (
                positions,
                startKp + (Go2StandUpSequence.kp - startKp) * progress,
                startKd + (Go2StandUpSequence.kd - startKd) * progress
            )
        }

        let afterSettle = clampedElapsed - Self.settleDuration
        if afterSettle < Self.holdStandDuration {
            return (standPose, Go2StandUpSequence.kp, Go2StandUpSequence.kd)
        }

        let afterHold = afterSettle - Self.holdStandDuration
        if afterHold < Self.foldDuration {
            let progress = afterHold / Self.foldDuration
            let positions = zip(standPose, floorPose).map { start, end in
                start + (end - start) * progress
            }
            return (positions, Go2StandUpSequence.kp, Go2StandUpSequence.kd)
        }

        return (floorPose, Go2StandUpSequence.kp, Go2StandUpSequence.kd)
    }
}
