/// Converts the network's 12 raw action outputs into joint-position
/// targets, in `Go2JointMap.mujocoOrder` (FL, FR, RL, RR × hip/thigh/calf —
/// the policy's native order, NOT `Go2JointMap.unitreeOrder`; callers at
/// the sim/real boundary are responsible for permuting).
public enum Go2WalkPolicyAction {
    public static let clipMagnitude: Float = 10.0
    public static let scale: Float = 0.25
    public static let hipScaleReduction: Float = 0.5
    /// This checkpoint's own PD gains (see the design spec's "known fidelity
    /// gap" note on `control_type = "actuator_net"` vs. plain PD control).
    /// Shared by `Go2WalkPolicySimRunner` and `go2-walk-policy-real` so the
    /// two command paths can't silently drift apart.
    public static let pdGainKp: Double = 22
    public static let pdGainKd: Double = 0.5
    /// 50 Hz -- the control rate this policy was trained at. Shared by
    /// `Go2WalkPolicySimRunner` and `go2-walk-policy-real`.
    public static let controlPeriodSeconds: Double = 0.02
    /// FL_hip, FR_hip, RL_hip, RR_hip — indices 0, 3, 6, 9 in mujocoOrder.
    public static let hipIndices: Set<Int> = [0, 3, 6, 9]
    /// FL_hip, FL_thigh, FL_calf, FR_hip, FR_thigh, FR_calf, RL_hip,
    /// RL_thigh, RL_calf, RR_hip, RR_thigh, RR_calf — this checkpoint's own
    /// Go2-specific default pose (NOT uniform across legs: RL/RR thighs are
    /// 1.0, not 0.8 — a genuine tweak over the original Go1 defaults).
    public static let defaultJointPositions: [Float] = [
        0.1, 0.8, -1.5,
        -0.1, 0.8, -1.5,
        0.1, 1.0, -1.5,
        -0.1, 1.0, -1.5,
    ]

    /// Clips the network's raw output to ±10 — this clipped value (NOT the
    /// raw network output, and NOT the final joint target) is what feeds
    /// back into the next step's observation as `actions`/`last_actions`.
    public static func clipped(_ rawActions: [Float]) -> [Float] {
        precondition(rawActions.count == 12)
        return rawActions.map { max(-clipMagnitude, min(clipMagnitude, $0)) }
    }

    /// Converts already-clipped actions (see `clipped(_:)`) into joint
    /// targets: `clipped * scale [* hipScaleReduction for hips] + default`.
    public static func jointTargets(clippedActions: [Float]) -> [Float] {
        precondition(clippedActions.count == 12)
        return clippedActions.enumerated().map { index, clipped in
            var scaled = clipped * scale
            if hipIndices.contains(index) {
                scaled *= hipScaleReduction
            }
            return scaled + defaultJointPositions[index]
        }
    }
}
