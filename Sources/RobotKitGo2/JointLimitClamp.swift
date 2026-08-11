// Sources/RobotKitGo2/JointLimitClamp.swift

/// Clamps commanded joint positions to each joint's known-safe range,
/// independent of whatever the real robot's own firmware enforces — a
/// second, independent layer specifically against bugs in this codebase (a
/// bad interpolation, a NaN) reaching the robot.
public enum JointLimitClamp {
    /// Per-joint `(min, max)` position limits in canonical (Unitree/
    /// firmware: FR, FL, RR, RL) order, read directly from the real
    /// Menagerie `go2.xml` model's `<default class="...">` joint `range`
    /// attributes (verified 2026-08-08 against the actual XML, not from
    /// memory or a derived value): hip (`abduction` class) is ±1.0472 rad on
    /// every leg; thigh differs FRONT vs. REAR (`front_hip` class:
    /// -1.5708...3.4907; `back_hip` class: -0.5236...4.5379 — these are NOT
    /// the same range, and collapsing them to one shared thigh range would
    /// be silently wrong for whichever pair it didn't come from); calf
    /// (`knee` class) is -2.7227...-0.83776 on every leg.
    public static let limits: [(min: Double, max: Double)] = [
        (-1.0472, 1.0472),  // 0: FR_hip
        (-1.5708, 3.4907),  // 1: FR_thigh (front_hip)
        (-2.7227, -0.83776),  // 2: FR_calf
        (-1.0472, 1.0472),  // 3: FL_hip
        (-1.5708, 3.4907),  // 4: FL_thigh (front_hip)
        (-2.7227, -0.83776),  // 5: FL_calf
        (-1.0472, 1.0472),  // 6: RR_hip
        (-0.5236, 4.5379),  // 7: RR_thigh (back_hip)
        (-2.7227, -0.83776),  // 8: RR_calf
        (-1.0472, 1.0472),  // 9: RL_hip
        (-0.5236, 4.5379),  // 10: RL_thigh (back_hip)
        (-2.7227, -0.83776),  // 11: RL_calf
    ]

    /// How far a *measured* joint position may sit outside `limits` and
    /// still be believed.
    ///
    /// `limits` describes what this codebase is willing to COMMAND, read
    /// from the Menagerie model. It does not describe what the hardware can
    /// physically reach, and the two differ: measured on a real Go2 lying
    /// folded on the ground (2026-08-11), all four calves rested at
    /// -2.768...-2.775, roughly 0.05 rad beyond the model's -2.7227 lower
    /// limit, and Unitree's own calf range reaches about -2.82. Validating
    /// an observation against command limits refused to start a robot that
    /// was sitting in a perfectly ordinary resting pose.
    ///
    /// 0.15 rad (8.6 degrees) covers that model-versus-hardware gap with
    /// margin while still rejecting the reads this check exists for: an
    /// all-zero `LowState` puts every calf 0.84 rad above its upper limit.
    public static let measuredPoseTolerance: Double = 0.15

    /// Judges whether a pose read back from the robot is believable.
    ///
    /// Deliberately separate from `clamp`: a measured pose is an
    /// observation and may legitimately sit outside the command range,
    /// whereas anything on its way to a motor must not. Callers using a
    /// measured pose as an interpolation origin should run it through
    /// `clamp` afterwards — that keeps every commanded value inside
    /// `limits` while costing ~0.05 rad of fidelity at the origin.
    ///
    /// - Returns: one entry per implausible joint, empty when the pose is
    ///   believable.
    public static func implausibleMeasuredJoints(
        _ positions: [Double]
    ) -> [(index: Int, position: Double, reason: String)] {
        precondition(
            positions.count == limits.count,
            "JointLimitClamp: expected \(limits.count) positions, got \(positions.count)")
        return zip(positions, limits).enumerated().compactMap { index, pair in
            let (position, limit) = pair
            guard position.isFinite else { return (index, position, "not finite") }
            let low = limit.min - measuredPoseTolerance
            let high = limit.max + measuredPoseTolerance
            guard position >= low, position <= high else {
                return (
                    index, position,
                    "outside [\(low), \(high)] (command limits [\(limit.min), \(limit.max)] "
                        + "widened by \(measuredPoseTolerance) rad for a measured pose)"
                )
            }
            return nil
        }
    }

    public static func clamp(_ positions: [Double]) -> [Double] {
        precondition(
            positions.count == limits.count,
            "JointLimitClamp: expected \(limits.count) positions, got \(positions.count)")
        return zip(positions, limits).map { position, limit in
            precondition(
                position.isFinite,
                "JointLimitClamp: commanded position is NaN or infinite — refusing to clamp it")
            return min(max(position, limit.min), limit.max)
        }
    }
}
