/// The fixed "trot forward" command this port always uses — see
/// docs/superpowers/specs/2026-08-09-go2-walk-policy-port-design.md for why
/// these exact values (trotting, not the source repo's own "pronking" eval
/// default, which does not produce forward motion). Not exposed as CLI
/// flags for this first version (YAGNI).
public enum Go2WalkPolicyGaitCommand {
    /// The 15-dim command vector, BEFORE `scale` is applied. Trotting is
    /// `[phase, offset, bound] = [0.5, 0, 0]` at indices 5/6/7 — the source
    /// repo's `play.py`: `gaits = {"trotting": [0.5, 0, 0], ...}`.
    public static let raw: [Float] = [
        1.5,  // 0: x velocity (m/s)
        0.0,  // 1: y velocity
        0.0,  // 2: yaw velocity
        0.0,  // 3: body height
        3.0,  // 4: gait frequency (Hz)
        0.5,  // 5: phase (trot)
        0.0,  // 6: offset
        0.0,  // 7: bound
        0.5,  // 8: duration / duty cycle
        0.08,  // 9: footswing height
        0.0,  // 10: body pitch
        0.0,  // 11: body roll
        0.25,  // 12: stance width
        0.0,  // 13: stance length
        0.0,  // 14: aux reward coefficient (training-only artifact, unused)
    ]

    /// Per-index scale applied before the command enters the observation
    /// vector — see the design spec's command table.
    public static let scale: [Float] = [
        2.0, 2.0, 0.25, 2.0, 1.0, 1.0, 1.0, 1.0, 1.0, 0.15, 0.3, 0.3, 1.0, 1.0, 1.0,
    ]

    /// `raw * scale`, ready to be concatenated into the observation vector.
    public static var scaled: [Float] { zip(raw, scale).map(*) }

    /// Named accessors for the indices callers actually read directly,
    /// instead of inlining `raw[4]`/`raw[5]`/`raw[6]`/`raw[7]` magic indices
    /// at each call site (`Go2WalkPolicyGaitClock`,
    /// `Go2WalkPolicyObservationBuilder`). Names match this file's own
    /// table comment above.
    public static var gaitFrequencyHz: Float { raw[4] }
    public static var phase: Float { raw[5] }
    public static var offset: Float { raw[6] }
    public static var bound: Float { raw[7] }
}
