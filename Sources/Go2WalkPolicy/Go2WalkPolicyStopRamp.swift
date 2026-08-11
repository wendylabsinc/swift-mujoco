/// Brings the walking policy to a stationary stand by commanding it to
/// slow down, rather than by taking control away from it.
///
/// **Why this exists.** Handing a mid-stride trot straight to a lie-down
/// sequence topples the robot: measured in sim across 17 walk budgets
/// between 2.16s and 2.80s, 6 of them (35%) ended with the robot pitched
/// forward past the fall detector's threshold, and the surviving folds
/// scattered their final position across a 1.45m range. The robot is
/// moving at ~0.68 m/s with its mass over planted feet; a symmetric stand
/// pose commanded at an arbitrary point in the gait cycle removes the
/// support that was holding that momentum up.
///
/// Commanding a lower forward velocity is not a workaround for the policy
/// -- it is what the policy is *for*. `walk-these-ways` was trained across
/// velocity commands including near-zero, so "stand still" is a behavior
/// it already has. Deceleration therefore happens inside the trained
/// distribution, using the gait the policy chooses for it, and only a
/// stationary, balanced robot is handed to `Go2LieDownSequence`.
public struct Go2WalkPolicyStopRamp {
    /// Time spent easing the commanded forward velocity to zero.
    public static let decelerationDuration: Double = 1.0
    /// Time held at zero afterwards, so the policy settles into a
    /// stationary stand instead of being interrupted while still
    /// converging toward one.
    public static let settleDuration: Double = 0.5

    public var totalDuration: Double { Self.decelerationDuration + Self.settleDuration }

    /// The velocity this ramp eases down FROM -- whatever the run is
    /// actually cruising at, which is not necessarily the gait command's
    /// built-in 1.5.
    ///
    /// Reading the fixed value while a run cruises slower would make the
    /// "deceleration" accelerate the robot up to 1.5 first, which is both
    /// the opposite of stopping and most dangerous in exactly the
    /// calm-walk case a lower cruise exists to serve.
    private let cruiseXVelocity: Float

    /// - Parameter cruiseXVelocity: the forward velocity the run has been
    ///   commanding. Defaults to the gait command's own, so existing
    ///   callers are unaffected. Zero is meaningful: a run standing in
    ///   place has nothing to decelerate, and the ramp is then flat.
    public init(cruiseXVelocity: Float = Go2WalkPolicyGaitCommand.cruiseXVelocity) {
        self.cruiseXVelocity = cruiseXVelocity
    }

    /// - Returns: the forward velocity to place at index 0 of the command
    ///   vector this tick, easing from the cruising command to zero.
    public func commandedXVelocity(elapsed: Double) -> Float {
        let clampedElapsed = max(0, elapsed)
        guard clampedElapsed < Self.decelerationDuration else { return 0 }
        let progress = Float(clampedElapsed / Self.decelerationDuration)
        return cruiseXVelocity * (1 - progress)
    }

    /// Whether the robot can be considered stationary and ready to be
    /// handed over to a lie-down.
    public func isComplete(elapsed: Double) -> Bool {
        elapsed >= totalDuration
    }
}
