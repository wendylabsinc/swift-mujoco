/// The three command dimensions callers actually vary: forward/lateral
/// velocity and yaw rate. Everything else in the policy's 15-dim command
/// (gait frequency, phase/offset/bound, duty cycle, footswing height, body
/// pitch/roll, stance width/length, body height) stays fixed at the port's
/// validated trotting values in `Go2WalkPolicyGaitCommand` — this type
/// deliberately does not touch or duplicate those.
public struct Go2WalkPolicyVelocityCommand: Sendable, Equatable {
    public var forwardVelocity: Float
    public var lateralVelocity: Float
    public var yawVelocity: Float

    public init(forwardVelocity: Float = 1.5, lateralVelocity: Float = 0, yawVelocity: Float = 0) {
        self.forwardVelocity = forwardVelocity
        self.lateralVelocity = lateralVelocity
        self.yawVelocity = yawVelocity
    }

    /// Bit-identical to `Go2WalkPolicyGaitCommand.raw[0...2]` before this
    /// type existed -- go2-walk-policy-real's validated forward-only trot.
    public static let trotForward = Go2WalkPolicyVelocityCommand()
}
