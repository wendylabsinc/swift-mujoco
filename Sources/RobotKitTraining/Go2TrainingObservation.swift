import MuJoCoRLEnv

/// The Go2 training environment's policy-input vector, plus the
/// reward-relevant physics state `RobotKit`'s canonical `RobotObservation`
/// deliberately excludes (Phase 1's sim-to-real types carry no notion of
/// reward or termination — those are training-task-specific).
///
/// `asArray` starts from `RobotKit.ObservationEncoder`'s raw 45-value
/// output and applies the earlier `Go2Kit` stack's proven scale factors on
/// top, at this training-only boundary — `ObservationEncoder` itself is
/// unscaled and unchanged. Four of the encoder's six segments (projected
/// gravity, commanded velocity, joint position delta, previous action) were
/// already scale 1.0 in both `Go2Kit` and `ObservationEncoder`; only base
/// angular velocity (×0.25) and joint velocity (×0.05) need scaling here.
public struct Go2TrainingObservation: ObservationEncoding, Sendable {
    /// Height of the base body above the ground plane. Not part of
    /// `asArray` — used only for fall detection.
    public let baseHeight: Double
    /// 1.0 when perfectly upright, falling toward 0 (and below) as the base
    /// tips over. Not part of `asArray` — used only for fall detection.
    public let upright: Double
    /// The base's linear velocity in its own local (body) frame. Not part
    /// of `asArray` — used only for reward (velocity-tracking).
    public let baseLinearVelocity: (Double, Double, Double)

    /// The scaled 45-value policy input vector, stored inline (fixed size,
    /// no heap allocation) following this repo's `MuJoCo.Mat3` convention.
    private let scaled: [45 of Float]

    public init(
        rawEncoded: [Float], baseHeight: Double, upright: Double,
        baseLinearVelocity: (Double, Double, Double)
    ) {
        precondition(
            rawEncoded.count == 45, "Go2TrainingObservation: expected 45 values, got \(rawEncoded.count)")
        self.scaled = [45 of Float] { i in
            switch i {
            case 0..<3: rawEncoded[i] * 0.25  // base angular velocity
            case 21..<33: rawEncoded[i] * 0.05  // joint velocity
            default: rawEncoded[i]
            }
        }
        self.baseHeight = baseHeight
        self.upright = upright
        self.baseLinearVelocity = baseLinearVelocity
    }

    /// Heap-allocating escape hatch for `ObservationEncoding`'s `[Float]`-
    /// shaped requirement — `InlineArray` has no `Collection` conformance to
    /// `.map` over directly, so this indexes it by `Int` instead (which it
    /// does support), matching `Mat3.array`'s equivalent escape hatch.
    public var asArray: [Float] {
        (0..<45).map { scaled[$0] }
    }
}
