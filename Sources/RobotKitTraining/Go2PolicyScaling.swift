/// The observation-scale factors a policy sees at both training and
/// inference time — extracted from `Go2TrainingObservation`'s init so
/// `go2-policy-demo`'s inference-time `Controller` can apply the exact same
/// scaling `Go2TrainingObservation` applies during training, rather than
/// duplicating these numbers in two places that could silently drift apart.
public enum Go2PolicyScaling {
    /// Applies the earlier `Go2Kit` stack's proven scale factors to
    /// `RobotKit.ObservationEncoder`'s raw 45-value output: ×0.25 on base
    /// angular velocity (indices `0..<3`), ×0.05 on joint velocity (indices
    /// `21..<33`), unscaled elsewhere (projected gravity, commanded
    /// velocity, joint position delta, and previous action were already
    /// scale 1.0 in both `Go2Kit` and `ObservationEncoder`).
    public static func scaleObservation(_ raw: [Float]) -> [Float] {
        precondition(
            raw.count == 45, "Go2PolicyScaling.scaleObservation: expected 45 values, got \(raw.count)")
        return raw.enumerated().map { i, value in
            switch i {
            case 0..<3: value * 0.25
            case 21..<33: value * 0.05
            default: value
            }
        }
    }
}
