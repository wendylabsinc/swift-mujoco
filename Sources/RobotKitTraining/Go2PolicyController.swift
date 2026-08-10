// Sources/RobotKitTraining/Go2PolicyController.swift
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2

/// Runs a trained policy's mean action at inference time — no exploration
/// noise, matching how `go2-locomotion-demo`'s own inference loop already
/// uses `policyForward`.
///
/// Returns the policy's raw mean unscaled: per-joint action scaling is
/// `ActionDecoder`'s job (construct it with `scale: Go2TrainingEnv.actionScale`),
/// not this controller's. That keeps a single `Controller.act` return value
/// correct for both of `RobotRuntime.tick`'s uses of it — decoding into a
/// command, and being noted into `ObservationEncoder`'s "previous action"
/// history — where `Go2TrainingEnv.act` also notes the raw mean. Before
/// `ActionDecoder` supported a per-joint scale, this controller had to scale
/// the action itself to satisfy the decoder, which corrupted what
/// `RobotRuntime` stored as history and forced this type to separately track
/// and splice the raw mean back in — see git history for that workaround.
public struct Go2PolicyController: Controller {
    public let weights: PolicyWeights

    public init(weights: PolicyWeights) {
        self.weights = weights
    }

    public mutating func act(observation: [Float]) -> [Float] {
        let scaled = Go2PolicyScaling.scaleObservation(observation)
        let (mean, _) = policyForward(weights, observation: scaled)
        precondition(
            mean.count == Go2Adapter.jointCount,
            "Go2PolicyController: policy action count (\(mean.count)) does not match "
                + "Go2Adapter.jointCount (\(Go2Adapter.jointCount)) — checkpoint dimension mismatch")
        return mean
    }

    public mutating func reset() {}
}
