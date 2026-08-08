// Sources/RobotKitTraining/Go2PolicyController.swift
import MuJoCoRLEnv
import RobotKit

/// Runs a trained policy's mean action at inference time — no exploration
/// noise, matching how `go2-locomotion-demo`'s own inference loop already
/// uses `policyForward`. Applies the same per-joint action scale
/// `Go2TrainingEnv` applies during training before returning, so a
/// `RobotRuntime<Go2PolicyController>` can hand the result straight to an
/// `ActionDecoder(scale: 1.0, ...)` unchanged — matching the "pre-multiply
/// the action, don't modify `ActionDecoder`" pattern `Go2TrainingEnv`
/// itself established.
public struct Go2PolicyController: Controller {
    public let weights: PolicyWeights

    public init(weights: PolicyWeights) {
        self.weights = weights
    }

    public mutating func act(observation: [Float]) -> [Float] {
        let scaled = Go2PolicyScaling.scaleObservation(observation)
        let (mean, _) = policyForward(weights, observation: scaled)
        precondition(
            mean.count == Go2TrainingEnv.actionScale.count,
            "Go2PolicyController: policy action count (\(mean.count)) does not match "
                + "Go2TrainingEnv.actionScale.count (\(Go2TrainingEnv.actionScale.count))")
        return (0..<mean.count).map { Float(Go2TrainingEnv.actionScale[$0]) * mean[$0] }
    }

    public mutating func reset() {}
}
