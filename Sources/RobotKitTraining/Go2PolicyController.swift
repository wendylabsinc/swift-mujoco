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
///
/// Also corrects a mismatch between `RobotRuntime.tick` and
/// `Go2TrainingEnv.act` that this type is uniquely positioned to fix.
/// `RobotRuntime.tick` calls `encoder.noteAction(action)` with the *same*
/// value `act` returns here — the per-joint-*scaled* action, since that's
/// what `ActionDecoder(scale: 1.0, ...)` needs — so observation indices
/// `33..<45` (the "previous action" segment) end up holding the scaled
/// command actually sent to the actuators. But `Go2TrainingEnv.act`
/// deliberately notes the *raw* (unscaled) policy mean instead (see its own
/// doc comment): indices `33..<45` are meant to carry the policy's own last
/// output, not the scaled command applied. `RobotRuntime` cannot be changed
/// (out of scope) and has no way to distinguish these two uses of a single
/// returned value, so this controller tracks the raw action itself and
/// splices it into the incoming observation before scaling and forwarding,
/// overriding whatever `RobotRuntime`'s own (incorrectly-scaled)
/// `noteAction` call stored — keeping inference faithful to what the policy
/// was actually trained against.
public struct Go2PolicyController: Controller {
    public let weights: PolicyWeights
    /// The raw (pre-action-scale) policy output from the previous tick.
    /// `RobotRuntime.tick` feeds `ObservationEncoder.noteAction` the value
    /// this `act` returns — which is the per-joint-*scaled* action, since
    /// that's what `ActionDecoder(scale: 1.0, ...)` needs — but
    /// `Go2TrainingEnv.act` deliberately notes the *raw* policy mean instead
    /// (see its own doc comment), since indices `33..<45` are meant to carry
    /// the policy's own last output, not the scaled command actually applied
    /// to the actuators. `RobotRuntime` has no way to distinguish these two
    /// uses of a single returned value, so this splices the correct raw
    /// value into the observation here instead, overriding whatever
    /// `RobotRuntime`'s own (incorrectly-scaled) `noteAction` call stored.
    private var lastRawAction = [Float](repeating: 0, count: 12)

    public init(weights: PolicyWeights) {
        self.weights = weights
    }

    public mutating func act(observation: [Float]) -> [Float] {
        var corrected = observation
        corrected.replaceSubrange(33..<45, with: lastRawAction)
        let scaled = Go2PolicyScaling.scaleObservation(corrected)
        let (mean, _) = policyForward(weights, observation: scaled)
        precondition(
            mean.count == Go2TrainingEnv.actionScale.count,
            "Go2PolicyController: policy action count (\(mean.count)) does not match "
                + "Go2TrainingEnv.actionScale.count (\(Go2TrainingEnv.actionScale.count))")
        lastRawAction = mean
        return (0..<mean.count).map { Float(Go2TrainingEnv.actionScale[$0]) * mean[$0] }
    }

    public mutating func reset() {
        lastRawAction = [Float](repeating: 0, count: 12)
    }
}
