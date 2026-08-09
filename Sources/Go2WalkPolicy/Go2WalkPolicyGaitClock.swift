import Foundation

/// Computes each foot's phase-in-turns for the observation's `clock_inputs`
/// term. `gaitIndex(t) = fmod(t * gaitFrequencyHz, 1.0)`; each foot adds its
/// configured phase/offset/bound term from `Go2WalkPolicyGaitCommand`.
/// Trotting's `[phase=0.5, offset=0, bound=0]` gives FL+RR synced 180°
/// apart from FR+RL — a diagonal trot, not four legs moving together.
public enum Go2WalkPolicyGaitClock {
    /// FL, FR, RL, RR order (`Go2JointMap.mujocoOrder`'s leg order).
    public static func footPhases(elapsedSeconds: Double, gaitFrequencyHz: Float) -> [Float] {
        let gaitIndex = Float((elapsedSeconds * Double(gaitFrequencyHz)).truncatingRemainder(dividingBy: 1.0))
        let phase: Float = Go2WalkPolicyGaitCommand.raw[5]
        let offset: Float = Go2WalkPolicyGaitCommand.raw[6]
        let bound: Float = Go2WalkPolicyGaitCommand.raw[7]
        func wrap(_ x: Float) -> Float {
            let w = x.truncatingRemainder(dividingBy: 1.0)
            return w < 0 ? w + 1 : w
        }
        return [
            wrap(gaitIndex + phase + offset + bound),  // FL
            wrap(gaitIndex + offset),  // FR
            wrap(gaitIndex + bound),  // RL
            wrap(gaitIndex + phase),  // RR
        ]
    }

    /// `sin(2*pi*phase)` for each foot — the observation's `clock_inputs`.
    public static func clockInputs(elapsedSeconds: Double, gaitFrequencyHz: Float) -> [Float] {
        footPhases(elapsedSeconds: elapsedSeconds, gaitFrequencyHz: gaitFrequencyHz)
            .map { Foundation.sinf(2 * Float.pi * $0) }
    }
}
