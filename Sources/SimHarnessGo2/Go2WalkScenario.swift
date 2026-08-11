// Sources/SimHarnessGo2/Go2WalkScenario.swift
import Go2WalkPolicySim
import SimHarness

/// Thrown when a `Conditions.axes` entry cannot be honored as-is, rather
/// than trapping the whole process -- `SweepRunner` tolerates a single
/// episode failing, but only if that failure surfaces as a thrown error.
public struct Go2WalkScenarioError: Error, CustomStringConvertible {
    public let description: String
}

/// The ported walk-these-ways policy, walking for a budget and then
/// decelerating and lying down.
public struct Go2WalkScenario: SimScenario {
    public let name = "walk-then-stop"
    private let modelXMLPath: String
    /// Headroom after the walk budget for deceleration (1.5s) and the
    /// lie-down (3.5s), plus slack: 250 steps = 5s at the 50Hz control
    /// rate.
    private static let tailSteps = 250

    public init(modelXMLPath: String) {
        self.modelXMLPath = modelXMLPath
    }

    public func run(conditions: Conditions) throws -> Trace {
        // A fresh simulator per episode: MuJoCo state is not safe to reuse
        // across episodes, and reset alone does not restore everything a
        // fall can perturb.
        let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
        // A finite-and-in-range check rather than a bare Int($0): a
        // non-finite or out-of-range "walkSteps" axis value must surface as
        // a thrown error, not a trap -- trapping would take down the whole
        // sweep instead of just this one episode.
        let walkSteps: Int?
        if let rawWalkSteps = conditions.axes["walkSteps"] {
            guard rawWalkSteps.isFinite,
                rawWalkSteps >= Double(Int.min), rawWalkSteps <= Double(Int.max)
            else {
                throw Go2WalkScenarioError(
                    description:
                        "conditions.axes[\"walkSteps\"] = \(rawWalkSteps) is not representable as Int"
                )
            }
            walkSteps = Int(rawWalkSteps)
        } else {
            walkSteps = nil
        }
        let maxSteps = (walkSteps ?? 0) + Self.tailSteps
        return runner.runEpisode(
            maxSteps: maxSteps, walkSteps: walkSteps, conditions: conditions
        ).trace
    }
}
