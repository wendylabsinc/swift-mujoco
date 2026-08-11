// Sources/SimHarnessGo2/Go2WalkScenario.swift
import Go2WalkPolicySim
import SimHarness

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
        let walkSteps = conditions.axes["walkSteps"].map { Int($0) }
        let maxSteps = (walkSteps ?? 0) + Self.tailSteps
        return runner.runEpisode(
            maxSteps: maxSteps, walkSteps: walkSteps, conditions: conditions
        ).trace
    }
}
