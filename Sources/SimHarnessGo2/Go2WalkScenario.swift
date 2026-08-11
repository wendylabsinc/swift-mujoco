// Sources/SimHarnessGo2/Go2WalkScenario.swift
import Go2WalkPolicy
import Go2WalkPolicySim
import SimHarness

/// Thrown when a `Conditions.axes` entry cannot be honored as-is, rather
/// than trapping the whole process -- `SweepRunner` tolerates a single
/// episode failing, but only if that failure surfaces as a thrown error.
public struct Go2WalkScenarioError: Error, CustomStringConvertible {
    public let description: String
}

/// The ported walk-these-ways policy, walking for a budget and then
/// decelerating and lying down -- or, with no budget and
/// `maxStepsWithoutWalkBudget` set, just walking for a fixed episode
/// length throughout.
public struct Go2WalkScenario: SimScenario {
    private let modelXMLPath: String
    /// Headroom after the walk budget for deceleration (1.5s) and the
    /// lie-down (3.5s), plus slack: 250 steps = 5s at the 50Hz control
    /// rate.
    private static let tailSteps = 250
    /// Step budget used when `conditions.axes["walkSteps"]` is absent --
    /// i.e. an axis-free declaration, which never triggers the stop ramp,
    /// so the robot walks throughout. `nil` (the default) keeps this
    /// scenario's original behavior of `tailSteps` alone, which is right
    /// for `walk-then-stop`/`walk-budget-sweep`'s own "no override given"
    /// case but far too short to measure a walking speed over. A scenario
    /// parameter rather than a swept axis: the `walk-only` declaration that
    /// needs a larger value is deliberately axis-free (`axes: [:]`) --
    /// this is a fixed per-scenario constant, not something to vary
    /// per episode.
    private let maxStepsWithoutWalkBudget: Int?

    public init(modelXMLPath: String, maxStepsWithoutWalkBudget: Int? = nil) {
        self.modelXMLPath = modelXMLPath
        self.maxStepsWithoutWalkBudget = maxStepsWithoutWalkBudget
    }

    public func run(conditions: Conditions) async throws -> Trace {
        // A fresh simulator per episode: MuJoCo state is not safe to reuse
        // across episodes, and reset alone does not restore everything a
        // fall can perturb.
        let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)
        // `Int(exactly:)` rather than a manual finite-and-in-range check: a
        // non-finite or out-of-range "walkSteps" axis value must surface as
        // a thrown error, not a trap -- trapping would take down the whole
        // sweep instead of just this one episode. The manual check this
        // replaced compared against `Double(Int.max)`, which rounds UP to
        // 2^63 (not representable as `Int`) and so still trapped on exactly
        // the input it was meant to catch, e.g. `--from 9223372036854775808`.
        let walkSteps: Int?
        if let rawWalkSteps = conditions.axes["walkSteps"] {
            guard let intValue = Int(exactly: rawWalkSteps) else {
                throw Go2WalkScenarioError(
                    description:
                        "conditions.axes[\"walkSteps\"] = \(rawWalkSteps) is not representable as Int"
                )
            }
            walkSteps = intValue
        } else {
            walkSteps = nil
        }
        let maxSteps = walkSteps.map { $0 + Self.tailSteps } ?? (maxStepsWithoutWalkBudget ?? Self.tailSteps)

        // An optional "speed" axis sweeps the commanded forward velocity --
        // the same quantity go2-walk-policy-real's --speed sets. Absent
        // means the gait command's own trained value.
        let commandedSpeed: Float?
        if let rawSpeed = conditions.axes["speed"] {
            guard rawSpeed.isFinite, rawSpeed >= 0,
                rawSpeed <= Double(Go2WalkPolicyGaitCommand.cruiseXVelocity)
            else {
                throw Go2WalkScenarioError(
                    description:
                        "conditions.axes[\"speed\"] = \(rawSpeed) is outside "
                        + "0...\(Go2WalkPolicyGaitCommand.cruiseXVelocity) m/s")
            }
            commandedSpeed = Float(rawSpeed)
        } else {
            commandedSpeed = nil
        }

        return await runner.runEpisode(
            maxSteps: maxSteps, walkSteps: walkSteps, conditions: conditions,
            commandedSpeed: commandedSpeed
        ).trace
    }
}
