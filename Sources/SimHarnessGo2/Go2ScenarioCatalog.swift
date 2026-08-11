// Sources/SimHarnessGo2/Go2ScenarioCatalog.swift
import SimHarness

/// The scenarios `sim` knows how to run, given the resolved path to the Go2
/// MuJoCo model. Kept here rather than in the `sim` executable -- which has
/// no test target -- so what each scenario measures (axes, seed count,
/// jitter, metrics) is pinned by a test, not only by running the binary.
public enum Go2ScenarioCatalog {
    public static func declarations(modelXMLPath: String) -> [ScenarioDeclaration] {
        [
            ScenarioDeclaration(
                name: "walk-then-stop",
                executor: Go2WalkScenario(modelXMLPath: modelXMLPath),
                axes: ["walkSteps": .range(108...140, by: 2)],
                seeds: 1...5,
                jitter: .default,
                metrics: [.forwardDistance, .fell, .finalBaseHeight, .peakJointVelocity]),
            // Renamed from "walk-only": every episode here has a walkSteps
            // budget, so it decelerates and folds like walk-then-stop -- it
            // was never actually walk-only. See the real "walk-only" below.
            ScenarioDeclaration(
                name: "walk-budget-sweep",
                executor: Go2WalkScenario(modelXMLPath: modelXMLPath),
                axes: ["walkSteps": .range(50...500, by: 50)],
                seeds: 1...1,
                jitter: .none,
                metrics: [.forwardDistance, .fell, .episodeDuration]),
            // Genuinely axis-free: no "walkSteps" axis means Go2WalkScenario
            // never sets a walk budget, so the stop ramp/lie-down never
            // triggers and the policy walks for the whole episode -- the
            // measurement a walking-speed metric actually needs.
            // `maxStepsWithoutWalkBudget` supplies the step count an
            // axis-free declaration otherwise has no way to reach (see the
            // doc on that parameter): 300 steps is 6s at the 50Hz control
            // rate, comfortably past the policy's ramp-up and long enough to
            // measure a settled walking speed.
            // Sweeps the commanded forward velocity -- the same knob
            // go2-walk-policy-real's --speed turns -- so that flag maps to a
            // measured actual speed rather than a guess. Axis-free of
            // walkSteps on purpose: no stop maneuver, so forwardDistance over
            // episodeDuration is the cruising speed itself.
            ScenarioDeclaration(
                name: "speed-sweep",
                executor: Go2WalkScenario(modelXMLPath: modelXMLPath, maxStepsWithoutWalkBudget: 300),
                axes: ["speed": .values([0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5])],
                seeds: 1...1,
                jitter: .none,
                metrics: [.forwardDistance, .fell, .episodeDuration, .finalBaseHeight]),
            ScenarioDeclaration(
                name: "walk-only",
                executor: Go2WalkScenario(modelXMLPath: modelXMLPath, maxStepsWithoutWalkBudget: 300),
                axes: [:],
                seeds: 1...1,
                jitter: .none,
                metrics: [.forwardDistance, .fell, .episodeDuration]),
        ]
    }
}
