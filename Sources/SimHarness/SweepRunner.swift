// Sources/SimHarness/SweepRunner.swift

public enum SweepRunner {
    /// Runs every expanded episode in declaration order.
    ///
    /// Sequential on purpose: `Go2Simulator` wraps MuJoCo state that is
    /// not safe to share across concurrent episodes, and the first
    /// conformer constructs one per episode. Parallelism belongs behind a
    /// measured need, not a guess.
    public static func run(_ declaration: ScenarioDeclaration) -> ScenarioReport {
        let outcomes = declaration.expand().map { conditions -> EpisodeOutcome in
            do {
                let trace = try declaration.executor.run(conditions: conditions)
                var values: [String: MetricValue] = [:]
                for metric in declaration.metrics {
                    values[metric.name] = metric.reduce(trace)
                }
                return EpisodeOutcome(conditions: conditions, values: values, failure: nil)
            } catch {
                return EpisodeOutcome(
                    conditions: conditions, values: [:], failure: "\(error)")
            }
        }
        return ScenarioReport(scenarioName: declaration.name, outcomes: outcomes)
    }
}
