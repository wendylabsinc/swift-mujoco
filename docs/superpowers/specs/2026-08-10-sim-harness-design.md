# Sim harness: measured behavior as a first-class artifact

## Context

Every real defect found in the walk-policy work was found by measurement,
and every measurement was expensive to set up.

The clearest example, 2026-08-10: ending a bounded walk by folding the
robot straight out of a trot toppled it in **6 of 17 walk budgets (35%)**.
Nothing in the repository could have told you that. It surfaced only
because a throwaway test file was written by hand, run once, and its
printed output read by eye — the failure was three rows into a table, and
noticing it was luck-adjacent. The same session also established that the
policy travels ~0.68 m/s despite a commanded 1.5 m/s, and that the stop
maneuver's displacement varies from 0.854m to 1.884m across budgets
differing by 0.6s. All three numbers now live in code comments and a
checklist. None of them is reproducible from the repository, because the
harness that produced them was deleted.

Three structural problems this exposes:

1. **Measurements are bespoke.** Each question needs a new file, run by
   hand, read by eye.
2. **Metrics require source changes.** `finalBaseHeightMeters` had to be
   added to `Go2WalkPolicySimResult` and threaded through its call sites
   mid-investigation, because the result type carried four scalars and the
   question needed a fifth.
3. **Nothing regresses loudly.** If the fall rate returns to 35% tomorrow,
   CI stays green. One budget (110 steps) is guarded by one test.

The evidence is also weaker than it reads. "0 of 17" is 17 samples along
*one* varied axis in a fully deterministic simulator — same initial pose,
same friction, same masses, no sensor noise, no latency. It is not 17
independent trials, and it says nothing about the real robot.

## Goal

Make "what did the robot actually do" a declared, reproducible, versioned
artifact — measured on demand, compared against a baseline, and enforced by
thresholds — for the ported walk policy, for trained checkpoints, and
eventually for training itself.

## Design reference

[ordo-one/package-benchmark](https://github.com/ordo-one/package-benchmark).
Its core insight is that a measurement harness earns its keep through
**baselines and thresholds**, not output formatting: benchmarks are
declared with per-benchmark absolute or relative threshold tolerances, PR
metrics are compared against main, and breaches fail the workflow. Its
percentile orientation (p50/p90/p99 rather than a mean) is directly
applicable to a stop maneuver whose outcome is phase-sensitive.

**Borrow the shape, not the dependency.** Its execution model is "run this
closure many times and measure how long it took," with a subprocess per
benchmark target for isolation. The unit here is "run one episode under
these conditions and record what the robot did." Expressing a parameter
sweep in terms of iteration counts would be fighting the model, and custom
metric counters alone do not bridge it.

## The program

Four sub-projects, each independently valuable, in order:

1. **Harness core** — protocol, conditions, trace, metrics, sweep,
   percentile reporting, CLI. Randomization limited to initial conditions.
2. **Baselines and thresholds** — JSON baselines, compare command, CI
   regression check.
3. **Dynamics randomization** — friction, link mass, joint damping.
4. **Sensor/actuator noise and latency** — observation noise, action
   delay, control-rate jitter.

3 and 4 are where sim-to-real prediction comes from. 1 and 2 are what make
3 and 4 measurable when they arrive. This document specifies **1** in
full, and fixes the extension points 2–4 depend on.

---

# Sub-project 1: harness core

## Architecture

```
Scenario declaration  ──►  Sweep expansion  ──►  Episode execution  ──►  Trace
   (name, axes,              (axes x seeds ->        (SimScenario           (per-tick
    metrics, thresholds)      [Conditions])           conformer)             record)
                                                                              │
                                                       Report  ◄── Metrics ◄──┘
                                              (percentiles,     (pure reductions
                                               fall rate)        over the trace)
```

### `SimScenario`

```swift
public protocol SimScenario: Sendable {
    /// Human-readable, stable across runs -- it keys baselines.
    var name: String { get }
    func run(conditions: Conditions) throws -> Trace
}
```

First conformer is `Go2WalkPolicySimRunner`. Later: a trained-checkpoint
runner, and `Go2TrainingEnv`. The protocol deliberately does not have an
associated metric type — metrics are reductions over `Trace`, so a
scenario cannot restrict which questions may be asked of its episodes.

### `Conditions`

One value type describing everything a seed perturbs. Sub-projects 3 and 4
add fields; scenarios that ignore new fields keep compiling.

```swift
public struct Conditions: Sendable, Codable {
    public var seed: UInt64
    /// Named sweep axis values, e.g. ["walkSteps": 110].
    public var axes: [String: Double]

    // Sub-project 1: initial-condition randomization.
    public var jointPoseJitter: Double     // radians, symmetric
    public var baseHeightJitter: Double    // metres, symmetric
    public var yawJitter: Double           // radians, symmetric

    // Sub-project 3 adds: frictionScale, massScale, dampingScale.
    // Sub-project 4 adds: observationNoise, actionDelayTicks, tickJitter.
}
```

**Seed-to-conditions is a pure, documented function.** Given a seed and the
sweep declaration, the concrete perturbations are fully determined. This is
the property that makes a failing episode actionable: the failure report
carries the seed, and re-running that seed reproduces the episode exactly.
A harness that reports "1 of 170 episodes fell" without reproducibility is
worse than no harness, because it produces alarm without recourse.

Initial-condition jitter needs **no new simulator surface**:
`Go2Simulator.reset(baseHeight:jointPositions:)` already accepts both, and
yaw is a base-quaternion component of the same reset.

### `Trace`

A per-tick record of the episode, plus terminal facts:

```swift
public struct Trace: Sendable {
    public struct Tick: Sendable {
        public var time: Double
        public var jointPositions: [Double]      // unitreeOrder, 12
        public var jointVelocities: [Double]
        public var commandedPositions: [Double]
        public var commandedKp: Double
        public var commandedKd: Double
        public var basePosition: (x: Double, y: Double, z: Double)
        public var projectedGravity: (Double, Double, Double)
        public var footContacts: [Bool]          // 4
    }
    public var ticks: [Tick]
    public var conditions: Conditions
    public var terminatedEarly: Bool
}
```

Rationale: one episode is expensive; questions are cheap. Recording the
tick stream means a question thought of *after* the run is answerable
without re-running, and adding a metric never edits the runner. This is the
direct fix for the `finalBaseHeightMeters` problem.

Memory: a 350-tick episode at ~60 doubles/tick is ~170KB — negligible for
sweeps in the hundreds. If sweeps reach tens of thousands of episodes,
traces become streamed reductions; explicitly out of scope here.

### Metrics

A metric is a named pure reduction over a `Trace`. It is deliberately
**not** generic over its value type: a scenario declares a heterogeneous
list of metrics, and `[Metric<Double>]` and `[Metric<Bool>]` cannot share
one array. Instead a single non-generic type carries a small closed value
enum, which also gives the reporter an exhaustive switch over how each
kind aggregates.

```swift
public enum MetricValue: Sendable {
    case scalar(Double)   // aggregated as percentiles
    case flag(Bool)       // aggregated as a rate
}

public struct Metric: Sendable {
    public let name: String
    public let reduce: @Sendable (Trace) -> MetricValue
}
```

Sub-project 1 ships: `forwardDistance`, `fell` (via the existing
`Go2WalkPolicyFallDetector` threshold, so sim and hardware keep one
definition), `finalBaseHeight`, `peakJointVelocity`, `episodeDuration`.
Adding one is a new `Metric` value — no protocol change, no runner change.

A closed enum is the right trade here because the aggregation rules are
the fixed part: percentiles for scalars, a rate for flags. A metric whose
value is neither (a histogram, a per-joint vector) is a signal to extend
`MetricValue` deliberately, with its aggregation defined, rather than to
add an unconstrained generic parameter that the reporter cannot handle.

### Sweep and reporting

Two distinct things share the word "scenario" and must not be conflated:
`SimScenario` above is the **executor** (it runs one episode), while
`ScenarioDeclaration` below is the **registration** that binds an executor
to a sweep and a metric list. The declaration is data; the protocol is
behavior.

```swift
public struct ScenarioDeclaration: Sendable {
    public let name: String
    public let executor: any SimScenario
    public let axes: [String: AxisRange]
    public let seeds: ClosedRange<UInt64>
    public let metrics: [Metric]
}

ScenarioDeclaration(
    name: "walk-then-stop",
    executor: Go2WalkPolicySimRunner(modelXMLPath: path),
    axes: ["walkSteps": .range(108...140, by: 2)],
    seeds: 1...10,
    metrics: [.forwardDistance, .fell, .finalBaseHeight])
```

17 budgets × 10 seeds = 170 episodes. Scalar metrics report **p10, p50,
p90, min, max**; boolean metrics report a **rate**. Percentiles are over
episodes, not over time within an episode.

Reported alongside every result: total episodes, and the seed of each
failing episode.

### CLI

`swift run sim`, with `go2-walk-calibration` folded in as the first
scenario and retained as an alias so the README instructions do not churn.

```
swift run -c release sim list
swift run -c release sim run --scenario walk-then-stop
swift run -c release sim run --scenario walk-then-stop --seeds 1 --format json
```

No SwiftPM command plugin in this sub-project. `swift run` is sufficient
until it is not, and this package already carries plugin-validation
friction (the documented whole-package test command needs
`-skipPackagePluginValidation`).

## Error handling

- A scenario that throws fails **that episode**, recorded with its seed;
  the sweep continues. One bad episode must not discard 169 good ones.
- An episode terminated by the fall detector is a *result*, not an error:
  `terminatedEarly = true`, and it counts in the fall rate.
- A missing Menagerie model is a hard, early exit with the existing fetch
  instructions — matching `go2-walk-policy-demo`'s current behavior.

## Testing

The harness is itself testable without running MuJoCo, by conforming a
stub `SimScenario` that returns synthetic traces:

- Seed determinism: same seed → identical `Conditions`.
- Sweep expansion: axes × seeds produces the expected episode count and
  the expected axis values.
- Percentile computation against hand-computed values.
- Rate computation for boolean metrics.
- A throwing scenario fails one episode, not the sweep.
- Metric reductions against hand-built traces.

One MuJoCo-backed integration test runs a short real sweep and asserts the
report is well-formed — deliberately not asserting robot behavior, which
is sub-project 2's job via thresholds.

## Scope boundaries

- MuJoCo-dependent throughout; dev-machine only. Must never enter the
  robot-deployable target set, matching the constraint that already keeps
  `Go2WalkPolicySim` out of `go2-walk-policy-real`.
- No thresholds, baselines, or CI integration (sub-project 2).
- No dynamics randomization (3), no noise or latency (4).
- No training integration. `Go2TrainingEnv` conforms after the protocol
  has survived contact with two real conformers.

## Decisions

| Decision | Choice | Why |
| --- | --- | --- |
| Executor scope | Protocol from day one | Trained checkpoints and the ported policy must be measurable on one ruler; retrofitting a protocol around a concrete type is worse. |
| Sweep axis | Named axes + seeds | General enough for gain and reward-weight sweeps without becoming an experiment framework. |
| Baseline storage | Committed blessed + gitignored local | PR-vs-main comparison is the feature that catches behavior regressions in review. |
| Randomization tier (this sub-project) | Initial conditions only | The only tier needing no new simulator surface; makes fall rate statistically meaningful immediately. |
| Command plugin | Deferred | `swift run` suffices; this package already has plugin-validation friction. |
