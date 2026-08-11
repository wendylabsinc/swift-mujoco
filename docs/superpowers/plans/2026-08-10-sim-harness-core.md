# Sim Harness Core Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make measured robot behavior a declared, reproducible artifact — a `SimHarness` module that runs declared scenarios across a sweep of conditions and reports percentile metrics, with `go2-walk-calibration` re-expressed as its first scenario.

**Architecture:** A new unconditional `SimHarness` target holds the pure pieces (`Conditions`, `Trace`, `Metric`, `ScenarioDeclaration`, sweep expansion, percentile reporting) with no MuJoCo dependency, so its own tests run without a model. A second target `SimHarnessGo2` conforms `Go2WalkPolicySimRunner` to `SimScenario` and owns the MuJoCo-dependent wiring. A `sim` executable registers scenarios and runs them.

**Tech Stack:** Swift 6.3, existing `Go2WalkPolicySim`/`Go2WalkPolicy`/`RobotKitSim`/`RobotKitGo2`, Swift Testing (`@Test`).

## Global Constraints

- **Spec:** `docs/superpowers/specs/2026-08-10-sim-harness-design.md`. Read it before starting.
- **`SimHarness` has NO MuJoCo dependency.** Its tests use a stub `SimScenario` returning synthetic traces. Only `SimHarnessGo2` and the `sim` executable may depend on `Go2WalkPolicySim`/MuJoCo.
- **Never add any harness target to the robot-deployable set.** `go2-walk-policy-real` depends only on `Go2WalkPolicy`/`RobotKit`/`RobotKitGo2`/`RobotKitROS2`. Do not add a dependency in either direction.
- **Build/test:** `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig` before any `swift build`/`swift test`.
- **Joint arrays are `Go2JointMap.unitreeOrder`** (FR, FL, RR, RL × hip/thigh/calf), 12 entries, matching `Go2Simulator.lowState()`.
- **Seed→conditions must be a pure function.** No `Date`, no global RNG, no `Math.random` equivalent. Use a seeded generator so the same seed always yields identical `Conditions`.
- **Metrics are pure reductions over `Trace`.** A new metric must never require editing a runner or the protocol.
- **This repo's lint hooks flag `print` in library code** (info-level) and unstructured `Task {}` (warning). Executables printing is established practice here; do not restructure existing files to satisfy them.
- **Scope:** no thresholds, no baselines, no CI integration, no dynamics randomization, no noise/latency, no SwiftPM command plugin. Those are sub-projects 2–4.

## File Structure

| File | Responsibility |
| --- | --- |
| `Sources/SimHarness/Conditions.swift` | `Conditions` value type + seeded derivation from a seed and axis values |
| `Sources/SimHarness/SeededGenerator.swift` | Deterministic `RandomNumberGenerator` (SplitMix64) |
| `Sources/SimHarness/Trace.swift` | `Trace` and `Trace.Tick` |
| `Sources/SimHarness/Metric.swift` | `MetricValue`, `Metric`, the built-in reductions |
| `Sources/SimHarness/SimScenario.swift` | The executor protocol |
| `Sources/SimHarness/ScenarioDeclaration.swift` | `AxisRange`, `ScenarioDeclaration`, sweep expansion |
| `Sources/SimHarness/Report.swift` | Percentiles, rates, `ScenarioReport`, text rendering |
| `Sources/SimHarness/SweepRunner.swift` | Runs a declaration's episodes, collects results, tolerates per-episode failure |
| `Sources/SimHarnessGo2/Go2WalkScenario.swift` | `SimScenario` conformance wrapping `Go2WalkPolicySimRunner`, incl. jitter application |
| `Sources/sim/main.swift` | CLI: `list`, `run --scenario` |
| `Tests/SimHarnessTests/*` | Pure tests, no MuJoCo |
| `Tests/SimHarnessGo2Tests/Go2WalkScenarioTests.swift` | One MuJoCo-backed integration test |

---

### Task 1: Deterministic seeded generator

**Files:**
- Create: `Sources/SimHarness/SeededGenerator.swift`
- Test: `Tests/SimHarnessTests/SeededGeneratorTests.swift`
- Modify: `Package.swift`

**Interfaces:**
- Consumes: nothing.
- Produces: `struct SeededGenerator: RandomNumberGenerator { init(seed: UInt64); mutating func next() -> UInt64 }`, and `func symmetricJitter(magnitude: Double) -> Double` as a `SeededGenerator` extension returning a value in `-magnitude...magnitude`.

- [ ] **Step 1: Add the targets to Package.swift**

In the `targets:` array, after the `Go2WalkPolicySim` entries:

```swift
    .target(name: "SimHarness"),
    .testTarget(name: "SimHarnessTests", dependencies: ["SimHarness"]),
```

- [ ] **Step 2: Write the failing tests**

```swift
// Tests/SimHarnessTests/SeededGeneratorTests.swift
import Testing

@testable import SimHarness

@Test func sameSeedProducesTheSameSequence() {
    var a = SeededGenerator(seed: 42)
    var b = SeededGenerator(seed: 42)
    for _ in 0..<10 {
        #expect(a.next() == b.next())
    }
}

@Test func differentSeedsProduceDifferentSequences() {
    var a = SeededGenerator(seed: 1)
    var b = SeededGenerator(seed: 2)
    let aValues = (0..<10).map { _ in a.next() }
    let bValues = (0..<10).map { _ in b.next() }
    #expect(aValues != bValues)
}

/// A seed of 0 must not degenerate into a constant stream -- SplitMix64's
/// increment is what prevents that, and getting it wrong silently makes
/// seed 0 useless.
@Test func seedZeroStillProducesAVaryingSequence() {
    var generator = SeededGenerator(seed: 0)
    let values = Set((0..<10).map { _ in generator.next() })
    #expect(values.count == 10)
}

@Test func symmetricJitterStaysWithinItsMagnitude() {
    var generator = SeededGenerator(seed: 7)
    for _ in 0..<100 {
        let value = generator.symmetricJitter(magnitude: 0.05)
        #expect(value >= -0.05)
        #expect(value <= 0.05)
    }
}

@Test func symmetricJitterOfZeroMagnitudeIsAlwaysZero() {
    var generator = SeededGenerator(seed: 7)
    for _ in 0..<10 {
        #expect(generator.symmetricJitter(magnitude: 0) == 0)
    }
}
```

- [ ] **Step 3: Run to verify it fails**

Run: `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig && swift test --filter SeededGenerator`
Expected: FAIL — `cannot find 'SeededGenerator' in scope`

- [ ] **Step 4: Implement**

```swift
// Sources/SimHarness/SeededGenerator.swift

/// Deterministic RNG so a seed always reproduces the same episode.
///
/// SplitMix64 -- chosen because it is a handful of lines, has no state
/// beyond a single UInt64, and passes the statistical bar this needs
/// (jittering initial conditions, not cryptography). Swift's
/// `SystemRandomNumberGenerator` is explicitly unsuitable: reproducing a
/// failing episode from its seed is the property that makes a red sweep
/// actionable rather than a mystery.
public struct SeededGenerator: RandomNumberGenerator, Sendable {
    private var state: UInt64

    public init(seed: UInt64) {
        self.state = seed
    }

    public mutating func next() -> UInt64 {
        // The odd increment (golden-ratio derived) is what keeps seed 0
        // from producing a constant stream.
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
}

extension SeededGenerator {
    /// A value uniformly in `-magnitude...magnitude`.
    public mutating func symmetricJitter(magnitude: Double) -> Double {
        guard magnitude != 0 else { return 0 }
        return Double.random(in: -magnitude...magnitude, using: &self)
    }
}
```

- [ ] **Step 5: Run to verify it passes**

Run: `swift test --filter SeededGenerator`
Expected: PASS, 5 tests

- [ ] **Step 6: Commit**

```bash
git add Package.swift Sources/SimHarness/SeededGenerator.swift Tests/SimHarnessTests/SeededGeneratorTests.swift
git commit -m "feat(sim-harness): deterministic seeded generator"
```

---

### Task 2: Conditions and seed derivation

**Files:**
- Create: `Sources/SimHarness/Conditions.swift`
- Test: `Tests/SimHarnessTests/ConditionsTests.swift`

**Interfaces:**
- Consumes: `SeededGenerator`, `symmetricJitter(magnitude:)` from Task 1.
- Produces:
  - `struct JitterBounds: Sendable, Codable { var jointPose: Double; var baseHeight: Double; var yaw: Double; static let none: JitterBounds; static let `default`: JitterBounds }`
  - `struct Conditions: Sendable, Codable { var seed: UInt64; var axes: [String: Double]; var jointPoseJitter: Double; var baseHeightJitter: Double; var yawJitter: Double }`
  - `static func Conditions.derive(seed: UInt64, axes: [String: Double], bounds: JitterBounds) -> Conditions`

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/SimHarnessTests/ConditionsTests.swift
import Testing

@testable import SimHarness

/// The property the whole harness rests on: a failing episode is
/// reproducible from its seed alone. If derivation is not pure, a red
/// sweep reports a seed that cannot be re-run.
@Test func derivingTwiceFromTheSameSeedGivesIdenticalConditions() {
    let first = Conditions.derive(seed: 99, axes: ["walkSteps": 110], bounds: .default)
    let second = Conditions.derive(seed: 99, axes: ["walkSteps": 110], bounds: .default)
    #expect(first == second)
}

@Test func differentSeedsGiveDifferentJitter() {
    let first = Conditions.derive(seed: 1, axes: [:], bounds: .default)
    let second = Conditions.derive(seed: 2, axes: [:], bounds: .default)
    #expect(
        first.jointPoseJitter != second.jointPoseJitter
            || first.baseHeightJitter != second.baseHeightJitter
            || first.yawJitter != second.yawJitter)
}

@Test func derivedConditionsCarryTheirSeedAndAxes() {
    let conditions = Conditions.derive(seed: 7, axes: ["walkSteps": 110], bounds: .default)
    #expect(conditions.seed == 7)
    #expect(conditions.axes["walkSteps"] == 110)
}

@Test func jitterStaysWithinTheDeclaredBounds() {
    let bounds = JitterBounds(jointPose: 0.05, baseHeight: 0.02, yaw: 0.10)
    for seed in UInt64(0)..<50 {
        let conditions = Conditions.derive(seed: seed, axes: [:], bounds: bounds)
        #expect(abs(conditions.jointPoseJitter) <= 0.05)
        #expect(abs(conditions.baseHeightJitter) <= 0.02)
        #expect(abs(conditions.yawJitter) <= 0.10)
    }
}

/// `.none` is what the walk-only sweep uses to reproduce the original
/// deterministic measurements exactly.
@Test func noneBoundsProduceNoJitter() {
    let conditions = Conditions.derive(seed: 12345, axes: [:], bounds: .none)
    #expect(conditions.jointPoseJitter == 0)
    #expect(conditions.baseHeightJitter == 0)
    #expect(conditions.yawJitter == 0)
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `swift test --filter Conditions`
Expected: FAIL — `cannot find 'Conditions' in scope`

- [ ] **Step 3: Implement**

```swift
// Sources/SimHarness/Conditions.swift

/// How far each initial-condition axis may be perturbed. Sub-projects 3
/// and 4 add dynamics and noise bounds alongside these.
public struct JitterBounds: Sendable, Codable, Equatable {
    public var jointPose: Double   // radians
    public var baseHeight: Double  // metres
    public var yaw: Double         // radians

    public init(jointPose: Double, baseHeight: Double, yaw: Double) {
        self.jointPose = jointPose
        self.baseHeight = baseHeight
        self.yaw = yaw
    }

    /// Fully deterministic -- reproduces the original single-trajectory
    /// measurements, where every episode starts from the identical pose.
    public static let none = JitterBounds(jointPose: 0, baseHeight: 0, yaw: 0)

    /// Small enough that the policy is still being asked to do the task it
    /// was trained for, large enough that a fall rate means something.
    public static let `default` = JitterBounds(jointPose: 0.05, baseHeight: 0.02, yaw: 0.10)
}

/// Everything a seed perturbs for one episode.
///
/// Sub-projects 3 and 4 add fields here (frictionScale, massScale,
/// dampingScale; observationNoise, actionDelayTicks, tickJitter).
/// Scenarios that ignore new fields keep compiling.
public struct Conditions: Sendable, Codable, Equatable {
    public var seed: UInt64
    public var axes: [String: Double]
    public var jointPoseJitter: Double
    public var baseHeightJitter: Double
    public var yawJitter: Double

    public init(
        seed: UInt64, axes: [String: Double], jointPoseJitter: Double,
        baseHeightJitter: Double, yawJitter: Double
    ) {
        self.seed = seed
        self.axes = axes
        self.jointPoseJitter = jointPoseJitter
        self.baseHeightJitter = baseHeightJitter
        self.yawJitter = yawJitter
    }

    /// Pure: the same (seed, axes, bounds) always yields the same value.
    /// Nothing here may read a clock, a global RNG, or the environment.
    public static func derive(
        seed: UInt64, axes: [String: Double], bounds: JitterBounds
    ) -> Conditions {
        var generator = SeededGenerator(seed: seed)
        return Conditions(
            seed: seed,
            axes: axes,
            jointPoseJitter: generator.symmetricJitter(magnitude: bounds.jointPose),
            baseHeightJitter: generator.symmetricJitter(magnitude: bounds.baseHeight),
            yawJitter: generator.symmetricJitter(magnitude: bounds.yaw))
    }
}
```

- [ ] **Step 4: Run to verify it passes**

Run: `swift test --filter Conditions`
Expected: PASS, 5 tests

- [ ] **Step 5: Commit**

```bash
git add Sources/SimHarness/Conditions.swift Tests/SimHarnessTests/ConditionsTests.swift
git commit -m "feat(sim-harness): Conditions with pure seed derivation"
```

---

### Task 3: Trace

**Files:**
- Create: `Sources/SimHarness/Trace.swift`
- Test: `Tests/SimHarnessTests/TraceTests.swift`

**Interfaces:**
- Consumes: `Conditions` from Task 2.
- Produces:
  - `struct Trace.Tick: Sendable { var time: Double; var jointPositions: [Double]; var jointVelocities: [Double]; var commandedPositions: [Double]; var commandedKp: Double; var commandedKd: Double; var basePosition: SIMD3<Double>; var projectedGravity: SIMD3<Double>; var orientation: SIMD4<Double>; var angularVelocity: SIMD3<Double>; var footContacts: [Bool] }`
  - `struct Trace: Sendable { var ticks: [Tick]; var conditions: Conditions; var terminatedEarly: Bool; var duration: Double; var startBasePosition: SIMD3<Double>?; var endBasePosition: SIMD3<Double>? }`

**Amended after Task 3's review, with the human partner's ruling — these supersede the code shown further down in this task:**
- `duration` is **elapsed** time, `last.time - first.time`, not the last tick's absolute time. Absolute end time silently misreports whenever a tick stream starts at a non-zero time.
- `Tick` carries `orientation: SIMD4<Double>` (quaternion, w/x/y/z, matching `unitree_go/IMUState.quaternion`) and `angularVelocity: SIMD3<Double>`, positioned between `projectedGravity` and `footContacts`. Without them `projectedGravity` is yaw-invariant, so no later metric could recover heading — defeating the point of trace-first. Every `Trace.Tick(...)` construction in Tasks 4, 7 and 8 includes both.

Note: `SIMD3<Double>` rather than a tuple, because tuples are not `Equatable`/`Sendable`-friendly and metrics need to compare and store these.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/SimHarnessTests/TraceTests.swift
import Testing

@testable import SimHarness

private func tick(time: Double, x: Double, z: Double) -> Trace.Tick {
    Trace.Tick(
        time: time,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: SIMD3(x, 0, z),
        projectedGravity: SIMD3(0, 0, -1),
        orientation: SIMD4(1, 0, 0, 0),
        angularVelocity: SIMD3(0, 0, 0),
        footContacts: [true, true, true, true])
}

@Test func traceDurationIsTheLastTicksTime() {
    let trace = Trace(
        ticks: [tick(time: 0, x: 0, z: 0.3), tick(time: 0.5, x: 1, z: 0.3)],
        conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.duration == 0.5)
}

@Test func emptyTraceHasZeroDurationAndNoEndpoints() {
    let trace = Trace(
        ticks: [], conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.duration == 0)
    #expect(trace.startBasePosition == nil)
    #expect(trace.endBasePosition == nil)
}

@Test func traceExposesItsFirstAndLastBasePositions() {
    let trace = Trace(
        ticks: [tick(time: 0, x: 0.5, z: 0.3), tick(time: 1, x: 2.0, z: 0.1)],
        conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: false)
    #expect(trace.startBasePosition?.x == 0.5)
    #expect(trace.endBasePosition?.x == 2.0)
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `swift test --filter Trace`
Expected: FAIL — `cannot find 'Trace' in scope`

- [ ] **Step 3: Implement**

```swift
// Sources/SimHarness/Trace.swift

/// A recorded episode.
///
/// The whole point of recording ticks rather than returning a fixed
/// result struct: one episode is expensive and questions are cheap, so a
/// question thought of *after* a sweep should be answerable without
/// re-running it, and adding a metric must never edit a runner.
public struct Trace: Sendable {
    public struct Tick: Sendable {
        public var time: Double
        /// All joint arrays are `Go2JointMap.unitreeOrder`, 12 entries.
        public var jointPositions: [Double]
        public var jointVelocities: [Double]
        public var commandedPositions: [Double]
        public var commandedKp: Double
        public var commandedKd: Double
        public var basePosition: SIMD3<Double>
        public var projectedGravity: SIMD3<Double>
        public var footContacts: [Bool]

        public init(
            time: Double, jointPositions: [Double], jointVelocities: [Double],
            commandedPositions: [Double], commandedKp: Double, commandedKd: Double,
            basePosition: SIMD3<Double>, projectedGravity: SIMD3<Double>, footContacts: [Bool]
        ) {
            self.time = time
            self.jointPositions = jointPositions
            self.jointVelocities = jointVelocities
            self.commandedPositions = commandedPositions
            self.commandedKp = commandedKp
            self.commandedKd = commandedKd
            self.basePosition = basePosition
            self.projectedGravity = projectedGravity
            self.footContacts = footContacts
        }
    }

    public var ticks: [Tick]
    public var conditions: Conditions
    /// True when the episode ended before its step budget -- e.g. the fall
    /// detector triggered. A *result*, not an error.
    public var terminatedEarly: Bool

    public init(ticks: [Tick], conditions: Conditions, terminatedEarly: Bool) {
        self.ticks = ticks
        self.conditions = conditions
        self.terminatedEarly = terminatedEarly
    }

    public var duration: Double { ticks.last?.time ?? 0 }
    public var startBasePosition: SIMD3<Double>? { ticks.first?.basePosition }
    public var endBasePosition: SIMD3<Double>? { ticks.last?.basePosition }
}
```

- [ ] **Step 4: Run to verify it passes**

Run: `swift test --filter Trace`
Expected: PASS, 3 tests

- [ ] **Step 5: Commit**

```bash
git add Sources/SimHarness/Trace.swift Tests/SimHarnessTests/TraceTests.swift
git commit -m "feat(sim-harness): Trace as the recorded episode"
```

---

### Task 4: Metrics

**Files:**
- Create: `Sources/SimHarness/Metric.swift`
- Test: `Tests/SimHarnessTests/MetricTests.swift`

**Interfaces:**
- Consumes: `Trace` from Task 3.
- Produces:
  - `enum MetricValue: Sendable, Equatable { case scalar(Double); case flag(Bool) }`
  - `struct Metric: Sendable { let name: String; let reduce: @Sendable (Trace) -> MetricValue }`
  - Statics: `Metric.forwardDistance`, `.fell`, `.finalBaseHeight`, `.peakJointVelocity`, `.episodeDuration`

`.fell` reads `trace.terminatedEarly` rather than recomputing an orientation threshold, so sim and hardware keep the single definition already in `Go2WalkPolicyFallDetector` — the runner applies that detector and sets the flag.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/SimHarnessTests/MetricTests.swift
import Testing

@testable import SimHarness

private func trace(
    positions: [(x: Double, z: Double)], velocities: [[Double]] = [],
    terminatedEarly: Bool = false
) -> Trace {
    let ticks = positions.enumerated().map { index, position in
        Trace.Tick(
            time: Double(index) * 0.02,
            jointPositions: [Double](repeating: 0, count: 12),
            jointVelocities: index < velocities.count
                ? velocities[index] : [Double](repeating: 0, count: 12),
            commandedPositions: [Double](repeating: 0, count: 12),
            commandedKp: 20, commandedKd: 0.5,
            basePosition: SIMD3(position.x, 0, position.z),
            projectedGravity: SIMD3(0, 0, -1),
            orientation: SIMD4(1, 0, 0, 0),
            angularVelocity: SIMD3(0, 0, 0),
            footContacts: [true, true, true, true])
    }
    return Trace(
        ticks: ticks, conditions: Conditions.derive(seed: 1, axes: [:], bounds: .none),
        terminatedEarly: terminatedEarly)
}

@Test func forwardDistanceIsTheChangeInBaseX() {
    let value = Metric.forwardDistance.reduce(trace(positions: [(0.5, 0.3), (2.0, 0.3)]))
    #expect(value == .scalar(1.5))
}

/// Walking backwards is a real outcome (the stop maneuver has produced
/// it), so this must be signed rather than a magnitude.
@Test func forwardDistanceIsNegativeWhenTheRobotEndsBehindItsStart() {
    let value = Metric.forwardDistance.reduce(trace(positions: [(1.0, 0.3), (0.4, 0.3)]))
    #expect(value == .scalar(-0.6))
}

@Test func forwardDistanceOfAnEmptyTraceIsZero() {
    let value = Metric.forwardDistance.reduce(trace(positions: []))
    #expect(value == .scalar(0))
}

@Test func fellReflectsEarlyTermination() {
    #expect(Metric.fell.reduce(trace(positions: [(0, 0.3)], terminatedEarly: true)) == .flag(true))
    #expect(Metric.fell.reduce(trace(positions: [(0, 0.3)], terminatedEarly: false)) == .flag(false))
}

@Test func finalBaseHeightIsTheLastTicksZ() {
    let value = Metric.finalBaseHeight.reduce(trace(positions: [(0, 0.3), (1, 0.09)]))
    #expect(value == .scalar(0.09))
}

@Test func peakJointVelocityIsTheLargestAbsoluteAcrossAllTicksAndJoints() {
    var slow = [Double](repeating: 0.5, count: 12)
    var fast = [Double](repeating: 0.5, count: 12)
    fast[7] = -9.0
    let value = Metric.peakJointVelocity.reduce(
        trace(positions: [(0, 0.3), (1, 0.3)], velocities: [slow, fast]))
    #expect(value == .scalar(9.0))
}

@Test func episodeDurationIsTheTraceDuration() {
    let value = Metric.episodeDuration.reduce(trace(positions: [(0, 0.3), (1, 0.3), (2, 0.3)]))
    #expect(value == .scalar(0.04))
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `swift test --filter Metric`
Expected: FAIL — `cannot find 'Metric' in scope`

- [ ] **Step 3: Implement**

```swift
// Sources/SimHarness/Metric.swift

/// Deliberately a closed enum rather than a generic parameter: the fixed
/// part of this design is how each kind aggregates across episodes
/// (percentiles for scalars, a rate for flags), and a heterogeneous
/// `[Metric]` cannot hold `Metric<Double>` and `Metric<Bool>`. A metric
/// whose value is neither is a signal to extend this deliberately, with
/// its aggregation defined.
public enum MetricValue: Sendable, Equatable {
    case scalar(Double)
    case flag(Bool)
}

/// A named pure reduction over a recorded episode.
public struct Metric: Sendable {
    public let name: String
    public let reduce: @Sendable (Trace) -> MetricValue

    public init(name: String, reduce: @escaping @Sendable (Trace) -> MetricValue) {
        self.name = name
        self.reduce = reduce
    }
}

extension Metric {
    /// Signed: the stop maneuver has been measured moving the robot
    /// backwards, and a magnitude would hide that.
    public static let forwardDistance = Metric(name: "forwardDistance") { trace in
        guard let start = trace.startBasePosition, let end = trace.endBasePosition else {
            return .scalar(0)
        }
        return .scalar(end.x - start.x)
    }

    /// Reads the flag the runner set via `Go2WalkPolicyFallDetector`
    /// rather than recomputing a threshold here -- sim and hardware share
    /// one definition of "fallen", and duplicating it would let them
    /// drift.
    public static let fell = Metric(name: "fell") { trace in
        .flag(trace.terminatedEarly)
    }

    public static let finalBaseHeight = Metric(name: "finalBaseHeight") { trace in
        .scalar(trace.endBasePosition?.z ?? 0)
    }

    public static let peakJointVelocity = Metric(name: "peakJointVelocity") { trace in
        .scalar(trace.ticks.reduce(0.0) { peak, tick in
            max(peak, tick.jointVelocities.reduce(0.0) { max($0, abs($1)) })
        })
    }

    public static let episodeDuration = Metric(name: "episodeDuration") { trace in
        .scalar(trace.duration)
    }
}
```

- [ ] **Step 4: Run to verify it passes**

Run: `swift test --filter Metric`
Expected: PASS, 7 tests

- [ ] **Step 5: Commit**

```bash
git add Sources/SimHarness/Metric.swift Tests/SimHarnessTests/MetricTests.swift
git commit -m "feat(sim-harness): metrics as pure trace reductions"
```

---

### Task 5: Scenario protocol, axes, and sweep expansion

**Files:**
- Create: `Sources/SimHarness/SimScenario.swift`
- Create: `Sources/SimHarness/ScenarioDeclaration.swift`
- Test: `Tests/SimHarnessTests/SweepExpansionTests.swift`

**Interfaces:**
- Consumes: `Conditions`, `JitterBounds`, `Trace`, `Metric`.
- Produces:
  - `protocol SimScenario: Sendable { var name: String { get }; func run(conditions: Conditions) throws -> Trace }`
  - `struct AxisRange: Sendable { static func range(_ bounds: ClosedRange<Double>, by: Double) -> AxisRange; static func values(_ values: [Double]) -> AxisRange; var values: [Double] { get } }`
  - `struct ScenarioDeclaration: Sendable { let name: String; let executor: any SimScenario; let axes: [String: AxisRange]; let seeds: ClosedRange<UInt64>; let jitter: JitterBounds; let metrics: [Metric]; func expand() -> [Conditions] }`

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/SimHarnessTests/SweepExpansionTests.swift
import Testing

@testable import SimHarness

private struct StubScenario: SimScenario {
    let name = "stub"
    func run(conditions: Conditions) throws -> Trace {
        Trace(ticks: [], conditions: conditions, terminatedEarly: false)
    }
}

private func declaration(
    axes: [String: AxisRange], seeds: ClosedRange<UInt64>
) -> ScenarioDeclaration {
    ScenarioDeclaration(
        name: "test", executor: StubScenario(), axes: axes, seeds: seeds,
        jitter: .default, metrics: [.forwardDistance])
}

@Test func rangeAxisExpandsInclusiveOfItsUpperBound() {
    #expect(AxisRange.range(108...114, by: 2).values == [108, 110, 112, 114])
}

@Test func rangeAxisThatDoesNotDivideEvenlyStopsBeforeOvershooting() {
    #expect(AxisRange.range(108...115, by: 2).values == [108, 110, 112, 114])
}

@Test func explicitValuesAxisIsUsedAsGiven() {
    #expect(AxisRange.values([1, 5, 20]).values == [1, 5, 20])
}

@Test func expansionIsTheProductOfAxisValuesAndSeeds() {
    let expanded = declaration(
        axes: ["walkSteps": .range(108...114, by: 2)], seeds: 1...10
    ).expand()
    #expect(expanded.count == 40)  // 4 budgets x 10 seeds
}

@Test func expansionWithNoAxesIsOneEpisodePerSeed() {
    #expect(declaration(axes: [:], seeds: 1...5).expand().count == 5)
}

@Test func expandedConditionsCarryTheirAxisValue() {
    let expanded = declaration(
        axes: ["walkSteps": .values([110])], seeds: 1...3
    ).expand()
    #expect(expanded.allSatisfy { $0.axes["walkSteps"] == 110 })
    #expect(Set(expanded.map(\.seed)) == Set([1, 2, 3]))
}

/// Two axes multiply. Sub-project 3 sweeps friction alongside a budget,
/// so this cannot be special-cased to one axis.
@Test func twoAxesProduceTheirCartesianProduct() {
    let expanded = declaration(
        axes: ["a": .values([1, 2]), "b": .values([10, 20, 30])], seeds: 1...1
    ).expand()
    #expect(expanded.count == 6)
}

/// Expansion must be deterministic in order as well as content, or a
/// sweep's Nth episode means something different between runs.
@Test func expansionOrderIsStableAcrossCalls() {
    let declared = declaration(
        axes: ["a": .values([1, 2]), "b": .values([10, 20])], seeds: 1...2)
    #expect(declared.expand() == declared.expand())
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `swift test --filter SweepExpansion`
Expected: FAIL — `cannot find 'SimScenario' in scope`

- [ ] **Step 3: Implement the protocol**

```swift
// Sources/SimHarness/SimScenario.swift

/// Runs exactly one episode under the given conditions and reports what
/// happened.
///
/// Deliberately has no associated metric type: metrics are reductions over
/// `Trace`, so a scenario cannot restrict which questions may be asked of
/// its episodes.
public protocol SimScenario: Sendable {
    /// Stable across runs -- it keys baselines in sub-project 2.
    var name: String { get }
    func run(conditions: Conditions) throws -> Trace
}
```

- [ ] **Step 4: Implement the declaration**

```swift
// Sources/SimHarness/ScenarioDeclaration.swift

/// The values one sweep axis takes.
public struct AxisRange: Sendable, Equatable {
    public let values: [Double]

    private init(values: [Double]) {
        self.values = values
    }

    public static func values(_ values: [Double]) -> AxisRange {
        AxisRange(values: values)
    }

    /// Inclusive of `bounds.upperBound` when it lands exactly on a step;
    /// otherwise stops at the last value that does not overshoot.
    public static func range(_ bounds: ClosedRange<Double>, by step: Double) -> AxisRange {
        precondition(step > 0, "axis step must be positive, got \(step)")
        var values: [Double] = []
        var value = bounds.lowerBound
        while value <= bounds.upperBound {
            values.append(value)
            value += step
        }
        return AxisRange(values: values)
    }
}

/// Binds an executor to a sweep and a metric list. This is data; the
/// `SimScenario` protocol is behavior. Keeping them separate is what stops
/// sweep configuration leaking into every conformer.
public struct ScenarioDeclaration: Sendable {
    public let name: String
    public let executor: any SimScenario
    public let axes: [String: AxisRange]
    public let seeds: ClosedRange<UInt64>
    public let jitter: JitterBounds
    public let metrics: [Metric]

    public init(
        name: String, executor: any SimScenario, axes: [String: AxisRange],
        seeds: ClosedRange<UInt64>, jitter: JitterBounds, metrics: [Metric]
    ) {
        self.name = name
        self.executor = executor
        self.axes = axes
        self.seeds = seeds
        self.jitter = jitter
        self.metrics = metrics
    }

    /// Cartesian product of every axis's values, crossed with every seed.
    ///
    /// Axis names are sorted before combining so expansion order is stable
    /// across runs -- `axes` is a Dictionary, whose iteration order is not.
    /// Without this the Nth episode of a sweep would mean something
    /// different between runs, and a reported seed would be the only
    /// reliable way back to an episode.
    public func expand() -> [Conditions] {
        var combinations: [[String: Double]] = [[:]]
        for axisName in axes.keys.sorted() {
            guard let axis = axes[axisName] else { continue }
            combinations = combinations.flatMap { partial in
                axis.values.map { value in
                    var extended = partial
                    extended[axisName] = value
                    return extended
                }
            }
        }
        return combinations.flatMap { axisValues in
            seeds.map { seed in
                Conditions.derive(seed: seed, axes: axisValues, bounds: jitter)
            }
        }
    }
}
```

- [ ] **Step 5: Run to verify it passes**

Run: `swift test --filter SweepExpansion`
Expected: PASS, 8 tests

- [ ] **Step 6: Commit**

```bash
git add Sources/SimHarness/SimScenario.swift Sources/SimHarness/ScenarioDeclaration.swift Tests/SimHarnessTests/SweepExpansionTests.swift
git commit -m "feat(sim-harness): scenario protocol and sweep expansion"
```

---

### Task 6: Report — percentiles, rates, rendering

**Files:**
- Create: `Sources/SimHarness/Report.swift`
- Test: `Tests/SimHarnessTests/ReportTests.swift`

**Interfaces:**
- Consumes: `MetricValue`, `Conditions`.
- Produces:
  - `struct EpisodeOutcome: Sendable { let conditions: Conditions; let values: [String: MetricValue]; let failure: String? }`
  - `enum MetricSummary: Sendable, Equatable { case percentiles(min: Double, p10: Double, p50: Double, p90: Double, max: Double); case rate(Double) }`
  - `struct ScenarioReport: Sendable { let scenarioName: String; let episodeCount: Int; let failedEpisodes: [(seed: UInt64, reason: String)]; let summaries: [String: MetricSummary]; func renderText() -> String }`
  - `func percentile(_ sorted: [Double], _ fraction: Double) -> Double`

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/SimHarnessTests/ReportTests.swift
import Testing

@testable import SimHarness

private func outcome(seed: UInt64, distance: Double, fell: Bool) -> EpisodeOutcome {
    EpisodeOutcome(
        conditions: Conditions.derive(seed: seed, axes: [:], bounds: .none),
        values: ["forwardDistance": .scalar(distance), "fell": .flag(fell)],
        failure: nil)
}

@Test func percentileOfASingleValueIsThatValue() {
    #expect(percentile([1.5], 0.5) == 1.5)
}

@Test func percentileInterpolatesBetweenNeighbours() {
    // p50 of [0, 10] sits exactly between them.
    #expect(percentile([0, 10], 0.5) == 5)
}

@Test func percentileAtTheExtremesIsMinAndMax() {
    let values = [1.0, 2.0, 3.0, 4.0]
    #expect(percentile(values, 0) == 1.0)
    #expect(percentile(values, 1) == 4.0)
}

@Test func percentileOfAnEmptySetIsZero() {
    #expect(percentile([], 0.5) == 0)
}

@Test func scalarMetricsSummariseAsPercentiles() {
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [
            outcome(seed: 1, distance: 1.0, fell: false),
            outcome(seed: 2, distance: 2.0, fell: false),
            outcome(seed: 3, distance: 3.0, fell: false),
        ])
    guard case .percentiles(let min, _, let p50, _, let max) = report.summaries["forwardDistance"]
    else {
        Issue.record("expected percentiles")
        return
    }
    #expect(min == 1.0)
    #expect(p50 == 2.0)
    #expect(max == 3.0)
}

@Test func flagMetricsSummariseAsARate() {
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [
            outcome(seed: 1, distance: 1, fell: true),
            outcome(seed: 2, distance: 1, fell: false),
            outcome(seed: 3, distance: 1, fell: false),
            outcome(seed: 4, distance: 1, fell: true),
        ])
    #expect(report.summaries["fell"] == .rate(0.5))
}

@Test func failedEpisodesAreListedWithTheirSeedsAndExcludedFromSummaries() {
    let failed = EpisodeOutcome(
        conditions: Conditions.derive(seed: 9, axes: [:], bounds: .none),
        values: [:], failure: "model exploded")
    let report = ScenarioReport(
        scenarioName: "s",
        outcomes: [outcome(seed: 1, distance: 2.0, fell: false), failed])

    #expect(report.failedEpisodes.count == 1)
    #expect(report.failedEpisodes.first?.seed == 9)
    #expect(report.episodeCount == 2)
    guard case .percentiles(let min, _, _, _, let max) = report.summaries["forwardDistance"] else {
        Issue.record("expected percentiles")
        return
    }
    #expect(min == 2.0)
    #expect(max == 2.0)
}

/// A red sweep is only actionable if the report says which seed to re-run.
@Test func renderedTextNamesTheSeedsOfFailedEpisodes() {
    let failed = EpisodeOutcome(
        conditions: Conditions.derive(seed: 4242, axes: [:], bounds: .none),
        values: [:], failure: "boom")
    let text = ScenarioReport(scenarioName: "s", outcomes: [failed]).renderText()
    #expect(text.contains("4242"))
    #expect(text.contains("boom"))
}

@Test func renderedTextIncludesEveryMetricName() {
    let text = ScenarioReport(
        scenarioName: "s", outcomes: [outcome(seed: 1, distance: 1, fell: false)]
    ).renderText()
    #expect(text.contains("forwardDistance"))
    #expect(text.contains("fell"))
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `swift test --filter Report`
Expected: FAIL — `cannot find 'EpisodeOutcome' in scope`

- [ ] **Step 3: Implement**

```swift
// Sources/SimHarness/Report.swift
import Foundation

/// One episode's measured values, or the reason it could not be measured.
public struct EpisodeOutcome: Sendable {
    public let conditions: Conditions
    public let values: [String: MetricValue]
    /// Non-nil when the scenario threw. The episode is excluded from
    /// summaries and reported separately -- one bad episode must not
    /// discard the rest of the sweep.
    public let failure: String?

    public init(conditions: Conditions, values: [String: MetricValue], failure: String?) {
        self.conditions = conditions
        self.values = values
        self.failure = failure
    }
}

public enum MetricSummary: Sendable, Equatable {
    case percentiles(min: Double, p10: Double, p50: Double, p90: Double, max: Double)
    case rate(Double)
}

/// Linear-interpolated percentile over an already-sorted array.
public func percentile(_ sorted: [Double], _ fraction: Double) -> Double {
    guard !sorted.isEmpty else { return 0 }
    guard sorted.count > 1 else { return sorted[0] }
    let position = fraction * Double(sorted.count - 1)
    let lower = Int(position.rounded(.down))
    let upper = Int(position.rounded(.up))
    guard lower != upper else { return sorted[lower] }
    return sorted[lower] + (sorted[upper] - sorted[lower]) * (position - Double(lower))
}

public struct ScenarioReport: Sendable {
    public let scenarioName: String
    public let episodeCount: Int
    public let failedEpisodes: [(seed: UInt64, reason: String)]
    public let summaries: [String: MetricSummary]

    public init(scenarioName: String, outcomes: [EpisodeOutcome]) {
        self.scenarioName = scenarioName
        self.episodeCount = outcomes.count
        self.failedEpisodes = outcomes.compactMap { outcome in
            outcome.failure.map { (seed: outcome.conditions.seed, reason: $0) }
        }

        let measured = outcomes.filter { $0.failure == nil }
        var scalars: [String: [Double]] = [:]
        var flags: [String: [Bool]] = [:]
        for outcome in measured {
            for (name, value) in outcome.values {
                switch value {
                case .scalar(let number): scalars[name, default: []].append(number)
                case .flag(let flag): flags[name, default: []].append(flag)
                }
            }
        }

        var summaries: [String: MetricSummary] = [:]
        for (name, values) in scalars {
            let sorted = values.sorted()
            summaries[name] = .percentiles(
                min: sorted.first ?? 0,
                p10: percentile(sorted, 0.10),
                p50: percentile(sorted, 0.50),
                p90: percentile(sorted, 0.90),
                max: sorted.last ?? 0)
        }
        for (name, values) in flags {
            let rate = values.isEmpty
                ? 0 : Double(values.filter { $0 }.count) / Double(values.count)
            summaries[name] = .rate(rate)
        }
        self.summaries = summaries
    }

    public func renderText() -> String {
        var lines = ["scenario: \(scenarioName)", "episodes: \(episodeCount)"]
        for name in summaries.keys.sorted() {
            switch summaries[name] {
            case .percentiles(let min, let p10, let p50, let p90, let max):
                lines.append(
                    String(
                        format: "  %-20@  min %.3f  p10 %.3f  p50 %.3f  p90 %.3f  max %.3f",
                        name as NSString, min, p10, p50, p90, max))
            case .rate(let rate):
                lines.append(String(format: "  %-20@  rate %.1f%%", name as NSString, rate * 100))
            case nil:
                continue
            }
        }
        if !failedEpisodes.isEmpty {
            lines.append("failed episodes (re-run with --seeds <seed>):")
            for failure in failedEpisodes {
                lines.append("  seed \(failure.seed): \(failure.reason)")
            }
        }
        return lines.joined(separator: "\n")
    }
}
```

- [ ] **Step 4: Run to verify it passes**

Run: `swift test --filter Report`
Expected: PASS, 9 tests

- [ ] **Step 5: Commit**

```bash
git add Sources/SimHarness/Report.swift Tests/SimHarnessTests/ReportTests.swift
git commit -m "feat(sim-harness): percentile and rate reporting"
```

---

### Task 7: SweepRunner

**Files:**
- Create: `Sources/SimHarness/SweepRunner.swift`
- Test: `Tests/SimHarnessTests/SweepRunnerTests.swift`

**Interfaces:**
- Consumes: `ScenarioDeclaration`, `EpisodeOutcome`, `ScenarioReport`.
- Produces: `enum SweepRunner { static func run(_ declaration: ScenarioDeclaration) -> ScenarioReport }`

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/SimHarnessTests/SweepRunnerTests.swift
import Testing

@testable import SimHarness

private struct FixedDistanceScenario: SimScenario {
    let name = "fixed"
    let distance: Double
    func run(conditions: Conditions) throws -> Trace {
        func tick(time: Double, x: Double) -> Trace.Tick {
            Trace.Tick(
                time: time,
                jointPositions: [Double](repeating: 0, count: 12),
                jointVelocities: [Double](repeating: 0, count: 12),
                commandedPositions: [Double](repeating: 0, count: 12),
                commandedKp: 20, commandedKd: 0.5,
                basePosition: SIMD3(x, 0, 0.3),
                projectedGravity: SIMD3(0, 0, -1),
                orientation: SIMD4(1, 0, 0, 0),
                angularVelocity: SIMD3(0, 0, 0),
                footContacts: [true, true, true, true])
        }
        return Trace(
            ticks: [tick(time: 0, x: 0), tick(time: 1, x: distance)],
            conditions: conditions, terminatedEarly: false)
    }
}

private struct ThrowingOnOneSeedScenario: SimScenario {
    let name = "throws"
    let badSeed: UInt64
    struct Boom: Error, CustomStringConvertible { let description = "boom" }
    func run(conditions: Conditions) throws -> Trace {
        if conditions.seed == badSeed { throw Boom() }
        return Trace(ticks: [], conditions: conditions, terminatedEarly: false)
    }
}

@Test func runnerProducesOneOutcomePerExpandedEpisode() {
    let report = SweepRunner.run(
        ScenarioDeclaration(
            name: "s", executor: FixedDistanceScenario(distance: 1.5), axes: [:],
            seeds: 1...5, jitter: .none, metrics: [.forwardDistance]))
    #expect(report.episodeCount == 5)
}

@Test func runnerAppliesEveryDeclaredMetric() {
    let report = SweepRunner.run(
        ScenarioDeclaration(
            name: "s", executor: FixedDistanceScenario(distance: 1.5), axes: [:],
            seeds: 1...3, jitter: .none, metrics: [.forwardDistance, .fell]))
    #expect(report.summaries["forwardDistance"] != nil)
    #expect(report.summaries["fell"] != nil)
}

/// One bad episode must not discard the other 169.
@Test func aThrowingEpisodeIsRecordedAndTheSweepContinues() {
    let report = SweepRunner.run(
        ScenarioDeclaration(
            name: "s", executor: ThrowingOnOneSeedScenario(badSeed: 3), axes: [:],
            seeds: 1...5, jitter: .none, metrics: [.forwardDistance]))
    #expect(report.episodeCount == 5)
    #expect(report.failedEpisodes.count == 1)
    #expect(report.failedEpisodes.first?.seed == 3)
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `swift test --filter SweepRunner`
Expected: FAIL — `cannot find 'SweepRunner' in scope`

- [ ] **Step 3: Implement**

```swift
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
```

- [ ] **Step 4: Run to verify it passes**

Run: `swift test --filter SweepRunner`
Expected: PASS, 3 tests

- [ ] **Step 5: Commit**

```bash
git add Sources/SimHarness/SweepRunner.swift Tests/SimHarnessTests/SweepRunnerTests.swift
git commit -m "feat(sim-harness): sweep runner tolerating per-episode failure"
```

---

### Task 8: Trace recording in Go2WalkPolicySimRunner

**Files:**
- Modify: `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift`
- Modify: `Package.swift`
- Test: `Tests/Go2WalkPolicySimTests/Go2WalkPolicyTraceTests.swift`

**Interfaces:**
- Consumes: `Trace` from Task 3.
- Produces: `Go2WalkPolicySimResult.trace: Trace` — the existing scalar fields stay, so every current caller and test keeps working.

**Amended after Task 8's review, with the human partner's ruling — this supersedes the tick-recording code and the count assertion shown below:**

N control steps produce **N+1** state boundaries, so N ticks cannot pin both ends of an episode. The shipped-then-corrected version sampled `basePosition` after the physics step while every other field came from the top of the loop, which produced three sampling conventions in one trace. Measured consequences: the first per-tick Δx was 2.14× the second while the robot was accelerating from rest, a duplicated `basePosition` appeared at the walk→lie-down handover, `duration` under-reported by one control period on every episode, and trace-vs-scalar disagreed by 1.95 mm (displacement) and 2.35 mm (final height) on lie-down episodes — via the normal end-of-loop return, where no test looked.

The contract is therefore:
- **Every tick is a coherent whole-robot snapshot at `time = step * controlPeriodSeconds`** — all fields, `basePosition` included, read before the command is applied and before decimation.
- **One terminal tick is appended at each of the three return sites**, capturing the final state. Its `commanded*` fields repeat the last command actually applied, which is physically true because the PD target is held until superseded.
- **`ticks.count == maxSteps + 1`** on a budget-exhausted episode. Both endpoints then match the runner's scalars exactly, on all three return paths.

Tasks 9 and 10 read traces produced under this contract.

`Go2WalkPolicySim` gains a `SimHarness` dependency for the `Trace` type. This does not violate the no-MuJoCo rule for `SimHarness` — the dependency points *from* the MuJoCo target *to* the pure one.

- [ ] **Step 1: Add the dependency**

In `Package.swift`, change the `Go2WalkPolicySim` target:

```swift
    .target(
        name: "Go2WalkPolicySim",
        dependencies: ["Go2WalkPolicy", "RobotKit", "RobotKitGo2", "RobotKitSim", "MuJoCo", "SimHarness"]),
```

- [ ] **Step 2: Write the failing test**

```swift
// Tests/Go2WalkPolicySimTests/Go2WalkPolicyTraceTests.swift
import Foundation
import RobotKitSim
import SimHarness
import Testing

@testable import Go2WalkPolicySim

@Test func episodeRecordsOneTickPerControlStep() throws {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)
    let runner = try Go2WalkPolicySimRunner(modelXMLPath: modelXMLPath)

    let result = runner.runEpisode(maxSteps: 50)

    #expect(result.trace.ticks.count == 50)
    #expect(result.trace.ticks[0].jointPositions.count == 12)
    #expect(result.trace.ticks[0].footContacts.count == 4)
    // The trace must agree with the scalar the existing tests assert on,
    // or metrics computed from it would silently disagree with the suite.
    let traced = (result.trace.endBasePosition?.x ?? 0) - (result.trace.startBasePosition?.x ?? 0)
    #expect(abs(traced - result.forwardDisplacementMeters) < 1e-9)
}
```

- [ ] **Step 3: Run to verify it fails**

Run: `swift test --filter episodeRecordsOneTickPerControlStep`
Expected: FAIL — `value of type 'Go2WalkPolicySimResult' has no member 'trace'`

- [ ] **Step 4: Implement**

In `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift`:

Add `import SimHarness` at the top. Add to `Go2WalkPolicySimResult`:

```swift
    /// The full recorded episode. The scalars above are retained because
    /// existing tests and `go2-walk-policy-demo` read them; new questions
    /// should be asked of this instead.
    public let trace: Trace
```

Inside `runEpisode`, declare a tick buffer next to `lieDown`:

```swift
        var ticks: [Trace.Tick] = []
```

Immediately after `simulator.applyLowCmd(...)` in **both** the lie-down branch and the policy branch, append the tick. In the lie-down branch, after `simulator.applyLowCmd(adapter.lowCmd(from: command))`:

```swift
                ticks.append(
                    Trace.Tick(
                        time: Double(step) * Self.controlPeriodSeconds,
                        jointPositions: (0..<12).map { Double(state.motorState[$0].q) },
                        jointVelocities: (0..<12).map { Double(state.motorState[$0].dq) },
                        commandedPositions: JointLimitClamp.clamp(positions),
                        commandedKp: kp, commandedKd: kd,
                        basePosition: SIMD3(
                            simulator.baseHorizontalPosition.x,
                            simulator.baseHorizontalPosition.y, simulator.baseHeight),
                        projectedGravity: SIMD3(gravity.0, gravity.1, gravity.2),
                        orientation: SIMD4(
                            Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                            Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])),
                        angularVelocity: SIMD3(
                            Double(state.imuState.gyroscope[0]), Double(state.imuState.gyroscope[1]),
                            Double(state.imuState.gyroscope[2])),
                        footContacts: (0..<4).map { state.footForce[$0] > 1 }))
```

In the policy branch, after `simulator.step()` loop:

```swift
            ticks.append(
                Trace.Tick(
                    time: Double(step) * Self.controlPeriodSeconds,
                    jointPositions: unitreeQ.map { Double($0) },
                    jointVelocities: unitreeDq.map { Double($0) },
                    commandedPositions: clampedTargets,
                    commandedKp: Go2WalkPolicyAction.pdGainKp,
                    commandedKd: Go2WalkPolicyAction.pdGainKd,
                    basePosition: SIMD3(
                        simulator.baseHorizontalPosition.x,
                        simulator.baseHorizontalPosition.y, simulator.baseHeight),
                    projectedGravity: SIMD3(gravity.0, gravity.1, gravity.2),
                    orientation: SIMD4(
                        Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                        Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])),
                    angularVelocity: SIMD3(
                        Double(state.imuState.gyroscope[0]), Double(state.imuState.gyroscope[1]),
                        Double(state.imuState.gyroscope[2])),
                    footContacts: (0..<4).map { state.footForce[$0] > 1 }))
```

Every `return Go2WalkPolicySimResult(...)` site gains a `trace:` argument. Build the trace with a helper declared just above the loop:

```swift
        func trace(terminatedEarly: Bool) -> Trace {
            Trace(
                ticks: ticks,
                conditions: Conditions.derive(seed: 0, axes: [:], bounds: .none),
                terminatedEarly: terminatedEarly)
        }
```

Pass `trace: trace(terminatedEarly: true)` at the fall-detector return, and `trace: trace(terminatedEarly: false)` at the other two.

Note: the placeholder `Conditions` here is replaced in Task 9, where the scenario passes real conditions in.

- [ ] **Step 5: Run to verify it passes**

Run: `swift test --filter Go2WalkPolicy`
Expected: PASS — the new test plus all existing `Go2WalkPolicySim` tests

- [ ] **Step 6: Commit**

```bash
git add Package.swift Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift Tests/Go2WalkPolicySimTests/Go2WalkPolicyTraceTests.swift
git commit -m "feat(sim-harness): record a Trace from the walk-policy sim runner"
```

---

### Task 9: Go2 walk scenario with jitter

**Files:**
- Create: `Sources/SimHarnessGo2/Go2WalkScenario.swift`
- Modify: `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift`
- Modify: `Package.swift`
- Test: `Tests/SimHarnessGo2Tests/Go2WalkScenarioTests.swift`

**Interfaces:**
- Consumes: `SimScenario`, `Conditions`, `Trace`, `Go2WalkPolicySimRunner`.
- Produces: `struct Go2WalkScenario: SimScenario { init(modelXMLPath: String); var name: String { "walk-then-stop" } }`, reading `conditions.axes["walkSteps"]` (absent → no budget) and applying jitter.
- Also produces: `Go2WalkPolicySimRunner.runEpisode(maxSteps:walkSteps:conditions:)` — the existing two-argument form stays, defaulting `conditions` to a `.none`-jitter seed-0 value.

- [ ] **Step 1: Add the targets**

In `Package.swift`:

```swift
    .target(name: "SimHarnessGo2", dependencies: ["SimHarness", "Go2WalkPolicySim"]),
    .testTarget(name: "SimHarnessGo2Tests", dependencies: ["SimHarnessGo2"]),
```

- [ ] **Step 2: Write the failing test**

```swift
// Tests/SimHarnessGo2Tests/Go2WalkScenarioTests.swift
import Foundation
import RobotKitSim
import SimHarness
import Testing

@testable import SimHarnessGo2

private func modelPath() throws -> String? {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README")
        return nil
    }
    return try Go2SimModel.writeWrapper(besideScene: scene)
}

@Test func scenarioRunsAnEpisodeAndReturnsAPopulatedTrace() throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let conditions = Conditions.derive(seed: 1, axes: ["walkSteps": 30], bounds: .none)

    let trace = try scenario.run(conditions: conditions)

    #expect(!trace.ticks.isEmpty)
    #expect(trace.conditions.seed == 1)
}

/// Jitter has to actually reach the simulator. If it is dropped, every
/// seed produces an identical episode and the fall rate is meaningless.
@Test func differentSeedsProduceDifferentTrajectories() throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let axes = ["walkSteps": 40.0]

    let first = try scenario.run(
        conditions: Conditions.derive(seed: 1, axes: axes, bounds: .default))
    let second = try scenario.run(
        conditions: Conditions.derive(seed: 2, axes: axes, bounds: .default))

    let firstX = first.endBasePosition?.x ?? 0
    let secondX = second.endBasePosition?.x ?? 0
    #expect(firstX != secondX)
}

@Test func noJitterReproducesTheSameTrajectory() throws {
    guard let path = try modelPath() else { return }
    let scenario = Go2WalkScenario(modelXMLPath: path)
    let axes = ["walkSteps": 40.0]

    let first = try scenario.run(conditions: Conditions.derive(seed: 1, axes: axes, bounds: .none))
    let second = try scenario.run(conditions: Conditions.derive(seed: 2, axes: axes, bounds: .none))

    #expect(first.endBasePosition?.x == second.endBasePosition?.x)
}
```

- [ ] **Step 3: Run to verify it fails**

Run: `swift test --filter Go2WalkScenario`
Expected: FAIL — `cannot find 'Go2WalkScenario' in scope`

- [ ] **Step 4: Thread conditions into the runner**

In `Go2WalkPolicySimRunner`, change the signature and the reset:

```swift
    public func runEpisode(
        maxSteps: Int, walkSteps: Int? = nil,
        conditions: Conditions = Conditions.derive(seed: 0, axes: [:], bounds: .none)
    ) -> Go2WalkPolicySimResult {
```

Replace the existing reset call with a jittered one:

```swift
        var generator = SeededGenerator(seed: conditions.seed)
        let jitteredPose = startPoseUnitree.map {
            $0 + generator.symmetricJitter(magnitude: abs(conditions.jointPoseJitter))
        }
        simulator.reset(
            baseHeight: 0.32 + conditions.baseHeightJitter, jointPositions: jitteredPose)
```

and make the `trace(terminatedEarly:)` helper use the real conditions:

```swift
        func trace(terminatedEarly: Bool) -> Trace {
            Trace(ticks: ticks, conditions: conditions, terminatedEarly: terminatedEarly)
        }
```

Note: yaw jitter is deliberately not applied here — `Go2Simulator.reset`
takes only base height and joint positions, and adding base-orientation
reset is new simulator surface. Leave `conditions.yawJitter` unread for
now; Task 10's README note records it as a known gap for sub-project 3.

- [ ] **Step 5: Implement the scenario**

```swift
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
```

- [ ] **Step 6: Run to verify it passes**

Run: `swift test --filter Go2WalkScenario`
Expected: PASS, 3 tests

- [ ] **Step 7: Commit**

```bash
git add Package.swift Sources/SimHarnessGo2/Go2WalkScenario.swift Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift Tests/SimHarnessGo2Tests/Go2WalkScenarioTests.swift
git commit -m "feat(sim-harness): Go2 walk scenario with initial-condition jitter"
```

---

### Task 10: The `sim` executable, replacing go2-walk-calibration

**Files:**
- Create: `Sources/sim/main.swift`
- Delete: `Sources/go2-walk-calibration/main.swift`
- Modify: `Package.swift`
- Modify: `README.md`

**Interfaces:**
- Consumes: everything above.
- Produces: `swift run -c release sim list` and `swift run -c release sim run --scenario walk-then-stop [--seeds N] [--from N --to N --by N]`

- [ ] **Step 1: Swap the executable targets in Package.swift**

Replace the `Go2WalkCalibration` target and product with:

```swift
    .executableTarget(
        name: "Sim", dependencies: ["SimHarness", "SimHarnessGo2", "Go2WalkPolicySim"],
        path: "Sources/sim"),
```

and

```swift
    .executable(name: "sim", targets: ["Sim"]),
```

- [ ] **Step 2: Write the executable**

```swift
// Sources/sim/main.swift
//
// Runs declared sim scenarios and reports what the robot actually did.
//
// Replaces go2-walk-calibration, whose numbers (0.68 m/s effective speed,
// the 35% fall rate that motivated Go2WalkPolicyStopRamp) came from a
// hand-written throwaway. Those measurements are now declared, seeded and
// reproducible.
import Foundation
import Go2WalkPolicySim
import RobotKitSim
import SimHarness
import SimHarnessGo2

let arguments = Array(CommandLine.arguments.dropFirst())

func resolveModelPath() -> String {
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        print("""
            [sim] Menagerie Go2 not found in \(searchDirs).
            Fetch it with:
              git clone --depth 1 --filter=blob:none --sparse \\
                https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
              git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
            """)
        exit(2)
    }
    do {
        return try Go2SimModel.writeWrapper(besideScene: scene)
    } catch {
        print("[sim] could not write the model wrapper: \(error)")
        exit(1)
    }
}

func declarations() -> [ScenarioDeclaration] {
    let path = resolveModelPath()
    return [
        ScenarioDeclaration(
            name: "walk-then-stop",
            executor: Go2WalkScenario(modelXMLPath: path),
            axes: ["walkSteps": .range(108...140, by: 2)],
            seeds: 1...5,
            jitter: .default,
            metrics: [.forwardDistance, .fell, .finalBaseHeight, .peakJointVelocity]),
        ScenarioDeclaration(
            name: "walk-only",
            executor: Go2WalkScenario(modelXMLPath: path),
            axes: ["walkSteps": .range(50...500, by: 50)],
            seeds: 1...1,
            jitter: .none,
            metrics: [.forwardDistance, .fell, .episodeDuration]),
    ]
}

guard let command = arguments.first else {
    print("""
        sim -- run declared simulation scenarios and report measured behavior.

          sim list
          sim run --scenario <name> [--seeds <n>] [--from <n> --to <n> --by <n>]

        --seeds overrides the seed count; --from/--to/--by override the
        walkSteps axis. Both exist so a failing episode can be re-run alone.
        """)
    exit(0)
}

switch command {
case "list":
    for declaration in declarations() {
        print("\(declaration.name)  (\(declaration.expand().count) episodes)")
    }

case "run":
    var scenarioName: String?
    var seedCount: UInt64?
    var from: Double?
    var to: Double?
    var by: Double?
    var index = 1
    while index < arguments.count {
        switch arguments[index] {
        case "--scenario": index += 1; if index < arguments.count { scenarioName = arguments[index] }
        case "--seeds":
            index += 1
            if index < arguments.count { seedCount = UInt64(arguments[index]) }
        case "--from": index += 1; if index < arguments.count { from = Double(arguments[index]) }
        case "--to": index += 1; if index < arguments.count { to = Double(arguments[index]) }
        case "--by": index += 1; if index < arguments.count { by = Double(arguments[index]) }
        default:
            print("[sim] unknown argument: \(arguments[index])")
            exit(2)
        }
        index += 1
    }
    guard let scenarioName else {
        print("[sim] --scenario is required")
        exit(2)
    }
    guard var declaration = declarations().first(where: { $0.name == scenarioName }) else {
        print("[sim] no scenario named '\(scenarioName)'")
        exit(2)
    }
    if let seedCount {
        declaration = ScenarioDeclaration(
            name: declaration.name, executor: declaration.executor, axes: declaration.axes,
            seeds: 1...max(1, seedCount), jitter: declaration.jitter,
            metrics: declaration.metrics)
    }
    if let from, let to, let by {
        declaration = ScenarioDeclaration(
            name: declaration.name, executor: declaration.executor,
            axes: ["walkSteps": .range(from...to, by: by)], seeds: declaration.seeds,
            jitter: declaration.jitter, metrics: declaration.metrics)
    }
    print(SweepRunner.run(declaration).renderText())

default:
    print("[sim] unknown command: \(command)")
    exit(2)
}
```

- [ ] **Step 3: Delete the old executable**

```bash
git rm -r Sources/go2-walk-calibration
```

- [ ] **Step 4: Update the README**

Replace the `go2-walk-calibration` bullet in "What's here" with:

```markdown
- `sim` — runs declared simulation scenarios across a sweep of seeded
  conditions and reports percentile metrics (distance, fall rate, final
  base height, peak joint velocity). This is where the numbers in
  `go2-walk-policy-real`'s `--walk-distance` conversion and the checklist's
  warnings come from — measured, seeded and reproducible. Every episode is
  reproducible from its seed, which failed episodes report. Use
  `-c release`.

      swift run -c release sim list
      swift run -c release sim run --scenario walk-then-stop
      swift run -c release sim run --scenario walk-only
      swift run -c release sim run --scenario walk-then-stop --seeds 1 --from 108 --to 140 --by 2

  Known gap, closed during the final review wave: `Conditions.yawJitter`
  was derived but not applied at the time this task was written —
  `Go2Simulator.reset` took base height and joint positions only, so
  base-orientation jitter waited for the simulator surface added in
  sub-project 3. `Go2Simulator.reset` now also accepts `yaw:`, and
  `Go2WalkPolicySimRunner.runEpisode` passes `conditions.yawJitter`
  through to it, so this axis is genuinely exercised. That change moved
  the `walk-then-stop` forward-distance range measured elsewhere in this
  plan and in `docs/go2-walk-policy-real-checklist.md` — re-measure rather
  than trusting either doc's older numbers by eye.
```

- [ ] **Step 5: Verify the whole suite and the executable**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test
swift run -c release sim list
swift run -c release sim run --scenario walk-then-stop --seeds 2 --from 110 --to 114 --by 2
```

Expected: all tests pass; `list` prints both scenarios with episode counts; `run` prints a report with percentile lines for each metric and a `fell rate` line.

- [ ] **Step 6: Commit**

```bash
git add -A
git commit -m "feat(sim-harness): sim executable replacing go2-walk-calibration"
```

---

## Self-Review

**Spec coverage:** `SimScenario` (Task 5), `Conditions` + pure seed derivation (Tasks 1–2), `Trace` (Tasks 3, 8), metrics as reductions with the closed `MetricValue` enum (Task 4), `ScenarioDeclaration` distinct from the protocol (Task 5), sweep as axes × seeds (Task 5), percentiles for scalars and rates for flags (Task 6), per-episode failure tolerance (Tasks 6–7), failing seeds reported for reproduction (Task 6), initial-condition jitter with no new simulator surface (Task 9), CLI without a plugin (Task 10), `go2-walk-calibration` folded in (Task 10), `SimHarness` free of MuJoCo (Task 1 target has no dependencies).

**Known deviation from the spec, closed during the final review wave:** the spec lists `yawJitter` in `Conditions` for sub-project 1. At the time this plan was written it was derived but not applied, because `Go2Simulator.reset` exposed no base-orientation parameter and adding one was new simulator surface that belonged with sub-project 3's `MjModel` work. Task 9 Step 4 and a README note both recorded this at the time. Sub-project 3 has since landed a `yaw:` parameter on `Go2Simulator.reset`, `Go2WalkPolicySimRunner.runEpisode` now passes `conditions.yawJitter` through to it, and the README note that flagged the gap was removed once it closed — this plan keeps the history instead of erasing it. See `docs/go2-walk-policy-real-checklist.md` for the re-measured numbers this unblocked.

**Type consistency:** `Conditions.derive(seed:axes:bounds:)` is used with that signature in Tasks 2, 3, 5, 6, 8, 9, 10. `Trace(ticks:conditions:terminatedEarly:)` matches across Tasks 3, 7, 8, 9. `Metric.reduce` returns `MetricValue` in Tasks 4, 6, 7. `ScenarioDeclaration(name:executor:axes:seeds:jitter:metrics:)` matches across Tasks 5, 7, 10. `runEpisode(maxSteps:walkSteps:conditions:)` matches between Tasks 8, 9.
