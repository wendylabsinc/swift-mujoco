# go2-walk-demo Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A new `go2-walk-demo` target that learns a Go2 trot on flat ground, replacing the stand-still local optimum `go2-locomotion-demo` converges to.

**Architecture:** A new `Go2WalkEnv` (47-value observation with a gait clock, randomised velocity commands, an eight-term reward with foot air time) in `RobotKitTraining`, trained by an upgraded `PPOTrainer` (GAE, advantage normalisation, entropy bonus, log-std floor, minibatching) in `MLXPolicyTraining`, with rollout workers sharing one compiled `MjModel` instead of recompiling per episode.

**Tech Stack:** Swift 6.3, MuJoCo 3.10 via `CMuJoCo`, MLX-Swift 0.31.6 (Metal, macOS only), Swift Testing.

**Spec:** `docs/superpowers/specs/2026-08-08-go2-walk-demo-design.md`

## Global Constraints

- Swift tools version 6.3, `swift-version 6` (strict concurrency). All new library code must compile under it.
- The MLX-dependent targets (`MLXPolicyTraining`, `go2-walk-demo`) are gated behind `MUJOCO_RL_DEMO=1` in `Package.swift` and build only via `xcodebuild`, never `swift build`.
- Build/test commands require `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`.
- Library tests run with `swift test --skip MLXPolicyTrainingTests`. Tests touching `MLXPolicyTraining` require `xcodebuild test -scheme swift-mujoco-Package -destination 'platform=macOS' -skipPackagePluginValidation`.
- Tests use Swift Testing: `import Testing`, top-level `@Test func`, `#expect(...)`.
- Do not modify `Go2TrainingEnv`, `Go2TrainingObservation`, `Go2PolicyController`, `go2-locomotion-demo`, or `go2-policy-demo`. They keep working against `go2-policy-checkpoint.json`.
- New checkpoints go to `go2-walk-checkpoint.json`. Never write `go2-policy-checkpoint.json`.
- `RobotKitTrainingTests` constructs a real `Go2TrainingEnv`/`Go2WalkEnv` and needs the Menagerie Go2 in `.cache/mujoco_menagerie` (already present on this machine).
- Canonical joint order is the Unitree firmware's (FR, FL, RR, RL), 12 joints, via `Go2JointMap.unitreeOrder`.
- Control runs at 50 Hz (`Go2Simulator.controlDecimation == 10`, 2 ms physics timestep).

---

### Task 1: Expose per-foot contact forces on `Go2Simulator`

The air-time reward needs un-clamped per-foot contact. `footContactForces()` already exists but is `private` and reaches callers only through `lowState().footForce`, which clamps to `Int16`.

**Files:**
- Modify: `Sources/RobotKitSim/Go2Simulator.swift:246`
- Test: `Tests/RobotKitSimTests/Go2SimulatorTests.swift`

**Interfaces:**
- Consumes: nothing.
- Produces: `public var footContactForces: [Double]` on `Go2Simulator` — summed contact normal force per foot geom, in canonical leg order (FR, FL, RR, RL), count 4.

- [ ] **Step 1: Write the failing test**

Append to `Tests/RobotKitSimTests/Go2SimulatorTests.swift`:

```swift
@Test func footContactForcesAreExposedPerLeg() throws {
    let sim = try Go2Simulator(modelXMLPath: Go2TestModel.path)
    sim.reset(baseHeight: 0.32, jointPositions: Array(repeating: [0.0, 0.8, -1.5], count: 4).flatMap { $0 })
    #expect(sim.footContactForces.count == 4)
    #expect(sim.footContactForces.allSatisfy { $0 >= 0 })
}
```

If `Go2TestModel.path` does not exist in this test target, use the same model-resolution helper the neighbouring tests in this file already use; do not invent a new one.

- [ ] **Step 2: Run test to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --skip MLXPolicyTrainingTests --filter footContactForcesAreExposedPerLeg
```

Expected: FAIL — `value of type 'Go2Simulator' has no member 'footContactForces'`.

- [ ] **Step 3: Change the accessor**

In `Sources/RobotKitSim/Go2Simulator.swift`, change

```swift
    /// Summed contact normal force per foot geom, in canonical leg order.
    private func footContactForces() -> [Double] {
```

to

```swift
    /// Summed contact normal force per foot geom, in canonical leg order.
    ///
    /// Public because the walking reward's foot-air-time term needs
    /// un-clamped contact: `lowState().footForce` is the same data clamped to
    /// `Int16`, which loses sub-newton resolution right where a foot is
    /// lifting off or touching down.
    public var footContactForces: [Double] {
```

and update the single existing call site in `lowState()` from `footContactForces()` to `footContactForces`.

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter RobotKitSimTests
```

Expected: PASS, including the pre-existing `lowState` foot-force tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitSim/Go2Simulator.swift Tests/RobotKitSimTests/Go2SimulatorTests.swift
git commit -m "feat: expose un-clamped per-foot contact forces on Go2Simulator"
```

---

### Task 2: Record termination cause and final observation in `Trajectory`

GAE must distinguish a fall (bootstrap 0) from hitting `maxSteps` (bootstrap `V(s_T)`). `collectEpisode` currently collapses both into one `break` at `Rollout.swift:67`.

**Files:**
- Modify: `Sources/MuJoCoRLEnv/Rollout.swift:8-23` (the `Trajectory` struct), `:44-70` (`collectEpisode`)
- Test: `Tests/MuJoCoRLEnvTests/RolloutTests.swift`

**Interfaces:**
- Consumes: `Go2Simulator.footContactForces` (not used here).
- Produces:
  - `Trajectory.terminated: Bool` — true when the environment ended the episode on its own terms (`env.isTerminated`), false when the harness cut it off at `maxSteps`.
  - `Trajectory.finalObservation: [Float]` — the observation *after* the last recorded action, used to bootstrap `V(s_T)` on a timeout.

- [ ] **Step 1: Write the failing test**

Create `Tests/MuJoCoRLEnvTests/RolloutTests.swift`:

```swift
import RobotKit
import Testing

@testable import MuJoCoRLEnv

/// A deterministic environment that terminates after `terminateAfter` steps.
/// Observation is a single value: the step count.
private struct CountingEnv: Environment {
    typealias Observation = CountingObservation
    typealias Action = [Float]

    let terminateAfter: Int
    var steps = 0

    mutating func reset() -> CountingObservation {
        steps = 0
        return CountingObservation(value: 0)
    }

    mutating func act(_ action: [Float]) -> CountingObservation {
        steps += 1
        return CountingObservation(value: Float(steps))
    }

    var isTerminated: Bool { steps >= terminateAfter }
}

private struct CountingObservation: ObservationEncoding {
    let value: Float
    var asArray: [Float] { [value] }
}

private func flatWeights() -> PolicyWeights {
    PolicyWeights(
        w1: [0], b1: [0], w2: [0], b2: [0], logStd: [-10],
        inputDimensions: 1, hiddenDimensions: 1, actionDimensions: 1
    )
}

@Test func episodeEndingOnItsOwnTermsIsMarkedTerminated() {
    let trajectory = collectEpisode(
        makeEnvironment: { CountingEnv(terminateAfter: 3) }, weights: flatWeights(),
        reward: { _ in 1 }, maxSteps: 100, seed: 1
    )
    #expect(trajectory.terminated == true)
    #expect(trajectory.rewards.count == 3)
    #expect(trajectory.finalObservation == [3])
}

@Test func episodeCutOffByMaxStepsIsNotMarkedTerminated() {
    let trajectory = collectEpisode(
        makeEnvironment: { CountingEnv(terminateAfter: 1000) }, weights: flatWeights(),
        reward: { _ in 1 }, maxSteps: 5, seed: 1
    )
    #expect(trajectory.terminated == false)
    #expect(trajectory.rewards.count == 5)
    #expect(trajectory.finalObservation == [5])
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --skip MLXPolicyTrainingTests --filter RolloutTests
```

Expected: FAIL — `value of type 'Trajectory' has no member 'terminated'`.

- [ ] **Step 3: Add the fields and populate them**

In `Sources/MuJoCoRLEnv/Rollout.swift`, replace the `Trajectory` struct with:

```swift
public struct Trajectory: Sendable {
    public var observations: [[Float]]
    public var actions: [[Float]]
    public var logProbs: [Float]
    public var rewards: [Float]
    /// True when the environment ended the episode on its own terms (a fall).
    /// False when the harness cut it off at `maxSteps`. GAE bootstraps a
    /// truncated episode with `V(finalObservation)` and a terminated one with
    /// zero — conflating the two teaches the value function that surviving to
    /// the time limit is as bad as falling.
    public var terminated: Bool
    /// The observation after the last recorded action, for that bootstrap.
    public var finalObservation: [Float]

    public init(
        observations: [[Float]] = [], actions: [[Float]] = [], logProbs: [Float] = [],
        rewards: [Float] = [], terminated: Bool = false, finalObservation: [Float] = []
    ) {
        self.observations = observations
        self.actions = actions
        self.logProbs = logProbs
        self.rewards = rewards
        self.terminated = terminated
        self.finalObservation = finalObservation
    }
}
```

In `collectEpisode`, replace the loop's exit condition (currently `if env.isTerminated || steps >= maxSteps { break }`) with:

```swift
        observation = nextObservation
        if env.isTerminated {
            trajectory.terminated = true
            break
        }
        if steps >= maxSteps {
            trajectory.terminated = false
            break
        }
    }
    trajectory.finalObservation = observation.asArray
    return trajectory
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter MuJoCoRLEnvTests
```

Expected: PASS, including pre-existing rollout/cartpole tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/MuJoCoRLEnv/Rollout.swift Tests/MuJoCoRLEnvTests/RolloutTests.swift
git commit -m "feat: record termination cause and final observation in Trajectory"
```

---

### Task 3: Generalised advantage estimation

The highest-value test in this plan. GAE is easy to get subtly wrong and a wrong implementation mistrains silently for a full overnight run, so it is tested against a hand-computed trajectory.

**Files:**
- Create: `Sources/MuJoCoRLEnv/Advantage.swift`
- Test: `Tests/MuJoCoRLEnvTests/AdvantageTests.swift`

**Interfaces:**
- Consumes: `Trajectory.terminated`, `Trajectory.finalObservation` from Task 2.
- Produces:
  - `public func generalisedAdvantages(rewards: [Float], values: [Float], finalValue: Float, terminated: Bool, gamma: Float, lambda: Float) -> [Float]`
  - `public func normalised(_ values: [Float]) -> [Float]` — zero mean, unit variance, `1e-8` epsilon; returns the input unchanged when `count < 2`.

- [ ] **Step 1: Write the failing test**

Create `Tests/MuJoCoRLEnvTests/AdvantageTests.swift`:

```swift
import Testing

@testable import MuJoCoRLEnv

/// Hand-computed. rewards [1, 1, 1], values [0.5, 0.5, 0.5], gamma 1.0,
/// lambda 1.0, terminated (so the bootstrap after the last step is 0).
///
///   delta_2 = 1 + 1.0 * 0     - 0.5 = 0.5
///   delta_1 = 1 + 1.0 * 0.5   - 0.5 = 1.0
///   delta_0 = 1 + 1.0 * 0.5   - 0.5 = 1.0
///
///   A_2 = 0.5
///   A_1 = 1.0 + 1.0 * 1.0 * 0.5 = 1.5
///   A_0 = 1.0 + 1.0 * 1.0 * 1.5 = 2.5
@Test func gaeMatchesHandComputedTerminatedEpisode() {
    let advantages = generalisedAdvantages(
        rewards: [1, 1, 1], values: [0.5, 0.5, 0.5], finalValue: 99,
        terminated: true, gamma: 1.0, lambda: 1.0
    )
    #expect(advantages.count == 3)
    #expect(abs(advantages[0] - 2.5) < 1e-5)
    #expect(abs(advantages[1] - 1.5) < 1e-5)
    #expect(abs(advantages[2] - 0.5) < 1e-5)
}

/// Same numbers, but truncated: the bootstrap after the last step is
/// `finalValue` (2.0) rather than 0.
///
///   delta_2 = 1 + 1.0 * 2.0 - 0.5 = 2.5
///   delta_1 = 1 + 1.0 * 0.5 - 0.5 = 1.0
///   delta_0 = 1 + 1.0 * 0.5 - 0.5 = 1.0
///
///   A_2 = 2.5, A_1 = 3.5, A_0 = 4.5
@Test func gaeBootstrapsWithFinalValueWhenTruncated() {
    let advantages = generalisedAdvantages(
        rewards: [1, 1, 1], values: [0.5, 0.5, 0.5], finalValue: 2.0,
        terminated: false, gamma: 1.0, lambda: 1.0
    )
    #expect(abs(advantages[0] - 4.5) < 1e-5)
    #expect(abs(advantages[1] - 3.5) < 1e-5)
    #expect(abs(advantages[2] - 2.5) < 1e-5)
}

/// A terminated episode must ignore finalValue entirely — this is the exact
/// bug that would otherwise train the policy to believe falling is survivable.
@Test func terminatedEpisodeIgnoresFinalValue() {
    let a = generalisedAdvantages(
        rewards: [1, 1], values: [0, 0], finalValue: 0,
        terminated: true, gamma: 0.99, lambda: 0.95)
    let b = generalisedAdvantages(
        rewards: [1, 1], values: [0, 0], finalValue: 1000,
        terminated: true, gamma: 0.99, lambda: 0.95)
    #expect(a == b)
}

@Test func lambdaZeroReducesToOneStepTemporalDifference() {
    let advantages = generalisedAdvantages(
        rewards: [1, 1], values: [0.25, 0.5], finalValue: 0,
        terminated: true, gamma: 0.5, lambda: 0.0
    )
    // delta_0 = 1 + 0.5 * 0.5 - 0.25 = 1.0
    // delta_1 = 1 + 0.5 * 0   - 0.5  = 0.5
    #expect(abs(advantages[0] - 1.0) < 1e-5)
    #expect(abs(advantages[1] - 0.5) < 1e-5)
}

@Test func normalisationGivesZeroMeanAndUnitVariance() {
    let out = normalised([1, 2, 3, 4])
    let mean = out.reduce(0, +) / Float(out.count)
    let variance = out.map { ($0 - mean) * ($0 - mean) }.reduce(0, +) / Float(out.count)
    #expect(abs(mean) < 1e-5)
    #expect(abs(variance - 1) < 1e-4)
}

@Test func normalisationLeavesSingleElementUnchanged() {
    #expect(normalised([7]) == [7])
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
swift test --skip MLXPolicyTrainingTests --filter AdvantageTests
```

Expected: FAIL — `cannot find 'generalisedAdvantages' in scope`.

- [ ] **Step 3: Write the implementation**

Create `Sources/MuJoCoRLEnv/Advantage.swift`:

```swift
#if canImport(Glibc)
import Glibc
#else
import Darwin
#endif

/// Generalised advantage estimation, computed backward through one episode.
///
/// `finalValue` is `V(s_T)` for the observation after the last recorded
/// action, and is used only when the episode was truncated by the harness's
/// step cap. A terminated episode (the robot fell) has no future by
/// definition, so its bootstrap is zero regardless of what `finalValue`
/// holds.
public func generalisedAdvantages(
    rewards: [Float], values: [Float], finalValue: Float, terminated: Bool,
    gamma: Float, lambda: Float
) -> [Float] {
    precondition(rewards.count == values.count, "rewards and values must be the same length")
    var advantages = [Float](repeating: 0, count: rewards.count)
    var nextValue = terminated ? 0 : finalValue
    var runningAdvantage: Float = 0
    for t in stride(from: rewards.count - 1, through: 0, by: -1) {
        let delta = rewards[t] + gamma * nextValue - values[t]
        runningAdvantage = delta + gamma * lambda * runningAdvantage
        advantages[t] = runningAdvantage
        nextValue = values[t]
    }
    return advantages
}

/// Zero mean, unit variance. PPO's clipped surrogate is scale-sensitive, so
/// an unnormalised advantage makes the effective step size drift with the
/// reward scale as training progresses. Returns the input unchanged when
/// there is nothing to normalise against.
public func normalised(_ values: [Float]) -> [Float] {
    guard values.count > 1 else { return values }
    let mean = values.reduce(0, +) / Float(values.count)
    let variance = values.map { ($0 - mean) * ($0 - mean) }.reduce(0, +) / Float(values.count)
    let deviation = sqrt(variance) + 1e-8
    return values.map { ($0 - mean) / deviation }
}
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter AdvantageTests
```

Expected: PASS, all six tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/MuJoCoRLEnv/Advantage.swift Tests/MuJoCoRLEnvTests/AdvantageTests.swift
git commit -m "feat: add GAE and advantage normalisation"
```

---

### Task 4: Upgrade `PPOTrainer`

Advantage normalisation, GAE, entropy bonus, log-std floor, minibatching, gradient clipping. Upgraded in place rather than forked: two PPO implementations in one repository would drift apart.

**Files:**
- Modify: `Sources/MLXPolicyTraining/PPOTrainer.swift` (whole file)
- Modify: `Sources/mujoco-rl-demo/main.swift` (the `ppo` call site, to pass the new config explicitly)
- Test: `Tests/MLXPolicyTrainingTests/PPOTrainerTests.swift`

**Interfaces:**
- Consumes: `generalisedAdvantages`, `normalised` (Task 3); `Trajectory.terminated`, `.finalObservation` (Task 2).
- Produces:
  - `public struct PPOConfig` with `gamma: Float`, `lambda: Float`, `clipEpsilon: Float`, `epochs: Int`, `minibatchSize: Int`, `entropyCoefficient: Float`, `logStdFloor: Float`, `maxGradientNorm: Float`, and a `public init` defaulting to `gamma: 0.99, lambda: 0.95, clipEpsilon: 0.2, epochs: 5, minibatchSize: 4096, entropyCoefficient: 0.005, logStdFloor: log(0.1), maxGradientNorm: 1.0`.
  - `PPOTrainer.init(observationDimensions:hiddenDimensions:actionDimensions:policyLearningRate:valueLearningRate:config:)`.
  - `PPOTrainer.trainStep(trajectories:) -> (policyLoss: Float, valueLoss: Float)` — signature unchanged.
  - `GaussianPolicy.init` now takes `initialLogStd: Float = log(0.5)`.

- [ ] **Step 1: Write the failing tests**

Create `Tests/MLXPolicyTrainingTests/PPOTrainerTests.swift`:

```swift
import Foundation
import MLX
import MuJoCoRLEnv
import Testing

@testable import MLXPolicyTraining

private func constantTrajectory(steps: Int, reward: Float, terminated: Bool) -> Trajectory {
    Trajectory(
        observations: Array(repeating: [Float](repeating: 0.1, count: 4), count: steps),
        actions: Array(repeating: [Float](repeating: 0.0, count: 2), count: steps),
        logProbs: [Float](repeating: -1.0, count: steps),
        rewards: [Float](repeating: reward, count: steps),
        terminated: terminated,
        finalObservation: [Float](repeating: 0.1, count: 4)
    )
}

@Test func policyStartsWithNarrowerExplorationThanUnitStandardDeviation() {
    let policy = GaussianPolicy(
        observationDimensions: 4, hiddenDimensions: 8, actionDimensions: 2)
    let std = policy.snapshot().logStd.map { exp($0) }
    #expect(std.allSatisfy { $0 > 0.4 && $0 < 0.6 })
}

@Test func logStdIsClampedToTheConfiguredFloor() {
    var config = PPOConfig()
    config.logStdFloor = log(0.3)
    let trainer = PPOTrainer(
        observationDimensions: 4, hiddenDimensions: 8, actionDimensions: 2,
        policyLearningRate: 3e-4, valueLearningRate: 1e-3, config: config)
    for _ in 0..<20 {
        _ = trainer.trainStep(trajectories: [constantTrajectory(steps: 8, reward: 1, terminated: true)])
    }
    let std = trainer.policy.snapshot().logStd.map { exp($0) }
    #expect(std.allSatisfy { $0 >= 0.3 - 1e-5 })
}

@Test func trainStepRunsAndReturnsFiniteLosses() {
    let trainer = PPOTrainer(
        observationDimensions: 4, hiddenDimensions: 8, actionDimensions: 2,
        policyLearningRate: 3e-4, valueLearningRate: 1e-3, config: PPOConfig())
    let (policyLoss, valueLoss) = trainer.trainStep(trajectories: [
        constantTrajectory(steps: 16, reward: 1, terminated: true),
        constantTrajectory(steps: 9, reward: 0, terminated: false),
    ])
    #expect(policyLoss.isFinite)
    #expect(valueLoss.isFinite)
}

@Test func minibatchingHandlesBatchesSmallerThanTheMinibatchSize() {
    var config = PPOConfig()
    config.minibatchSize = 4096
    let trainer = PPOTrainer(
        observationDimensions: 4, hiddenDimensions: 8, actionDimensions: 2,
        policyLearningRate: 3e-4, valueLearningRate: 1e-3, config: config)
    let (policyLoss, _) = trainer.trainStep(trajectories: [
        constantTrajectory(steps: 3, reward: 1, terminated: true)
    ])
    #expect(policyLoss.isFinite)
}
```

- [ ] **Step 2: Run tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
export MUJOCO_RL_DEMO=1
xcodebuild test -scheme swift-mujoco-Package -destination 'platform=macOS' -skipPackagePluginValidation 2>&1 | grep -E "error:|Test Suite|PPOTrainerTests"
```

Expected: FAIL — `cannot find 'PPOConfig' in scope`.

- [ ] **Step 3: Add `initialLogStd` to `GaussianPolicy`**

In `Sources/MLXPolicyTraining/GaussianPolicy.swift`, change the initialiser to:

```swift
    public init(
        observationDimensions: Int, hiddenDimensions: Int, actionDimensions: Int,
        initialLogStd: Float = log(0.5)
    ) {
        self.observationDimensions = observationDimensions
        self.hiddenDimensions = hiddenDimensions
        self.actionDimensions = actionDimensions
        self.fc1 = Linear(observationDimensions, hiddenDimensions)
        self.fc2 = Linear(hiddenDimensions, actionDimensions)
        // std = 1.0 (logStd = 0) is very wide against per-joint action scales
        // of 0.125-0.25 rad, and with no entropy term the surrogate shrinks it
        // monotonically from there. Start narrower and let the entropy bonus
        // and floor in PPOTrainer hold it open.
        self.logStd = MLXArray([Float](repeating: initialLogStd, count: actionDimensions))
    }
```

Add `import Foundation` at the top of that file if `log` is not already available.

- [ ] **Step 4: Rewrite `PPOTrainer`**

Replace `Sources/MLXPolicyTraining/PPOTrainer.swift` from the `public final class PPOTrainer` declaration onward (keep `ValueNetwork` as it is, but change its hidden layer count to match whatever `hiddenDimensions` is passed — it already does):

```swift
/// Tuning knobs for `PPOTrainer`. Defaults are the locomotion-appropriate
/// settings from the go2-walk-demo spec; cartpole passes its own.
public struct PPOConfig: Sendable {
    public var gamma: Float
    public var lambda: Float
    public var clipEpsilon: Float
    public var epochs: Int
    public var minibatchSize: Int
    public var entropyCoefficient: Float
    public var logStdFloor: Float
    public var maxGradientNorm: Float

    public init(
        gamma: Float = 0.99, lambda: Float = 0.95, clipEpsilon: Float = 0.2,
        epochs: Int = 5, minibatchSize: Int = 4096, entropyCoefficient: Float = 0.005,
        logStdFloor: Float = log(0.1), maxGradientNorm: Float = 1.0
    ) {
        self.gamma = gamma
        self.lambda = lambda
        self.clipEpsilon = clipEpsilon
        self.epochs = epochs
        self.minibatchSize = minibatchSize
        self.entropyCoefficient = entropyCoefficient
        self.logStdFloor = logStdFloor
        self.maxGradientNorm = maxGradientNorm
    }
}

/// Clipped-surrogate PPO with GAE, normalised advantages, an entropy bonus,
/// a log-std floor, minibatched epochs, and gradient-norm clipping.
///
/// The "old" log-probs are the ones `collectBatch` recorded at rollout time
/// using this same weight snapshot, so no separate old-policy pass is needed.
public final class PPOTrainer {
    public let policy: GaussianPolicy
    private let valueNetwork: ValueNetwork
    private let policyOptimizer: Adam
    private let valueOptimizer: Adam
    private let config: PPOConfig
    private let observationDimensions: Int
    private let actionDimensions: Int

    public init(
        observationDimensions: Int, hiddenDimensions: Int, actionDimensions: Int,
        policyLearningRate: Float, valueLearningRate: Float, config: PPOConfig
    ) {
        self.observationDimensions = observationDimensions
        self.actionDimensions = actionDimensions
        self.policy = GaussianPolicy(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions,
            actionDimensions: actionDimensions
        )
        self.valueNetwork = ValueNetwork(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions)
        self.policyOptimizer = Adam(learningRate: policyLearningRate)
        self.valueOptimizer = Adam(learningRate: valueLearningRate)
        self.config = config
        eval(policy, valueNetwork)
    }

    @discardableResult
    public func trainStep(trajectories: [Trajectory]) -> (policyLoss: Float, valueLoss: Float) {
        var flatObservations: [Float] = []
        var flatActions: [Float] = []
        var flatOldLogProbs: [Float] = []
        var flatAdvantages: [Float] = []
        var flatReturns: [Float] = []

        for trajectory in trajectories {
            guard !trajectory.rewards.isEmpty else { continue }
            // Value estimates for this trajectory's states, plus the final
            // state used for the truncation bootstrap.
            let observationCount = trajectory.observations.count
            let allObservations = trajectory.observations + [trajectory.finalObservation]
            let flat = allObservations.flatMap { $0 }
            let batch = MLXArray(flat, [observationCount + 1, observationDimensions])
            let estimates = valueNetwork(batch).asArray(Float.self)
            let values = Array(estimates[0..<observationCount])
            let finalValue = estimates[observationCount]

            let advantages = generalisedAdvantages(
                rewards: trajectory.rewards, values: values, finalValue: finalValue,
                terminated: trajectory.terminated, gamma: config.gamma, lambda: config.lambda
            )
            // The value target is the advantage plus the current estimate —
            // the standard GAE return, which is what the critic regresses on.
            for i in 0..<observationCount {
                flatReturns.append(advantages[i] + values[i])
            }
            flatAdvantages.append(contentsOf: advantages)
            for observation in trajectory.observations { flatObservations.append(contentsOf: observation) }
            for action in trajectory.actions { flatActions.append(contentsOf: action) }
            flatOldLogProbs.append(contentsOf: trajectory.logProbs)
        }

        let count = flatOldLogProbs.count
        guard count > 0 else { return (0, 0) }
        let normalisedAdvantages = normalised(flatAdvantages)

        let observationsArray = MLXArray(flatObservations, [count, observationDimensions])
        let actionsArray = MLXArray(flatActions, [count, actionDimensions])
        let oldLogProbsArray = MLXArray(flatOldLogProbs, [count, 1])
        let advantagesArray = MLXArray(normalisedAdvantages, [count, 1])
        let returnsArray = MLXArray(flatReturns, [count, 1])

        func policyLoss(model: GaussianPolicy, args: (MLXArray, MLXArray, MLXArray, MLXArray)) -> [MLXArray] {
            let (observations, actions, oldLogProbs, advantages) = args
            let mean = model(observations)
            let std = exp(model.logStd)
            let newLogProbs = gaussianLogProbMLX(actions: actions, mean: mean, std: std)
            let ratio = exp(newLogProbs - oldLogProbs)
            let surrogate1 = ratio * advantages
            let surrogate2 = clip(ratio, min: 1 - self.config.clipEpsilon, max: 1 + self.config.clipEpsilon) * advantages
            // Differential entropy of a diagonal Gaussian, up to the constant
            // term: sum(logStd). Maximising it keeps exploration open, which
            // is what stops the policy collapsing onto "stand still".
            let entropy = model.logStd.sum()
            return [-minimum(surrogate1, surrogate2).mean() - self.config.entropyCoefficient * entropy]
        }

        func valueLoss(model: ValueNetwork, args: (MLXArray, MLXArray)) -> [MLXArray] {
            let (observations, returns) = args
            return [square(model(observations) - returns).mean()]
        }

        let policyLossAndGrad = valueAndGrad(model: policy, policyLoss)
        let valueLossAndGrad = valueAndGrad(model: valueNetwork, valueLoss)

        var lastPolicyLoss: Float = 0
        var lastValueLoss: Float = 0
        var rng = SplitMix64(seed: 0x5EED)

        for _ in 0..<config.epochs {
            var order = Array(0..<count)
            order.shuffle(using: &rng)
            var start = 0
            while start < count {
                let end = Swift.min(start + config.minibatchSize, count)
                let indices = MLXArray(Array(order[start..<end]).map { Int32($0) })
                let observationBatch = observationsArray[indices]
                let actionBatch = actionsArray[indices]
                let oldLogProbBatch = oldLogProbsArray[indices]
                let advantageBatch = advantagesArray[indices]
                let returnBatch = returnsArray[indices]

                let (policyLosses, policyGradients) = policyLossAndGrad(
                    policy, (observationBatch, actionBatch, oldLogProbBatch, advantageBatch))
                policyOptimizer.update(model: policy, gradients: clipped(policyGradients))
                eval(policy, policyOptimizer)
                lastPolicyLoss = policyLosses[0].item(Float.self)

                let (valueLosses, valueGradients) = valueLossAndGrad(
                    valueNetwork, (observationBatch, returnBatch))
                valueOptimizer.update(model: valueNetwork, gradients: clipped(valueGradients))
                eval(valueNetwork, valueOptimizer)
                lastValueLoss = valueLosses[0].item(Float.self)

                // Hold exploration open: without a floor the surrogate drives
                // logStd down monotonically and the policy stops sampling.
                policy.logStd = maximum(policy.logStd, MLXArray(config.logStdFloor))
                eval(policy)

                start = end
            }
        }

        return (lastPolicyLoss, lastValueLoss)
    }

    /// Global-norm gradient clipping.
    private func clipped(_ gradients: ModuleParameters) -> ModuleParameters {
        clipGradNorm(gradients: gradients, maxNorm: config.maxGradientNorm).0
    }
}
```

If `clipGradNorm` is unavailable in mlx-swift 0.31.6 under that name, check `MLXOptimizers`' exported symbols and use the equivalent; if none exists, implement `clipped` by computing the global L2 norm across `gradients` with `MLXNN.Module`'s flattened parameters and scaling by `min(1, maxNorm / (norm + 1e-6))`. Do not skip clipping silently.

- [ ] **Step 5: Update the cartpole call site**

In `Sources/mujoco-rl-demo/main.swift`, find the `PPOTrainer(` construction and add the config argument explicitly so the behaviour change is visible in the diff rather than inherited silently:

```swift
        let trainer = PPOTrainer(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions,
            actionDimensions: actionDimensions, policyLearningRate: 3e-4, valueLearningRate: 1e-3,
            config: PPOConfig(gamma: gamma, lambda: 0.95, clipEpsilon: 0.2, epochs: 4,
                              minibatchSize: 4096, entropyCoefficient: 0.0,
                              logStdFloor: log(0.01), maxGradientNorm: 1.0)
        )
```

- [ ] **Step 6: Run tests to verify they pass**

```bash
xcodebuild test -scheme swift-mujoco-Package -destination 'platform=macOS' -skipPackagePluginValidation 2>&1 | tail -30
```

Expected: PASS, including the pre-existing `MLXPolicyTrainingTests`.

- [ ] **Step 7: Verify cartpole still trains**

```bash
xcodebuild build -scheme mujoco-rl-demo -destination 'platform=macOS' -derivedDataPath .build-xcode -configuration Release
.build-xcode/Build/Products/Release/mujoco-rl-demo ppo 2>&1 | head -20
```

Expected: mean return rises over the first ~20 iterations. If it does not, stop and diagnose before continuing — a regression here means the GAE or minibatching wiring is wrong, and everything downstream depends on it.

- [ ] **Step 8: Commit**

```bash
git add Sources/MLXPolicyTraining Sources/mujoco-rl-demo/main.swift Tests/MLXPolicyTrainingTests/PPOTrainerTests.swift
git commit -m "feat: add GAE, entropy bonus, log-std floor and minibatching to PPOTrainer"
```

---

### Task 5: Share one compiled `MjModel` across rollout workers

`collectBatch` calls `makeEnvironment()` per episode and `Go2Simulator(modelXMLPath:)` compiles the full Menagerie Go2 each time — roughly 8,000 compiles across a 500-iteration run. `mujoco-rl-demo` already solved this for cartpole; the Go2 path never got it.

**Files:**
- Modify: `Sources/RobotKitSim/Go2Simulator.swift` (add a shared-model initialiser)
- Test: `Tests/RobotKitSimTests/Go2SimulatorTests.swift`

**Interfaces:**
- Consumes: nothing from earlier tasks.
- Produces: `public init(sharedModel: MjModel)` on `Go2Simulator` — builds a fresh `MjData` against an already-compiled, already-pre-warmed model.
- Produces: `public static func prewarmed(modelXMLPath: String) -> MjModel` on `Go2Simulator` — compiles the model and forces every lazy introspection cache `Go2Simulator.init` touches (`model.joints`, `model.actuators`, `model.id(of:name:)` for each foot geom, `model.sensor(named:)` for the three sensors), on the calling thread, before the model is shared.

- [ ] **Step 1: Write the failing test**

Append to `Tests/RobotKitSimTests/Go2SimulatorTests.swift`:

```swift
@Test func twoSimulatorsCanShareOnePrewarmedModel() throws {
    let model = try Go2Simulator.prewarmed(modelXMLPath: Go2TestModel.path)
    let pose = Array(repeating: [0.0, 0.8, -1.5], count: 4).flatMap { $0 }
    let a = Go2Simulator(sharedModel: model)
    let b = Go2Simulator(sharedModel: model)
    a.reset(baseHeight: 0.32, jointPositions: pose)
    b.reset(baseHeight: 0.40, jointPositions: pose)
    // Independent MjData: stepping one must not move the other.
    a.step()
    #expect(abs(b.baseHeight - 0.40) < 1e-9)
    #expect(a.baseHeight != b.baseHeight)
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
swift test --skip MLXPolicyTrainingTests --filter twoSimulatorsCanShareOnePrewarmedModel
```

Expected: FAIL — `type 'Go2Simulator' has no member 'prewarmed'`.

- [ ] **Step 3: Add the shared-model path**

In `Sources/RobotKitSim/Go2Simulator.swift`, make the existing `private init(model: MjModel)` public and rename its label:

```swift
    /// Builds a simulator around an already-compiled model. The model must
    /// have been produced by `prewarmed(modelXMLPath:)`: `MjModel`'s lazy
    /// introspection caches are mutable, so they have to be populated on one
    /// thread before the model is shared across rollout workers, after which
    /// this initialiser only reads them.
    public init(sharedModel model: MjModel) {
        // ... existing body of the private init, unchanged ...
    }
```

Keep the two convenience initialisers working by having them delegate to it.

Add:

```swift
    /// Compiles the model and forces every lazy introspection cache
    /// `init(sharedModel:)` will read, so the result is safe to share
    /// read-only across concurrent rollout workers. Compiling per episode
    /// costs far more than the physics it sets up — the same finding
    /// `mujoco-rl-demo` documents for cartpole.
    public static func prewarmed(modelXMLPath: String) throws -> MjModel {
        let model = try MjModel.load(xmlPath: modelXMLPath)
        _ = model.joints
        _ = model.actuators
        for name in Go2JointMap.footGeomNames { _ = model.id(of: objGeom, name: name) }
        _ = model.sensor(named: "rk_gyro")
        _ = model.sensor(named: "rk_accel")
        _ = model.sensor(named: "rk_quat")
        return model
    }
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter RobotKitSimTests
```

Expected: PASS, including all pre-existing simulator tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitSim/Go2Simulator.swift Tests/RobotKitSimTests/Go2SimulatorTests.swift
git commit -m "feat: allow Go2Simulator instances to share one prewarmed MjModel"
```

---

### Task 6: `Go2WalkObservation` — the 47-value policy input

**Files:**
- Create: `Sources/RobotKitTraining/Go2WalkObservation.swift`
- Test: `Tests/RobotKitTrainingTests/Go2WalkObservationTests.swift`

**Interfaces:**
- Consumes: `RobotKit.ObservationEncoder` (45 raw values), `Go2PolicyScaling.scaleObservation`.
- Produces:
  - `public struct Go2WalkObservation: ObservationEncoding, Sendable` with `public var asArray: [Float]` (47 values).
  - `public static let observationSize = 47`.
  - `public init(rawEncoded: [Float], gaitPhase: Double, baseHeight: Double, upright: Double, baseLinearVelocity: (Double, Double, Double), baseAngularVelocity: (Double, Double, Double), commandedVelocity: (Double, Double, Double), footContactForces: [Double], torques: [Double], previousAction: [Float])`.
  - Stored, reward-only (not in `asArray`): `baseHeight`, `upright`, `baseLinearVelocity`, `baseAngularVelocity`, `commandedVelocity`, `footContactForces`, `torques`, `previousAction`.
  - `public var reward: Float = 0` — set by `Go2WalkEnv` after construction. It has to travel on the observation because `collectEpisode`'s reward closure receives only the observation, never the action, and the reward depends on the action taken.
  - `public static func gaitClock(phase: Double) -> (Float, Float)` returning `(sin(2*pi*phase), cos(2*pi*phase))`.

- [ ] **Step 1: Write the failing test**

Create `Tests/RobotKitTrainingTests/Go2WalkObservationTests.swift`:

```swift
import Foundation
import MuJoCoRLEnv
import Testing

@testable import RobotKitTraining

private func observation(gaitPhase: Double) -> Go2WalkObservation {
    Go2WalkObservation(
        rawEncoded: (0..<45).map { Float($0) }, gaitPhase: gaitPhase,
        baseHeight: 0.32, upright: 1.0,
        baseLinearVelocity: (0.3, 0, 0), baseAngularVelocity: (0, 0, 0),
        commandedVelocity: (0.3, 0, 0),
        footContactForces: [10, 0, 10, 0], torques: [Double](repeating: 0, count: 12),
        previousAction: [Float](repeating: 0, count: 12)
    )
}

@Test func observationVectorHasFortySevenValues() {
    #expect(Go2WalkObservation.observationSize == 47)
    #expect(observation(gaitPhase: 0).asArray.count == 47)
}

@Test func firstFortyFiveValuesAreTheScaledLegacyLayout() {
    let raw = (0..<45).map { Float($0) }
    let expected = Go2PolicyScaling.scaleObservation(raw)
    let actual = Array(observation(gaitPhase: 0).asArray[0..<45])
    for i in 0..<45 {
        #expect(abs(actual[i] - expected[i]) < 1e-6)
    }
}

@Test func gaitClockOccupiesTheLastTwoSlots() {
    let atZero = observation(gaitPhase: 0).asArray
    #expect(abs(atZero[45] - 0) < 1e-6)   // sin(0)
    #expect(abs(atZero[46] - 1) < 1e-6)   // cos(0)

    let atQuarter = observation(gaitPhase: 0.25).asArray
    #expect(abs(atQuarter[45] - 1) < 1e-6)  // sin(pi/2)
    #expect(abs(atQuarter[46] - 0) < 1e-6)  // cos(pi/2)
}

@Test func gaitClockIsPeriodicInPhase() {
    let a = observation(gaitPhase: 0.3).asArray
    let b = observation(gaitPhase: 1.3).asArray
    #expect(abs(a[45] - b[45]) < 1e-5)
    #expect(abs(a[46] - b[46]) < 1e-5)
}

@Test func baseLinearVelocityIsNotVisibleToThePolicy() {
    // A real Go2 cannot measure base linear velocity; it is reward-only.
    let slow = Go2WalkObservation(
        rawEncoded: [Float](repeating: 0, count: 45), gaitPhase: 0,
        baseHeight: 0.32, upright: 1, baseLinearVelocity: (0, 0, 0),
        baseAngularVelocity: (0, 0, 0), commandedVelocity: (0, 0, 0),
        footContactForces: [0, 0, 0, 0], torques: [Double](repeating: 0, count: 12),
        previousAction: [Float](repeating: 0, count: 12))
    let fast = Go2WalkObservation(
        rawEncoded: [Float](repeating: 0, count: 45), gaitPhase: 0,
        baseHeight: 0.32, upright: 1, baseLinearVelocity: (9, 9, 9),
        baseAngularVelocity: (0, 0, 0), commandedVelocity: (0, 0, 0),
        footContactForces: [0, 0, 0, 0], torques: [Double](repeating: 0, count: 12),
        previousAction: [Float](repeating: 0, count: 12))
    #expect(slow.asArray == fast.asArray)
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
swift test --skip MLXPolicyTrainingTests --filter Go2WalkObservationTests
```

Expected: FAIL — `cannot find 'Go2WalkObservation' in scope`.

- [ ] **Step 3: Write the implementation**

Create `Sources/RobotKitTraining/Go2WalkObservation.swift`:

```swift
import Foundation
import MuJoCoRLEnv

/// The walking policy's input vector: `RobotKit.ObservationEncoder`'s 45
/// values, scaled by `Go2PolicyScaling`, plus a two-value gait clock.
///
/// The clock gives the policy a periodic signal to phase a gait against, so
/// "lift this foot now" is a learnable function of the observation rather
/// than something the policy has to invent unaided. Clock-free setups on this
/// reward converge to standing still.
///
/// Base linear velocity, foot contacts and torques are stored but deliberately
/// excluded from `asArray`: they are reward-only. A real Go2 cannot measure
/// base linear velocity, and keeping it out of the observation is what makes
/// the policy transferable.
public struct Go2WalkObservation: ObservationEncoding, Sendable {
    public static let observationSize = 47

    public let baseHeight: Double
    public let upright: Double
    public let baseLinearVelocity: (Double, Double, Double)
    public let baseAngularVelocity: (Double, Double, Double)
    public let commandedVelocity: (Double, Double, Double)
    public let footContactForces: [Double]
    public let torques: [Double]
    public let previousAction: [Float]

    /// Set by `Go2WalkEnv` after construction. `collectEpisode`'s reward
    /// closure is handed only the observation, never the action, but the
    /// reward depends on the action taken — so it rides along here.
    public var reward: Float = 0

    private let scaled: [Float]

    public init(
        rawEncoded: [Float], gaitPhase: Double, baseHeight: Double, upright: Double,
        baseLinearVelocity: (Double, Double, Double),
        baseAngularVelocity: (Double, Double, Double),
        commandedVelocity: (Double, Double, Double),
        footContactForces: [Double], torques: [Double], previousAction: [Float]
    ) {
        precondition(
            rawEncoded.count == 45,
            "Go2WalkObservation: expected 45 raw values, got \(rawEncoded.count)")
        let clock = Self.gaitClock(phase: gaitPhase)
        self.scaled = Go2PolicyScaling.scaleObservation(rawEncoded) + [clock.0, clock.1]
        self.baseHeight = baseHeight
        self.upright = upright
        self.baseLinearVelocity = baseLinearVelocity
        self.baseAngularVelocity = baseAngularVelocity
        self.commandedVelocity = commandedVelocity
        self.footContactForces = footContactForces
        self.torques = torques
        self.previousAction = previousAction
    }

    public var asArray: [Float] { scaled }

    /// `(sin, cos)` of the phase expressed in turns, so phase 0.25 is a
    /// quarter cycle. Two values rather than one so the signal is continuous
    /// across the wrap from 1.0 back to 0.
    public static func gaitClock(phase: Double) -> (Float, Float) {
        (Float(sin(2 * Double.pi * phase)), Float(cos(2 * Double.pi * phase)))
    }
}
```

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter Go2WalkObservationTests
```

Expected: PASS, all five tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitTraining/Go2WalkObservation.swift Tests/RobotKitTrainingTests/Go2WalkObservationTests.swift
git commit -m "feat: add Go2WalkObservation with gait clock"
```

---

### Task 7: `Go2WalkReward` — the eight reward terms

**Files:**
- Create: `Sources/RobotKitTraining/Go2WalkReward.swift`
- Test: `Tests/RobotKitTrainingTests/Go2WalkRewardTests.swift`

**Interfaces:**
- Consumes: `Go2WalkObservation` (Task 6).
- Produces:
  - `public struct Go2WalkReward` with `public static let contactForceThreshold = 1.0` and `public static let commandDeadband = 0.1`.
  - `public static func linearVelocityTracking(_ o: Go2WalkObservation) -> Float`
  - `public static func yawRateTracking(_ o: Go2WalkObservation) -> Float`
  - `public static func footAirTime(airTimes: [Double], justTouchedDown: [Bool], commandedSpeed: Double) -> Float`
  - `public static func verticalVelocityPenalty(_ o: Go2WalkObservation) -> Float`
  - `public static func rollPitchRatePenalty(_ o: Go2WalkObservation) -> Float`
  - `public static func orientationPenalty(projectedGravityXY: (Double, Double)) -> Float`
  - `public static func torquePenalty(_ o: Go2WalkObservation) -> Float`
  - `public static func actionRatePenalty(action: [Float], previousAction: [Float]) -> Float`
  - `public static func total(_ o: Go2WalkObservation, action: [Float], airTimes: [Double], justTouchedDown: [Bool], projectedGravityXY: (Double, Double)) -> Float`

- [ ] **Step 1: Write the failing test**

Create `Tests/RobotKitTrainingTests/Go2WalkRewardTests.swift`:

```swift
import Foundation
import Testing

@testable import RobotKitTraining

private func observation(
    velocity: (Double, Double, Double) = (0, 0, 0),
    angular: (Double, Double, Double) = (0, 0, 0),
    command: (Double, Double, Double) = (0, 0, 0),
    torques: [Double] = [Double](repeating: 0, count: 12)
) -> Go2WalkObservation {
    Go2WalkObservation(
        rawEncoded: [Float](repeating: 0, count: 45), gaitPhase: 0,
        baseHeight: 0.32, upright: 1, baseLinearVelocity: velocity,
        baseAngularVelocity: angular, commandedVelocity: command,
        footContactForces: [0, 0, 0, 0], torques: torques,
        previousAction: [Float](repeating: 0, count: 12))
}

@Test func linearTrackingPeaksAtZeroError() {
    let perfect = Go2WalkReward.linearVelocityTracking(
        observation(velocity: (0.5, 0, 0), command: (0.5, 0, 0)))
    let off = Go2WalkReward.linearVelocityTracking(
        observation(velocity: (0.0, 0, 0), command: (0.5, 0, 0)))
    #expect(abs(perfect - 1.0) < 1e-6)
    #expect(off < perfect)
    #expect(off > 0)  // bounded below by zero, unlike the old quadratic penalty
}

@Test func linearTrackingDecaysMonotonicallyWithError() {
    let near = Go2WalkReward.linearVelocityTracking(
        observation(velocity: (0.4, 0, 0), command: (0.5, 0, 0)))
    let far = Go2WalkReward.linearVelocityTracking(
        observation(velocity: (0.1, 0, 0), command: (0.5, 0, 0)))
    #expect(near > far)
}

@Test func yawTrackingPeaksAtZeroError() {
    let perfect = Go2WalkReward.yawRateTracking(
        observation(angular: (0, 0, 0.4), command: (0, 0, 0.4)))
    #expect(abs(perfect - 1.0) < 1e-6)
}

@Test func footAirTimePaysOnlyOnTouchdown() {
    let airborne = Go2WalkReward.footAirTime(
        airTimes: [0.8, 0, 0, 0], justTouchedDown: [false, false, false, false],
        commandedSpeed: 0.5)
    #expect(airborne == 0)

    let touchdown = Go2WalkReward.footAirTime(
        airTimes: [0.8, 0, 0, 0], justTouchedDown: [true, false, false, false],
        commandedSpeed: 0.5)
    #expect(abs(touchdown - 0.3) < 1e-6)  // 0.8 - 0.5
}

@Test func footAirTimeIsGatedOnACommandedSpeed() {
    let standing = Go2WalkReward.footAirTime(
        airTimes: [0.8, 0, 0, 0], justTouchedDown: [true, false, false, false],
        commandedSpeed: 0.05)
    #expect(standing == 0)
}

@Test func shortChoppyStepsAreNotRewarded() {
    let choppy = Go2WalkReward.footAirTime(
        airTimes: [0.2, 0, 0, 0], justTouchedDown: [true, false, false, false],
        commandedSpeed: 0.5)
    #expect(choppy < 0)  // 0.2 - 0.5
}

@Test func actionRatePenaltyIsZeroForAConstantAction() {
    let action = [Float](repeating: 0.3, count: 12)
    #expect(Go2WalkReward.actionRatePenalty(action: action, previousAction: action) == 0)
}

@Test func actionRatePenaltyGrowsWithChange() {
    let previous = [Float](repeating: 0, count: 12)
    let small = Go2WalkReward.actionRatePenalty(
        action: [Float](repeating: 0.1, count: 12), previousAction: previous)
    let large = Go2WalkReward.actionRatePenalty(
        action: [Float](repeating: 0.5, count: 12), previousAction: previous)
    #expect(large < small)  // both negative; larger change is more negative
}

@Test func torquePenaltyIsZeroAtRestAndNegativeUnderLoad() {
    #expect(Go2WalkReward.torquePenalty(observation()) == 0)
    #expect(Go2WalkReward.torquePenalty(
        observation(torques: [Double](repeating: 20, count: 12))) < 0)
}

@Test func verticalVelocityIsPenalised() {
    #expect(Go2WalkReward.verticalVelocityPenalty(observation(velocity: (0, 0, 0.5))) < 0)
    #expect(Go2WalkReward.verticalVelocityPenalty(observation(velocity: (0, 0, 0))) == 0)
}

@Test func standingStillUnderAWalkCommandScoresWellBelowWalking() {
    let standing = Go2WalkReward.total(
        observation(velocity: (0, 0, 0), command: (0.5, 0, 0)),
        action: [Float](repeating: 0, count: 12),
        airTimes: [0, 0, 0, 0], justTouchedDown: [false, false, false, false],
        projectedGravityXY: (0, 0))
    let walking = Go2WalkReward.total(
        observation(velocity: (0.5, 0, 0), command: (0.5, 0, 0)),
        action: [Float](repeating: 0, count: 12),
        airTimes: [0, 0, 0, 0], justTouchedDown: [false, false, false, false],
        projectedGravityXY: (0, 0))
    #expect(walking > standing + 0.5)
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
swift test --skip MLXPolicyTrainingTests --filter Go2WalkRewardTests
```

Expected: FAIL — `cannot find 'Go2WalkReward' in scope`.

- [ ] **Step 3: Write the implementation**

Create `Sources/RobotKitTraining/Go2WalkReward.swift`:

```swift
import Foundation

/// The walking reward, one term per function so each is testable alone.
///
/// The weights are applied in `total`. Exponential tracking replaces the
/// earlier raw negative-square penalty: it is bounded, peaks at 1.0 for zero
/// error, and gives standing-still-under-a-walk-command a visibly worse score
/// rather than one nearly indistinguishable from walking.
public enum Go2WalkReward {
    /// Summed normal force above which a foot counts as in contact.
    public static let contactForceThreshold = 1.0
    /// Commanded planar speed below which the air-time term is switched off,
    /// so a zero-command episode is not punished for standing still.
    public static let commandDeadband = 0.1
    /// Air time, in seconds, that a swing must exceed to earn reward.
    public static let airTimeTarget = 0.5

    static let trackingSigmaSquared = 0.25

    public static func linearVelocityTracking(_ o: Go2WalkObservation) -> Float {
        let ex = o.baseLinearVelocity.0 - o.commandedVelocity.0
        let ey = o.baseLinearVelocity.1 - o.commandedVelocity.1
        return Float(exp(-(ex * ex + ey * ey) / trackingSigmaSquared))
    }

    public static func yawRateTracking(_ o: Go2WalkObservation) -> Float {
        let e = o.baseAngularVelocity.2 - o.commandedVelocity.2
        return Float(exp(-(e * e) / trackingSigmaSquared))
    }

    /// Paid once, on the control step where a foot touches down, for the swing
    /// that just ended. This is the term that funds stepping: lifting a foot
    /// is transiently worse for velocity tracking and stability, and nothing
    /// else in the reward pays for it.
    public static func footAirTime(
        airTimes: [Double], justTouchedDown: [Bool], commandedSpeed: Double
    ) -> Float {
        guard commandedSpeed > commandDeadband else { return 0 }
        var total = 0.0
        for (i, touched) in justTouchedDown.enumerated() where touched {
            total += airTimes[i] - airTimeTarget
        }
        return Float(total)
    }

    public static func verticalVelocityPenalty(_ o: Go2WalkObservation) -> Float {
        let vz = o.baseLinearVelocity.2
        return Float(-(vz * vz))
    }

    public static func rollPitchRatePenalty(_ o: Go2WalkObservation) -> Float {
        let wx = o.baseAngularVelocity.0
        let wy = o.baseAngularVelocity.1
        return Float(-(wx * wx + wy * wy))
    }

    public static func orientationPenalty(projectedGravityXY: (Double, Double)) -> Float {
        let (gx, gy) = projectedGravityXY
        return Float(-(gx * gx + gy * gy))
    }

    public static func torquePenalty(_ o: Go2WalkObservation) -> Float {
        Float(-o.torques.reduce(0) { $0 + $1 * $1 })
    }

    public static func actionRatePenalty(action: [Float], previousAction: [Float]) -> Float {
        precondition(action.count == previousAction.count)
        var total: Float = 0
        for i in 0..<action.count {
            let d = action[i] - previousAction[i]
            total += d * d
        }
        return -total
    }

    public static func total(
        _ o: Go2WalkObservation, action: [Float], airTimes: [Double],
        justTouchedDown: [Bool], projectedGravityXY: (Double, Double)
    ) -> Float {
        let commandedSpeed = (o.commandedVelocity.0 * o.commandedVelocity.0
            + o.commandedVelocity.1 * o.commandedVelocity.1).squareRoot()
        return 1.0 * linearVelocityTracking(o)
            + 0.5 * yawRateTracking(o)
            + 1.0 * footAirTime(
                airTimes: airTimes, justTouchedDown: justTouchedDown,
                commandedSpeed: commandedSpeed)
            - 2.0 * -verticalVelocityPenalty(o)
            - 0.05 * -rollPitchRatePenalty(o)
            - 0.2 * -orientationPenalty(projectedGravityXY: projectedGravityXY)
            - 2e-4 * -torquePenalty(o)
            - 0.01 * -actionRatePenalty(action: action, previousAction: o.previousAction)
    }
}
```

Note the double negation in `total`: each penalty function already returns a
non-positive value, so `total` multiplies by the positive weight and adds. If
the implementer finds the `- w * -term()` form confusing, rewrite it as
`+ w * term()` with the same numeric result and keep the tests passing — do
not change the sign convention of the individual term functions, because the
tests assert they are negative.

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter Go2WalkRewardTests
```

Expected: PASS, all eleven tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitTraining/Go2WalkReward.swift Tests/RobotKitTrainingTests/Go2WalkRewardTests.swift
git commit -m "feat: add Go2WalkReward with foot air-time term"
```

---

### Task 8: `Go2WalkEnv`

Ties the pieces together: shared model, randomised commands, gait clock advance, air-time bookkeeping, termination.

**Files:**
- Create: `Sources/RobotKitTraining/Go2WalkEnv.swift`
- Test: `Tests/RobotKitTrainingTests/Go2WalkEnvTests.swift`

**Interfaces:**
- Consumes: `Go2Simulator.prewarmed(modelXMLPath:)`, `Go2Simulator.init(sharedModel:)`, `Go2Simulator.footContactForces` (Tasks 1, 5); `Go2WalkObservation` (Task 6); `Go2WalkReward` (Task 7).
- Produces:
  - `public final class Go2WalkEnv: Environment` with `Observation == Go2WalkObservation`, `Action == [Float]`.
  - `public init(sharedModel: MjModel, seed: UInt64)`.
  - `public static func sharedModel() throws -> MjModel` — resolves the Menagerie path exactly as `Go2TrainingEnv.modelXMLPath` does and returns a prewarmed model, compiled once per process.
  - `public static let gaitFrequency = 2.0` (Hz).
  - `public var lastReward: Float`, `public var achievedForwardVelocity: Double`, `public var commandedVelocity: (Double, Double, Double)` — read by the demo for diagnostics.
  - `public var mjModel: MjModel`, `public var mjData: MjData` — for `WorldSimRecorder`.
  - Reuses `Go2TrainingEnv.defaultPose`, `.actionScale`, `.spawnHeight`, `.fallHeightThreshold`, `.fallUprightThreshold` rather than redeclaring those constants.

- [ ] **Step 1: Write the failing test**

Create `Tests/RobotKitTrainingTests/Go2WalkEnvTests.swift`:

```swift
import Foundation
import MuJoCoRLEnv
import RobotKit
import Testing

@testable import RobotKitTraining

@Test func resetProducesAFortySevenValueObservation() throws {
    let model = try Go2WalkEnv.sharedModel()
    let env = Go2WalkEnv(sharedModel: model, seed: 1)
    let observation = env.reset()
    #expect(observation.asArray.count == 47)
    #expect(env.isTerminated == false)
}

@Test func commandsAreResampledWithinTheDeclaredRanges() throws {
    let model = try Go2WalkEnv.sharedModel()
    var sawNonZero = false
    for seed in 0..<40 {
        let env = Go2WalkEnv(sharedModel: model, seed: UInt64(seed))
        _ = env.reset()
        let (vx, vy, wz) = env.commandedVelocity
        #expect(vx >= -0.5 && vx <= 1.0)
        #expect(vy >= -0.5 && vy <= 0.5)
        #expect(wz >= -1.0 && wz <= 1.0)
        if vx != 0 || vy != 0 || wz != 0 { sawNonZero = true }
    }
    #expect(sawNonZero)
}

@Test func someEpisodesGetAZeroCommand() throws {
    let model = try Go2WalkEnv.sharedModel()
    var zeroCommands = 0
    for seed in 0..<200 {
        let env = Go2WalkEnv(sharedModel: model, seed: UInt64(seed))
        _ = env.reset()
        let (vx, vy, wz) = env.commandedVelocity
        if vx == 0 && vy == 0 && wz == 0 { zeroCommands += 1 }
    }
    #expect(zeroCommands > 0)
    #expect(zeroCommands < 200)
}

@Test func gaitClockAdvancesWithSimulationTime() throws {
    let model = try Go2WalkEnv.sharedModel()
    let env = Go2WalkEnv(sharedModel: model, seed: 7)
    let start = env.reset().asArray
    var latest = start
    for _ in 0..<5 {
        latest = env.act([Float](repeating: 0, count: 12)).asArray
    }
    #expect(latest[45] != start[45] || latest[46] != start[46])
}

@Test func actAcceptsTwelveValuesAndKeepsTheRobotUpRightInitially() throws {
    let model = try Go2WalkEnv.sharedModel()
    let env = Go2WalkEnv(sharedModel: model, seed: 3)
    _ = env.reset()
    let observation = env.act([Float](repeating: 0, count: 12))
    #expect(observation.baseHeight > Go2TrainingEnv.fallHeightThreshold)
    #expect(env.isTerminated == false)
}
```

- [ ] **Step 2: Run test to verify it fails**

```bash
swift test --skip MLXPolicyTrainingTests --filter Go2WalkEnvTests
```

Expected: FAIL — `cannot find 'Go2WalkEnv' in scope`.

- [ ] **Step 3: Write the implementation**

Create `Sources/RobotKitTraining/Go2WalkEnv.swift`:

```swift
import Foundation
import MuJoCo
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2
import RobotKitSim

/// A Go2 locomotion environment built for learning a gait, as distinct from
/// `Go2TrainingEnv`, which is left untouched so `go2-locomotion-demo` and
/// `go2-policy-demo` keep working.
///
/// Three differences carry the behaviour: the observation includes a gait
/// clock, the velocity command is resampled per episode instead of fixed, and
/// the reward pays for foot air time.
public final class Go2WalkEnv: Environment {
    public typealias Observation = Go2WalkObservation
    public typealias Action = [Float]

    /// Gait clock frequency. 2 Hz is a natural trot cadence for a robot this
    /// size, and the clock only has to be in the right neighbourhood — the
    /// policy learns the phase offsets itself.
    public static let gaitFrequency = 2.0

    private let sim: Go2Simulator
    private var encoder: ObservationEncoder
    private let decoder: ActionDecoder
    private let adapter = Go2Adapter()
    private var rng: SplitMix64

    public private(set) var commandedVelocity: (Double, Double, Double) = (0, 0, 0)
    public private(set) var lastReward: Float = 0
    public private(set) var achievedForwardVelocity: Double = 0

    private var airTimes = [Double](repeating: 0, count: 4)
    private var wasInContact = [Bool](repeating: true, count: 4)
    private var previousAction = [Float](repeating: 0, count: Go2Adapter.jointCount)

    private static let kp = 20.0
    private static let kd = 0.5
    private static let controlPeriod =
        Double(Go2Simulator.controlDecimation) * 0.002

    /// Compiled once per process and shared across rollout workers.
    /// Recompiling per episode costs more than the physics it sets up.
    private static let cachedModel: MjModel? = try? Go2Simulator.prewarmed(
        modelXMLPath: Go2TrainingEnv.modelXMLPath)

    public static func sharedModel() throws -> MjModel {
        guard let cachedModel else {
            throw Go2WalkEnvError.modelUnavailable
        }
        return cachedModel
    }

    public init(sharedModel model: MjModel, seed: UInt64) {
        self.sim = Go2Simulator(sharedModel: model)
        self.encoder = ObservationEncoder(
            defaultPose: Go2TrainingEnv.defaultPose, jointCount: Go2Adapter.jointCount)
        self.decoder = ActionDecoder(
            defaultPose: Go2TrainingEnv.defaultPose, scale: 1.0, kp: Self.kp, kd: Self.kd)
        self.rng = SplitMix64(seed: seed)
    }

    public var mjModel: MjModel { sim.mjModel }
    public var mjData: MjData { sim.mjData }

    public func reset() -> Go2WalkObservation {
        sim.reset(baseHeight: Go2TrainingEnv.spawnHeight, jointPositions: Go2TrainingEnv.defaultPose)
        encoder.reset()
        commandedVelocity = Self.sampleCommand(using: &rng)
        airTimes = [Double](repeating: 0, count: 4)
        wasInContact = [Bool](repeating: true, count: 4)
        previousAction = [Float](repeating: 0, count: Go2Adapter.jointCount)
        lastReward = 0
        achievedForwardVelocity = 0
        return currentObservation(justTouchedDown: [false, false, false, false], action: previousAction)
    }

    public func act(_ action: [Float]) -> Go2WalkObservation {
        var scaledAction = [Float](repeating: 0, count: Go2Adapter.jointCount)
        for i in 0..<Go2Adapter.jointCount {
            scaledAction[i] = Float(Go2TrainingEnv.actionScale[i]) * action[i]
        }
        let command = decoder.decode(scaledAction, stamp: RobotTime(seconds: sim.time))
        let cmd = adapter.lowCmd(from: command)
        for _ in 0..<Go2Simulator.controlDecimation {
            sim.applyLowCmd(cmd)
            sim.step()
        }

        // Air-time bookkeeping runs at the control rate, not the physics rate:
        // the reward is paid once per control step on the step where a foot
        // transitions from airborne to in contact.
        let forces = sim.footContactForces
        var justTouchedDown = [Bool](repeating: false, count: 4)
        for leg in 0..<4 {
            let inContact = forces[leg] > Go2WalkReward.contactForceThreshold
            if inContact && !wasInContact[leg] { justTouchedDown[leg] = true }
            if inContact {
                if justTouchedDown[leg] == false { airTimes[leg] = 0 }
            } else {
                airTimes[leg] += Self.controlPeriod
            }
            wasInContact[leg] = inContact
        }

        encoder.noteAction(action)
        let observation = currentObservation(justTouchedDown: justTouchedDown, action: action)
        // Reset air time only after the reward has been paid for it.
        for leg in 0..<4 where justTouchedDown[leg] { airTimes[leg] = 0 }
        previousAction = action
        return observation
    }

    public var isTerminated: Bool {
        sim.baseHeight < Go2TrainingEnv.fallHeightThreshold
            || sim.upright < Go2TrainingEnv.fallUprightThreshold
    }

    private func currentObservation(
        justTouchedDown: [Bool], action: [Float]
    ) -> Go2WalkObservation {
        let robotObservation = adapter.observation(
            from: sim.lowState(), stamp: RobotTime(seconds: sim.time))
        let rawEncoded = encoder.encode(robotObservation, commandedVelocity: commandedVelocity)
        let torques = robotObservation.joints.map { Double($0.torque) }
        let phase = sim.time * Self.gaitFrequency
        let observation = Go2WalkObservation(
            rawEncoded: rawEncoded, gaitPhase: phase,
            baseHeight: sim.baseHeight, upright: sim.upright,
            baseLinearVelocity: sim.baseLinearVelocity,
            baseAngularVelocity: robotObservation.imu.angularVelocity,
            commandedVelocity: commandedVelocity,
            footContactForces: sim.footContactForces, torques: torques,
            previousAction: previousAction)
        let g = ObservationEncoder.projectedGravity(robotObservation.imu.orientation)
        var withReward = observation
        withReward.reward = Go2WalkReward.total(
            observation, action: action, airTimes: airTimes,
            justTouchedDown: justTouchedDown, projectedGravityXY: (g.0, g.1))
        lastReward = withReward.reward
        achievedForwardVelocity = sim.baseLinearVelocity.0
        return withReward
    }

    static func sampleCommand(using rng: inout SplitMix64) -> (Double, Double, Double) {
        // Roughly one episode in ten is a standing command, so standing still
        // stays in the policy's repertoire rather than being trained out.
        if Double.random(in: 0..<1, using: &rng) < 0.1 { return (0, 0, 0) }
        return (
            Double.random(in: -0.5...1.0, using: &rng),
            Double.random(in: -0.5...0.5, using: &rng),
            Double.random(in: -1.0...1.0, using: &rng)
        )
    }
}

public enum Go2WalkEnvError: Error {
    case modelUnavailable
}
```

Two things the implementer must check against the real APIs rather than
assume, and fix if they differ:

- `Go2TrainingEnv.modelXMLPath` is currently `private static let`. Promote it
  to `static` (package-internal is enough, both types are in
  `RobotKitTraining`) so `Go2WalkEnv` reuses the same resolution and cache
  rather than duplicating the Menagerie lookup.
- `ObservationEncoder.projectedGravity` is currently package-internal
  (`static func`, no `public`). It is in `RobotKit`, so `RobotKitTraining`
  cannot see it. Either make it `public` in `RobotKit` — preferred, it is a
  documented part of the observation contract — or read the projected-gravity
  components back out of `rawEncoded[3..<6]`, which are the same numbers.
  Whichever is chosen, the double-computation must not silently disagree.
- `RobotObservation`'s joint entry may not expose `torque`. If it does not,
  read torques from `sim.lowState().motorState[i].tauEst` instead. Do not
  invent a field.

- [ ] **Step 4: Run tests to verify they pass**

```bash
swift test --skip MLXPolicyTrainingTests --filter Go2WalkEnvTests
```

Expected: PASS, all five tests.

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitTraining/Go2WalkEnv.swift Sources/RobotKit Tests/RobotKitTrainingTests/Go2WalkEnvTests.swift
git commit -m "feat: add Go2WalkEnv with randomised commands and air-time bookkeeping"
```

---

### Task 9: The `go2-walk-demo` executable

**Files:**
- Create: `Sources/go2-walk-demo/main.swift`
- Modify: `Package.swift` (add the target and product inside the `if buildRLDemo` block)
- Modify: `README.md` (a section documenting the demo, mirroring the existing "Go2 locomotion demo" section)

**Interfaces:**
- Consumes: everything from Tasks 1-8.
- Produces: the `go2-walk-demo` executable.

- [ ] **Step 1: Add the target to `Package.swift`**

Inside the existing `if buildRLDemo { ... }` block, after the `Go2LocomotionDemo` target:

```swift
targets.append(
    .executableTarget(
        name: "Go2WalkDemo",
        dependencies: ["MuJoCoRLEnv", "MLXPolicyTraining", "RobotKitTraining", "RobotKit",
                      "WendyMuJoCo", "MuJoCo"],
        path: "Sources/go2-walk-demo"
    )
)
products.append(.executable(name: "go2-walk-demo", targets: ["Go2WalkDemo"]))
```

- [ ] **Step 2: Write the executable**

Create `Sources/go2-walk-demo/main.swift`:

```swift
// Sources/go2-walk-demo/main.swift
//
// Trains a Go2 to walk via PPO against `Go2WalkEnv`, and replays the result.
//
// Unlike `go2-locomotion-demo`, unknown arguments are a hard error: an
// unrecognised flag there silently fell through to inference mode, and a run
// intended as training spent its time replaying a stale checkpoint instead.
import Foundation
import MLXPolicyTraining
import MuJoCo
import MuJoCoRLEnv
import RobotKit
import RobotKitTraining
import WendyMuJoCo

let observationDimensions = Go2WalkObservation.observationSize
let actionDimensions = 12
let hiddenDimensions = 256
let episodesPerBatch = 64
let maxStepsPerEpisode = 1000
let demoEpisodeSteps = 300

struct Options {
    var learn = false
    var iterations = 3000
    var checkpoint = URL(fileURLWithPath: "go2-walk-checkpoint.json")
    var watchEvery = 10
    var command: (Double, Double, Double) = (0.5, 0, 0)
}

func usage() -> String {
    """
    usage:
      go2-walk-demo --learn [--iterations N] [--checkpoint PATH] [--watch-every N]
      go2-walk-demo [--checkpoint PATH] [--command vx,vy,wz]
    """
}

func parseOptions(_ arguments: [String]) throws -> Options {
    var options = Options()
    var index = 1
    while index < arguments.count {
        switch arguments[index] {
        case "--learn":
            options.learn = true
        case "--iterations":
            index += 1
            guard index < arguments.count, let value = Int(arguments[index]), value > 0 else {
                throw OptionError.badValue("--iterations expects a positive integer")
            }
            options.iterations = value
        case "--checkpoint":
            index += 1
            guard index < arguments.count else {
                throw OptionError.badValue("--checkpoint expects a path")
            }
            options.checkpoint = URL(fileURLWithPath: arguments[index])
        case "--watch-every":
            index += 1
            guard index < arguments.count, let value = Int(arguments[index]), value > 0 else {
                throw OptionError.badValue("--watch-every expects a positive integer")
            }
            options.watchEvery = value
        case "--command":
            index += 1
            let parts = (index < arguments.count ? arguments[index] : "").split(separator: ",")
            guard parts.count == 3, let vx = Double(parts[0]), let vy = Double(parts[1]),
                let wz = Double(parts[2])
            else {
                throw OptionError.badValue("--command expects vx,vy,wz")
            }
            options.command = (vx, vy, wz)
        default:
            throw OptionError.unknown(arguments[index])
        }
        index += 1
    }
    return options
}

enum OptionError: Error, CustomStringConvertible {
    case unknown(String)
    case badValue(String)

    var description: String {
        switch self {
        case .unknown(let flag): "unknown argument '\(flag)'"
        case .badValue(let message): message
        }
    }
}

let options: Options
do {
    options = try parseOptions(CommandLine.arguments)
} catch {
    FileHandle.standardError.write(Data("error: \(error)\n\n\(usage())\n".utf8))
    exit(2)
}

func meanReturn(_ trajectories: [Trajectory]) -> Float {
    let totals = trajectories.map { $0.rewards.reduce(0, +) }
    return totals.reduce(0, +) / Float(max(totals.count, 1))
}

func meanEpisodeLength(_ trajectories: [Trajectory]) -> Double {
    Double(trajectories.reduce(0) { $0 + $1.rewards.count }) / Double(max(trajectories.count, 1))
}

let model = try Go2WalkEnv.sharedModel()

try await RunModeKey.$current.withValue(options.learn ? .learn : .infer) {
    switch RunModeKey.current {
    case .learn:
        let trainer = PPOTrainer(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions,
            actionDimensions: actionDimensions, policyLearningRate: 3e-4,
            valueLearningRate: 1e-3, config: PPOConfig())
        print("Training Go2 walking via PPO (\(options.iterations) iterations, \(episodesPerBatch) episodes/batch)")

        let demoEnv = Go2WalkEnv(sharedModel: model, seed: 0xD3M0)
        var demoRecorder = WorldSimRecorder()
        var demoFrame = 0
        var bestReturn = -Float.greatestFiniteMagnitude

        for iteration in 0..<options.iterations {
            let weights = trainer.policy.snapshot()
            let baseSeed = UInt64(iteration) &* 1_000_003
            let trajectories = await collectBatch(
                makeEnvironment: { Go2WalkEnv(sharedModel: model, seed: baseSeed) },
                weights: weights, episodeCount: episodesPerBatch,
                reward: { $0.reward }, maxSteps: maxStepsPerEpisode, baseSeed: baseSeed
            )
            let (policyLoss, valueLoss) = trainer.trainStep(trajectories: trajectories)
            let batchReturn = meanReturn(trajectories)
            let length = meanEpisodeLength(trajectories)
            print(
                "iter \(iteration): return \(batchReturn)  len \(String(format: "%.0f", length))"
                    + "  vx \(String(format: "%.2f", demoEnv.achievedForwardVelocity))"
                    + "/\(String(format: "%.2f", demoEnv.commandedVelocity.0))"
                    + "  (policy \(policyLoss), value \(valueLoss))")

            if iteration % options.watchEvery == 0 {
                demoFrame = recordDemoEpisode(
                    env: demoEnv, recorder: &demoRecorder, weights: trainer.policy.snapshot(),
                    iteration: iteration, meanReturn: batchReturn, startingFrame: demoFrame)
            }
            if batchReturn > bestReturn {
                bestReturn = batchReturn
                try? saveCheckpoint(trainer.policy.snapshot(), to: options.checkpoint)
            }
        }
        try? saveCheckpoint(trainer.policy.snapshot(), to: options.checkpoint)

    case .infer:
        guard let weights = try? loadCheckpoint(from: options.checkpoint) else {
            print("No checkpoint at \(options.checkpoint.path) — run with --learn first.")
            return
        }
        let env = Go2WalkEnv(sharedModel: model, seed: 1)
        var recorder = WorldSimRecorder()
        var observation = env.reset()
        var frame = 0
        let stepNanos: UInt64 = 20_000_000  // 50 Hz, matching controlDecimation
        while true {
            let (mean, _) = policyForward(weights, observation: observation.asArray)
            observation = env.act(mean)
            recorder.record(
                model: env.mjModel, data: env.mjData,
                title: "go2-walk-demo: Go2 quadruped walking", frame: frame,
                hud: [
                    "vx": .number(env.achievedForwardVelocity),
                    "cmd vx": .number(env.commandedVelocity.0),
                ])
            frame += 1
            if env.isTerminated {
                print("fell at frame \(frame), resetting")
                observation = env.reset()
            }
            try await Task.sleep(nanoseconds: stepNanos)
        }
    }
}

/// One extra serial episode using the policy's mean action, recorded to the
/// WorldSim slot so a `--learn` run is watchable. Deliberately outside
/// `collectBatch`, whose workers run concurrently and would otherwise be
/// `episodesPerBatch` writers racing on one slot directory.
func recordDemoEpisode(
    env: Go2WalkEnv, recorder: inout WorldSimRecorder, weights: PolicyWeights,
    iteration: Int, meanReturn: Float, startingFrame: Int
) -> Int {
    var observation = env.reset()
    var frame = startingFrame
    for step in 0..<demoEpisodeSteps {
        let (mean, _) = policyForward(weights, observation: observation.asArray)
        observation = env.act(mean)
        recorder.record(
            model: env.mjModel, data: env.mjData,
            title: "go2-walk-demo: Go2 quadruped training", frame: frame,
            hud: [
                "iter": .number(Double(iteration)),
                "return": .number(Double(meanReturn)),
                "vx": .number(env.achievedForwardVelocity),
                "cmd vx": .number(env.commandedVelocity.0),
                "step": .number(Double(step)),
            ])
        frame += 1
        if env.isTerminated { break }
    }
    return frame
}
```

The `reward:` closure passed to `collectBatch` reads `$0.reward`, the field
added in Task 6 and populated in Task 8. No revision of either is needed here.

- [ ] **Step 3: Build it**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
export MUJOCO_RL_DEMO=1
xcodebuild build -scheme go2-walk-demo -destination 'platform=macOS' -derivedDataPath .build-xcode -configuration Release
```

Expected: BUILD SUCCEEDED.

- [ ] **Step 4: Verify argument validation rejects the flag that caused the original incident**

```bash
.build-xcode/Build/Products/Release/go2-walk-demo --train; echo "exit=$?"
```

Expected: `error: unknown argument '--train'`, usage printed, `exit=2`.

- [ ] **Step 5: Smoke-test a short training run**

```bash
.build-xcode/Build/Products/Release/go2-walk-demo --learn --iterations 3 --watch-every 1
```

Expected: three `iter` lines reporting return, length and vx; `go2-walk-checkpoint.json` created; `go2-policy-checkpoint.json` unmodified (`git status` clean for it).

- [ ] **Step 6: Document it in the README**

Add a "Go2 walking demo (MLX-Swift)" section after the existing "Go2 locomotion demo" section, covering: `MUJOCO_RL_DEMO=1` and `xcodebuild`, the flags and their defaults, the separate checkpoint filename, the need for a running `wendy-worldsim-server` to watch it, and the success criteria from the spec.

- [ ] **Step 7: Commit**

```bash
git add Package.swift Sources/go2-walk-demo README.md Sources/RobotKitTraining
git commit -m "feat: add go2-walk-demo with strict argument parsing"
```

---

### Task 10: Measure the shared-model speedup and run overnight

**Files:**
- Modify: `docs/superpowers/plans/2026-08-08-go2-walk-demo.md` (record the measurement)

- [ ] **Step 1: Time one iteration with the shared model**

```bash
time .build-xcode/Build/Products/Release/go2-walk-demo --learn --iterations 1
```

Record wall-clock seconds per iteration at 64 episodes.

- [ ] **Step 2: Compare against the per-episode-compile baseline**

```bash
time .build-xcode/Build/Products/Release/go2-locomotion-demo --learn 2>&1 | head -2
```

Record seconds to the first `iter 0` line at 16 episodes, and normalise per episode. The spec claims the shared model is the difference between a useful overnight run and a mediocre one; this step either substantiates that or refutes it. Write the two numbers into this plan file under a "Measurements" heading.

- [ ] **Step 3: Commit the measurement**

```bash
git add docs/superpowers/plans/2026-08-08-go2-walk-demo.md
git commit -m "docs: record shared-model rollout speedup"
```

- [ ] **Step 4: Start the overnight run**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
export MUJOCO_RL_DEMO=1
swift run wendy-worldsim-server &
WENDY_WORLDSIM_SLOT=a-walk .build-xcode/Build/Products/Release/go2-walk-demo \
  --learn --iterations 3000 --watch-every 25
```

- [ ] **Step 5: Evaluate against the spec's success criteria**

After the run: mean episode length >= 900/1000, mean `|vx - cmd_x| <= 0.1` m/s, and visible foot clearance in the Sim tab. If the criteria are not met, do not start an open-ended tuning spiral — the spec's agreed fallback is reference-gait imitation, which is a new spec.

---

## Self-Review

**Spec coverage:** Every spec section maps to a task — contact accessor (1), Trajectory changes (2), GAE and normalisation (3), trainer upgrades (4), shared model (5), observation (6), reward (7), environment (8), executable, strict parsing, WorldSim recording, README (9), throughput measurement and the overnight run against the success criteria (10). The non-goals are respected: no task touches `Go2TrainingEnv`, `Go2PolicyController`, `go2-policy-demo`, or `go2-policy-checkpoint.json`.

**Known gaps handed to the implementer rather than guessed:** three API details in Task 8 (`Go2TrainingEnv.modelXMLPath` visibility, `ObservationEncoder.projectedGravity` visibility, whether `RobotObservation`'s joint entry exposes torque) and one in Task 4 (`clipGradNorm`'s availability in mlx-swift 0.31.6). Each names the fallback explicitly rather than saying "handle appropriately". These are the four places where I could not verify an API from the code I read, and guessing would have produced a plan that looks complete and fails on contact.

**Type consistency:** `Go2WalkObservation.observationSize` (47) is used by Task 9's `observationDimensions`. `Go2WalkObservation.reward` is declared in Task 6, populated in Task 8, and consumed by Task 9's `collectBatch` closure. `Go2WalkReward.contactForceThreshold` is used by `Go2WalkEnv.act`. `generalisedAdvantages` and `normalised` signatures match between Tasks 3 and 4. `Go2Simulator.prewarmed` and `init(sharedModel:)` match between Tasks 5 and 8. `PPOConfig`'s field names match between Tasks 4 and 9.
