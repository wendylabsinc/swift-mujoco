# go2-policy-demo Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Run a trained Go2 locomotion policy through the same `RobotRuntime`/DDS wire path `go2-demo` already proves matches real hardware, in both `sim` and `loopback` modes — with the training-time observation/action scaling applied correctly.

**Architecture:** Extract two pieces of logic that currently exist only inside training-specific code into shared, tested utilities (`PolicyCheckpoint` in `MuJoCoRLEnv`; `Go2PolicyScaling` in `RobotKitTraining`), add a `Go2PolicyController: Controller` (in `RobotKitTraining`, so it's unit-testable) that wraps a loaded policy, and fork `go2-demo`'s CLI scaffolding into a new unconditional executable, `go2-policy-demo`, that uses `Go2TrainingEnv`'s training-time pose/scale configuration instead of `go2-demo`'s Phase-1 stand-pose configuration.

**Tech Stack:** Swift 6.3, existing `RobotKit`/`RobotKitGo2`/`RobotKitSim`/`RobotKitROS2`/`RobotKitTraining`/`MuJoCoRLEnv` (all already in this repo, all unconditional/no MLX dependency).

## Global Constraints

- **`go2-policy-demo` is unconditional** (no `MUJOCO_RL_DEMO=1` gate) — `MuJoCoRLEnv.policyForward` is pure array arithmetic with zero MLX dependency, so this builds and runs everywhere `go2-demo` does.
- **The policy needs `Go2TrainingEnv`'s pose/scale configuration, NOT `go2-demo`'s.** `go2-demo`'s existing `makeRuntime()` builds its `ObservationEncoder`/`ActionDecoder` around `Go2JointMap.defaultStandPose` with a uniform action scale — that is the WRONG configuration for a trained policy. `go2-policy-demo` must use `Go2TrainingEnv.defaultPose` for both the encoder and decoder, and must reset the simulator to `Go2TrainingEnv.spawnHeight`/`Go2TrainingEnv.defaultPose` via `Go2Simulator.reset(baseHeight:jointPositions:)` — NOT the no-argument `Go2Simulator.reset()` `go2-demo` uses, which resets to the model's raw (unstable) compiled defaults. Getting either of these wrong wouldn't crash — it would just make the trained policy behave nothing like it did during training.
- **The action-side per-joint scale is applied inside `Go2PolicyController`, not by modifying `RobotKit.ActionDecoder`.** `ActionDecoder.scale` is a single uniform `Double`; `Go2PolicyController.act` pre-multiplies the policy's raw output by `Go2TrainingEnv.actionScale` (per-joint) before returning, so callers construct `ActionDecoder(scale: 1.0, ...)` — the same pattern `Go2TrainingEnv` itself already established.
- **The observation-side scale factors (×0.25 angular velocity, ×0.05 joint velocity, unscaled elsewhere) must be applied inside `Go2PolicyController.act` before calling `policyForward`** — via the new shared `Go2PolicyScaling.scaleObservation`, not a second copy of the switch-based logic.
- **`RobotKit.ObservationEncoder`/`ActionDecoder`/`Environment`/`Controller`/`RobotRuntime`, `RobotKitSim.Go2Simulator`, `RobotKitGo2.Go2Adapter`, and `MuJoCoRLEnv.PolicyWeights`/`policyForward` do not change.** This plan only adds new code and refactors two existing private implementation details (`go2-locomotion-demo`'s checkpoint I/O, `Go2TrainingObservation`'s init) behind unchanged public interfaces.
- Build/test with `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`. Tasks 1-3 need only plain `swift build`/`swift test`. Task 4's manual verification needs a real trained checkpoint, which requires `xcodebuild` (MLX is Metal-backed) to produce via a short `go2-locomotion-demo --learn` run — `go2-policy-demo` itself never needs `xcodebuild` to build or run.
- Spec: `docs/superpowers/specs/2026-08-07-go2-policy-demo-design.md`.

---

### Task 1: `PolicyCheckpoint` — shared checkpoint save/load in `MuJoCoRLEnv`

**Files:**
- Create: `Sources/MuJoCoRLEnv/PolicyCheckpoint.swift`
- Modify: `Sources/go2-locomotion-demo/main.swift`
- Test: `Tests/MuJoCoRLEnvTests/PolicyCheckpointTests.swift`

**Interfaces:**
- Consumes: `PolicyWeights` (`Sources/MuJoCoRLEnv/PolicyWeights.swift`, unchanged — `w1`, `b1`, `w2`, `b2`, `logStd`, `inputDimensions`, `hiddenDimensions`, `actionDimensions`, all already public).
- Produces: `PolicyCheckpoint: Codable` (same 8 fields as `PolicyWeights`), `saveCheckpoint(_ weights: PolicyWeights, to url: URL) throws`, `loadCheckpoint(from url: URL) throws -> PolicyWeights`.

`go2-locomotion-demo` currently declares a private `Checkpoint: Codable` struct and `saveCheckpoint()`/`loadCheckpoint()` functions inline in its own `main.swift`, both taking no `URL` argument (they close over a module-level `checkpointURL` constant). This task moves that logic to `MuJoCoRLEnv` as a reusable, URL-parameterized pair, so a later task's `go2-policy-demo` can load the exact same JSON format without a second, hand-kept-in-sync copy.

- [ ] **Step 1: Write the failing test**

```swift
// Tests/MuJoCoRLEnvTests/PolicyCheckpointTests.swift
import Foundation
import Testing

@testable import MuJoCoRLEnv

@Test func checkpointRoundTripsAllFields() throws {
    let weights = PolicyWeights(
        w1: [1, 2, 3, 4], b1: [5, 6], w2: [7, 8], b2: [9],
        logStd: [-0.5, -0.5], inputDimensions: 2, hiddenDimensions: 2, actionDimensions: 1
    )
    let url = FileManager.default.temporaryDirectory
        .appendingPathComponent("policy-checkpoint-test-\(UUID().uuidString).json")
    defer { try? FileManager.default.removeItem(at: url) }

    try saveCheckpoint(weights, to: url)
    let loaded = try loadCheckpoint(from: url)

    #expect(loaded.w1 == weights.w1)
    #expect(loaded.b1 == weights.b1)
    #expect(loaded.w2 == weights.w2)
    #expect(loaded.b2 == weights.b2)
    #expect(loaded.logStd == weights.logStd)
    #expect(loaded.inputDimensions == weights.inputDimensions)
    #expect(loaded.hiddenDimensions == weights.hiddenDimensions)
    #expect(loaded.actionDimensions == weights.actionDimensions)
}

@Test func loadingAMissingFileThrows() {
    let url = FileManager.default.temporaryDirectory
        .appendingPathComponent("policy-checkpoint-does-not-exist-\(UUID().uuidString).json")
    #expect(throws: (any Error).self) {
        try loadCheckpoint(from: url)
    }
}
```

- [ ] **Step 2: Run the test to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter PolicyCheckpointTests
```
Expected: FAIL to compile — `PolicyCheckpoint`/`saveCheckpoint`/`loadCheckpoint` don't exist in `MuJoCoRLEnv` yet.

- [ ] **Step 3: Write `PolicyCheckpoint.swift`**

```swift
// Sources/MuJoCoRLEnv/PolicyCheckpoint.swift
import Foundation

/// JSON-serializable snapshot of `PolicyWeights`, for saving/loading trained
/// policies to disk. Shared by every demo that trains or loads a policy
/// (`go2-locomotion-demo`, `go2-policy-demo`), so the format has only one
/// definition to keep in sync.
public struct PolicyCheckpoint: Codable {
    public let w1: [Float]
    public let b1: [Float]
    public let w2: [Float]
    public let b2: [Float]
    public let logStd: [Float]
    public let inputDimensions: Int
    public let hiddenDimensions: Int
    public let actionDimensions: Int

    public init(
        w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float],
        inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
    ) {
        self.w1 = w1
        self.b1 = b1
        self.w2 = w2
        self.b2 = b2
        self.logStd = logStd
        self.inputDimensions = inputDimensions
        self.hiddenDimensions = hiddenDimensions
        self.actionDimensions = actionDimensions
    }
}

public func saveCheckpoint(_ weights: PolicyWeights, to url: URL) throws {
    let checkpoint = PolicyCheckpoint(
        w1: weights.w1, b1: weights.b1, w2: weights.w2, b2: weights.b2, logStd: weights.logStd,
        inputDimensions: weights.inputDimensions, hiddenDimensions: weights.hiddenDimensions,
        actionDimensions: weights.actionDimensions
    )
    try JSONEncoder().encode(checkpoint).write(to: url)
}

public func loadCheckpoint(from url: URL) throws -> PolicyWeights {
    let checkpoint = try JSONDecoder().decode(PolicyCheckpoint.self, from: Data(contentsOf: url))
    return PolicyWeights(
        w1: checkpoint.w1, b1: checkpoint.b1, w2: checkpoint.w2, b2: checkpoint.b2,
        logStd: checkpoint.logStd, inputDimensions: checkpoint.inputDimensions,
        hiddenDimensions: checkpoint.hiddenDimensions, actionDimensions: checkpoint.actionDimensions
    )
}
```

- [ ] **Step 4: Run the test to verify it passes**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter PolicyCheckpointTests
```
Expected: PASS (2 tests).

- [ ] **Step 5: Update `go2-locomotion-demo` to use the shared checkpoint functions**

In `Sources/go2-locomotion-demo/main.swift`, delete the entire private `saveCheckpoint(_ weights: PolicyWeights) throws` function (including its nested `Checkpoint: Codable` struct) and the entire private `loadCheckpoint() throws -> PolicyWeights` function (including its nested `Checkpoint: Codable` struct) — both currently defined between `meanReturn` and the `let learn = ...` line.

Update the three call sites:
- `try? saveCheckpoint(trainer.policy.snapshot())` (appears twice, inside the `.learn` case) → `try? saveCheckpoint(trainer.policy.snapshot(), to: checkpointURL)`
- `try? loadCheckpoint()` (inside the `.infer` case's `guard let weights = ...`) → `try? loadCheckpoint(from: checkpointURL)`

No new import is needed — `MuJoCoRLEnv` is already imported by this file, and that's where `saveCheckpoint`/`loadCheckpoint` now live.

- [ ] **Step 6: Run the full test suite and confirm the demo still compiles**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
swift test --skip MLXPolicyTrainingTests
MUJOCO_RL_DEMO=1 swift build
```
Expected: all three succeed. The last command confirms `Go2LocomotionDemo` (which uses the now-shared checkpoint functions) still compiles under the opt-in flag.

- [ ] **Step 7: Commit**

```bash
git add Sources/MuJoCoRLEnv/PolicyCheckpoint.swift Sources/go2-locomotion-demo/main.swift Tests/MuJoCoRLEnvTests/PolicyCheckpointTests.swift
git commit -m "refactor: extract PolicyCheckpoint into MuJoCoRLEnv, shared by both Go2 demos"
```

---

### Task 2: `Go2PolicyScaling` — extract the observation-scale factors

**Files:**
- Create: `Sources/RobotKitTraining/Go2PolicyScaling.swift`
- Modify: `Sources/RobotKitTraining/Go2TrainingObservation.swift`
- Test: `Tests/RobotKitTrainingTests/Go2PolicyScalingTests.swift`

**Interfaces:**
- Consumes: nothing (pure function, no dependencies beyond `Foundation`-free arithmetic).
- Produces: `Go2PolicyScaling.scaleObservation(_ raw: [Float]) -> [Float]`.

The observation-scale factors (×0.25 on angular velocity, ×0.05 on joint velocity, unscaled elsewhere) currently live only inside `Go2TrainingObservation`'s private init, applied while building its `[45 of Float]` inline storage. This task extracts that scaling into a standalone function `Go2TrainingObservation` itself calls, so a later task's inference-time `Go2PolicyController` can apply the identical scaling without a second, hand-kept-in-sync copy of the switch statement and its magic numbers.

- [ ] **Step 1: Write the failing test**

```swift
// Tests/RobotKitTrainingTests/Go2PolicyScalingTests.swift
import Testing

@testable import RobotKitTraining

@Test func angularVelocitySegmentIsScaledByAQuarter() {
    var raw = [Float](repeating: 0, count: 45)
    raw[0] = 4.0
    raw[1] = -4.0
    raw[2] = 8.0
    let scaled = Go2PolicyScaling.scaleObservation(raw)
    #expect(scaled[0] == 1.0)
    #expect(scaled[1] == -1.0)
    #expect(scaled[2] == 2.0)
}

@Test func jointVelocitySegmentIsScaledByOneTwentieth() {
    var raw = [Float](repeating: 0, count: 45)
    for i in 21..<33 { raw[i] = 2.0 }
    let scaled = Go2PolicyScaling.scaleObservation(raw)
    for i in 21..<33 {
        #expect(abs(scaled[i] - 0.1) < 1e-6)
    }
}

@Test func remainingSegmentsPassThroughUnscaled() {
    var raw = [Float](repeating: 0, count: 45)
    for i in 3..<21 { raw[i] = 7.0 }
    for i in 33..<45 { raw[i] = 7.0 }
    let scaled = Go2PolicyScaling.scaleObservation(raw)
    for i in 3..<21 { #expect(scaled[i] == 7.0) }
    for i in 33..<45 { #expect(scaled[i] == 7.0) }
}
```

- [ ] **Step 2: Run the test to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2PolicyScalingTests
```
Expected: FAIL to compile — `Go2PolicyScaling` doesn't exist.

- [ ] **Step 3: Write `Go2PolicyScaling.swift`**

```swift
// Sources/RobotKitTraining/Go2PolicyScaling.swift

/// The observation-scale factors a policy sees at both training and
/// inference time — extracted from `Go2TrainingObservation`'s init so
/// `go2-policy-demo`'s inference-time `Controller` can apply the exact same
/// scaling `Go2TrainingObservation` applies during training, rather than
/// duplicating these numbers in two places that could silently drift apart.
public enum Go2PolicyScaling {
    /// Applies the earlier `Go2Kit` stack's proven scale factors to
    /// `RobotKit.ObservationEncoder`'s raw 45-value output: ×0.25 on base
    /// angular velocity (indices `0..<3`), ×0.05 on joint velocity (indices
    /// `21..<33`), unscaled elsewhere (projected gravity, commanded
    /// velocity, joint position delta, and previous action were already
    /// scale 1.0 in both `Go2Kit` and `ObservationEncoder`).
    public static func scaleObservation(_ raw: [Float]) -> [Float] {
        precondition(
            raw.count == 45, "Go2PolicyScaling.scaleObservation: expected 45 values, got \(raw.count)")
        return raw.enumerated().map { i, value in
            switch i {
            case 0..<3: value * 0.25
            case 21..<33: value * 0.05
            default: value
            }
        }
    }
}
```

- [ ] **Step 4: Run the test to verify it passes**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2PolicyScalingTests
```
Expected: PASS (3 tests).

- [ ] **Step 5: Refactor `Go2TrainingObservation`'s init to call `Go2PolicyScaling`**

In `Sources/RobotKitTraining/Go2TrainingObservation.swift`, replace the body of `init(rawEncoded:baseHeight:upright:baseLinearVelocity:baseAngularVelocity:commandedVelocity:)` — specifically the `self.scaled = [45 of Float] { i in switch i { ... } }` block — with:

```swift
        let scaledArray = Go2PolicyScaling.scaleObservation(rawEncoded)
        self.scaled = [45 of Float] { i in scaledArray[i] }
```

Leave the `precondition(rawEncoded.count == 45, ...)` line above it in place (it still guards the precondition `Go2PolicyScaling.scaleObservation` itself also checks — redundant but harmless, and removing it would change this type's own error message on a bad input). This is a behavior-preserving refactor — do not change the struct's public interface, stored properties, or `asArray`.

- [ ] **Step 6: Run the existing `Go2TrainingObservationTests` to confirm the refactor is behavior-preserving**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2TrainingObservationTests
```
Expected: PASS, with the exact same assertions that existed before this task (do not modify `Tests/RobotKitTrainingTests/Go2TrainingObservationTests.swift` — if any assertion fails, the refactor changed behavior and that is a bug to fix, not a test to update).

- [ ] **Step 7: Run the full test suite**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --skip MLXPolicyTrainingTests
```
Expected: PASS, no regressions.

- [ ] **Step 8: Commit**

```bash
git add Sources/RobotKitTraining/Go2PolicyScaling.swift Sources/RobotKitTraining/Go2TrainingObservation.swift Tests/RobotKitTrainingTests/Go2PolicyScalingTests.swift
git commit -m "refactor: extract Go2PolicyScaling from Go2TrainingObservation"
```

---

### Task 3: `Go2PolicyController`

**Files:**
- Create: `Sources/RobotKitTraining/Go2PolicyController.swift`
- Test: `Tests/RobotKitTrainingTests/Go2PolicyControllerTests.swift`

**Interfaces:**
- Consumes: `Controller` (`RobotKit`), `PolicyWeights`/`policyForward` (`MuJoCoRLEnv`), `Go2PolicyScaling.scaleObservation` (Task 2), `Go2TrainingEnv.actionScale` (already public, from the earlier training-reconciliation plan).
- Produces: `Go2PolicyController: Controller` with `init(weights: PolicyWeights)`.

`Go2PolicyController` lives in `RobotKitTraining` (not directly in the `go2-policy-demo` executable a later task creates) specifically so it has a test target to be verified against — this repo's existing demo executables (`Go2Demo`, `Go2LocomotionDemo`, etc.) have no test targets of their own, and their logic is verified by manual runs instead; putting genuinely testable logic in a library target keeps it under automated test the same way `Go2TrainingEnv` already is.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/RobotKitTrainingTests/Go2PolicyControllerTests.swift
import MuJoCoRLEnv
import Testing

@testable import RobotKitTraining

@Test func actProducesATwelveValueAction() {
    let weights = PolicyWeights(
        w1: [Float](repeating: 0.1, count: 8 * 45),
        b1: [Float](repeating: 0, count: 8),
        w2: [Float](repeating: 0.1, count: 12 * 8),
        b2: [Float](repeating: 0, count: 12),
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: 8, actionDimensions: 12
    )
    var controller = Go2PolicyController(weights: weights)
    let action = controller.act(observation: [Float](repeating: 0, count: 45))
    #expect(action.count == 12)
}

@Test func actIsDeterministicForFixedWeightsAndObservation() {
    let weights = PolicyWeights(
        w1: [Float](repeating: 0.2, count: 8 * 45),
        b1: [Float](repeating: 0.1, count: 8),
        w2: [Float](repeating: 0.3, count: 12 * 8),
        b2: [Float](repeating: 0, count: 12),
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: 8, actionDimensions: 12
    )
    var a = Go2PolicyController(weights: weights)
    var b = Go2PolicyController(weights: weights)
    let observation = (0..<45).map { Float($0) * 0.01 }
    #expect(a.act(observation: observation) == b.act(observation: observation))
}

@Test func actAppliesThePerJointActionScale() {
    // Zero weights except a bias on action 0 (hip, Go2TrainingEnv.actionScale
    // 0.125) and action 1 (thigh, scale 0.25) — with w1=w2=0, policyForward's
    // hidden layer is exactly 0 regardless of the observation, so mean == b2
    // exactly, isolating the per-joint action-scale multiply this test checks.
    var b2 = [Float](repeating: 0, count: 12)
    b2[0] = 4.0
    b2[1] = 4.0
    let weights = PolicyWeights(
        w1: [Float](repeating: 0, count: 8 * 45),
        b1: [Float](repeating: 0, count: 8),
        w2: [Float](repeating: 0, count: 12 * 8),
        b2: b2,
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: 8, actionDimensions: 12
    )
    var controller = Go2PolicyController(weights: weights)
    let action = controller.act(observation: [Float](repeating: 0, count: 45))
    #expect(abs(action[0] - 0.5) < 1e-6)  // 4.0 * 0.125 (hip)
    #expect(abs(action[1] - 1.0) < 1e-6)  // 4.0 * 0.25 (thigh)
}
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2PolicyControllerTests
```
Expected: FAIL to compile — `Go2PolicyController` doesn't exist.

- [ ] **Step 3: Write `Go2PolicyController.swift`**

```swift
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
public struct Go2PolicyController: Controller {
    public let weights: PolicyWeights

    public init(weights: PolicyWeights) {
        self.weights = weights
    }

    public mutating func act(observation: [Float]) -> [Float] {
        let scaled = Go2PolicyScaling.scaleObservation(observation)
        let (mean, _) = policyForward(weights, observation: scaled)
        precondition(
            mean.count == Go2TrainingEnv.actionScale.count,
            "Go2PolicyController: policy action count (\(mean.count)) does not match "
                + "Go2TrainingEnv.actionScale.count (\(Go2TrainingEnv.actionScale.count))")
        return (0..<mean.count).map { Float(Go2TrainingEnv.actionScale[$0]) * mean[$0] }
    }

    public mutating func reset() {}
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2PolicyControllerTests
```
Expected: PASS (3 tests).

- [ ] **Step 5: Run the full test suite**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --skip MLXPolicyTrainingTests
```
Expected: PASS, no regressions.

- [ ] **Step 6: Commit**

```bash
git add Sources/RobotKitTraining/Go2PolicyController.swift Tests/RobotKitTrainingTests/Go2PolicyControllerTests.swift
git commit -m "feat: add Go2PolicyController running a trained policy's mean action"
```

---

### Task 4: `go2-policy-demo` executable

**Files:**
- Modify: `Package.swift`
- Create: `Sources/go2-policy-demo/main.swift`
- Modify: `README.md`

**Interfaces:**
- Consumes: `Go2PolicyController` (Task 3), `Go2PolicyScaling` (Task 2, transitively via `Go2PolicyController`), `loadCheckpoint(from:)` (Task 1), `Go2TrainingEnv.defaultPose`/`.spawnHeight`/`.actionScale` (existing), `Go2Simulator`/`Go2SimModel`/`Go2Adapter`/`ROS2Transport`/`RobotRuntime`/`ObservationEncoder`/`ActionDecoder` (existing, unchanged).
- Produces: the `go2-policy-demo` executable with `--checkpoint <path>` (required), `--mode sim|loopback` (default `sim`), `--steps N` (default 2000).

- [ ] **Step 1: Add the `Go2PolicyDemo` target**

In `Package.swift`, append to the unconditional `targets` array (after the existing `Go2Demo` entry):

```swift
    .executableTarget(
        name: "Go2PolicyDemo",
        dependencies: [
            "RobotKit", "RobotKitGo2", "RobotKitSim", "RobotKitROS2", "RobotKitTraining", "MuJoCoRLEnv",
        ],
        path: "Sources/go2-policy-demo"),
```

And to the unconditional `products` array (after `go2-demo`):

```swift
    .executable(name: "go2-policy-demo", targets: ["Go2PolicyDemo"]),
```

- [ ] **Step 2: Write `go2-policy-demo/main.swift`**

```swift
// Sources/go2-policy-demo/main.swift
import Foundation
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2
import RobotKitROS2
import RobotKitSim
import RobotKitTraining
import SwiftROS2

// Runs a trained Go2 locomotion policy through the same sim/loopback wire
// path go2-demo already proves matches real hardware — the actual Phase 2
// deliverable ("policy trained in sim, running in loopback"). Unlike
// go2-demo's StandController, this needs the training-time pose/scale
// configuration (Go2TrainingEnv.defaultPose, per-joint action scale via
// Go2PolicyController, and Go2PolicyScaling's observation scale factors)
// rather than Phase 1's stand pose — feeding a trained policy through the
// wrong configuration wouldn't crash, it would just silently behave nothing
// like what was trained.

let arguments = Array(CommandLine.arguments.dropFirst())
var mode = "sim"
var steps = 2000
var checkpointPath: String?
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--mode": index += 1; if index < arguments.count { mode = arguments[index] }
    case "--steps": index += 1; if index < arguments.count { steps = Int(arguments[index]) ?? steps }
    case "--checkpoint": index += 1; if index < arguments.count { checkpointPath = arguments[index] }
    default: break
    }
    index += 1
}

guard let checkpointPath else {
    print("Usage: go2-policy-demo --checkpoint <path> [--mode sim|loopback] [--steps N]")
    exit(2)
}

let weights: PolicyWeights
do {
    weights = try loadCheckpoint(from: URL(fileURLWithPath: checkpointPath))
} catch {
    print("[go2-policy-demo] failed to load checkpoint at \(checkpointPath): \(error)")
    exit(2)
}

let searchDirs = [
    FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
    NSHomeDirectory() + "/.cache/mujoco_menagerie",
]

func makeSimulator() throws -> Go2Simulator {
    if let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) {
        let wrapper = try Go2SimModel.writeWrapper(besideScene: scene)
        print("[go2-policy-demo] model: \(wrapper)")
        return try Go2Simulator(modelXMLPath: wrapper)
    }
    print("""
        [go2-policy-demo] Menagerie Go2 not found in \(searchDirs).
        Fetch it with:
          git clone --depth 1 --filter=blob:none --sparse \\
            https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
          git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
        """)
    exit(2)
}

func makeRuntime() -> RobotRuntime<Go2PolicyController> {
    RobotRuntime(
        controller: Go2PolicyController(weights: weights),
        encoder: ObservationEncoder(defaultPose: Go2TrainingEnv.defaultPose, jointCount: 12),
        decoder: ActionDecoder(
            defaultPose: Go2TrainingEnv.defaultPose, scale: 1.0, kp: 20, kd: 0.5),
        commandedVelocity: (0, 0, 0))
}

let adapter = Go2Adapter()

switch mode {
case "sim":
    let sim = try makeSimulator()
    sim.reset(baseHeight: Go2TrainingEnv.spawnHeight, jointPositions: Go2TrainingEnv.defaultPose)
    var runtime = makeRuntime()
    var command = LowCmd()

    for step in 0..<steps {
        if step % Go2Simulator.controlDecimation == 0 {
            let observation = adapter.observation(
                from: sim.lowState(), stamp: RobotTime(seconds: sim.time))
            command = adapter.lowCmd(from: runtime.tick(observation: observation))
            if step % 500 == 0 {
                print("[sim] t=\(String(format: "%.2f", sim.time))s baseHeight=\(String(format: "%.3f", sim.baseHeight)) contacts=\(observation.contacts.filter(\.inContact).count)/4")
            }
        }
        sim.applyLowCmd(command)
        sim.step()
    }
    print("[sim] done after \(String(format: "%.2f", sim.time))s")

case "loopback":
    let sim = try makeSimulator()
    sim.reset(baseHeight: Go2TrainingEnv.spawnHeight, jointPositions: Go2TrainingEnv.defaultPose)

    let simTransport = try await ROS2Transport(
        nodeName: "go2_policy_sim", transport: .ddsMulticast(domainId: 0))
    let controlTransport = try await ROS2Transport(
        nodeName: "go2_policy_control", transport: .ddsMulticast(domainId: 0))

    let commands = try await simTransport.subscribe(LowCmd.self, topic: "lowcmd")
    let states = try await controlTransport.subscribe(LowState.self, topic: "lowstate")
    try await Task.sleep(for: .milliseconds(500))

    actor LatestCommand {
        private var value: LowCmd?
        private var received = 0
        func store(_ cmd: LowCmd) {
            value = cmd
            received += 1
        }
        func current() -> LowCmd? { value }
        func count() -> Int { received }
    }
    let latest = LatestCommand()

    let controlTask = Task {
        var runtime = makeRuntime()
        for await state in states {
            let observation = adapter.observation(
                from: state, stamp: RobotTime(seconds: Double(state.tick) / 1000.0))
            let command = adapter.lowCmd(from: runtime.tick(observation: observation))
            try? await controlTransport.publish(command, topic: "lowcmd")
        }
    }

    let commandReader = Task {
        for await cmd in commands { await latest.store(cmd) }
    }

    for step in 0..<steps {
        if step % Go2Simulator.controlDecimation == 0 {
            var state = sim.lowState()
            state.tick = UInt32(sim.time * 1000)
            try await simTransport.publish(state, topic: "lowstate")
            try await Task.sleep(for: .milliseconds(2))
            if step % 500 == 0 {
                let n = await latest.count()
                print("[loopback] t=\(String(format: "%.2f", sim.time))s commandsReceived=\(n)")
            }
        }
        if let cmd = await latest.current() { sim.applyLowCmd(cmd) }
        sim.step()
    }

    let totalReceived = await latest.count()
    controlTask.cancel()
    commandReader.cancel()
    await simTransport.shutdown()
    await controlTransport.shutdown()

    if totalReceived == 0 {
        print("[loopback] FAILED: no LowCmd ever arrived over DDS")
        exit(1)
    }
    print("""
        [loopback] done — \(totalReceived) commands flowed over DDS \
        for \(String(format: "%.2f", sim.time))s of simulated time
        """)

default:
    print("Unknown mode '\(mode)'. Usage: go2-policy-demo --checkpoint <path> --mode sim|loopback [--steps N]")
    exit(2)
}
```

- [ ] **Step 3: Build**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
```
Expected: succeeds without `MUJOCO_RL_DEMO=1` — this target has no MLX dependency.

- [ ] **Step 4: Produce a real checkpoint to verify against**

If a `go2-policy-checkpoint.json` doesn't already exist from earlier work, produce one with a short training run (a handful of iterations is enough — this is only to get a valid, real checkpoint file, not to produce a good policy):

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
MUJOCO_RL_DEMO=1 xcodebuild build -scheme go2-locomotion-demo -destination 'platform=macOS' -derivedDataPath .build-xcode
.build-xcode/Build/Products/Debug/go2-locomotion-demo --learn
```
Let it run for a few iterations (it checkpoints at iteration 0 immediately, and every 20 thereafter), then stop it (SIGTERM if SIGINT/Ctrl-C doesn't stop it promptly — this is a known quirk from earlier work, not specific to this task). Confirm `go2-policy-checkpoint.json` exists in the current directory.

- [ ] **Step 5: Manually verify `go2-policy-demo` runs in `sim` mode against the real checkpoint**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-policy-demo --checkpoint go2-policy-checkpoint.json --mode sim --steps 500
```
Expected: prints periodic `[sim] t=...s baseHeight=...` lines and a `[sim] done after ...s` line, no crash. `baseHeight` starting near `Go2TrainingEnv.spawnHeight` (0.32) confirms the reset pose is correct — report the actual observed values, don't just confirm it didn't crash.

- [ ] **Step 6: Manually verify `go2-policy-demo` runs in `loopback` mode**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-policy-demo --checkpoint go2-policy-checkpoint.json --mode loopback --steps 500
```
Expected: prints periodic `[loopback] t=...s commandsReceived=...` lines and a `[loopback] done — N commands flowed over DDS ...` line. If DDS discovery is unavailable in this environment (it prints `[loopback] FAILED: no LowCmd ever arrived over DDS` and exits 1), record that in the task report as an environment limitation rather than reworking the code — `sim` mode plus `go2-demo`'s own existing loopback proof already cover the DDS logic itself; this task's own contribution is the pose/scale configuration, which `sim` mode already exercises.

- [ ] **Step 7: Run the full test suite**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
swift test --skip MLXPolicyTrainingTests
```
Expected: both succeed, no regressions.

- [ ] **Step 8: Update `README.md`**

Add a bullet to the "What's here" list, near the existing `go2-demo` mention (find the `## Sim-to-real demo (Go2)` section's lead-in bullet or the "What's here" list's `RobotKit`/`RobotKitGo2`/`RobotKitSim`/`RobotKitROS2` entry, whichever this repo's README currently uses to introduce `go2-demo`, and add `go2-policy-demo` alongside it):

```markdown
- `go2-policy-demo` — runs a trained Go2 locomotion policy (a checkpoint
  produced by `go2-locomotion-demo --learn`) through the same
  `RobotRuntime`/DDS wire path `go2-demo` proves matches real hardware, in
  both `--mode sim` and `--mode loopback`. Unconditional — no MLX dependency,
  since inference only needs `MuJoCoRLEnv.policyForward`'s plain-array
  forward pass, not the MLX-backed trainer.
```

Add a short usage section (place it after the existing `## Sim-to-real demo (Go2)` section):

```markdown
## Running a trained policy (go2-policy-demo)

    # one-time: fetch the Go2 model (see "Sim-to-real demo (Go2)" above)
    # one-time: train a checkpoint (see "Go2 locomotion demo" above)

    swift run go2-policy-demo --checkpoint go2-policy-checkpoint.json --mode sim
    swift run go2-policy-demo --checkpoint go2-policy-checkpoint.json --mode loopback

Unlike `go2-demo`'s `StandController`, this runs the trained policy's own
mean action every control tick, using `Go2TrainingEnv`'s training-time pose
and per-joint action scale (via `Go2PolicyController`) rather than Phase 1's
stand pose — so the checkpoint sees the same inputs it was trained against,
whether driven in-process or over real DDS.
```

- [ ] **Step 9: Commit**

```bash
git add Package.swift Sources/go2-policy-demo README.md
git commit -m "feat: add go2-policy-demo, running a trained policy through sim/loopback"
```
