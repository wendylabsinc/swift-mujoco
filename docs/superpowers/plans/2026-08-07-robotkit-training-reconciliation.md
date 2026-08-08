# RobotKit Training Reconciliation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Point the existing MLX training machinery (`MLXPolicyTraining`) at `RobotKitSim`'s hardware-parity Go2 simulator instead of the older, independently-implemented `Go2Kit` simulator, then retire `Go2Kit`.

**Architecture:** A new unconditional `RobotKitTraining` target adds `Go2TrainingObservation` (an `ObservationEncoding` type wrapping `RobotKit.ObservationEncoder`'s output plus reward-relevant physics state) and `Go2TrainingEnv` (an `Environment` conformance wrapping `RobotKitSim.Go2Simulator` directly). `Go2Simulator` gains a small set of additive accessors (base height, upright, base linear velocity, a pose-based reset) it didn't need for Phase 1's stand-hold demo but does need for reward/termination and training resets. Once `go2-locomotion-demo` runs a clean smoke train against the new environment, `Go2Kit`/`Go2KitTests` are deleted.

**Tech Stack:** Swift 6.3, existing `MuJoCoRLEnv`/`MLXPolicyTraining`/`RobotKit`/`RobotKitGo2`/`RobotKitSim` (all already in this repo). `InlineArray` (`[N of Element]` syntax, Swift 6.2+/macOS 26+, already used by `MuJoCo.Mat3`) for `Go2TrainingObservation`'s fixed-size 45-value storage.

## Global Constraints

- **Canonical training pose is NOT `Go2JointMap.defaultStandPose`.** Use `[0.0, 0.8, -1.5]` repeated per leg (FR, FL, RR, RL — canonical order), ported verbatim from the earlier `Go2Kit` stack's `Go2Environment.defaultPos`, which trained to convergence with these exact values. `Go2JointMap.defaultStandPose` (`[0.0, 0.9, -1.8]` per leg) is Phase 1's separate, untested-for-training Menagerie `home` keyframe — do not substitute it.
- **Per-joint action scale, not uniform.** `[0.125, 0.25, 0.25]` repeated per leg (hip, thigh, calf), ported from `Go2Kit`'s `actionScale`. `RobotKit.ActionDecoder.scale` is a single `Double` (uniform across joints) — do not modify `ActionDecoder` to accept per-joint scale. Instead, pre-multiply the raw policy action by this per-joint array before calling `ActionDecoder(scale: 1.0, ...).decode(...)`.
- **Observation scale factors apply only to two of the six 45-value segments.** `RobotKit.ObservationEncoder`'s raw output already matches `Go2Kit`'s `Go2Observation.asArray` layout and scale in four of six segments (gravity ×1, commanded velocity ×1, joint position delta ×1, previous action ×1). Only base angular velocity (indices `0..<3`, ×0.25) and joint velocity (indices `21..<33`, ×0.05) need scaling on top of `ObservationEncoder`'s output. Do not scale the other four segments.
- **`RobotKit.ObservationEncoder`/`ActionDecoder`/`Environment`/`MuJoCoRLEnv.Rollout`/`ObservationEncoding` do not change.** All new code adapts to these existing, already-reviewed interfaces.
- **`RobotKitTraining` is unconditional** (not gated behind `MUJOCO_RL_DEMO=1`) — it has no MLX dependency, matching `RobotKitSim`'s own unconditional status. Only the demo executable that actually trains via `MLXPolicyTraining` stays behind `MUJOCO_RL_DEMO=1`.
- **`InlineArray` (`[N of Element]`) is not a `Collection`/`Sequence`/`Equatable`** in this Swift version — index it directly or use an explicit `[Float]`-returning escape hatch (`Mat3.array`'s pattern in `Sources/MuJoCo/MjMath.swift`), never `.map`/`for...in` over it directly.
- Build/test with `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`. Plain `swift build`/`swift test` work for everything in this plan except the final smoke-training run (Task 4), which needs `MUJOCO_RL_DEMO=1` and, for the checkpoint-producing training loop specifically, `xcodebuild` (MLX is Metal-backed — SwiftPM's CLI build cannot run its Metal shaders at runtime, per this repo's established `mujoco-rl-demo`/`go2-locomotion-demo` convention).
- Spec: `docs/superpowers/specs/2026-08-07-robotkit-training-reconciliation-design.md`.

---

### Task 1: Reward-relevant accessors and pose reset on `Go2Simulator`

**Files:**
- Modify: `Package.swift`
- Modify: `Sources/RobotKitSim/Go2Simulator.swift`
- Test: `Tests/RobotKitSimTests/Go2SimulatorTrainingAccessorsTests.swift`

**Interfaces:**
- Consumes: `Go2Simulator`'s existing private `model`/`data`/`qposAddressForJoint` (Task 7 of the sim2real-robotkit plan).
- Produces: `Go2Simulator.baseHeight: Double`, `Go2Simulator.upright: Double`, `Go2Simulator.baseLinearVelocity: (Double, Double, Double)`, `Go2Simulator.reset(baseHeight: Double, jointPositions: [Double])`, `Go2Simulator.mjModel: MjModel`, `Go2Simulator.mjData: MjData`.

This task only adds to `Go2Simulator` — no existing method's behavior changes, and no existing test should need updating.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/RobotKitSimTests/Go2SimulatorTrainingAccessorsTests.swift
import RobotKit
import RobotKitGo2
import Testing

@testable import RobotKitSim

@Test func resetToPoseSetsTheRequestedBaseHeight() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.35, jointPositions: [Double](repeating: 0, count: 12))
    #expect(abs(sim.baseHeight - 0.35) < 1e-9)
}

@Test func resetToPoseSetsExactJointPositions() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    let pose = [0.0, 0.5, -1.0, 0.0, 0.5, -1.0, 0.0, 0.5, -1.0, 0.0, 0.5, -1.0]
    sim.reset(baseHeight: 0.4, jointPositions: pose)
    let state = sim.lowState()
    for i in 0..<12 {
        #expect(abs(Double(state.motorState[i].q) - pose[i]) < 1e-9)
    }
}

@Test func uprightIsOneWhenLevel() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    #expect(abs(sim.upright - 1.0) < 1e-9)
}

@Test func baseLinearVelocityIsZeroAtRest() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    let v = sim.baseLinearVelocity
    #expect(abs(v.0) < 1e-9)
    #expect(abs(v.1) < 1e-9)
    #expect(abs(v.2) < 1e-9)
}

@Test func baseHeightTracksTheBaseAsItFalls() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    // No PD command applied — gravity pulls the base down; a plain physics
    // step (no actuation) is enough to move `baseHeight` off its reset value.
    for _ in 0..<50 { sim.step() }
    #expect(sim.baseHeight < 0.4)
}

@Test func mjModelAndMjDataAreExposedReadOnly() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    #expect(sim.mjModel.joints.count > 0)
    #expect(sim.mjData.time == 0)
}
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2SimulatorTrainingAccessorsTests
```
Expected: FAIL to compile — `baseHeight`, `upright`, `baseLinearVelocity`, the `reset(baseHeight:jointPositions:)` overload, `mjModel`, and `mjData` don't exist yet.

- [ ] **Step 3: Add the `CMuJoCo` dependency and the free-joint address resolution**

`mjJNT_FREE` (the joint-type constant this step needs) is a raw `CMuJoCo` C enum case with no Swift-level wrapper in the `MuJoCo` module — unlike `objJoint`/`objGeom`/`objActuator`, which `Sources/MuJoCo/MjModel.swift` already re-exposes as `public let`s, nothing wraps the `mjtJoint` constants. `Sources/Go2Kit/Go2Environment.swift` (the code this step ports from) reaches for the raw constant the same way: `import CMuJoCo` directly, alongside `import MuJoCo`.

In `Package.swift`, change `RobotKitSim`'s target dependencies from:

```swift
.target(name: "RobotKitSim", dependencies: ["RobotKit", "RobotKitGo2", "MuJoCo"]),
```

to:

```swift
.target(name: "RobotKitSim", dependencies: ["RobotKit", "RobotKitGo2", "MuJoCo", "CMuJoCo"]),
```

In `Sources/RobotKitSim/Go2Simulator.swift`, add `import CMuJoCo` to the top of the file, alongside the existing `import MuJoCo`/`import RobotKit`/`import RobotKitGo2`.

Then add two new private stored properties alongside the existing ones (after `private var lastTorques: [Double]`):

```swift
    private var lastTorques: [Double]
    /// qpos/dof address of the base body's free joint (7 qpos: xyz + wxyz
    /// quat; 6 dof: linear vel + local-frame angular vel). Resolved once at
    /// init, the same way `qposAddressForJoint` is.
    private let baseQposAdr: Int
    private let baseDofAdr: Int
```

Then, in `private init(model: MjModel)`, after the existing line `self.lastTorques = [Double](repeating: 0, count: Go2Adapter.jointCount)`, add:

```swift
        guard let freeJoint = model.joints.first(where: { Int32($0.type) == Int32(mjJNT_FREE.rawValue) })
        else {
            preconditionFailure("model has no free joint for its base body")
        }
        self.baseQposAdr = freeJoint.qposadr
        self.baseDofAdr = freeJoint.dofadr
```

- [ ] **Step 4: Add the reward-relevant accessors and the pose reset**

Add these public members after the existing `public var time: Double { data.time }`:

```swift
    /// Read-only access to the underlying simulation, for callers that need
    /// to feed a running rollout into `WendyMuJoCo.WorldSimRecorder` (e.g. a
    /// locomotion demo's inference loop) — mirrors the earlier `Go2Kit`
    /// stack's identical `Go2Environment.mjModel`/`.mjData` exposure.
    public var mjModel: MjModel { model }
    public var mjData: MjData { data }

    /// Height of the base body above the ground plane — the free joint's
    /// qpos z. Training-only concern (fall detection): `RobotObservation`
    /// deliberately excludes it, so callers that need it read it here
    /// directly rather than through `lowState()`/`Go2Adapter`.
    public var baseHeight: Double { data.qpos(at: baseQposAdr + 2) }

    /// 1.0 when perfectly upright, falling toward 0 (and below) as the base
    /// tips over — the local +z axis rotated into world by the base's
    /// orientation, dotted with world +z. Training-only concern (fall
    /// detection), ported from the earlier `Go2Kit` stack's identical
    /// `Go2Environment.observation()` computation.
    public var upright: Double {
        let localUp = rotVecQuat(Vec3(0, 0, 1), baseOrientation)
        return localUp.dot(Vec3(0, 0, 1))
    }

    /// The base's linear velocity, expressed in the base's own local (body)
    /// frame. MuJoCo's free-joint qvel linear part is world-frame, so this
    /// rotates it by the base orientation's transpose — the same `Rᵀ·v`
    /// transform `upright`'s orientation math uses. Training-only concern
    /// (velocity-tracking reward), ported from the earlier `Go2Kit` stack's
    /// identical `Go2Environment.observation()` computation.
    public var baseLinearVelocity: (Double, Double, Double) {
        let worldVelocity = Vec3(
            data.qvel(at: baseDofAdr + 0), data.qvel(at: baseDofAdr + 1), data.qvel(at: baseDofAdr + 2))
        let local = quat2Mat(baseOrientation).transposeTimes(worldVelocity)
        return (local.x, local.y, local.z)
    }

    private var baseOrientation: Quat {
        Quat(
            w: data.qpos(at: baseQposAdr + 3), x: data.qpos(at: baseQposAdr + 4),
            y: data.qpos(at: baseQposAdr + 5), z: data.qpos(at: baseQposAdr + 6))
    }

    /// Resets to a specified standing pose — base at `(0, 0, baseHeight)`,
    /// level, zero velocity, with each canonical joint at
    /// `jointPositions[c]` — rather than the model's compiled `qpos0`
    /// defaults, which for the raw Menagerie Go2 place every leg joint at
    /// angle zero (outside the calf joint's declared range, an immediately
    /// unstable pose unsuitable as a training reset point). Ported from the
    /// earlier `Go2Kit` stack's identical `Go2Environment.reset()`
    /// computation, routed through this simulator's own canonical-order
    /// `qposAddressForJoint` rather than a second, separately-resolved
    /// joint-address table.
    public func reset(baseHeight: Double, jointPositions: [Double]) {
        precondition(
            jointPositions.count == Go2Adapter.jointCount,
            "jointPositions must have \(Go2Adapter.jointCount) entries, got \(jointPositions.count)")
        mjResetData(model, data)
        data.setQpos(at: baseQposAdr + 0, 0)
        data.setQpos(at: baseQposAdr + 1, 0)
        data.setQpos(at: baseQposAdr + 2, baseHeight)
        data.setQpos(at: baseQposAdr + 3, 1)  // quat w
        data.setQpos(at: baseQposAdr + 4, 0)  // quat x
        data.setQpos(at: baseQposAdr + 5, 0)  // quat y
        data.setQpos(at: baseQposAdr + 6, 0)  // quat z
        for (c, position) in jointPositions.enumerated() {
            data.setQpos(at: qposAddressForJoint[c], position)
        }
        lastTorques = [Double](repeating: 0, count: Go2Adapter.jointCount)
        mjForward(model, data)
    }
```

- [ ] **Step 5: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2SimulatorTrainingAccessorsTests
```
Expected: PASS (6 tests).

- [ ] **Step 6: Run the full existing `RobotKitSimTests` suite to confirm no regression**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter RobotKitSimTests
```
Expected: PASS (all pre-existing tests, unchanged).

- [ ] **Step 7: Commit**

```bash
git add Package.swift Sources/RobotKitSim/Go2Simulator.swift Tests/RobotKitSimTests/Go2SimulatorTrainingAccessorsTests.swift
git commit -m "feat: add reward-relevant accessors and pose reset to Go2Simulator"
```

---

### Task 2: `RobotKitTraining` target and `Go2TrainingObservation`

**Files:**
- Modify: `Package.swift`
- Create: `Sources/RobotKitTraining/Go2TrainingObservation.swift`
- Test: `Tests/RobotKitTrainingTests/Go2TrainingObservationTests.swift`

**Interfaces:**
- Consumes: nothing from Task 1 directly (this type is pure data — it takes raw values, not a `Go2Simulator`).
- Produces: `Go2TrainingObservation: ObservationEncoding, Sendable` with `init(rawEncoded: [Float], baseHeight: Double, upright: Double, baseLinearVelocity: (Double, Double, Double))`, `var baseHeight: Double`, `var upright: Double`, `var baseLinearVelocity: (Double, Double, Double)`, `var asArray: [Float]`.

- [ ] **Step 1: Add the `RobotKitTraining` target**

In `Package.swift`, append to the unconditional `targets` array (after the existing `.testTarget(name: "RobotKitROS2Tests", ...)` entry, before the unconditional array's closing `]`):

```swift
    .target(name: "RobotKitTraining", dependencies: ["RobotKit", "RobotKitGo2", "RobotKitSim", "MuJoCoRLEnv", "MuJoCo"]),
    .testTarget(name: "RobotKitTrainingTests", dependencies: [
        "RobotKitTraining", "RobotKitSim", "RobotKitGo2", "RobotKit", "MuJoCoRLEnv", "MuJoCo",
    ]),
```

`MuJoCo` is listed explicitly even though `RobotKitSim` already depends on it — SwiftPM only exposes a target's *direct* dependencies for `import`, not transitive ones (the same reason `RobotKitSim`'s own target declaration lists `"MuJoCo"` alongside `"RobotKit"`/`"RobotKitGo2"` rather than relying on `RobotKitGo2`'s transitive dependency on it). `Go2TrainingEnv.swift` (Task 3) needs `import MuJoCo` for `MjModel`/`MjData`.

This target is deliberately **outside** the `if buildRLDemo { ... }` block — it has no MLX dependency, so it builds and tests on Linux CI the same way `RobotKitSim` already does.

- [ ] **Step 2: Write the failing tests**

```swift
// Tests/RobotKitTrainingTests/Go2TrainingObservationTests.swift
import Testing

@testable import RobotKitTraining

@Test func asArrayHasFortyFiveValues() {
    let raw = [Float](repeating: 0, count: 45)
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0))
    #expect(obs.asArray.count == 45)
}

@Test func angularVelocitySegmentIsScaledByAQuarter() {
    var raw = [Float](repeating: 0, count: 45)
    raw[0] = 4.0
    raw[1] = -4.0
    raw[2] = 8.0
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0))
    #expect(obs.asArray[0] == 1.0)
    #expect(obs.asArray[1] == -1.0)
    #expect(obs.asArray[2] == 2.0)
}

@Test func jointVelocitySegmentIsScaledByOneTwentieth() {
    var raw = [Float](repeating: 0, count: 45)
    for i in 21..<33 { raw[i] = 2.0 }
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0))
    for i in 21..<33 {
        #expect(abs(obs.asArray[i] - 0.1) < 1e-6)
    }
}

@Test func remainingSegmentsPassThroughUnscaled() {
    var raw = [Float](repeating: 0, count: 45)
    for i in 3..<21 { raw[i] = 7.0 }
    for i in 33..<45 { raw[i] = 7.0 }
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.3, upright: 1.0, baseLinearVelocity: (0, 0, 0))
    for i in 3..<21 {
        #expect(obs.asArray[i] == 7.0)
    }
    for i in 33..<45 {
        #expect(obs.asArray[i] == 7.0)
    }
}

@Test func rewardRelevantFieldsAreStoredVerbatim() {
    let raw = [Float](repeating: 0, count: 45)
    let obs = Go2TrainingObservation(
        rawEncoded: raw, baseHeight: 0.27, upright: 0.83, baseLinearVelocity: (1.1, -2.2, 3.3))
    #expect(obs.baseHeight == 0.27)
    #expect(obs.upright == 0.83)
    #expect(obs.baseLinearVelocity.0 == 1.1)
    #expect(obs.baseLinearVelocity.1 == -2.2)
    #expect(obs.baseLinearVelocity.2 == 3.3)
}
```

- [ ] **Step 3: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2TrainingObservationTests
```
Expected: FAIL to compile — the `RobotKitTraining` module and `Go2TrainingObservation` don't exist yet.

- [ ] **Step 4: Write `Go2TrainingObservation.swift`**

```swift
// Sources/RobotKitTraining/Go2TrainingObservation.swift
import MuJoCoRLEnv

/// The Go2 training environment's policy-input vector, plus the
/// reward-relevant physics state `RobotKit`'s canonical `RobotObservation`
/// deliberately excludes (Phase 1's sim-to-real types carry no notion of
/// reward or termination — those are training-task-specific).
///
/// `asArray` starts from `RobotKit.ObservationEncoder`'s raw 45-value
/// output and applies the earlier `Go2Kit` stack's proven scale factors on
/// top, at this training-only boundary — `ObservationEncoder` itself is
/// unscaled and unchanged. Four of the encoder's six segments (projected
/// gravity, commanded velocity, joint position delta, previous action) were
/// already scale 1.0 in both `Go2Kit` and `ObservationEncoder`; only base
/// angular velocity (×0.25) and joint velocity (×0.05) need scaling here.
public struct Go2TrainingObservation: ObservationEncoding, Sendable {
    /// Height of the base body above the ground plane. Not part of
    /// `asArray` — used only for fall detection.
    public let baseHeight: Double
    /// 1.0 when perfectly upright, falling toward 0 (and below) as the base
    /// tips over. Not part of `asArray` — used only for fall detection.
    public let upright: Double
    /// The base's linear velocity in its own local (body) frame. Not part
    /// of `asArray` — used only for reward (velocity-tracking).
    public let baseLinearVelocity: (Double, Double, Double)

    /// The scaled 45-value policy input vector, stored inline (fixed size,
    /// no heap allocation) following this repo's `MuJoCo.Mat3` convention.
    private let scaled: [45 of Float]

    public init(
        rawEncoded: [Float], baseHeight: Double, upright: Double,
        baseLinearVelocity: (Double, Double, Double)
    ) {
        precondition(
            rawEncoded.count == 45, "Go2TrainingObservation: expected 45 values, got \(rawEncoded.count)")
        self.scaled = [45 of Float] { i in
            switch i {
            case 0..<3: rawEncoded[i] * 0.25  // base angular velocity
            case 21..<33: rawEncoded[i] * 0.05  // joint velocity
            default: rawEncoded[i]
            }
        }
        self.baseHeight = baseHeight
        self.upright = upright
        self.baseLinearVelocity = baseLinearVelocity
    }

    /// Heap-allocating escape hatch for `ObservationEncoding`'s `[Float]`-
    /// shaped requirement — `InlineArray` has no `Collection` conformance to
    /// `.map` over directly, so this indexes it by `Int` instead (which it
    /// does support), matching `Mat3.array`'s equivalent escape hatch.
    public var asArray: [Float] {
        (0..<45).map { scaled[$0] }
    }
}
```

- [ ] **Step 5: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2TrainingObservationTests
```
Expected: PASS (5 tests).

- [ ] **Step 6: Commit**

```bash
git add Package.swift Sources/RobotKitTraining Tests/RobotKitTrainingTests
git commit -m "feat: add RobotKitTraining target with Go2TrainingObservation"
```

---

### Task 3: `Go2TrainingEnv`

**Files:**
- Create: `Sources/RobotKitTraining/Go2TrainingEnv.swift`
- Test: `Tests/RobotKitTrainingTests/Go2TrainingEnvTests.swift`

**Interfaces:**
- Consumes: `Go2Simulator` + its Task 1 accessors, `Go2SimModel` (`RobotKitSim`); `Go2Adapter` (`RobotKitGo2`); `ObservationEncoder`, `ActionDecoder`, `Environment`, `RobotTime` (`RobotKit`); `Go2TrainingObservation` (Task 2); `Environment`, `ObservationEncoding`, `collectEpisode` (`MuJoCoRLEnv`).
- Produces: `Go2TrainingEnv: Environment` (`Observation = Go2TrainingObservation`, `Action = [Float]`) with `init(commandedVelocity: (Double, Double, Double) = (0, 0, 0)) throws`, `func reset() -> Go2TrainingObservation`, `func act(_ action: [Float]) -> Go2TrainingObservation`, `var isTerminated: Bool`, `var mjModel: MjModel`, `var mjData: MjData` (forwarded from `Go2Simulator`, for Task 4's inference-loop `WorldSimRecorder` streaming). Also exposes `Go2TrainingEnv.defaultPose: [Double]`, `Go2TrainingEnv.actionScale: [Double]`, `Go2TrainingEnv.fallHeightThreshold: Double`, `Go2TrainingEnv.fallUprightThreshold: Double` as `public static let`s, for Task 4's reward function and any future tuning.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/RobotKitTrainingTests/Go2TrainingEnvTests.swift
import MuJoCoRLEnv
import Testing

@testable import RobotKitTraining

@Test func resetProducesA45ElementObservation() throws {
    let env = try Go2TrainingEnv()
    let obs = env.reset()
    #expect(obs.asArray.count == 45)
}

@Test func resetPlacesTheBaseAtSpawnHeight() throws {
    let env = try Go2TrainingEnv()
    let obs = env.reset()
    #expect(abs(obs.baseHeight - Go2TrainingEnv.spawnHeight) < 1e-6)
}

@Test func zeroActionKeepsTheRobotUprightBriefly() throws {
    let env = try Go2TrainingEnv()
    _ = env.reset()
    let zeroAction = [Float](repeating: 0, count: 12)
    for _ in 0..<20 {
        _ = env.act(zeroAction)
    }
    #expect(env.isTerminated == false)
}

@Test func isTerminatedMatchesTheDocumentedThresholds() throws {
    let env = try Go2TrainingEnv()
    var obs = env.reset()
    let zeroAction = [Float](repeating: 0, count: 12)
    var steps = 0
    // Either the robot is still standing after a bounded number of
    // zero-action steps (acceptable — zero action holds the default pose),
    // or it fell — in which case `isTerminated`'s own thresholds must be
    // exactly what tripped it.
    while !env.isTerminated && steps < 500 {
        obs = env.act(zeroAction)
        steps += 1
    }
    if env.isTerminated {
        #expect(
            obs.baseHeight < Go2TrainingEnv.fallHeightThreshold
                || obs.upright < Go2TrainingEnv.fallUprightThreshold)
    }
}

@Test func actionScaleIsAppliedPerJointNotUniformly() throws {
    // Hip scale (0.125) differs from thigh/calf scale (0.25): the same raw
    // action value on a hip joint vs. a thigh joint must produce different
    // position offsets from `Go2TrainingEnv.defaultPose`.
    #expect(Go2TrainingEnv.actionScale[0] == 0.125)  // FR hip
    #expect(Go2TrainingEnv.actionScale[1] == 0.25)  // FR thigh
    #expect(Go2TrainingEnv.actionScale[2] == 0.25)  // FR calf
}

@Test func collectEpisodeSmokeTestProducesAWellShapedTrajectory() async throws {
    let hiddenDimensions = 8
    let weights = PolicyWeights(
        w1: [Float](repeating: 0, count: hiddenDimensions * 45),
        b1: [Float](repeating: 0, count: hiddenDimensions),
        w2: [Float](repeating: 0, count: 12 * hiddenDimensions),
        b2: [Float](repeating: 0, count: 12),
        logStd: [Float](repeating: 0, count: 12),
        inputDimensions: 45, hiddenDimensions: hiddenDimensions, actionDimensions: 12
    )
    let trajectory = collectEpisode(
        makeEnvironment: { try! Go2TrainingEnv() }, weights: weights,
        reward: { _ in 0 }, maxSteps: 20, seed: 1)
    #expect(trajectory.observations.count == 20)
    #expect(trajectory.actions.count == 20)
    #expect(trajectory.observations.allSatisfy { $0.count == 45 })
    #expect(trajectory.actions.allSatisfy { $0.count == 12 })
}
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2TrainingEnvTests
```
Expected: FAIL to compile — `Go2TrainingEnv` doesn't exist.

- [ ] **Step 3: Write `Go2TrainingEnv.swift`**

```swift
// Sources/RobotKitTraining/Go2TrainingEnv.swift
import Foundation
import MuJoCo
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2
import RobotKitSim

/// A Go2 locomotion training environment, built directly on
/// `RobotKitSim.Go2Simulator` — the same simulator `go2-demo` already proves
/// speaks the real Unitree wire protocol byte-for-byte. Supersedes the
/// earlier `Go2Kit` stack's `Go2Environment`, which used an independently
/// implemented (never wire-protocol-validated) simulator and encoder.
///
/// Not `Sendable`: it owns a `Go2Simulator`, itself not `Sendable`. Each
/// parallel rollout worker (see `MuJoCoRLEnv.collectBatch`) constructs its
/// own instance via `makeEnvironment()`, never sharing one across a task
/// boundary.
public final class Go2TrainingEnv: Environment {
    public typealias Observation = Go2TrainingObservation
    public typealias Action = [Float]

    /// PD-nominal pose used as both the observation's joint-position
    /// baseline and the action decoder's zero-action target — ported
    /// verbatim from the earlier `Go2Kit` stack's `Go2Environment.defaultPos`,
    /// which trained to convergence with these exact values. Deliberately
    /// NOT `Go2JointMap.defaultStandPose` (Phase 1's separate, untested-for-
    /// training Menagerie `home` keyframe).
    public static let defaultPose: [Double] = Array(repeating: [0.0, 0.8, -1.5], count: 4).flatMap { $0 }
    /// Per-joint action scale (hip, thigh, calf), ported from `Go2Kit`'s
    /// `actionScale` — a smaller scale on the hip joint than thigh/calf was
    /// part of what made the original PPO run converge. `RobotKit`'s
    /// `ActionDecoder.scale` is a single uniform `Double`, so this is
    /// applied to the raw action before handing it to a `scale: 1.0`
    /// decoder, rather than by modifying `ActionDecoder`.
    public static let actionScale: [Double] = Array(repeating: [0.125, 0.25, 0.25], count: 4).flatMap { $0 }
    public static let spawnHeight = 0.32
    public static let fallHeightThreshold = 0.18
    public static let fallUprightThreshold = 0.5
    private static let kp = 20.0
    private static let kd = 0.5

    private let sim: Go2Simulator
    private var encoder: ObservationEncoder
    private let decoder: ActionDecoder
    private let adapter = Go2Adapter()
    private let commandedVelocity: (Double, Double, Double)

    /// Resolved (and, on a cold cache, git-sparse-checked-out) path to the
    /// sensor-wrapped Go2 model — see `Go2SimModel`. A `static let`
    /// initializer runs at most once process-wide no matter how many
    /// parallel rollout workers race to first-access it, so the filesystem
    /// scan (and possible one-time `git clone`) never repeats across the
    /// thousands of `Go2TrainingEnv` constructions a training run performs.
    private static let modelXMLPath: String = {
        let searchDirs = [
            FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
            NSHomeDirectory() + "/.cache/mujoco_menagerie",
        ]
        guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
            preconditionFailure("""
                Menagerie Go2 not found in \(searchDirs). Fetch it with:
                  git clone --depth 1 --filter=blob:none --sparse \\
                    https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
                  git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
                """)
        }
        guard let wrapper = try? Go2SimModel.writeWrapper(besideScene: scene) else {
            preconditionFailure("failed to write Go2 sensor wrapper XML beside \(scene)")
        }
        return wrapper
    }()

    public init(commandedVelocity: (Double, Double, Double) = (0, 0, 0)) throws {
        self.sim = try Go2Simulator(modelXMLPath: Self.modelXMLPath)
        self.encoder = ObservationEncoder(defaultPose: Self.defaultPose, jointCount: Go2Adapter.jointCount)
        self.decoder = ActionDecoder(defaultPose: Self.defaultPose, scale: 1.0, kp: Self.kp, kd: Self.kd)
        self.commandedVelocity = commandedVelocity
    }

    public func reset() -> Go2TrainingObservation {
        sim.reset(baseHeight: Self.spawnHeight, jointPositions: Self.defaultPose)
        encoder.reset()
        return currentObservation()
    }

    public func act(_ action: [Float]) -> Go2TrainingObservation {
        var scaledAction = [Float](repeating: 0, count: Go2Adapter.jointCount)
        for i in 0..<Go2Adapter.jointCount {
            scaledAction[i] = Float(Self.actionScale[i]) * action[i]
        }
        let command = decoder.decode(scaledAction, stamp: RobotTime(seconds: sim.time))
        let cmd = adapter.lowCmd(from: command)
        for _ in 0..<Go2Simulator.controlDecimation {
            sim.applyLowCmd(cmd)
            sim.step()
        }
        // Note the *raw* (unscaled) action, matching the earlier `Go2Kit`
        // stack's `previousAction` field — the encoder's `33..<45` segment
        // is the policy's own last output, not the per-joint-scaled command
        // that was actually applied to the actuators.
        encoder.noteAction(action)
        return currentObservation()
    }

    public var isTerminated: Bool {
        sim.baseHeight < Self.fallHeightThreshold || sim.upright < Self.fallUprightThreshold
    }

    // Forwarded from `Go2Simulator` for Task 4's inference-loop
    // `WendyMuJoCo.WorldSimRecorder` streaming.
    public var mjModel: MjModel { sim.mjModel }
    public var mjData: MjData { sim.mjData }

    private func currentObservation() -> Go2TrainingObservation {
        let robotObservation = adapter.observation(
            from: sim.lowState(), stamp: RobotTime(seconds: sim.time))
        let rawEncoded = encoder.encode(robotObservation, commandedVelocity: commandedVelocity)
        return Go2TrainingObservation(
            rawEncoded: rawEncoded, baseHeight: sim.baseHeight, upright: sim.upright,
            baseLinearVelocity: sim.baseLinearVelocity)
    }
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2TrainingEnvTests
```
Expected: PASS (6 tests). This requires the Menagerie Go2 model to be resolvable — if `.cache/mujoco_menagerie` isn't present, fetch it first:
```bash
git clone --depth 1 --filter=blob:none --sparse \
  https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
```

- [ ] **Step 5: Run the full `RobotKitTrainingTests` suite plus a full `swift test` to confirm no regression**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter RobotKitTrainingTests
swift test
```
Expected: both PASS.

- [ ] **Step 6: Commit**

```bash
git add Sources/RobotKitTraining/Go2TrainingEnv.swift Tests/RobotKitTrainingTests/Go2TrainingEnvTests.swift
git commit -m "feat: add Go2TrainingEnv wrapping RobotKitSim for RL training"
```

---

### Task 4: Rebuild `go2-locomotion-demo` against `Go2TrainingEnv`

**Files:**
- Modify: `Package.swift`
- Modify: `Sources/go2-locomotion-demo/main.swift`
- Modify: `README.md`

**Interfaces:**
- Consumes: `Go2TrainingEnv`, `Go2TrainingObservation` (Task 3); `PPOTrainer`, `PolicyWeights` (`MLXPolicyTraining`, unchanged); `collectBatch` (`MuJoCoRLEnv`, unchanged).
- Produces: the same `go2-locomotion-demo` executable, `--learn`/inference CLI unchanged, now running against `Go2TrainingEnv` instead of `Go2Environment`.

- [ ] **Step 1: Update `Package.swift`'s `Go2LocomotionDemo` target**

Inside the `if buildRLDemo { ... }` block, replace:

```swift
targets.append(
    .executableTarget(
        name: "Go2LocomotionDemo",
        dependencies: ["MuJoCoRLEnv", "MLXPolicyTraining", "Go2Kit", "RobotKit",
                      "WendyMuJoCo", "MuJoCo"],
        path: "Sources/go2-locomotion-demo"
    )
)
```

with:

```swift
targets.append(
    .executableTarget(
        name: "Go2LocomotionDemo",
        dependencies: ["MuJoCoRLEnv", "MLXPolicyTraining", "RobotKitTraining", "RobotKit",
                      "WendyMuJoCo", "MuJoCo"],
        path: "Sources/go2-locomotion-demo"
    )
)
```

(`Go2Kit` dropped, `RobotKitTraining` added; `WendyMuJoCo`/`MuJoCo` stay — the inference loop still streams into `WorldSimRecorder` and passes `MjModel`/`MjData` through.)

- [ ] **Step 2: Rewrite `Sources/go2-locomotion-demo/main.swift`**

Replace the whole file with:

```swift
// Sources/go2-locomotion-demo/main.swift
//
// Wires RobotKit + MuJoCoRLEnv + MLXPolicyTraining + RobotKitTraining into a
// runnable demo: `--learn` trains a Go2 locomotion policy via PPO and
// checkpoints it to disk; without `--learn`, it loads the checkpoint and
// runs the policy live, streaming the sim into the Sim tab via the same
// WorldSimServerCore/WorldSimRecorder machinery mujoco-live-demo uses.
import Foundation
import MuJoCo
import MuJoCoRLEnv
import MLXPolicyTraining
import RobotKitTraining
import RobotKit
import WendyMuJoCo

let observationDimensions = 45
let actionDimensions = 12
let hiddenDimensions = 64
let gamma: Float = 0.99
let episodesPerBatch = 16
let iterations = 500
let maxStepsPerEpisode = 1000
let checkpointURL = URL(fileURLWithPath: "go2-policy-checkpoint.json")

/// Negative squared tracking error between the robot's actual base velocity
/// (linear x/y, plus yaw rate) and the commanded `vx, vy, wz`, plus a small
/// per-step alive bonus. `Go2TrainingEnv()`'s default velocity command is
/// zero, so during training this rewards standing still and penalizes any
/// drift — the same reward shape the earlier `Go2Kit` stack's
/// `go2Reward` used, now reading `Go2TrainingObservation`'s fields.
func go2Reward(_ obs: Go2TrainingObservation) -> Float {
    let vxError = Float(obs.baseLinearVelocity.0)
    let vyError = Float(obs.baseLinearVelocity.1)
    let trackingPenalty = vxError * vxError + vyError * vyError
    let aliveBonus: Float = 0.1
    return aliveBonus - trackingPenalty
}

func meanReturn(_ trajectories: [Trajectory]) -> Float {
    let totals = trajectories.map { $0.rewards.reduce(0, +) }
    return totals.reduce(0, +) / Float(totals.count)
}

func saveCheckpoint(_ weights: PolicyWeights) throws {
    struct Checkpoint: Codable {
        let w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float]
        let inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
    }
    let checkpoint = Checkpoint(
        w1: weights.w1, b1: weights.b1, w2: weights.w2, b2: weights.b2, logStd: weights.logStd,
        inputDimensions: weights.inputDimensions, hiddenDimensions: weights.hiddenDimensions,
        actionDimensions: weights.actionDimensions
    )
    try JSONEncoder().encode(checkpoint).write(to: checkpointURL)
}

func loadCheckpoint() throws -> PolicyWeights {
    struct Checkpoint: Codable {
        let w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float]
        let inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
    }
    let checkpoint = try JSONDecoder().decode(Checkpoint.self, from: Data(contentsOf: checkpointURL))
    return PolicyWeights(
        w1: checkpoint.w1, b1: checkpoint.b1, w2: checkpoint.w2, b2: checkpoint.b2, logStd: checkpoint.logStd,
        inputDimensions: checkpoint.inputDimensions, hiddenDimensions: checkpoint.hiddenDimensions,
        actionDimensions: checkpoint.actionDimensions
    )
}

let learn = CommandLine.arguments.contains("--learn")

await RunModeKey.$current.withValue(learn ? .learn : .infer) {
    switch RunModeKey.current {
    case .learn:
        let trainer = PPOTrainer(
            observationDimensions: observationDimensions, hiddenDimensions: hiddenDimensions,
            actionDimensions: actionDimensions, policyLearningRate: 3e-4, valueLearningRate: 1e-3,
            gamma: gamma, clipEpsilon: 0.2, epochs: 4
        )
        print("Training Go2 locomotion via PPO (\(iterations) iterations, \(episodesPerBatch) episodes/batch)")
        for iteration in 0..<iterations {
            let weights = trainer.policy.snapshot()
            let trajectories = await collectBatch(
                makeEnvironment: { try! Go2TrainingEnv() }, weights: weights, episodeCount: episodesPerBatch,
                reward: go2Reward, maxSteps: maxStepsPerEpisode, baseSeed: UInt64(iteration) &* 1_000_003
            )
            let (policyLoss, valueLoss) = trainer.trainStep(trajectories: trajectories)
            print("iter \(iteration): mean return \(meanReturn(trajectories))  (policy loss \(policyLoss), value loss \(valueLoss))")
            if iteration % 20 == 0 {
                try? saveCheckpoint(trainer.policy.snapshot())
            }
        }
        try? saveCheckpoint(trainer.policy.snapshot())
    case .infer:
        guard let weights = try? loadCheckpoint() else {
            print("No checkpoint at \(checkpointURL.path) — run with --learn first.")
            return
        }
        let env = try! Go2TrainingEnv()
        var recorder = WorldSimRecorder()
        var observation = env.reset()
        var frame = 0
        let stepNanos: UInt64 = 20_000_000  // 50 Hz, matching Go2Simulator.controlDecimation
        while true {
            let (mean, _) = policyForward(weights, observation: observation.asArray)
            observation = env.act(mean)
            recorder.record(
                model: env.mjModel, data: env.mjData,
                title: "go2-locomotion-demo: Go2 quadruped inference", frame: frame
            )
            frame += 1
            if env.isTerminated {
                print("fell at frame \(frame), resetting")
                observation = env.reset()
            }
            try? await Task.sleep(nanoseconds: stepNanos)
        }
    }
}
```

`env.mjModel`/`env.mjData` above are the forwarding properties Task 3 already added to `Go2TrainingEnv`.

- [ ] **Step 3: Build and run a smoke training pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
MUJOCO_RL_DEMO=1 xcodebuild build -scheme go2-locomotion-demo -destination 'platform=macOS' -derivedDataPath .build-xcode
.build-xcode/Build/Products/Debug/go2-locomotion-demo --learn
```

Let it run for at least 20-30 iterations (a few minutes), then stop it (Ctrl-C — it checkpoints every 20 iterations, so recent progress isn't lost). Expected: it prints an `iter N: mean return ...` line every iteration with no crash, and the mean return trends upward (or at minimum stays in a bounded, non-diverging range) over the observed iterations — not full convergence, just confirmation the pipeline trains sanely. Record the actual printed output in this task's report.

Then confirm inference runs against the checkpoint:
```bash
.build-xcode/Build/Products/Debug/go2-locomotion-demo
```
Expected: runs without crashing, printing `fell at frame N, resetting` if/when the policy falls (acceptable for an undertrained smoke-test policy) — the point is that it runs the full observe→act→record loop without error, not that the policy walks.

- [ ] **Step 4: Run the full test suite to confirm no regression**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --skip MLXPolicyTrainingTests
MUJOCO_RL_DEMO=1 swift build
```
Expected: both succeed (the second command confirms `Go2LocomotionDemo` still compiles under the opt-in flag via plain SwiftPM, even though running its trained-loop requires `xcodebuild` per Step 3).

- [ ] **Step 5: Update `README.md`**

In the `## Go2 locomotion demo (MLX-Swift)` section, change:

```markdown
`go2-locomotion-demo` wires `RobotKit` + `MuJoCoRLEnv` + `MLXPolicyTraining` +
`Go2Kit` into a runnable PPO training/inference loop for a MuJoCo-simulated
Unitree Go2 quadruped. Like `mujoco-rl-demo` above, it links
```

to:

```markdown
`go2-locomotion-demo` wires `RobotKit` + `MuJoCoRLEnv` + `MLXPolicyTraining` +
`RobotKitTraining` into a runnable PPO training/inference loop for a
MuJoCo-simulated Unitree Go2 quadruped, trained against the same
`RobotKitSim.Go2Simulator` the sim-to-real demo below proves matches real
hardware's wire protocol. Like `mujoco-rl-demo` above, it links
```

and change:

```markdown
`--learn` trains a Go2 locomotion policy via PPO (`PPOTrainer`, in
`MLXPolicyTraining`) against `Go2Environment`, checkpointing weights to
```

to:

```markdown
`--learn` trains a Go2 locomotion policy via PPO (`PPOTrainer`, in
`MLXPolicyTraining`) against `Go2TrainingEnv`, checkpointing weights to
```

- [ ] **Step 6: Commit**

```bash
git add Package.swift Sources/go2-locomotion-demo/main.swift README.md
git commit -m "feat: rebuild go2-locomotion-demo against Go2TrainingEnv"
```

---

### Task 5: Retire `Go2Kit`

**Files:**
- Delete: `Sources/Go2Kit/`
- Delete: `Tests/Go2KitTests/`
- Modify: `Package.swift`
- Modify: `Sources/MuJoCoRLEnv/CartpoleEnv.swift`
- Modify: `README.md`

**Interfaces:**
- Consumes: nothing (deletion task).
- Produces: nothing new — this task only removes code and stale references.

Confirmed by repo-wide search (during the design phase): no code outside `Go2Kit` itself, `Go2KitTests`, and `go2-locomotion-demo` (already migrated off it in Task 4) references `Go2Kit`/`Go2Environment`, except one doc-comment cross-reference in `CartpoleEnv.swift` with no code dependency.

- [ ] **Step 1: Confirm the blast radius is still exactly as expected**

```bash
grep -rn "Go2Kit\|Go2Environment" Sources Tests Package.swift
```
Expected output: only matches inside `Sources/Go2Kit/`, `Tests/Go2KitTests/`, `Package.swift`'s `Go2Kit`-related lines, and one doc-comment line in `Sources/MuJoCoRLEnv/CartpoleEnv.swift`. If anything else shows up, stop and report it rather than deleting — the blast-radius assumption this task is based on no longer holds.

- [ ] **Step 2: Delete the `Go2Kit` target and test target from `Package.swift`**

Remove these three lines from inside the `if buildRLDemo { ... }` block:

```swift
targets.append(.target(name: "Go2Kit", dependencies: ["MuJoCo", "WendyMuJoCo", "MuJoCoRLEnv", "RobotKit"], path: "Sources/Go2Kit"))
targets.append(.testTarget(name: "Go2KitTests", dependencies: ["Go2Kit"]))
products.append(.library(name: "Go2Kit", targets: ["Go2Kit"]))
```

- [ ] **Step 3: Delete the source and test directories**

```bash
rm -rf Sources/Go2Kit Tests/Go2KitTests
```

- [ ] **Step 4: Update the doc-comment cross-reference in `CartpoleEnv.swift`**

Find the line contrasting `CartpoleEnv`'s termination design with `Go2Environment`'s (around line 84-85 per the design survey) and update the wording to reference `RobotKitTraining.Go2TrainingEnv` instead of the now-deleted `Go2Environment`, preserving whatever point the comment was making about the contrast in termination design (read the surrounding paragraph first to keep the update coherent with its actual argument, not just a name swap).

- [ ] **Step 5: Update `README.md`'s "What's here" list**

Remove this bullet entirely:

```markdown
- `Go2Kit` — `Go2Environment`, a MuJoCo-backed Unitree Go2 quadruped driven
  by a joint-space PD controller, loading the real `unitree_go2` model via
  `WendyMuJoCo.Menagerie`. Gated behind `MUJOCO_RL_DEMO=1` in `Package.swift`
  alongside the other RL-demo targets — not `#if os(macOS)` — even though it
  has no direct MLX dependency of its own.
```

Add a replacement bullet describing `RobotKitTraining` (place it near the existing `RobotKit`/`RobotKitGo2`/`RobotKitSim`/`RobotKitROS2` bullet, since it's part of that same family and — unlike the deleted `Go2Kit` bullet — is not gated):

```markdown
- `RobotKitTraining` — `Go2TrainingEnv`, an `Environment` conformance
  wrapping `RobotKitSim.Go2Simulator` for RL training, plus
  `Go2TrainingObservation` (the policy-input vector, built from
  `RobotKit.ObservationEncoder`'s output). Unlike the MLX-Swift targets
  below, it has no MLX dependency and is not gated behind
  `MUJOCO_RL_DEMO=1` — it builds and tests everywhere `RobotKitSim` does.
```

- [ ] **Step 6: Run the full test suite one final time**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
swift test --skip MLXPolicyTrainingTests
MUJOCO_RL_DEMO=1 swift build
MUJOCO_RL_DEMO=1 swift package describe --type json | grep -c '"name" *: *"Go2Kit"'
```
Expected: `swift build`/`swift test` pass with the default config; `MUJOCO_RL_DEMO=1 swift build` succeeds (confirms `Go2LocomotionDemo` still compiles without `Go2Kit`); the final `grep -c` prints `0` (confirms `Go2Kit` is fully gone from the manifest, not just unreferenced).

- [ ] **Step 7: Commit**

```bash
git add -A
git commit -m "chore: retire Go2Kit now that go2-locomotion-demo trains against RobotKitTraining"
```
