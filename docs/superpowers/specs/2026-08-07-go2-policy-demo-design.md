# go2-policy-demo: running a trained policy through the sim-to-real wire path

## Context

`go2-demo` (`Sources/go2-demo/main.swift`) proves `RobotRuntime`/`ObservationEncoder`/
`ActionDecoder`/`ROS2Transport` behave identically in-process and over real DDS —
but only for `StandController`, a trivial fixed policy. `go2-locomotion-demo`
trains a real PPO policy, but only ever runs it in-process against
`Go2TrainingEnv` (`Sources/RobotKitTraining/Go2TrainingEnv.swift`); it never
touches `RobotRuntime` or a transport at all. No demo proves a *trained*
policy survives the same DDS wire path `StandController` already does — the
actual Phase 2 deliverable from the original sim-to-real design spec
("a locomotion policy trained in sim and running in loopback").

This is a narrower fidelity problem than it looks: `go2-demo`'s
`ObservationEncoder`/`ActionDecoder` are currently configured for Phase 1's
stand pose (`Go2JointMap.defaultStandPose`, uniform action scale), while a
policy trained via `Go2TrainingEnv` expects `Go2TrainingEnv.defaultPose`
(`[0, 0.8, -1.5]` per leg), a *per-joint* action scale, and two extra
observation scale factors (`Go2TrainingObservation` applies ×0.25 to angular
velocity and ×0.05 to joint velocity on top of `ObservationEncoder`'s raw
output). Feeding a trained policy through `go2-demo`'s existing config
wouldn't crash — it would silently behave nothing like what was trained.

## Goal

A new demo that loads a checkpoint trained by `go2-locomotion-demo` and runs
it through the exact same `RobotRuntime`/transport path `go2-demo` already
proves matches real hardware — in both `sim` and `loopback` modes — with the
training-time observation/action scaling applied correctly, not silently
dropped.

## Architecture

A new unconditional executable, `go2-policy-demo` (no `MUJOCO_RL_DEMO=1`
gate — `MuJoCoRLEnv.policyForward` is pure array arithmetic with zero MLX
dependency, so this stays as lightweight to build as `go2-demo`). It forks
`go2-demo`'s `--mode sim|loopback` scaffolding (mode dispatch, the
`LatestCommand` actor for loopback) rather than parameterizing `go2-demo`
itself — the two demos' correctness-critical config (pose, scale) is
genuinely different, and a single parameterized `makeRuntime()` serving both
configs is exactly the kind of shared code path that makes it easy to wire
the wrong config to the wrong controller later. The CLI scaffolding itself
(argument parsing, mode dispatch, DDS setup) is boilerplate with no
correctness stakes, so duplicating it is an acceptable, deliberate
trade-off; the actual numbers that must match between training and
inference (below) are not duplicated.

```
PolicyCheckpoint (NEW, in MuJoCoRLEnv)
        │ load
        ▼
Go2PolicyController: Controller (NEW, in go2-policy-demo)
  - act(observation): Go2PolicyScaling.scaleObservation(observation)
                       → policyForward(weights, scaled) → mean
                       → per-joint actionScale multiply → return
        │
        ▼
RobotRuntime<Go2PolicyController>          (existing, unchanged)
  encoder: ObservationEncoder(defaultPose: Go2TrainingEnv.defaultPose, ...)
  decoder: ActionDecoder(defaultPose: Go2TrainingEnv.defaultPose, scale: 1.0, ...)
        │
        ▼
Go2Adapter / Go2Simulator / ROS2Transport  (existing, unchanged — same
                                             path go2-demo already proves)
```

## Components

### `PolicyCheckpoint` (new, in `Sources/MuJoCoRLEnv/PolicyWeights.swift` or a
sibling file in that target)

`go2-locomotion-demo` currently declares a private `Checkpoint: Codable`
struct plus `saveCheckpoint`/`loadCheckpoint` functions inline in its own
`main.swift`. Extracting these into `MuJoCoRLEnv` (alongside `PolicyWeights`
itself — this is generic "persist policy weights to JSON," not Go2-specific)
gives both demos one canonical format instead of two copies that must be
kept identical by convention:

```swift
public struct PolicyCheckpoint: Codable {
    public let w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float]
    public let inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
}
public func saveCheckpoint(_ weights: PolicyWeights, to url: URL) throws
public func loadCheckpoint(from url: URL) throws -> PolicyWeights
```

`go2-locomotion-demo` is updated to call these instead of its own private
copies (behavior-preserving refactor — same JSON shape, same file).

### `Go2PolicyScaling` (new, in `Sources/RobotKitTraining/`)

The observation- and action-scaling constants currently live only inside
`Go2TrainingObservation`'s private init. Extracting the observation-scaling
step into a standalone, tested function — and reusing `Go2TrainingEnv`'s
existing public `defaultPose`/`actionScale` constants for the action side —
gives training and inference one source of truth for the exact numbers that
must match:

```swift
public enum Go2PolicyScaling {
    /// Applies the same scale factors Go2TrainingObservation applies before
    /// a policy ever sees an observation: ×0.25 on angular velocity
    /// (indices 0..<3), ×0.05 on joint velocity (indices 21..<33), unscaled
    /// elsewhere.
    public static func scaleObservation(_ raw: [Float]) -> [Float]
}
```

`Go2TrainingObservation`'s init is refactored to call
`Go2PolicyScaling.scaleObservation(rawEncoded)` instead of its own inline
switch — behavior-preserving; the existing `Go2TrainingObservationTests`
boundary-index assertions must still pass unchanged against the refactored
path.

### `Go2PolicyController: Controller` (new, in `Sources/go2-policy-demo/`)

```swift
struct Go2PolicyController: Controller {
    let weights: PolicyWeights

    mutating func act(observation: [Float]) -> [Float] {
        let scaled = Go2PolicyScaling.scaleObservation(observation)
        let (mean, _) = policyForward(weights, observation: scaled)
        return (0..<mean.count).map { Float(Go2TrainingEnv.actionScale[$0]) * mean[$0] }
    }
    mutating func reset() {}
}
```

Inference only — `policyForward`'s returned `mean` is used directly, no
Gaussian sampling (`sampleGaussian`), matching how `go2-locomotion-demo`'s
own existing inference loop already works.

### `go2-policy-demo/main.swift`

Forked from `go2-demo/main.swift`: same `--mode sim|loopback --steps N`
dispatch and `LatestCommand` actor, plus a required `--checkpoint <path>`
argument. `makeRuntime()` builds `RobotRuntime<Go2PolicyController>` with
`ObservationEncoder`/`ActionDecoder` configured from `Go2TrainingEnv.defaultPose`
(not `Go2JointMap.defaultStandPose`) and `ActionDecoder(scale: 1.0, kp: 20, kd: 0.5)`
(the controller already applied the per-joint scale, matching the "do not
modify `ActionDecoder`, pre-multiply the action instead" pattern established
by `Go2TrainingEnv` itself).

## Data flow

One control tick, `sim` mode: `sim.lowState()` → `Go2Adapter.observation` →
`RobotRuntime.tick` → `encoder.encode` (raw `ObservationEncoder` output) →
`Go2PolicyController.act` (scales the observation, runs `policyForward`,
scales the action) → `ActionDecoder.decode(scale: 1.0)` → `Go2Adapter.lowCmd`
→ `Go2Simulator.applyLowCmd`. `loopback` mode is identical except the
observation/command cross a real DDS round trip in between — exactly
`go2-demo`'s existing proof, now exercised with a real trained policy instead
of `StandController`.

## Error handling

A missing or malformed `--checkpoint` file fails loudly (`fatalError`/`exit`
with a clear message naming the path and the underlying decode error),
matching `go2-demo`'s existing "Menagerie model not found" pattern — no
silent fallback to `StandController` or a zeroed policy. `--checkpoint` has
no default; omitting it is a usage error.

## Testing

- `Go2PolicyScalingTests` (new): the same boundary-index assertions
  (indices 0,1,2 / 21..32 / everything else) `Go2TrainingObservationTests`
  already has, now against the standalone function directly.
- `Go2TrainingObservationTests` (existing): unchanged assertions must still
  pass after the refactor to call `Go2PolicyScaling.scaleObservation` —
  proves the extraction is behavior-preserving.
- `Go2PolicyControllerTests` (new): fixed `PolicyWeights` → deterministic
  12-value action (`Controller` conformance sanity, no MuJoCo needed).
- `PolicyCheckpointTests` (new, in `MuJoCoRLEnvTests`): save → load round
  trip preserves all fields exactly.
- No new MuJoCo-integration test for `go2-policy-demo` itself — its actual
  sim/loopback behavior is verified by manually running it against a real
  checkpoint, the same way `go2-demo` and `go2-locomotion-demo` were each
  verified when built.

## Out of scope

- Actually training a policy worth demonstrating — this uses whatever
  checkpoint already exists from `go2-locomotion-demo`'s smoke run, or a
  fresh one; the demo doesn't care about training quality, only that it runs
  the trained policy through the correct pipeline.
- Any change to `go2-demo`, `Go2Simulator`, `Go2Adapter`, `RobotRuntime`,
  `ObservationEncoder`, or `ActionDecoder` — this plan only adds new code and
  refactors one existing private implementation detail
  (`Go2TrainingObservation`'s init) behind an unchanged public interface.
- Phase 3 (hardware safety gating, e-stop, physical bring-up) — this demo
  still only runs in `sim`/`loopback`, never against real hardware.
