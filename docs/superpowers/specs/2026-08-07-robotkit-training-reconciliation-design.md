# RobotKit training reconciliation: retiring Go2Kit in favor of RobotKitSim

## Context

Two overlapping Go2 RL stacks now exist in this repo:

- **`Go2Kit`/`MLXPolicyTraining`/`go2-locomotion-demo`** (built first): a sim-only
  training pipeline. `Go2Environment` conforms to `RobotKit`'s
  `Environment<Observation, Action>` protocol, producing `Go2Observation` (a
  45-value encoded vector plus reward-relevant fields) and consuming a raw
  torque/PD command. `MLXPolicyTraining` holds `PPOTrainer`/`ReinforceTrainer`,
  already proven to train a Go2 locomotion policy to convergence.
- **`RobotKit`/`RobotKitGo2`/`RobotKitSim`/`RobotKitROS2`/`go2-demo`** (built
  second, per `2026-08-06-sim2real-robotkit-design.md`, Phase 1 now merged): a
  hardware-complete sim-to-real framework. `Go2Simulator` speaks the real
  `unitree_go` wire protocol (genuine CRC, generated vendor messages), proven
  byte-identical whether driven in-process or over real DDS. It has no
  training capability by design — reward and termination are training-only
  concerns Phase 1 deliberately excludes from the canonical types.

A policy trained against `Go2Kit`'s simulator would run through a different
observation encoder than the one `go2-demo`/loopback/real hardware use — the
exact class of silent divergence the sim-to-real framework exists to prevent.
The two encoders already agree on content and order (survey confirmed: same
45-value layout, same physical quantities, same order), but `Go2Observation`
applies scale factors `ObservationEncoder` doesn't, and each computes
projected gravity independently rather than sharing code.

The original design spec's own Phase 2 already calls for training to be built
against `RobotKitSim`, reusing `ReinforceTrainer`/`PPOTrainer` promoted into a
library target — which already happened, as `MLXPolicyTraining`. This document
covers building the minimum environment wrapper needed to point that existing
trainer machinery at `RobotKitSim` instead of `Go2Kit`, and retiring `Go2Kit`
once it works.

## Goal

One canonical Go2 simulator. Training runs through the same `Go2Simulator` /
`Go2Adapter` / `RobotKit.ObservationEncoder` path that `go2-demo` already
proves matches real hardware's wire protocol — no second, independently
-maintained encoder to keep in sync.

## Architecture

A new unconditional target, `RobotKitTraining`, depending on `RobotKit`,
`RobotKitGo2`, `RobotKitSim`, and `MuJoCoRLEnv` (for the `ObservationEncoding`
protocol). It has no MLX dependency — unlike `Go2Kit`, which was gated behind
`MUJOCO_RL_DEMO=1` purely for co-location convenience despite not touching MLX
either — so `RobotKitTraining` builds and tests on Linux CI, same as
`RobotKitSim`.

```
Trainers (MLXPolicyTraining, unchanged — already environment-agnostic,
          operates only on Trajectory)
        │
        ▼
Rollout.collectEpisode/collectBatch<E: Environment>
        │
        ▼
Go2TrainingEnv (NEW, in RobotKitTraining)
  - reward/termination/reset, ported from Go2Environment
  - reuses Go2Simulator's PD control + Go2Adapter's leg-order/CRC handling
    as-is — zero new physics or wire-protocol code
        │
        ▼
RobotKitSim.Go2Simulator (the same simulator go2-demo drives)
```

Only the eventual demo executable (`go2-locomotion-demo`, rebuilt against
`Go2TrainingEnv`) depends on `MLXPolicyTraining` and stays behind
`MUJOCO_RL_DEMO=1`, matching the existing gating rationale (MLX is Metal-only
via SwiftPM; `xcodebuild` is required to run its tests).

## Components

### `Go2TrainingObservation`

```swift
public struct Go2TrainingObservation: ObservationEncoding, Sendable {
    public var raw: RobotObservation
    public var commandedVelocity: (Double, Double, Double)
    public var previousAction: [Float]

    // Reward-relevant only — excluded from `asArray`, matching
    // Go2Observation's existing split between policy input and reward state.
    public var baseHeight: Double
    public var isUpright: Bool
    public var baseLinearVelocity: (Double, Double, Double)

    public var asArray: [Float] { get }
}
```

`asArray` calls `RobotKit.ObservationEncoder.encode(raw, commandedVelocity:)`
for the 45-value vector (RobotKit's existing, reviewed, shipped code — not
touched by this work) and applies `Go2Observation`'s proven scale factors
(×0.25 angular velocity, ×0.05 joint velocity) on top, at this training-only
boundary. `RobotKit.ObservationEncoder` itself does not change.

The scaled vector is held internally as `[45 of Float]` (`InlineArray<45,
Float>`), following this repo's existing `Mat3` convention exactly: fixed-size
inline storage, converted to `[Float]` via an `.array`-style escape hatch for
`asArray`'s protocol conformance. `InlineArray` does not conform to
`Collection`/`Sequence`/`Equatable` (confirmed against `Mat3`'s own comments
and SE-0453), so this is internal storage only — `asArray`'s return type and
`Environment.Action` stay plain `[Float]`, matching what
`Rollout.swift`'s generic functions already require
(`E.Action == [Float]`, `E.Observation: ObservationEncoding`). No change to
`ObservationEncoding`, `Environment`, `Rollout.swift`, `PolicyWeights`,
`CartpoleEnv`, or `MLXPolicyTraining`'s generic constraints — those already
work exactly as needed and are out of scope here.

### `Go2TrainingEnv`

```swift
public final class Go2TrainingEnv: Environment {
    public typealias Observation = Go2TrainingObservation
    public typealias Action = [Float]

    public init(modelXMLPath: String, commandedVelocity: (Double, Double, Double) = (0, 0, 0)) throws
    public func reset() -> Go2TrainingObservation
    public func act(_ action: [Float]) -> Go2TrainingObservation
    public var isTerminated: Bool { get }
}
```

Not `Sendable` (owns a `Go2Simulator`, itself not `Sendable` — matches
`Go2Simulator`'s own documented single-task-ownership rule).

`act(_:)` decodes the action via `RobotKit.ActionDecoder` (unchanged, existing
Phase 1 code) into a `RobotCommand`, converts to `LowCmd` via `Go2Adapter`
(unchanged), applies it, and steps physics `Go2Simulator.controlDecimation`
times (matching `go2-demo`'s control rate) before reading back through
`Go2Adapter.observation(from:stamp:)` and assembling the next
`Go2TrainingObservation`. It does not use `RobotRuntime`/`Controller` — those
exist to run a fixed controller inside a transport loop, and here the RL
trainer itself plays the controller's role via `Rollout`'s `collectEpisode`.

`isTerminated` and the reward-relevant fields (`baseHeight`, `isUpright`,
`baseLinearVelocity`) port `Go2Environment`'s existing threshold logic
directly, reading the same `mjData` quantities through a small set of new
accessor methods on `Go2Simulator` (mirroring its existing
`appliedTorquesForTesting()`/`setJointPositionForTesting(...)` test-hook
pattern) — this is the one piece of genuinely new physics-reading code, since
`RobotObservation`/`Go2Simulator.lowState()` deliberately don't carry
base-height/orientation-uprightness/linear-velocity (Phase 1 excluded
reward-relevant state from the canonical types by design).

Reward itself is not baked into `Go2TrainingEnv` — `Rollout.collectEpisode`/
`collectBatch` already take reward as an external closure
(`reward: (E.Observation) -> Float`), so the ported `Go2Environment` reward
formula becomes a plain closure passed at the call site, operating on
`Go2TrainingObservation`'s reward-relevant fields.

## Data flow

One RL step: `Go2TrainingEnv.act(action)` → `ActionDecoder.decode` →
`Go2Adapter.lowCmd(from:)` (CRC stamped) → `Go2Simulator.applyLowCmd` →
`Go2Simulator.step()` × `controlDecimation` → `Go2Simulator.lowState()` →
`Go2Adapter.observation(from:stamp:)` → `RobotKit.ObservationEncoder.encode`
(inside `Go2TrainingObservation.asArray`) + scale factors → `[Float]` handed
to the policy. Every step in this chain except the reward/termination read and
the scale-factor application is exactly the code path `go2-demo` already
proves matches real hardware.

## Error handling

`Go2TrainingEnv.init` propagates `Go2Simulator`'s existing `throws` (model
load failure). Within a training run, `Go2Simulator.applyLowCmd`'s existing
CRC-validation `preconditionFailure` (added during Phase 1's final review)
applies unchanged — a policy producing an action that somehow decodes into an
invalid `LowCmd` fails loudly rather than corrupting training silently, same
as it does for `go2-demo`.

## Testing

- `Go2TrainingEnvTests` (new, in `RobotKitTrainingTests`): `Environment`
  conformance sanity (reset returns a valid observation, `asArray.count ==
  45`), termination fires when the ported threshold conditions are met (base
  too low / not upright, driven via `Go2Simulator`'s existing test-hook
  pattern), and one `Rollout.collectEpisode` smoke test — confirms a full
  episode runs to completion or termination without crashing and produces a
  `Trajectory` with the expected shapes. Not a training-convergence test;
  that's Phase 2 R&D, not architecture verification.
- Existing `RobotKitSimTests`/`RobotKitGo2Tests` are untouched — `Go2Simulator`
  and `Go2Adapter` themselves don't change (only gain a few new
  reward-relevant read accessors, additive).
- `MLXPolicyTrainingTests` (existing, macOS/`xcodebuild`-only) is unaffected —
  it already tests the trainers independent of any environment.

## Migration and retirement

1. Build `RobotKitTraining`/`Go2TrainingEnv` (new code only; nothing existing
   changes except `Go2Simulator` gaining additive reward-relevant accessors).
2. Rebuild `go2-locomotion-demo`'s CLI/checkpoint/inference wiring against
   `Go2TrainingEnv` in place of `Go2Environment`/`Go2VectorEnvironment`,
   confirm a short PPO smoke run behaves sanely (return trends up over a
   handful of iterations — not full convergence).
3. Delete `Sources/Go2Kit/`, `Tests/Go2KitTests/`, and their `Package.swift`
   entries (target, test target, product, and the `Go2LocomotionDemo`
   dependency on `Go2Kit`). Confirmed blast radius (via repo-wide grep): no
   code outside `Go2Kit` itself, `Go2KitTests`, and `go2-locomotion-demo`
   references `Go2Kit`/`Go2Environment` — one doc-comment cross-reference in
   `CartpoleEnv.swift` needs its wording updated but has no code dependency.
4. Update `README.md`'s `Go2Kit` bullet and RL-sample section accordingly.

## Out of scope

- Actually achieving a trained, walking Go2 policy — that's Phase 2 R&D on top
  of this reconciliation, not part of it.
- Retrofitting `InlineArray` onto `Go2JointMap`'s existing 12-element arrays,
  `ObservationEncoding.asArray`, or `Environment.Action` — the latter two
  aren't achievable given `InlineArray`'s lack of `Collection` conformance in
  this Swift version, and the former is already-shipped, reviewed Phase 1
  code not touched by this work.
- `CartpoleEnv`/`MuJoCoRLEnv`'s existing generic training infrastructure —
  unchanged, already environment-agnostic, reused as-is.
- Phase 3 (hardware safety gating, e-stop, bring-up checklist) — untouched by
  this reconciliation.
