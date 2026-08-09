# Go2 walk-policy port: design

## Goal

Get the Go2 walking forward — in this repo's MuJoCo sim first, then on the
physical robot — by porting a pre-trained locomotion policy instead of
waiting on this repo's own from-scratch PPO training (`go2-locomotion-demo`,
`go2-walk-demo`), which has not yet converged to a working gait.

## Source policy

[`Teddy-Liao/walk-these-ways-go2`](https://github.com/Teddy-Liao/walk-these-ways-go2)
(`test_branch`), a Go2 retrain of
[`Improbable-AI/walk-these-ways`](https://github.com/Improbable-AI/walk-these-ways).
MIT-licensed (upstream `legged_gym`/`rsl_rl`-derived files carry permissive
attribution-only sub-licenses — no legal blocker). Checkpoint:
`runs/gait-conditioned-agility/pretrain-go2/train/142238.667503/checkpoints/{body_latest.jit,adaptation_module_latest.jit}`.

Rejected alternatives (do not re-litigate): `unitree_rl_gym` (no Go2
checkpoint, training code only), MuJoCo Playground (no Go2 environment
at all), `diasAiMaster/unitree-go2-velocity-flat` (a simpler single-MLP
alternative that was available but not chosen, in favor of this policy's
real-world sim-to-real pedigree).

### Verified architecture (from the actual checkpoint's `parameters.pkl` and source, not assumptions)

- **Observation history**: 30 timesteps × 70-dim single-step observation,
  flattened to 2100. Single-step observation order: `projected_gravity`(3),
  `commands * commands_scale`(15), `(dof_pos - default_dof_pos) *
  obs_scales.dof_pos`(12), `dof_vel * obs_scales.dof_vel`(12), `actions`(12,
  the action just applied), `last_actions`(12, the one before that),
  `clock_inputs`(4, `sin(2π · foot_indices[i])` for FL/FR/RL/RR).
- **Adaptation MLP**: `Linear(2100, 256) → ELU → Linear(256, 128) → ELU →
  Linear(128, 2)`. Output is a 2-dim latent (friction + restitution
  estimates — not a general-purpose code; this run only set
  `priv_observe_friction`/`priv_observe_restitution`).
- **Actor MLP**: `Linear(2102, 512) → ELU → Linear(512, 256) → ELU →
  Linear(256, 128) → ELU → Linear(128, 12)`, linear output (no squashing).
  Input is the **full flattened 2100-dim history concatenated with the
  2-dim latent** — not just the current-frame observation.
- **Command vector** (15-dim, scaled before concatenation into the
  observation):

  | idx | meaning | scale |
  |---|---|---|
  | 0 | x (forward) velocity cmd | 2.0 |
  | 1 | y (lateral) velocity cmd | 2.0 |
  | 2 | yaw velocity cmd | 0.25 |
  | 3 | body height cmd | 2.0 |
  | 4 | gait frequency | 1.0 |
  | 5 | phase θ (bound-related) | 1.0 |
  | 6 | offset θ (trot-related) | 1.0 |
  | 7 | bound θ (pace-related) | 1.0 |
  | 8 | duration / duty-cycle | 1.0 |
  | 9 | footswing height | 0.15 |
  | 10 | body pitch | 0.3 |
  | 11 | body roll | 0.3 |
  | 12 | stance width | 1.0 |
  | 13 | stance length | 1.0 |
  | 14 | aux reward coefficient (training-only artifact) | 1.0 |

- **Action postprocessing**: raw actor output clipped to ±10.0, then
  `actions * action_scale` (`action_scale = 0.25`), with indices 0/3/6/9
  (the four hip joints, in FL/FR/RL/RR-hip/thigh/calf order) additionally
  scaled by `hip_scale_reduction = 0.5`, then `+ default_dof_pos`.
  Go2-specific `default_dof_pos` (FL_hip, FL_thigh, FL_calf, FR_hip,
  FR_thigh, FR_calf, RL_hip, RL_thigh, RL_calf, RR_hip, RR_thigh, RR_calf
  order): `[0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0,
  -1.5]` — note this is **not** uniform across legs (RL/RR thighs are 1.0,
  not 0.8), a genuine Go2-specific tweak over the original Go1 defaults.
- **Joint order**: FL, FR, RL, RR × hip/thigh/calf — confirmed against
  both the checkpoint's own URDF and the deploy code's hardcoded
  `joint_names` list. This **matches this repo's own
  `Go2JointMap.mujocoOrder` exactly** — no new remap logic needed for sim.
  The real-firmware remap (`Go2JointMap.mujocoToUnitree`) is applied only
  at the hardware boundary, same as the source repo does at its own LCM
  boundary.
- **Default eval command** (`scripts/play.py`): the shipped default gait is
  **"pronking"** (`[0,0,0]` phase/offset/bound), which does not translate
  to forward walking — this port uses **"trotting"** (`[0.5, 0, 0]`)
  instead, at `x_vel_cmd = 1.5`, matching the repo's own eval magnitude.
- **Known fidelity gap**: this checkpoint was trained with
  `control_type = "actuator_net"` (a learned motor-dynamics model), and the
  source repo only ships a **Go1** actuator net — there is no Go2 one. This
  port uses simple PD control instead (`kp=22, kd=0.5`, this checkpoint's
  own config values), which is a reasonable approximation but is **not**
  bit-identical to what the policy saw during training. If the ported
  policy's sim behavior is worse than the source repo's own demo videos,
  this mismatch is the first thing to suspect — not a porting bug.

## Architecture

### 1. Weight extraction & verification (one-time, Python)

A Python script (new local venv, `pip install torch`) that:
1. Loads both `.jit` files via `torch.jit.load`.
2. Walks each module's `state_dict()` and dumps every tensor to a portable
   fixture: a JSON manifest (tensor names → shape) alongside raw float32
   binary blobs, checked into the repo (e.g.
   `Tests/RobotKitTrainingTests/Fixtures/go2-walk-policy/`).
3. Runs a handful of fixed/random inputs through the **real PyTorch model**
   and saves input/output pairs as a reference fixture.

No ONNX conversion hop — the architecture is already confirmed to be plain
`Linear`/ELU stacks, so a direct `state_dict` read has one fewer place to
introduce a translation bug than an extra jit→ONNX→MLX round trip.

### 2. Sim-side Swift components

New code, likely under `Sources/RobotKitTraining/` (network + observation
logic) and a new `Sources/go2-walk-policy/` executable (sim entry point):

- **`Go2WalkPolicyWeights`**: loads the extracted fixture into `MLXArray`s.
- **`Go2WalkPolicyNetwork`**: builds the adaptation + actor `MLXNN.Linear`
  stacks from those weights and exposes a single `act(history:) -> [Float]`
  (12 joint targets) call.
- **`ObservationHistoryBuffer`**: a 30-slot ring buffer of the 70-dim
  single-step observation, flattened to 2100 for the adaptation module.
- **`Go2GaitCommand`**: the hardcoded 15-dim trotting command described
  above (not exposed as CLI flags for this first version — YAGNI until a
  real need for tunability shows up).
- **Action postprocessing**: clip/scale/offset exactly as specified above.
- **Automated sim test**: runs the policy against `RobotKitSim`/MuJoCo and
  asserts net forward base displacement ≥ 1m within a bounded step budget,
  without falling (base height and roll/pitch stay within thresholds) —
  mirroring `go2-walk-demo`'s existing episode-diagnostics style. This is
  the sim acceptance test, not just a smoke test.

### 3. Real-hardware components

Extends the existing `go2-hardware-bringup` safety pattern rather than
reinventing it:

- Reuses `SoftStartRamp` (ramping to the policy's own `default_dof_pos`,
  not `go2-hardware-bringup`'s existing stand pose), `JointLimitClamp`, and
  `Watchdog` (staleness cutoff) unchanged.
- Runs **co-located on the robot's own companion computer** (`woof.local`),
  same as `go2-hardware-bringup` — not relayed through `go2-network-bridge`
  (which is state-only and WiFi-only by design; extending it for `LowCmd`
  was explicitly deferred in its own spec).
- A new fall/instability detector (base orientation threshold from
  `LowState`'s IMU, via the projected-gravity vector the observation already
  computes: trigger when the base's tilt from vertical exceeds 45°, i.e.
  `-projectedGravity.z < cos(45°)` — a conservative default well short of
  vertical, and intentionally simpler than tracking roll/pitch separately)
  that, on trigger, **stops publishing commands entirely** rather than
  sending an explicit final command — same "no final command sent" e-stop
  philosophy as the existing bring-up tool. This means the robot holds
  whatever it was last commanded to (a walking/mid-stride target, not
  necessarily a stand pose) until the robot's own firmware command-timeout
  takes over, rather than actively commanding a zero-torque state.
- **Hard, non-negotiable requirement**: the executable refuses to publish
  any `LowCmd` unless launched with an explicit confirmation flag (e.g.
  `--confirm-real-motion`), and the actual first real run against the
  physical robot only happens with the user's live, explicit go-ahead in
  the moment. This is a new capability class (autonomous walking commands,
  not a fixed stand pose) and is squarely inside this session's standing
  rule that first-time robot-commanding capability requires explicit human
  confirmation before use — approving this design does **not** constitute
  that confirmation.

## Testing

- **Unit — weight/forward-pass parity**: load the extracted fixture into
  `Go2WalkPolicyNetwork`, run the same fixed/random inputs used to generate
  the PyTorch reference fixture, assert near-equality within float
  tolerance. This is what actually proves the port is correct, not merely
  "doesn't crash" — the single most important test in this plan.
- **Unit — supporting logic**: `ObservationHistoryBuffer` ring-buffer
  behavior (oldest-frame eviction, flattening order), command-vector
  scaling, action clip/scale/offset — all pure functions, straightforward
  to test in isolation.
- **Sim integration**: the automated ~1m forward-walk pass/fail described
  above, runnable headless in CI (matching this repo's existing MuJoCo
  CI setup).
- **Real hardware**: manual, supervised, checklist-driven acceptance test
  (new doc, modeled on the existing
  `docs/go2-hardware-bringup-checklist.md`), explicitly gated on the user's
  presence and live go-ahead — not something any automated process (this
  agent included) triggers on its own.

## Non-goals

- Bidirectional command relay over `go2-network-bridge` — the real-hardware
  path here runs directly on `woof.local`, sidestepping that question
  entirely.
- Matching the actuator-network motor model exactly — plain PD control is
  accepted as an approximation, with the fidelity gap documented above
  rather than hidden.
- Exposing gait parameters (frequency, phase, stance dimensions) as
  runtime-tunable CLI flags — hardcoded trotting-forward is sufficient for
  this spec's "walk forward" goal; revisit only if a real need for
  different gaits emerges.
- Reconciling or merging the separate, still-open `go2-walk-demo` (this
  repo's own from-scratch training) branch — that is unrelated, ongoing
  work tracked separately.
