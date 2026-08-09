# go2-walk-demo: a Go2 that actually walks

## Context

`go2-locomotion-demo --learn` trains, but it does not produce walking. A full
500-iteration run (16 episodes/batch, 1000-step episodes) climbed mean return
from -40.2 to +3.5 and then flattened. The learning curve is real; the
destination is wrong.

The reward at `Sources/go2-locomotion-demo/main.swift:37` is

    0.1 - (vx - 0.3)^2 - vy^2 - wz^2

per 50 Hz control step, over episodes capped at 1000 steps. That fixes the
achievable range:

| behaviour                | per step        | episode return |
| ------------------------ | --------------- | -------------- |
| perfect 0.3 m/s walk     | +0.100          | 100            |
| stand perfectly still    | 0.1 - 0.09 = +0.010 | 10         |
| the trained policy       | +0.0035         | 3.5            |

So +3.5 is not 3.5 out of 4 — it is 3.5 out of 100, and it is *below* the
do-nothing baseline of 10. Backing the velocity out of the per-step average:
a loss of 0.0965/step means a velocity error of about 0.31, i.e. `vx ~ 0`
plus small lateral drift and yaw. The policy learned to stand still without
falling, for the full episode. That matches what the Sim tab shows.

Four causes compound, all visible in the code:

1. **The reward funds no intermediate step toward a gait.** It scores base
   velocity only. Raising `vx` requires a coordinated gait, and the first
   attempts at one are *worse* — weight shifts, near-falls, lost alive bonus.
   Nothing pays for lifting a foot, so the policy never buys the first step.

2. **Exploration collapses.** `Sources/MLXPolicyTraining/GaussianPolicy.swift:26`
   initialises `logStd` to zero, so std = 1.0 — very wide against per-joint
   action scales of 0.125-0.25 rad. It is a free parameter with no entropy
   bonus and no floor, so the clipped surrogate shrinks it monotonically. The
   policy becomes near-deterministic around "stand" and can no longer sample
   its way into a gait.

3. **Advantages are not normalised.** `PPOTrainer.swift:81` feeds
   `returns - values` straight into the ratio. The effective step size then
   drifts with the reward scale, which moved by an order of magnitude across
   the run.

4. **No GAE.** Stated outright at `PPOTrainer.swift:21`. Monte-Carlo returns
   at gamma = 0.99 over 1000-step episodes are very high variance.

None of this is a defect in `PPOTrainer` on its own terms — it is explicitly a
minimal teaching implementation, and it is sufficient for the cartpole task it
was written for. It is simply under-equipped for legged locomotion.

## Goal

A new demo that learns a Go2 trot on flat ground: a policy that tracks a
commanded base velocity with visible foot clearance, trained overnight on this
machine, watchable in the Sim tab while it trains.

## Non-goals

- **The LiteReality room import.** Walking in a scanned real room is the
  eventual target, but it is independent work (`.glb` -> OBJ -> MJCF, plus a
  collision representation for a non-convex room mesh) and it is worthless
  until the robot can walk at all. It gets its own spec.
- **Updating `Go2PolicyController` and `go2-policy-demo` to the new
  observation contract.** They validate 45/12 at
  `Sources/go2-policy-demo/main.swift:49`. They keep working unchanged against
  the existing `go2-policy-checkpoint.json`; the new checkpoint simply is not
  loadable by them until a follow-up does that migration.
- Rewriting or deleting `Go2TrainingEnv` or `go2-locomotion-demo`. Both stay
  exactly as they are.

## Success criteria

Stated up front so the next run is interpretable without reverse-engineering
the reward algebra:

- Mean episode length >= 900 of 1000 steps (it survives rather than falls).
- Mean `|vx - cmd_x| <= 0.1` m/s across the sampled command distribution.
- Visible foot clearance — feet leave the ground in a repeating gait.

"Mean return went up" is explicitly not a success criterion.

## Architecture

Nothing existing is deleted or repurposed.

New, in `RobotKitTraining` — chosen because it is a library target with a real
test target, whereas this repo's demo executables have none:

- `Go2WalkEnv.swift` — the environment.
- `Go2WalkObservation.swift` — the 47-value policy input.
- `Go2WalkReward.swift` — reward terms as a pure function, one term per
  function, each unit-testable in isolation.

New executable: `Sources/go2-walk-demo/` producing `go2-walk-demo`, gated
behind `MUJOCO_RL_DEMO=1` alongside the other MLX-dependent targets in
`Package.swift`. It writes `go2-walk-checkpoint.json` — a distinct filename, so
the existing checkpoint survives.

Modified:

- `Go2Simulator` — promote the existing `footContactForces()` at
  `Sources/RobotKitSim/Go2Simulator.swift:246` from `private` to a
  `public var footContactForces: [Double]`, in canonical leg order. It
  currently reaches callers only through `lowState().footForce`, which clamps
  to `Int16` and so loses sub-newton resolution. `Go2WalkEnv` derives boolean
  contact by thresholding at 1.0 N. No behaviour change to existing callers.
- `MuJoCoRLEnv/Rollout.swift` — `Trajectory` gains a terminal flag and a final
  observation. GAE must distinguish a fall (bootstrap 0) from hitting
  `maxSteps` (bootstrap `V(s_T)`); without the distinction, timeouts are
  mislabelled as failures and the value function learns that surviving is bad.
  `collectEpisode` currently collapses both into one `break` at
  `Rollout.swift:67`.
- `MLXPolicyTraining/PPOTrainer` — upgraded in place rather than forked into a
  second trainer. Two PPO implementations in one repository would drift apart.
  This does change `mujoco-rl-demo ppo`'s behaviour; GAE and advantage
  normalisation help cartpole as well, and that call site is updated
  explicitly rather than left to inherit the change silently.

Torques need no new plumbing: `lastTorques` is already surfaced per joint as
`motorState[c].tauEst` (`Go2Simulator.swift:225`).

## Environment

### Observation — 47 values

The existing 45-value layout, plus a two-value gait clock:

| segment                | size | note                        |
| ---------------------- | ---- | --------------------------- |
| base angular velocity  | 3    | x0.25, from the gyro sensor |
| projected gravity      | 3    |                             |
| commanded velocity     | 3    | now randomised per episode  |
| joint position delta   | 12   | against `defaultPose`       |
| joint velocity         | 12   | x0.05                       |
| previous action        | 12   | raw, unscaled               |
| gait clock             | 2    | `sin(2*pi*f*t)`, `cos(2*pi*f*t)`, f = 2 Hz |

The clock is the load-bearing addition. It gives the policy a periodic signal
to phase a gait against, so "lift this foot now" becomes a learnable function
of the observation instead of something the policy must invent unaided.
Clock-conditioned setups learn to trot; clock-free ones frequently converge to
standing, which is exactly the observed failure.

Base linear velocity stays *out* of the observation and is used only in the
reward. A real Go2 cannot measure it, and the existing 45-value encoder
already respects that split. Preserving it keeps the policy transferable.

### Commands

Resampled once per episode:

- `vx` in [-0.5, 1.0]
- `vy` in [-0.5, 0.5]
- `wz` in [-1.0, 1.0]

with approximately 10% of episodes forced to all-zero so standing still
remains in the repertoire. Training across a distribution rather than one
fixed target is also what makes the resulting policy steerable, which is what
the room demo will need later.

### Termination

Thresholds unchanged from `Go2TrainingEnv.isTerminated`
(`baseHeight < 0.18`, `upright < 0.5`). Episodes still cap at 1000 steps —
20 s at the 50 Hz control rate set by `Go2Simulator.controlDecimation` — but a
timeout is now flagged distinctly from a fall.

## Reward

A pure function of `(observation, footContacts, torques, previousAction)`:

| term                      | form                                   | weight  |
| ------------------------- | -------------------------------------- | ------- |
| linear velocity tracking  | `exp(-norm(v_xy - cmd_xy)^2 / 0.25)`   | +1.0    |
| yaw rate tracking         | `exp(-(wz - cmd_wz)^2 / 0.25)`         | +0.5    |
| foot air time             | `sum_feet (t_air - 0.5)` at touchdown  | +1.0    |
| vertical velocity         | `-(vz^2)`                              | -2.0    |
| roll/pitch rate           | `-norm(w_xy)^2`                        | -0.05   |
| orientation               | `-norm(g_proj_xy)^2`                   | -0.2    |
| torque                    | `-norm(tau)^2`                         | -2e-4   |
| action rate               | `-norm(a_t - a_{t-1})^2`               | -0.01   |

**Foot air time is the term that buys stepping.** It pays for a foot being
airborne longer than 0.5 s per swing — precisely the intermediate cost the
current reward refuses to fund. It is gated on `norm(cmd_xy) > 0.1` m/s, so
zero-command episodes are not punished for standing. Contact is thresholded at
1.0 N of summed normal force per foot; air time accumulates while a foot is
below that threshold and is paid, once, on the step where it rises above it.

**Exponential tracking changes the geometry.** Maximum per-step reward goes
from +0.1 to about +1.5, and error is scored on a smooth bounded curve rather
than an unbounded quadratic penalty. Standing still under a walk command
scores roughly 0.3 instead of being nearly indistinguishable from walking.

There is no explicit fall penalty. Per-step reward is positive, so terminating
early already forfeits it.

## Trainer

1. Advantage normalisation, per batch, zero mean and unit variance.
2. GAE with lambda = 0.95, using per-step value estimates, the terminal flag,
   and each trajectory's final observation for the timeout bootstrap.
3. Entropy bonus, beta ~ 0.005, and a log-std floor at `ln(0.1)`. Initial
   `logStd` drops from 0 (std = 1.0) to `ln(0.5)`. Together these stop the
   collapse that froze the previous run.
4. Minibatching — shuffled, ~4096-sample minibatches, ~5 epochs, replacing the
   current full-batch by 4 epochs.
5. Gradient-norm clipping at 1.0.
6. 2x256 tanh MLP for both policy and value networks, up from a single
   45 -> 64 -> 12 hidden layer.

## Throughput: share the compiled model

`collectBatch` calls `makeEnvironment()` once per episode
(`Rollout.swift:76`), and `Go2TrainingEnv.init` calls
`Go2Simulator(modelXMLPath:)` -> `MjModel.load(xmlPath:)`
(`Go2TrainingEnv.swift:83`). That is a full MJCF parse and compile of the
Menagerie Go2, meshes included, **once per episode** — roughly 8,000 model
compiles across the 500-iteration run described in Context.

The repository already solved this for cartpole. From the README: *"compiling
it per episode (which writes and re-parses a temp MJCF file) cost more than
the physics it was setting up"* — so `mujoco-rl-demo` shares one compiled
`MjModel` process-wide and gives each worker its own `MjData`.
`Go2TrainingEnv` never received the same treatment.

This spec applies it: one shared compiled `MjModel`, per-worker `MjData`. The
hazard is the same one cartpole documents — `MjModel`'s lazy introspection
caches are mutable, and `Go2Simulator.init` performs joint and actuator
lookups through them — so the caches must be pre-warmed on a single thread
before the model is published, and read-only afterwards. The speedup is to be
measured before and after, not asserted.

## The executable

Strict argument parsing: unknown flags exit non-zero with usage. This is a
direct consequence of a real incident during design — `--train` is not a
recognised flag, `main.swift:51` only tests for `--learn`, and an intended
training run silently became an inference run against a stale checkpoint.

    go2-walk-demo --learn [--iterations N] [--checkpoint PATH] [--watch-every N]
    go2-walk-demo [--checkpoint PATH] [--command vx,vy,wz]

Defaults: `--iterations 3000`, `--watch-every 10`, `--checkpoint
go2-walk-checkpoint.json`, `--command 0.5,0,0`. Batch size is 64
episodes/iteration, up from the current 16 — with the shared-model fix above,
rollout collection is physics-bound rather than compile-bound, so a larger
batch buys lower-variance gradients at close to proportional cost.

Per-iteration console output reports **mean return, mean episode length, and
mean achieved vx against commanded vx**. Return alone is what made the +3.5
result uninterpretable. Episode length separates "fell at step 300" from
"stood for 1000"; achieved-versus-commanded velocity is the number that
actually answers whether it is walking.

Checkpoints are written to `go2-walk-checkpoint.json` periodically, on exit,
and on best-so-far mean return.

## Watching it

The WorldSim path already in place: a recorded demo episode every
`--watch-every` iterations during training, continuous recording during
inference, served by a separately running `wendy-worldsim-server`. The HUD
carries iteration, mean return, and commanded versus achieved velocity. The
slot remains overridable through `WENDY_WORLDSIM_SLOT`, so a training run and
an inference run can be watched side by side.

## Testing

The reward and observation are pure functions and test directly in
`RobotKitTrainingTests`:

- Air time accumulates while a foot is airborne and pays only at touchdown.
- Tracking reward peaks at zero error and decays monotonically.
- Action-rate penalises change and is zero for a constant action.
- The 47-value vector places each segment at the expected offsets, and the
  clock is periodic with the expected frequency.
- Commands sample within their declared ranges, and the zero-command fraction
  is present.
- A fall and a timeout produce different terminal flags.

The highest-value test is **GAE against a hand-computed toy trajectory** in
`MuJoCoRLEnvTests`, including the terminal-versus-timeout bootstrap
difference. GAE is easy to get subtly wrong, and a wrong implementation
mistrains silently for eight hours. Advantage normalisation and the log-std
floor get their own small tests.

Additions to `MLXPolicyTrainingTests` still require `xcodebuild` rather than
`swift test`, consistent with the existing arrangement documented in the
README.

## Risks and fallback

- **PPO may still not produce a gait.** Reward-shaped, clock-conditioned PPO
  on a quadruped is well-trodden rather than speculative, but it is tuning-
  sensitive. Mitigation: the success criteria above make failure legible
  within a single run, and the agreed fallback is reference-gait imitation —
  generate an analytic trot, reward tracking it, fade the imitation term out —
  rather than an open-ended tuning spiral.
- **Sharing one `MjModel` across rollout workers** is a genuine concurrency
  hazard because of the mutable lazy caches. Mitigation: pre-warm on one
  thread as cartpole does; if it proves unsafe, fall back to per-worker
  compilation and accept the cost.
- **Changing `Trajectory` and `PPOTrainer` touches the cartpole demo.**
  Mitigation: update `mujoco-rl-demo`'s call site in the same change and
  verify cartpole still trains, rather than discovering the regression later.
