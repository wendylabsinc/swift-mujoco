# Actor decomposition: from one binary to a hot-reloadable goal mapper

## Target

Two containers where there is one today:

```
planner ──goal──►  goal mapper  ──command vector──►  RL container  ──LowCmd──► robot
                   (hot-reloadable,                  (long-lived,
                    pure function)                    stateful, sole publisher)
```

The **RL container** owns the walk policy, the phase sequencing, every
safety layer, and — critically — is the *only* thing that ever publishes
`LowCmd`. It is not hot-reloaded.

The **goal mapper** turns a high-level goal plus world state into a
command vector in the robot's local frame. It holds no state across ticks
and may be redeployed at any moment, including mid-walk.

## Why this shape

**The single-publisher property is structural, not procedural.** Because
the hot-reloadable component never publishes to the motor topics, no
redeploy — however slow, however overlapped — can produce two controllers
driving the same motors. That hazard was hit twice on real hardware on
2026-08-11 and cost an hour of misdiagnosis. A lease or a token would
mitigate it; this eliminates it.

**Statefulness is quarantined behind the boundary.** The walk policy
carries 30 steps of observation history (2100 floats, the input to its
adaptation module) and a gait clock keyed to elapsed time. Restarting that
mid-walk resets both, which is a physical discontinuity, not a cold-start
latency blip. Putting it in the container that is never reloaded means
that problem simply does not arise.

## Invariants

Every phase below preserves these. A change that cannot preserve one is a
change to this document first.

1. **Only the RL container publishes `LowCmd`.** The goal mapper emits
   command vectors and nothing else.
2. **The goal mapper is a pure function of (world state, goal).** No
   integrators, no internal phase machine, no memory between calls.
   Anything needing continuity lives in the world state, where it outlives
   the container.
3. **A stale or absent command eases the commanded velocity to zero via
   `Go2WalkPolicyStopRamp`**, leaving the robot standing and waiting — not
   holding its last command, and not ceasing to publish. Measured 0 falls
   in 17 budgets versus 35% for the abrupt alternative.
4. **Every existing safety layer stays in the RL container**: the
   confirmation gate, posture check, motion-control release and reclaim
   watch, joint limit clamp, `LowState` watchdog, fall detector, and the
   no-final-command e-stop.
5. **No motion behaviour changes** as a consequence of restructuring.
   Stand-up poses and durations, ramp, gain blends, deceleration and
   lie-down keep their current values.

## Acceptance test for the whole programme

**Kill and restart the goal mapper mid-episode and measure the
discontinuity.** In sim first, then on hardware. The `Trace` makes this
measurable: a restart should produce no step change in commanded velocity
beyond what the stop ramp itself introduces, and no discontinuity in joint
targets.

If that test cannot be made to pass, the mapper is not actually pure and
the architecture is not delivering what it claims.

---

## Phase 0 — one control path (in flight)

Unify the sim and real control loops behind one shared core with two thin
wrappers. Already dispatched; the RL container cannot exist while the
control loop is implemented twice.

**Done when:** the phase sequencing exists once, the robot binary's
dependency closure is still MuJoCo-free, and the 490-test suite passes.

## Phase 1 — the command vector becomes an input

Today `Go2WalkPolicyGaitCommand.raw` is a static constant and `--speed`
overrides exactly one element of it.

- Introduce a `Go2WalkPolicyCommand` value type carrying at minimum
  forward, lateral and yaw velocity, with the current constant as its
  default. Everything else in the 15-dim vector stays fixed for now —
  those are trained gait parameters, not a control surface.
- Thread it through `Go2WalkPolicyObservationBuilder` as data rather than
  a global.
- **Record it per tick in `Trace`.** A reviewer flagged on 2026-08-11 that
  a walk-phase-speed metric had to reconstruct the phase boundary from an
  axis value and a hard-coded control period because nothing in the trace
  says what was asked of the policy. Recording it also makes **velocity
  tracking error** measurable for the first time — the quantity we most
  need, given the real robot appears to cover roughly twice the ground sim
  predicts.

**Entirely in-process. No containers. Testable by the existing harness** —
the `speed-sweep` scenario already sweeps commanded velocity and only
needs to start reading the recorded value instead of inferring it.

**Done when:** a sweep reports commanded-versus-actual velocity per
episode, and `--speed` is a thin caller of the new type rather than a
special case.

## Phase 2 — command source and the staleness failsafe

Introduce the boundary the two containers will eventually straddle, while
both sides still live in one process.

- A `CommandSource` abstraction yielding the latest command **with a
  timestamp**. The RL container polls it; it does not block on it. The
  control loop runs at 50 Hz; a mapper runs at 5–20 Hz. This is a
  latest-value channel, never lockstep.
- Two conformers: a constant source (today's behaviour, so nothing
  regresses) and an in-memory source a test can drive.
- Implement invariant 3: when the newest command is older than a declared
  staleness bound, ease commanded velocity to zero through the existing
  stop ramp and hold a stationary stand. Resume when a fresh command
  arrives.

**Tests, all in sim:** a command that goes stale mid-episode produces a
deceleration to standing rather than continued travel or a freeze; a
command that resumes after staleness resumes walking; the robot does not
fall in either transition.

**Done when:** the staleness contract is enforced and measured, and the
control core no longer reads any global command constant.

## Phase 3 — two containers, deliberately dumb mapper

First split. The mapper starts as a **constant emitter** — "walk forward
at 0.5 m/s for N seconds" — because the point of this phase is to prove
the plumbing, the failsafe and the redeploy story, not to be clever.

- RL container: control core, DDS `LowCmd` publisher, command subscriber.
- Goal mapper container: emits command vectors, publishes nothing else.
- Multi-service `wendy.json`. The platform already supports this —
  `border-collie-demo` on `woof.local` runs two services today.
- Command transport: a DDS topic with a timestamp, matching how `LowState`
  and `LowCmd` already move.

**The phase's real deliverable is the acceptance test:** `wendy run
--watch` the mapper while the robot is walking, and confirm it decelerates
to a stand, waits, and resumes — with the RL container untouched
throughout.

**Done when:** a mapper redeploy during a live walk is a non-event, and
`MotionControlWatch` never fires as a result of one.

## Phase 4 — the mapper becomes a function of world state

Requires a world state to be a function *of*, which is where the
observation and persistence subsystems enter. That is its own programme
and gets its own design document; the relevant contract from here is:

- observations are **timestamped and atomically published**
- consumers distinguish **absent** from **stale** from **current**, the
  same three-way distinction the `LowState` watchdog already makes at
  250 ms

Only once that exists can the mapper be given a goal and a world state and
be expected to produce anything meaningful. Until then, Phase 3's constant
emitter is the honest placeholder.

---

## On enforcing purity

Swift cannot prove a function is pure. The enforcement here is layered and
deliberately cheap:

- the mapper type has **no `var` storage** — a `struct` of `let`s, or a
  free function
- a **determinism test**: the same inputs produce identical outputs, on a
  fresh instance and a reused one
- the **restart test** above, which is the only one that actually proves
  the property in the deployed system

The first two are hygiene. The third is the evidence.

## Sequencing note

Phases 1 and 2 retire almost all the risk while remaining a single process
and fully sim-testable. Nothing about the container split is load-bearing
until Phase 3, and by then the failsafe it depends on has already been
measured. Each phase gets its own implementation plan when it starts,
following this repo's established spec → plan → subagent-execution
pattern.
