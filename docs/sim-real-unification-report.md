# Sim/real unification of the walk-policy control loop

The walk policy's control sequence existed twice — a bespoke loop in
`Go2WalkPolicySimRunner`, and a second bespoke loop in
`go2-walk-policy-real/main.swift`. Both implemented the same phase
sequencing (stand-up → soft-start ramp → policy → decelerate → lie-down),
the same fall detection and the same joint clamping, written separately.
They had already drifted, and a defect fixed in one was not fixed in the
other.

There is now one implementation. Both executables are wrappers that build an
I/O source and get out of the way.

## What was extracted, and where it lives

| Piece | New home |
| --- | --- |
| The whole phase state machine — stand-up, soft-start ramp, policy inference, deceleration, lie-down, every transition, gain blending at handoffs, fall detection, joint clamping, measured-pose validation | `Sources/Go2WalkPolicy/Go2WalkPolicyControlLoop.swift` |
| The I/O boundary (`Go2WalkPolicyControlIO`), abort/outcome vocabulary, and the control loop that pumps them (`Go2WalkPolicyControlDriver`) | `Sources/Go2WalkPolicy/Go2WalkPolicyControlIO.swift` |
| Sim I/O source: `Go2Simulator` in, `LowCmd` out, `Trace` recorded | `Sources/Go2WalkPolicySim/Go2WalkPolicySimIO.swift` |
| Hardware I/O source: DDS `LowState` in, DDS `LowCmd` out, watchdog / Ctrl-C / reclaim / publish-failure reported as aborts | `Sources/go2-walk-policy-real/Go2WalkPolicyRealIO.swift` |
| Sim wrapper: reset, plumb, reduce the episode to scalars + `Trace` | `Sources/Go2WalkPolicySim/Go2WalkPolicySimRunner.swift` (≈150 lines, no control logic) |
| Hardware wrapper: flags, confirmation gate, posture gate, motion-control release, reclaim watch, operator reporting | `Sources/go2-walk-policy-real/main.swift` |

`Go2WalkPolicy` was chosen as the shared target because both drivers already
depended on it and it is already MuJoCo-free — no new target, and no new
dependency edge for the robot binary. It can reach `RobotKit` (canonical
types) and `RobotKitGo2` (`Go2StandUpSequence`, `Go2LieDownSequence`,
`SoftStartRamp`, `JointLimitClamp`), which is everything the loop needs.

### The shape

```
Go2WalkPolicyControlDriver.run(io:loop:)
    ├── io.nextObservation() -> .observation(RobotObservation, now:) | .abort(reason)
    ├── loop.tick(observation:now:) -> .command(...) | .stop(reason)
    ├── io.send(command)            -> .delivered | .dropped | .abort(reason)
    │      └── on .delivered: loop.noteCommandDelivered(command, at:)
    └── io.waitForNextTick()
```

The loop owns no I/O and knows nothing about MuJoCo, DDS, Ctrl-C or
watchdogs. The I/O sources own no control logic — no phases, no gains, no
transitions. Aborts that only exist on hardware are *inputs* to the driver,
reported by the I/O source, not `#if`s or mode flags threaded through the
state machine.

### The only configured difference between the two

`Go2WalkPolicyPreamble`:

- **Hardware** — `.standUpThenSoftStart(rampDuration: 3.0)`.
- **Sim** — `.none`. A simulator is reset directly into the policy's own
  default pose, so it has nothing to stand up from and nothing to ramp into.
  This is not new behaviour; it is the sim runner's existing behaviour, now
  stated as configuration rather than as a different loop.

Everything else — phase sequencing, transitions, gain blending, fall
detection, clamping, and what happens on each abort — is one code path.

## Where each safety property now lives

| Property | Location | Notes |
| --- | --- | --- |
| `--confirm-real-motion` / `CONFIRM_REAL_MOTION` | `go2-walk-policy-real/main.swift`, before any transport is opened | Unchanged. Still requires a human supplying it live; still refuses to start otherwise. |
| `Go2WeightBearingCheck` posture gate | `go2-walk-policy-real/main.swift`, before `releaseMode()` | Unchanged. Hardware-only by nature — it gates an RPC that does not exist in sim. |
| `JointLimitClamp` on every commanded position | `Go2WalkPolicyControlLoop` — `command(positions:kp:kd:now:)` and the policy branch | Now structurally unavoidable: a `Go2WalkPolicyControlCommand` can only be constructed by the loop, and every construction site clamps. Covered by `everyCommandedPositionIsClamped`. |
| Measured-pose plausibility check | `Go2WalkPolicyControlLoop.interpolationOrigin(from:refusedIn:)` | Applies at both interpolation origins (stand-up, soft-start ramp). **Order fixed** — see "Defects found" below. |
| Clamping a measured pose before using it as an interpolation origin | Same function, after validation | Unchanged in effect: origins are still clamped. |
| `LowState` watchdog (250ms) | `Go2WalkPolicyRealIO.nextObservation()` → `.abort(.stateStale)` | Same `Watchdog`, same 0.25s. Now also armed during the stand-up phase, which it previously was not (the stand-up ran in a separate loop that never checked it). Strengthening. |
| `Go2WalkPolicyFallDetector` | `Go2WalkPolicyControlLoop.tick`, first thing after computing projected gravity | Armed in every phase except `standingUp`, which matches both previous implementations exactly. Covered by `fallDetectionStopsTheLoopUnderPolicyControl` and `fallDetectionIsNotArmedDuringTheStandUp`. |
| `MotionControlWatch` (1Hz poll, abort not contest) | Polling task in `main.swift`; the decision reaches the loop as `Go2WalkPolicyRealIO` → `.abort(.motionControlReclaimed)` | Still concurrent with the control loop, never inline — a `checkMode()` round trip can take seconds. |
| No-final-command e-stop | `Go2WalkPolicyControlDriver.run` | Now structural rather than a convention repeated at each `break`: every `.stop` and every `.abort` returns from the driver *without* calling `io.send`. Nothing further is published — not a zero-torque command, not a safe pose. Covered by `theDriverStopsSendingTheInstantTheLoopSaysStop`, which asserts `io.sent.isEmpty`. |

The fall detector deliberately stays disarmed during the stand-up. A robot
that starts folded on an incline can legitimately read past 45 degrees, and
arming it there would refuse to stand up a robot both previous
implementations would have stood up — a new failure mode, not a safety gain.

## Defects the unification exposed

Two places where the two implementations disagreed. In both, the shared loop
adopts the correct behaviour.

1. **The measured-pose check was vacuous on hardware.** `main.swift` ran
   `JointLimitClamp.clamp` *first* and validated the clamped result. A
   clamped pose is inside the limits by construction, so the check could
   never fire: an all-zero `LowState` — the exact garbage read it exists to
   catch — was silently pulled into range and accepted as a stand-up origin.
   (A NaN did not get through, but only because `clamp` traps on one.) The
   shared loop validates the raw reading, then clamps, which is the order
   `JointLimitClamp`'s own documentation prescribes. Covered by
   `anAllZeroMeasuredPoseIsRefusedAsAStandUpOrigin`.

2. **The lie-down started from an unpublished pose on hardware.**
   `main.swift` handed `Go2LieDownSequence` the *unclamped* policy targets as
   its interpolation origin while publishing the clamped ones. The fold's
   whole no-step-input property depends on starting from the command the
   robot actually received, which is what the sim runner already did. The
   shared loop uses the clamped targets. Covered by
   `theLieDownHandoverIsNotAStepInput`.

## Behaviour changes (deliberate, and their bounds)

No stand-up phase duration, target pose, gain, ramp duration, deceleration
duration, settle duration or lie-down duration changed. `Go2StandUpSequence`,
`Go2LieDownSequence`, `SoftStartRamp`, `Go2WalkPolicyStopRamp`,
`JointLimitClamp` and `Go2WalkPolicyAction` are untouched.

One timing convention was unified. The two implementations started their
phase clocks differently:

- The hardware loop gated the stand-up and ramp clocks on the first
  *successful publish* (because `ROS2Transport.publish` creates its DDS
  writer lazily and best-effort QoS drops anything written before a
  subscriber matches), but started the deceleration and lie-down clocks at
  the tick that triggered the handover — so their first tick already read
  one control period elapsed.
- The sim runner started every clock at the *next* step, so the first tick of
  each phase read zero elapsed.

The shared loop uses one rule everywhere: **a phase's clock starts at its
first delivered command**, so every phase's first tick reads zero elapsed.
That reproduces the sim runner exactly (which is why the existing sim tests
pass unchanged) and generalises the hardware's publish gating to all phases.
On hardware it shifts the deceleration and fold handovers one 20ms tick
later. Nothing else moves.

Also strengthened, as noted above: the `LowState` watchdog is now armed
during the stand-up phase.

## What is still duplicated, and why

- **The pre-flight sequence** (`--confirm-real-motion`, the posture gate, the
  `motion_switcher` check/release/verify, the reclaim polling task) lives only
  in `go2-walk-policy-real`. It is not duplicated — it has no sim
  counterpart, because there is no service to release and no motors to
  contest. It is composed *around* the loop, as pre-flight and as an abort
  input, never branched into it.
- **The two I/O conformers** are separate by design; that is the entire
  abstraction boundary.
- **Argument parsing and operator reporting** are wrapper-local. The wrapper
  prints from `Go2WalkPolicyControlEvent`s the loop emits, so the loop
  decides *when* something happens and the wrapper decides *how to say it*.
- **`Go2StandUpSimRunner`** (`Sources/Go2WalkPolicySim/`) still drives
  `Go2StandUpSequence` directly. It is a narrow proof that the stand-up
  trajectory is not badly wrong in MuJoCo, not a walk-policy episode, and it
  predates and is independent of this loop. Folding it in would mean giving
  the shared loop a "stand up and then stop" mode that no real driver wants.

## Trace recording

`Go2WalkPolicySimResult.trace` and its contract are intact, and the contract
is now enforced in one place (`Go2WalkPolicySimIO`) rather than at three
return sites:

- Every tick is a coherent whole-robot snapshot taken **before** the command
  is applied — `send` captures `basePosition` before `applyLowCmd` and before
  the decimation loop, and reuses the `LowState` that `nextObservation` read.
- One terminal tick is appended at each exit — `finish()` is called once,
  after the driver returns, whichever way it returned.
- `ticks.count == maxSteps + 1` — one tick per executed step plus the
  terminal one.
- Both endpoints agree bit-exactly with the runner's scalar fields: the
  runner reads `endX`/`finalBaseHeight` immediately after `finish()`, with
  nothing in between.

`Go2WalkScenario` still runs one seeded episode under given `Conditions` and
returns a `Trace`. Its signature is now `async` (see below).

### The stretch goal (recording a hardware `Trace`) — not done, and why

`Trace` lives in `SimHarness`, and constraint 1 forbids `SimHarness` in the
robot binary's closure. Recording a hardware `Trace` therefore requires
moving `Trace` (and `Conditions`, which it embeds) into a MuJoCo-free target
both binaries can reach, which is a `SimHarness` API change with its own
blast radius across `Metric`, `Report` and `SweepRunner`. That is a
worthwhile next step and the refactor sets it up — `Go2WalkPolicyRealIO`
already sees every observation and every command at exactly the points a tick
would be recorded, so it is a self-contained addition — but it is a separate
change, not a rider on this one.

## `SimScenario.run` became `async`

The shared loop's I/O boundary has to be asynchronous: the hardware half
publishes over DDS (`await transport.publish`). A synchronous boundary would
have forced the sim side to reimplement the loop, which is the thing this
change exists to stop. So `Go2WalkPolicySimRunner.runEpisode`,
`SimScenario.run` and `SweepRunner.run` are now `async`. `SweepRunner` is
still sequential, for the same reason as before (MuJoCo state is not safe to
share across concurrent episodes).

## Dependency-graph evidence for constraint 1

From `swift package describe --type json`, transitively closing
`target_dependencies` from the `Go2WalkPolicyReal` target:

```
Go2WalkPolicyReal closure: ['Go2WalkPolicy', 'Go2WalkPolicyReal', 'RobotKit',
                            'RobotKitGo2', 'RobotKitROS2']
```

Edge by edge, with external product dependencies included:

```
Go2WalkPolicyReal | targets: [Go2WalkPolicy, RobotKit, RobotKitGo2, RobotKitROS2] | products: []
Go2WalkPolicy     | targets: [RobotKit, RobotKitGo2]                              | products: []
RobotKit          | targets: []                                                   | products: [SwiftROS2]
RobotKitGo2       | targets: [RobotKit, RobotKitROS2]                             | products: [SwiftROS2]
RobotKitROS2      | targets: [RobotKit]                                           | products: [SwiftROS2]
```

No `MuJoCo`, `CMuJoCo`, `Go2WalkPolicySim`, `RobotKitSim`, `SimHarness` or
MLX target appears anywhere in the closure, and `SwiftROS2` is the only
external product. This is identical to the closure before the change: the
shared code was placed in a target the robot binary already depended on, so
`Package.swift` gained no product-affecting edge. The only `Package.swift`
change is to the `Go2WalkPolicyTests` *test* target, which now also depends
on `RobotKit`/`RobotKitGo2` so the new tests can build `RobotObservation`s
and assert against `Go2StandUpSequence.kp` / `JointLimitClamp.limits`
directly rather than against copied constants.

## Tests

`export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig` before any of these.

- `swift build --product go2-walk-policy-real` — succeeds.
- `swift build --product go2-hardware-bringup` — succeeds.
- `swift test` — **501 tests, 0 failures.**

The pre-change baseline, measured on the parent commit in this same
worktree, is **485 tests, 0 failures**; 501 = 485 + the 16 new tests. (The
brief's figure of 490 does not reproduce in the default configuration; the
opt-in `MUJOCO_RL_DEMO=1` build adds `MLXPolicyTrainingTests`, which is the
likely difference. Nothing was removed — every pre-existing test still runs
and passes.)

All existing sim assertions pass unchanged, including the ones this refactor
had to not disturb: the ≥1m forward walk
(`portedPolicyWalksForwardAtLeastOneMeterWithoutFalling`), the fold ending
below 0.20m base height
(`walkBudgetEndsWithTheRobotFoldedOnTheGroundAndNotFallen`), and all five
trace-contract tests.

### New tests — `Tests/Go2WalkPolicyTests/Go2WalkPolicyControlLoopTests.swift` (16)

The state machine was previously untestable: half of it lived in an
executable target with no test target, and half lived behind MuJoCo. It is
now driven directly, with no simulator and no robot, against a tiny
deterministic stand-in network.

Phase sequencing:
- `hardwarePreambleRunsStandUpThenRampThenPolicy` — 4.0s stand-up at kp 60 /
  kd 5, then 3.0s ramp with kp falling 60 → 22 and kd held at 5, then the
  policy at kp 22 / kd 0.5.
- `softStartRampEndsAtThePolicysDefaultPose`
- `noPreambleStartsUnderPolicyControlImmediately`

Phase clocks:
- `aPhaseClockDoesNotAdvanceUntilACommandIsActuallyDelivered` — 300 ticks
  with nothing delivered still command the sequence's first pose.

Fall detection:
- `fallDetectionStopsTheLoopUnderPolicyControl`
- `fallDetectionIsNotArmedDuringTheStandUp`

Measured-pose validation:
- `anAllZeroMeasuredPoseIsRefusedAsAStandUpOrigin` (the vacuous-check defect)
- `anImplausibleMeasuredPoseIsRefusedAsASoftStartOrigin`

Joint limits:
- `everyCommandedPositionIsClamped` — with a saturating action, so it fails
  if clamping is removed rather than passing vacuously.

Walk budget, deceleration, fold:
- `theWalkBudgetDeceleratesFirstAndOnlyThenFolds` — 1.5s of deceleration at
  the policy's own gains, then a 3.5s fold, then `.stop(.lieDownComplete)`.
- `theLieDownHandoverIsNotAStepInput`
- `noWalkBudgetMeansThePolicyKeepsControl`

Driver and the e-stop contract, against a scripted I/O source:
- `theDriverStopsSendingTheInstantTheLoopSaysStop` — asserts nothing at all
  was sent.
- `theDriverReportsAnIOAbortWithoutSendingAnythingFurther`
- `aDroppedCommandDoesNotAdvanceThePhaseClock`
- `aPublishFailureAbortIsReportedWithTheFailureCount`

## Not done

No deployment, and no `wendy` command was run. Nothing in this change has
been exercised against the live Go2 on `woof.local`; the hardware path is
verified by construction (it is the same code the sim tests exercise), by the
state-machine tests, and by a successful build — not by a run.
