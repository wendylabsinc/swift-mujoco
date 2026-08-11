# go2-walk-policy-real checklist

Modeled on docs/go2-hardware-bringup-checklist.md — read that checklist's
own safety framing first if you haven't run it.

This executable commands the robot to walk autonomously using a ported
third-party policy, not a fixed stand pose — a materially different risk
than go2-hardware-bringup's single soft-start-to-standing motion. Do not
run it without every item below confirmed.

0. **Put the robot in damping mode**: press L2+B on the physical remote.
   The robot should go limp and settle to the ground.

   Releasing the robot's onboard motion control drops all motor torque
   instantly, so it must already be on the floor when that happens.

   > **What the tool actually checks.** Not "damping mode" — the robot
   > does not report that. `CheckMode` names the loaded motion *service*
   > (`mcf` here) and reads identically whether it is standing the robot
   > up or limp after L2+B (verified live 2026-08-10: `form='0',
   > name='mcf'` in both states). The tool instead reads **posture** from
   > `LowState` and refuses if the robot looks like it is standing under
   > its own weight — feet loaded *and* legs extended. See
   > `Go2WeightBearingCheck`, and `go2-hardware-bringup`'s checklist for
   > the full explanation; the two tools share this pre-flight.
   >
   > Both first-session `motion_switcher` unknowns (best-effort DDS QoS
   > matching, and the empty `typeHash` on the new wire types) were
   > **resolved live on 2026-08-10** with no motion: `CheckMode` returned
   > a real mode name, which proves both directions of the
   > request/response path matched.
1. **Physical safety.** The robot has at least 3 meters of clear, flat,
   obstacle-free space directly in front of it (the trotting command asks
   for ~1.5 m/s forward). No people, pets, furniture, stairs, or drops
   within that space or to either side.
2. **A human is present and ready to intervene** — physically able to
   reach the robot's e-stop or power switch, not just watching a terminal.
3. **Network check**: confirm the same DDS reachability go2-hardware-bringup's
   own checklist establishes (either direct LAN or via the deployed
   go2-network-bridge, matching whichever this run actually uses).
4. **No competing controller** running against the same domain/topics
   (same requirement as go2-hardware-bringup's checklist, same reason).
5. **Run go2-observe first** (read-only) to confirm LowState is flowing
   before ever running this tool.
6. Only once 1-5 are confirmed: run
   `swift run -c release go2-walk-policy-real --confirm-real-motion`, watch
   the robot (not just the terminal) continuously, and be ready to Ctrl-C or
   hit the physical e-stop at the first sign of instability.
   **Use a release build, not a debug build** — the Swift-side network
   forward pass measures ~18ms/step in debug vs. ~4ms/step in release,
   against a policy trained at 50Hz (a 20ms control period); a debug build
   cannot keep up with the control rate this policy expects.

   What to expect at startup, in order: the tool checks the robot is in
   damping mode (refusing to proceed if not — see step 0), releases the
   robot's onboard motion control, waits for the robot's first `LowState`
   to read its **actual** current pose (printed as "stand-up starting
   pose"), then runs a ~4 second stand-up sequence at fixed gains to bring
   it up from lying flat (1s interpolating from that measured pose, 1s to
   a bent-knee stand, then a 2s hold). The stand-up clock only starts once
   a command has actually been published successfully, so a slow DDS match
   delays the sequence rather than truncating it. Ctrl-C is honored during
   this, same as everywhere else. Only once that completes does it
   soft-start ramp to the policy's default pose over ~3 seconds, then hand
   off to the walking policy itself.
7. Record the outcome (distance walked, whether it fell, anything
   unexpected) back into this plan's ledger / a follow-up note — this
   first real run is exactly the kind of result that should inform
   whether kp/kd tuning or further work is needed before treating this as
   done.

## How the run ends on its own

The run is bounded. `--walk-distance <m>` (default 1.5) or `--walk-seconds
<n>` sets a budget, timed from the moment the policy takes over — not from
process start, so stand-up and ramp time don't count against it. When it
expires:

1. **Deceleration, ~1.0s.** The commanded forward velocity is eased to
   zero while the *policy stays in control*. It slows down using the gait
   it was trained for.
2. **Settle, ~0.5s.** Held at zero velocity so it reaches a stationary
   stand.
3. **Lie-down, 3.5s.** Only now does `Go2LieDownSequence` take over:
   settle to a stand (blending the PD gains from the policy's kp=22/kd=0.5
   to kp=60/kd=5), hold, fold to the tucked floor pose, hold.
4. Publishing stops. The robot is already resting folded, so the firmware
   command timeout costs it nothing.

**Do not shorten step 1 or 2.** Folding straight out of a trot — no
deceleration ramp at all — was measured in sim to topple the robot in **6
of 17 runs (35%)**: the body keeps moving over its planted feet and
pitches forward. Decelerating first took that to **0 of 17**, with the
robot consistently ending folded at what was then a 0.077–0.112m base
height band.

**The 35% figure is historical and not reproducible by any shipped
scenario.** It predates `Go2WalkPolicyStopRamp`: the shared control
loop now constructs a stop ramp unconditionally
(`Sources/Go2WalkPolicy/Go2WalkPolicyControlLoop.swift` — the same code
this executable and the sim runner both drive), so every walk
budget decelerates before folding and there is no code path, scenario, or
flag left that reproduces a straight-into-lie-down measurement. That is by
design — the whole point of the stop ramp is that this failure mode no
longer exists — but it means 35% is a record of what used to happen, not
a number you can re-derive today by running anything in this repo.

**The distance is open-loop and imprecise.** The robot has no odometry. The
budget is converted to time using a forward speed measured *in sim*
(~0.68 m/s — note the policy does **not** achieve the 1.5 m/s in its own
command vector). Worse, the stop maneuver's own displacement is not
repeatable: across budgets from 2.16s to 2.80s the final distance is not a
single number, because how far the robot travels while braking depends on
where in the gait cycle the budget expired. Treat `--walk-distance` as
"roughly this far," give it more clearance than you think it needs, and
expect the real robot to differ from sim again on top of that.

**What actually reproduces, measured 2026-08-11 against the shipped code**
(`export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`, then `swift run -c
release sim run --scenario <name>` — see the `sim` bullet in the README):

- **0% fall rate** — `walk-then-stop`, default seeds (`1...5`, 85 episodes
  swept over the `walkSteps` 108...140-by-2 axis): `fell rate 0.0%`.
- **~0.68 m/s walking speed** — `walk-only` (a single unjittered,
  budget-free episode): 4.124m forward over the fixed 6.000s episode,
  4.124 / 6.000 = 0.687 m/s.
- **Final base height after folding, 0.077–0.110m** (min–max) —
  `walk-then-stop`, default seeds. Not the 0.077–0.112m band cited above:
  that band predates yaw jitter being wired into `Conditions` and is
  stale.
- **Forward distance while braking, 0.696–1.957m** (min–max, all 85
  default-seed episodes), or **0.871–1.957m** with `--seeds 1` (one
  episode per budget step, no seed-to-seed variation). Both ranges are
  wider than the previously cited 0.854–1.884m: yaw jitter is now
  genuinely applied during the stop (`Conditions.yawJitter`, closed during
  the final review wave — see the sim-harness-core plan doc), which moves
  how far the robot travels while braking. Re-run the command above
  yourself before trusting either range by eye; it is cheap and seeded.

The 35% figure is deliberately **not** on this list: it is a historical,
pre-deceleration measurement with no scenario behind it, not something
`sim` reproduces or ever will, since the code path that produced it no
longer exists by design.

## What to expect on a detected fall

When the fall detector triggers, `go2-walk-policy-real` **stops publishing
entirely** — it does not send one final zero-torque (or any other) command.
This is the same "no final command sent" e-stop philosophy
`go2-hardware-bringup` already uses, applied here to a fall trigger instead
of Ctrl-C. Practically: the robot will **hold its last commanded joint
targets** (whatever position the walking gait was mid-stride at, not
necessarily a stand pose) until the robot's own firmware command-timeout
takes over — it will not go limp or actively command zero torque. Be
prepared for the robot to stay in a walking/mid-stride pose briefly after a
detected fall, not fall over as a rag doll.

## Note on `LowState` reuse between control ticks

The main control loop (inherited from `go2-hardware-bringup`) reuses
whatever `LowState` `latestState` currently holds on each tick rather than
blocking for a guaranteed-fresh reading. The watchdog still stops the run if
`LowState` goes fully stale (250ms with no update), but if updates merely
*slow down* without crossing that threshold, the same reading could be used
to compute more than one consecutive control tick. This is informational
only — a known, pre-existing characteristic of the shared control-loop
pattern, not something this checklist asks you to fix.
