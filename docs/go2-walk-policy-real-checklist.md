# go2-walk-policy-real checklist

Modeled on docs/go2-hardware-bringup-checklist.md — read that checklist's
own safety framing first if you haven't run it.

This executable commands the robot to walk autonomously using a ported
third-party policy, not a fixed stand pose — a materially different risk
than go2-hardware-bringup's single soft-start-to-standing motion. Do not
run it without every item below confirmed.

0. **Put the robot in damping mode**: press L2+B on the physical remote.
   The robot should go limp and settle to the ground. This tool will
   refuse to start (and will not touch the robot) if it isn't already in
   damping mode when it checks -- it does not assume this was done.

   > **MUST BE VERIFIED LIVE, BEFORE ANY MOTION — first live session
   > only.** Two things about the `motion_switcher` RPC path cannot be
   > verified from this repository at all; they can only be established
   > against the real robot. **On the very first live session, run the
   > pre-flight check ALONE** — connect and let the tool perform its
   > damping-mode `checkMode()` and nothing else (it already refuses to
   > proceed when the mode isn't `damping`, so starting with the robot
   > *not* in damping mode gives you a release-free, motion-free run) —
   > and confirm it prints a **real mode name**, not merely that it fails
   > to crash. If `checkMode()` reports an empty mode (`form='',
   > name=''`) or times out, STOP: one of the two unknowns below is the
   > likely cause, and no motion should be attempted until it's resolved.
   > (Doing this once via `go2-hardware-bringup`, whose pre-flight is
   > identical, covers both tools.)
   >
   > 1. **DDS QoS mismatch.** This codebase uses best-effort QoS for
   >    everything, including the `api/motion_switcher/request` and
   >    `.../response` topics. It is not known from here whether Unitree's
   >    own `motion_switcher` service publishes/subscribes those topics as
   >    *reliable*. If the robot's side is reliable, the endpoints may
   >    never match at all and the RPC will simply time out.
   > 2. **Empty `typeHash` on the new wire types.** The `Request`/
   >    `Response`/header types added for this RPC (see
   >    `Sources/RobotKitGo2/Generated/UnitreeApi/*.swift`) carry an empty
   >    `typeHash`. Whether that prevents endpoint discovery from matching
   >    on the robot's real `rmw_cyclonedds_cpp` stack is unverified. The
   >    same pre-flight-only run smokes this out: a successful
   >    `checkMode()` proves both directions of the request/response path
   >    actually matched.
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
