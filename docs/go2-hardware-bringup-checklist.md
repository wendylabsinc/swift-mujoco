# Go2 hardware bring-up checklist

Read this whole document before starting. Every step assumes the previous
one succeeded — do not skip ahead.

## 0. Put the robot in damping mode

- [ ] Press L2+B on the physical remote. The robot should go limp and
      settle to the ground.

Why this matters: releasing the robot's onboard motion control drops all
motor torque instantly. Doing that while the robot is standing means it
collapses from standing height. L2+B gets it safely to the floor first, so
the release costs it nothing.

> **What the tool actually checks.** It does *not* check for "damping
> mode" — the robot does not report that. `motion_switcher`'s `CheckMode`
> names the motion *service* that is loaded (on this robot, `mcf`) and
> answers identically whether that service is standing the robot up or
> sitting limp after L2+B. Verified live 2026-08-10: `form='0',
> name='mcf'` both before and after pressing L2+B. Unitree's own
> `go2_stand_example.cpp` treats it the same way — it only checks whether
> the name is empty, never what it says.
>
> Instead, the tool reads the robot's **posture** from `LowState` and
> refuses if it looks like it is standing under its own weight (feet
> loaded *and* legs extended — see `Go2WeightBearingCheck`). It then
> releases whatever service is active and confirms `CheckMode` goes empty
> before publishing anything.
>
> This is a backstop against the obviously dangerous case, not proof that
> releasing is safe. It cannot see the floor, the room, or you. Steps 1–4
> below are still the real controls.

> **Both first-session `motion_switcher` unknowns are now resolved**
> (verified live 2026-08-10, motion-free). Kept here because they'd
> otherwise get re-derived:
>
> 1. **DDS QoS mismatch** — best-effort against the robot's
>    `api/motion_switcher/request`/`.../response` topics matches fine.
> 2. **Empty `typeHash` on the new wire types** — does not prevent
>    endpoint discovery on the robot's real `rmw_cyclonedds_cpp` stack.
>
> A `CheckMode` that returns a real mode name proves both directions of
> the request/response path matched, and it did.

## 1. Physical check

- [ ] The robot is on a stand with all four feet off the ground — required
      for this first bring-up run (see step 6's warning: ending the run
      drops the joints limp, which would collapse the robot if it were
      bearing weight on the ground). Ground-standing bring-up is a later,
      separate step, once this tool is proven.

  **Note on the robot's starting position, since step 0 and step 5 might
  otherwise read as describing three different postures:** step 0 (damping
  mode) leaves the robot limp and lying flat, wherever it happened to
  settle. This checklist's own requirement, right above, is that the robot
  is *also* on a stand with its feet hanging free while it's in that limp,
  lying-flat state -- not yet bearing any weight. Step 5's stand-up
  sequence then runs with the robot still hung up like this: it will
  visibly move through its stand-up motion, but because the feet aren't
  touching anything, it is never bearing its own weight during this
  checklist. Actually setting the robot down on the ground to bear weight
  -- either while limp, mid-stand-up, or once standing -- is a separate,
  explicitly-authorized, later step in this plan's staged real-hardware
  testing, not part of running this checklist.
- [ ] No people or obstacles are near the robot that it could contact if it
      moved unexpectedly.
- [ ] You know where the physical means of cutting power is, and it's within
      reach for the entire duration of this checklist.
- [ ] You will watch the robot continuously during step 5 — not the
      terminal, the robot.

## 2. Network check

- [ ] `ping woof.local` succeeds from this machine.
- [ ] This machine and the robot are confirmed on the same WiFi network.

## 3. Do not manually release the robot's motion controller

- [ ] Beyond putting the robot in damping mode (step 0), do **not** attempt
      any separate, manual procedure to disable or release the robot's
      factory sport/motion service. This step used to ask for exactly that
      -- it no longer applies and now actively conflicts with step 0.

  Damping mode means the robot's onboard sport/motion service is present
  but limp, not removed. `go2-hardware-bringup` itself checks for exactly
  that state, then calls the official `ReleaseMode` RPC the moment it
  connects — before it ever publishes a `LowCmd`. If you release or
  disable the service yourself first, `checkMode()` may no longer report
  `name == "damping"`, and the tool will simply refuse to start ("robot is
  not in damping mode"). If that happens, the fix is step 0 (L2+B on the
  remote), not a manual release.

  This ordering — confirmed damping mode, then this tool's own RPC release
  — is what closes the two-controllers-writing-the-same-motors hazard this
  step used to describe: `LowCmd` at low-level control (`levelFlag = 0xFF`)
  is only ever published after the release RPC has actually completed.

## 4. Observe-only connectivity check (zero risk — never publishes)

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-observe
```

- [ ] `LowState` messages arrive (printed lines appear, not just the
      "connecting..." message).
- [ ] Joint positions look plausible for however the robot is actually
      resting right now.
- [ ] IMU orientation roughly matches the robot's actual physical attitude.
- [ ] Foot-contact counts make sense (0/4 if on a stand with feet clear of
      anything, up to 4/4 if standing on the ground).
- [ ] If nothing prints after a few seconds: STOP. Do not proceed to step 5.
      DDS discovery isn't completing — check the domain ID
      (`--domain <id>`, default `0`) and topic names
      (`--topic-state`, default `lowstate`) against what the robot is
      actually configured to use, and the network path from step 2, before
      trying again.

## 5. First real motion (the actual bring-up)

Only proceed here once step 4 fully checks out.

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-hardware-bringup --confirm-real-motion
```

- [ ] You are watching the robot, not the terminal.
- [ ] One hand is near the physical means of cutting power.
- [ ] If anything looks wrong — unexpected motion, unexpected sound, any
      hesitation on your part about whether it looks right — press Ctrl-C
      immediately, or cut power if Ctrl-C doesn't stop it fast enough.
- [ ] What to expect, in order: the tool checks the robot is in damping
      mode (refusing to proceed if not — see step 0), releases the robot's
      onboard motion control, waits for the robot's first `LowState` to
      read its **actual** current pose (printed as "stand-up starting
      pose"), then runs a ~4 second stand-up sequence at fixed gains (1s
      interpolating from that measured pose to an extended-leg pose, 1s to
      a bent-knee stand, then a 2s hold — matching the phase timing of
      Unitree's own official stand-up example) to bring it up from lying
      flat. The stand-up clock only starts once a command has actually
      been published successfully, so a slow DDS match delays the sequence
      rather than truncating it. Ctrl-C is honored during this stand-up,
      same as everywhere else in this tool. Only once the stand-up
      completes does it soft-start ramp to the final stand pose over ~3
      seconds, then hold.

## 6. After

- [ ] Confirm the robot actually reached and is holding a stable stand pose.
- [ ] Note anything unusual, even if it seemed to work — timing, sound,
      any joint that looked like it moved differently than the others.
- [ ] To end a normal run, press Ctrl-C in the terminal. The tool stops
      publishing cleanly and exits.
- [ ] **Before you press Ctrl-C: this tool's only safe state is "no new
      commands." Ending the run — Ctrl-C, the watchdog tripping because
      the state stream went stale, or a loss of power — means the robot's
      joints go limp immediately.** If the robot is bearing its own weight
      on the ground when that happens, it will collapse. Only end the run
      (or let it end) while the robot is on a stand with its feet clear,
      exactly as step 1 set up. If you ever need to end the run while the
      robot is standing on the ground under its own weight, be ready for
      it to drop and make sure nothing and no one is under or near it.
- [ ] Stop here. Walking, the trained PPO policy from `go2-locomotion-demo`,
      or any behavior beyond holding this stand pose is explicitly a
      separate, later step — not part of this bring-up.
