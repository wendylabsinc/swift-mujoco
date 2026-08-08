# Go2 hardware bring-up: first real-robot motion

## Context

Phases 1 and 2 built and proved a complete sim-to-real pipeline — `go2-demo`
proves `RobotRuntime`/`ObservationEncoder`/`ActionDecoder`/`ROS2Transport`
behave identically in-process and over real DDS (`--mode loopback`, two local
processes on the same machine); `go2-policy-demo` runs a trained PPO
checkpoint through that same path. Neither has ever connected to an actual
physical robot's DDS network — loopback exercises the wire protocol, but
both peers are still software on the same box. This is the one piece of the
original sim-to-real design spec's Phase 3 that hasn't been built: real
hardware bring-up.

This is a different category of risk than everything built so far. A real,
physical Unitree Go2 can fall, collide with something, or injure someone if
commanded incorrectly — Phases 1–2 had no such failure mode, since nothing
they built could move anything real. The robot (`woof.local`) is physically
present but currently powered off; the user will power it on and connect it
manually, in person, only once this bring-up software and checklist exist.

## Goal

Prove the software side of sim-to-real end-to-end against real hardware —
receive genuine `LowState` from the robot, then command it to hold a stand
pose — with enough independent safety layers that a bug in this code cannot
produce a dangerous command, and with the actual first motion gated behind a
human physically present and ready to intervene. Walking, the trained
policy, or any behavior beyond holding a stand pose is explicitly Phase 4+
and out of scope here.

## Architecture

Two new, minimal, purpose-built executables — not a third `--mode real` on
`go2-demo` — so the tool that can only ever observe has no code path that
could publish a command, and the tool that can command has no other modes to
mistype into:

```
go2-observe                              go2-hardware-bringup
  ROS2Transport (real DDS)                  ROS2Transport (real DDS)
        │ subscribe(LowState)                     │ subscribe(LowState) ──┐
        ▼                                          ▼                      │
  print joint/IMU/foot-force                 SoftStartRamp                │
  summary, ~2 Hz                             (reads first real            │
  NEVER PUBLISHES                             LowState for the            │
                                               actual starting pose)       │
                                                    │                      │
                                                    ▼                      │
                                              JointLimitClamp              │
                                                    │                      │
                                                    ▼                      │
                                              Watchdog ◄────────────────────┘
                                              (stale-state cutoff)
                                                    │
                                                    ▼
                                              publish(LowCmd)

                                          SIGINT (Ctrl-C): stop publishing,
                                          exit. No final command sent.
```

Both reuse the existing, unchanged `RobotKitGo2`/`RobotKitROS2` types
(`Go2Adapter`, `UnitreeCRC`, `ROS2Transport`) — this bring-up is about the
network path and safety gating around them, not new wire-protocol code.

## Components

### `go2-observe`

Connects via `ROS2Transport(nodeName:, transport: .ddsMulticast(domainId:),
distro: .humble)`, subscribes to `LowState`, and prints a low-rate (~2 Hz)
summary: joint positions/velocities, IMU orientation (as roll/pitch/yaw for
readability), and per-foot contact force. No `LowCmd` type is ever
constructed in this binary — the capability to publish doesn't exist in the
code, not just "isn't used."

The DDS domain ID is a configuration value to confirm empirically, not
assume — `go2-demo`'s loopback mode uses domain 0 for its own two local
peers, which has no bearing on what a real robot is actually configured for.
The bring-up checklist's first real step is finding this out by running
`go2-observe` and confirming it receives real messages.

### `SoftStartRamp` (new, small, in `go2-hardware-bringup`)

Reads the robot's actual current joint positions from the first real
`LowState` received — not an assumed starting pose — and linearly
interpolates the commanded position from that measured pose to
`Go2JointMap.defaultStandPose` over a fixed window (3 seconds), while
simultaneously ramping `kp` from a low starting value (2.0) up to the target
gain (20.0, matching `go2-demo`'s existing `StandController` runtime
configuration) over the same window. `kd` stays fixed at 0.5 throughout —
damping doesn't have the same "sudden snap" failure mode gain does, so it
doesn't need ramping. After the ramp window, it holds the target pose at
full gain, same as `StandController` already does in sim/loopback.

This exists because commanding an instant, full-gain position jump on a
robot that could be resting in an arbitrary pose is how a real robot injures
itself on its first command — ramping from wherever it actually is, gently,
removes the dependence on assuming any particular starting pose.

### `JointLimitClamp` (new, small, in `go2-hardware-bringup`)

Clamps every commanded position against each joint's known safe range
(the same per-joint limits already used elsewhere in this codebase for the
Menagerie model) immediately before it's packed into a `LowCmd` —
independent of whatever the real firmware itself enforces. This is a second,
independent layer specifically against bugs in *this* code (a bad
interpolation, a NaN) reaching the robot, not a substitute for firmware-side
protection.

### `Watchdog` (new, small, in `go2-hardware-bringup`)

If no new `LowState` arrives within 250ms (several multiples of the robot's
expected update rate), stops publishing new commands, logs why, and exits.
The checklist notes this should be verified as a second, independent layer
alongside whatever command-timeout behavior the robot's own firmware has —
not assumed to be the only protection.

### E-stop

Ctrl-C (`SIGINT`) is caught, immediately stops publishing, and exits — no
"final safe command" is sent, since the absence of new commands is itself
the safe state (matching whatever the robot's firmware does on command
loss, the same condition the watchdog and a lost network connection would
also produce).

## Data flow

One control tick: `LowState` arrives over real DDS → `Go2Adapter.observation`
(unchanged) → `SoftStartRamp` computes this tick's target position/kp (or,
post-ramp, the fixed stand target) → `JointLimitClamp` → `Go2Adapter.lowCmd`
(unchanged, stamps the real CRC) → publish over real DDS. The `Watchdog`
runs alongside, independent of this per-tick path, checking wall-clock time
since the last received `LowState`.

## Error handling

- DDS discovery never completing: `go2-observe` prints nothing and the
  checklist step fails visibly (no output is the failure signal) — no
  ambiguity with a partial/corrupt read.
- Stale state mid-run: the `Watchdog` stops publishing and exits with a
  clear message, per above.
- Any other failure (connection drop, decode error): fail loudly and exit —
  no silent fallback to a default behavior, consistent with this codebase's
  established pattern (`go2-demo`/`go2-policy-demo`'s own checkpoint/model
  failure handling) applied to the one place it matters most.

## Testing

- `SoftStartRamp` and `JointLimitClamp` are pure functions of (elapsed time,
  starting pose, target pose) and (raw position, joint limits) respectively
  — both get direct unit tests with no MuJoCo/DDS dependency, verifying the
  interpolation math and clamping boundaries.
- `Watchdog`'s stale-state detection is testable with an injected clock,
  independent of real DDS timing.
- No integration test against real hardware — that's what the checklist's
  manual, supervised run *is*. The two binaries differ in how much of their
  path gets a pre-hardware smoke test, though: `go2-observe` IS smoke-tested
  against real simulated DDS traffic — it's run against `go2-demo --mode
  loopback`, which publishes genuine `unitree_go/LowState` over DDS,
  exercising discovery, CDR decoding, and the CRC/leg-order remap before
  ever touching a real robot. `go2-hardware-bringup` is NOT smoke-tested
  this way: `go2-demo --mode loopback` runs its own `controlTask`, which
  already publishes `LowCmd` on `lowcmd` for its `StandController` —
  pointing `go2-hardware-bringup` at it would create two controllers racing
  to publish the same topic, not a clean test of this binary in isolation.
  Building a dedicated simulator-only DDS peer with no competing controller
  was out of scope for this plan. `go2-hardware-bringup`'s
  command-publishing path is instead first exercised for real by the
  checklist's own manual, supervised run against the robot.

## Bring-up checklist (delivered as a document, not code)

1. Physical check — robot on a stand with feet off the ground (required for
   this bring-up, not optional — every way the run can end drops the joints
   limp, so a ground-standing robot would collapse), no people/obstacles
   nearby, physical means of cutting power within reach.
2. Network check — `ping woof.local` succeeds.
3. Confirm the robot's factory sport/motion service is disabled — it
   commands the same motors at low level, and would otherwise fight our
   commands the moment step 5 starts publishing.
4. Run `go2-observe`; confirm `LowState` arrives and the printed
   joints/IMU/foot-forces look sane for however the robot is actually
   resting. Zero risk — this step never publishes anything.
5. Only after step 4 checks out: run `go2-hardware-bringup`, watching the
   robot the entire time, ready to Ctrl-C or cut power immediately.
6. After: confirm it reached the stand pose; note anything unusual. Walking,
   the trained policy, or anything beyond holding a stand pose is out of
   scope for this bring-up.

## Out of scope

- Walking, the trained PPO policy, or any behavior beyond holding a stand
  pose — this bring-up proves the wire path and the safety gating, nothing
  more.
- Any autonomous execution of the actual first real-hardware run — that
  step is manual, in-person, and outside this repo's code entirely.
- Changes to `RobotKitGo2`, `RobotKitROS2`, `Go2Adapter`, `UnitreeCRC`, or
  any other already-shipped, already-reviewed sim-to-real code — this
  bring-up only adds new, self-contained safety-gating components around
  them.
- Confirming or hardcoding the real robot's actual DDS domain ID — that's a
  checklist-time discovery, not a design-time assumption.
