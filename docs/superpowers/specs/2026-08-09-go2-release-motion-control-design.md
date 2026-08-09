# Releasing Unitree motion control before low-level commands: design

## Motivation

`go2-hardware-bringup` and `go2-walk-policy-real` both publish `LowCmd`
messages with `levelFlag = 0xFF`, and `Go2Adapter.swift`'s own comment
claims this "selects low-level (direct motor) control rather than sport
mode." **This is incorrect.** `levelFlag` is metadata on the command
message itself — it does not disable the robot's onboard motion-control
service. That requires a separate, distinct RPC call:
`MotionSwitcherClient.ReleaseMode()`.

This gap caused a real incident: `go2-walk-policy-real` was run against
the physical robot for the first time this session (with the operator's
own sport-mode app confirmed off beforehand) and the robot vibrated for
~10 seconds — the robot's own onboard motion-control service (still
active, since `ReleaseMode()` was never called) fighting our externally
published `LowCmd` targets for the same motors. The operator stopped it
physically (e-stop); the robot was inspected afterward and is
undamaged. No further real-hardware attempts happen until this is fixed
properly, reviewed, and explicitly re-authorized.

## What we verified (with sources, not assumptions)

- **Damping mode (the robot's remote `L2+B` combo) does not release
  control either.** Unitree's own official `go2_stand_example.cpp`
  treats damping mode and sport mode identically: both are "active
  motion control services" its own deactivation loop polls for and
  calls `ReleaseMode()` against. `L2+B` is a physically safe resting
  state, not a software handoff.
- **`ReleaseMode()` causes an immediate torque drop** — "the motors are
  no longer actively actuated... the robot... would simply collapse" —
  until externally published low-level commands take over. This is why
  the operator's plan (put the robot in damping mode via `L2+B` *first*,
  so it's already safely down when `ReleaseMode()` is called) matters:
  it doesn't skip this transition risk, it removes the "collapse from
  standing height" consequence of it.
- **The protocol is DDS-native**, not something exotic:
  `rt/api/motion_switcher/request` / `.../response`, using
  `unitree_api::msg::dds_::Request_`/`Response_` message types —
  implementable over this codebase's existing CDR/DDS infrastructure,
  the same way `LowCmd`/`LowState` already are. The exact
  `Request_`/`Response_` field layout and the numeric `api_id` for
  `ReleaseMode` were not found via web research and must be confirmed
  from `unitree_sdk2`'s actual header/IDL source during implementation
  — a concrete first task, not a design blocker.
- **Reverting to sport mode afterward has a documented ~10s cooldown**
  — calling `SelectMode("normal")` within ~10s of `ReleaseMode()`
  returns error code 7002 — and getting back to a normal stand needs
  `RecoveryStand()`, not just re-selecting sport mode. Relevant to how
  this codebase's tools should shut down cleanly, not to the
  release-and-take-over path itself.
- **Unitree's own official stand-up example explicitly requires
  starting from "hung up or lying on the ground"** — this matches the
  operator's plan exactly, not a workaround for it. It does **not**
  use a simple linear position ramp: it interpolates through three
  distinct intermediate poses (extended-leg stand → bent-knee relaxed
  stand → a final variation) over specific short phases
  (500ms / 500ms / 1000ms hold / 900ms) at constant `kp=60, kd=5` — no
  gain ramping. Sources:
  [How to disable sport mode on the Go2](https://ric.engineering/posts/Unitree-Sportmode/),
  [Unitree Go2 mode switch forum thread](https://forum.mybotshop.de/t/unitree-go2-mode-switch/1856),
  [`go2_stand_example.cpp`](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/go2/go2_stand_example.cpp).

## Architecture

### 1. Pre-flight check: confirm damping mode before doing anything else

Before calling `ReleaseMode()`, query the motion-switcher service's
current mode (the same `CheckMode()`-equivalent query
`go2_stand_example.cpp` uses in its own deactivation loop). **If it does
not report damping mode active, refuse to proceed** — print a clear
error telling the operator to press `L2+B` first, and exit. Do not
assume the operator remembered; do not attempt to force a transition
from an unconfirmed state ourselves. This is a new, explicit safety
gate — not something either executable does today.

### 2. Release + immediate takeover, same process, no gap

Sequence, all within the same process that will publish `LowCmd`:
connect → confirm damping mode (step 1) → call `ReleaseMode()` over
`rt/api/motion_switcher` → **immediately** begin publishing low-level
commands. No separate executable, no gap between release and takeover —
this was the operator's explicit requirement, and it directly addresses
the torque-drop risk.

### 3. Standing up from lying flat is a new, dedicated component —
not a `SoftStartRamp` reuse

`SoftStartRamp` stays exactly as it is for its existing use case
(already standing, small adjustment to a target pose). Getting up from
lying flat is a different, harder problem — the kind of dynamically
delicate motion Unitree's own tested firmware handles via a specific
multi-phase sequence, not a naive single linear ramp (which is close in
spirit to what caused tonight's incident). The new component mirrors
Unitree's own official example's approach: the same shape of multi-phase
interpolation (multiple intermediate poses, short fixed-duration phases,
constant PD gains) — using Unitree's own validated pose/gain/timing
values once confirmed from the SDK source, not values invented for this
codebase.

### 4. Fix the incorrect code comment

`Go2Adapter.swift`'s claim that `levelFlag=0xFF` alone "selects
low-level (direct motor) control rather than sport mode" gets corrected
regardless of everything else in this design — it's confirmed wrong and
must not persist uncorrected.

## Testing, staged from safest to riskiest

**Sim/unit-testable (build and pass all of these before any hardware):**
- `ReleaseMode()`'s DDS request/response CDR encoding, round-trip
  tested the same way `LowCmd`/`LowState` already are — no robot
  needed.
- The multi-phase stand-up sequence as a pure function (elapsed time →
  joint targets), same shape as `SoftStartRamp.command(elapsed:)` —
  fully unit-testable without hardware.
- A MuJoCo sim test starting the model in a lying-flat pose and running
  the actual sequence through it, checking it ends up standing without
  falling over — same shape as `Go2WalkPolicySimRunner`. This won't
  simulate `ReleaseMode()` itself (sim has no such service) or exactly
  match real motor/contact dynamics, but it's a real, useful gate
  against a badly-wrong joint trajectory before hardware ever sees it.

**Real hardware, staged — not attempted all at once:**
1. **`ReleaseMode()` alone, holding still.** Confirm damping mode
   (step 1 above), call `ReleaseMode()`, and immediately publish a
   "hold current position" command (target = the robot's actual
   current joint positions, zero intended motion) rather than
   attempting the stand-up sequence. Isolates the newest, riskiest part
   — release + immediate takeover — from any dynamic motion at all.
2. **The stand-up sequence itself, a separate session.** Given
   Unitree's own example accepts "hung up **or** lying on the ground,"
   the first real attempt at the joint trajectory should use the
   robot hung up (legs free, no body weight loaded) before ever trying
   it bearing weight on the ground.
3. Only after both of those succeed cleanly does revisiting the actual
   walking policy make sense.

Each stage requires its own explicit, live, in-the-moment
authorization from the operator — same standing rule this codebase has
followed for every prior first-time robot-commanding capability, now
doubly warranted.

## Non-goals

- Reconstructing Unitree's exact `_targetPos_1`/`_targetPos_2`/
  `_targetPos_3` joint values and the precise `api_id` constant is
  implementation research, not a design decision — the design commits
  to *mirroring* Unitree's own validated sequence shape, not to
  specific numbers here.
- The ~10s cooldown / `RecoveryStand()` path for cleanly returning to
  sport mode afterward is a real, documented detail but not required
  for this design's scope (getting low-level control safely) — a
  reasonable follow-up, not blocking here.
- No change to `SoftStartRamp`'s existing behavior for its existing
  (already-standing) use case.
