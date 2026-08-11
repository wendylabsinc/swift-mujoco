theme: Fira, 3
autoscale: true
slidenumbers: true
build-lists: true
code-language: Swift
footer: Sim-to-real with Wendy + swift-mujoco

# [fit] Sim to Real
# [fit] in Swift

## One control loop. A simulator, a wire protocol, and a robot.

^ The through-line of this deck: every claim here was measured today, on a real Go2. Where a number is a sim number, I say so.

---

# The problem

A locomotion policy is easy to run in a simulator.

Getting the *same code* onto a robot is where projects die:

- joint ordering silently differs
- units and sign conventions drift
- the sim's model limits aren't the hardware's limits
- "it worked in sim" is unfalsifiable once the robot moves

^ None of these are exotic. All four bit us today.

---

# The central idea

Two pure functions are the entire sim-to-real contract.

```swift
ObservationEncoder:  RobotObservation + history → [Float]
ActionDecoder:       [Float] + RobotObservation → RobotCommand
```

The policy sees only `[Float]`.
The robot sees only `RobotCommand`.

**Neither knows whether physics came from MuJoCo or from a motor.**

^ Making these pure and directly unit-tested is the framework's whole value. Everything else is plumbing that feeds them.

---

# Canonical types

```swift
struct RobotObservation {
    var joints:   [JointReading]    // position, velocity, effort
    var imu:      IMUReading        // quaternion, gyro, accel
    var contacts: [ContactReading]  // per-foot force + bool
}

struct RobotCommand {
    var joints: [JointTarget]       // position, velocity, tau, kp, kd
}
```

`RobotCommand` carries **PD setpoints** — because that is simultaneously what `unitree_go/MotorCmd` carries and what a MuJoCo actuator implements.

No impedance mismatch at the boundary.

---

# The architecture

```
MuJoCo ──synthesize──┐                    ┌── real Go2
                     ▼                    ▼
              unitree_go/LowState ── transport ──► Go2Adapter ──► RobotObservation
                                                                        │
                                                                     Policy
                                                                        ▼
              unitree_go/LowCmd ◄── transport ◄── Go2Adapter ◄── RobotCommand
                     │                    │
                     ▼                    ▼
              MuJoCo actuators        real Go2
```

---

# Same binary, three modes

```bash
swift run go2-demo --mode sim        # in-process, no serialization
swift run go2-demo --mode loopback   # same code over real DDS
swift run go2-walk-policy-real       # a real robot
```

`loopback` is the one that earns its keep: the simulator publishes genuine `unitree_go/LowState` and consumes `/lowcmd`, so **CDR serialization, the Unitree CRC, and the leg-order remap** are exercised without a robot.

^ MuJoCo's Menagerie model declares legs FL, FR, RL, RR. Unitree firmware indexes FR, FL, RR, RL. Go2JointMap is the single place those are reconciled — one place, not twelve call sites.

---

# [fit] Wendy

## Getting it onto the robot's own computer

---

# The deployment problem

The policy has to run **on the robot**, not next to it.

- 50 Hz control loop — a laptop over WiFi is not where this belongs
- the robot's companion computer is arm64 Linux
- the DDS network the robot actually uses may not be the one you're on

---

# `wendy.json`

```json
{
  "appId": "sh.wendy.go2-walk-policy-real",
  "platform": "linux",
  "entitlements": [
    { "type": "network", "mode": "host" }
  ],
  "frameworks": {
    "ros2": {
      "domainId": 0,
      "rmw": "cyclonedds",
      "discoveryScope": "host"
    }
  }
}
```

Declare what the app needs. Wendy wires up host networking and the ROS 2 / CycloneDDS runtime.

---

# One command

```bash
wendy run --yes --detach --no-restart \
  --dockerfile Dockerfile.go2-walk-policy-real \
  --device woof.local
```

Cross-builds arm64, pushes only changed layers, creates and starts the container.

```
✓ Built & pushed (7 cached, 2 rebuilt) in 6.2s
Layer 4/6 applying (1.8 MiB)
Container sh.wendy.go2-walk-policy-real created.
Application running in detached mode.
```

^ Multi-stage matters: the single-stage version shipped the whole Swift toolchain — ~1.5GB over the robot's WiFi, which knocked the device offline mid-push.

---

# [fit] Safety is the feature

---

# Layered, and each layer is independent

- **`--confirm-real-motion`** — refuses to publish anything without live human confirmation, per invocation, never baked into an image
- **posture gate** — reads `LowState`, refuses if the robot looks weight-bearing
- **`JointLimitClamp`** — every commanded position, regardless of what computed it
- **`Watchdog`** — stops if `LowState` goes stale for 250 ms
- **no-final-command e-stop** — Ctrl-C stops publishing; it does not send one last thing
- **fall detector** — orientation past 45°

^ The clamp exists specifically against bugs in *our* code — a bad interpolation, a NaN — reaching the motors. It is not a substitute for the firmware's own limits.

---

# A gate that could never pass

The tool refused to start:

```
refusing to start: robot is not in damping mode
(currently: form='0', name='mcf')
```

The robot was limp on the floor.

`CheckMode` names the motion **service** that is loaded — not whether it's limp. It returns `mcf` either way.

Unitree's own example never string-compares the mode. It checks `motionName.empty()`.

^ Our own design doc had recorded this fact three paragraphs above the section that then invented the gate. The fix reads posture from LowState instead, which is the thing we actually care about.

---

# Model limits ≠ hardware limits

Next run, next refusal:

```
measured starting pose failed validation
  joint 2:  -2.768  (outside [-2.7227, -0.83776])
  joint 5:  -2.768
  joint 8:  -2.775
  joint 11: -2.775
```

All four calves, resting on the floor, **0.05 rad past the model's limit**.

The limits come from Menagerie's `go2.xml`. They describe what we're willing to *command*. A measured pose is an *observation* — the hardware doesn't have to honour them.

^ Fix: validate observations against a widened plausibility band, then clamp before using the pose as an interpolation origin. Commands still go through the unwidened limits.

---

# [fit] Measure it

## or you don't know

---

# Why a harness

Ending a bounded walk by folding the robot straight out of a trot toppled it in **6 of 17 budgets — 35%**.

Nothing in the repo could have told you that. It surfaced from a hand-written throwaway file, run once, output read by eye. The failure was three rows into a table.

Then the file was deleted.

^ Three structural problems: measurements were bespoke, adding a metric meant editing the runner, and nothing regressed loudly.

---

# The harness

```swift
ScenarioDeclaration(
    name: "walk-then-stop",
    executor: Go2WalkScenario(modelXMLPath: path),
    axes:    ["walkSteps": .range(108...140, by: 2)],
    seeds:   1...5,
    jitter:  .default,
    metrics: [.forwardDistance, .fell,
              .finalBaseHeight, .peakJointVelocity])
```

17 budgets × 5 seeds = 85 episodes. Scalars report as percentiles, flags as a rate.

---

# Three properties that make it trustworthy

1. **Seed → conditions is pure.** A failing episode is reproducible from its reported seed alone. Verified bit-exact across 361 ticks, after unrelated episodes ran in between.

2. **Metrics are reductions over a recorded trace.** Adding one never edits the code that produced the episode.

3. **Every tick is one coherent snapshot.** N control steps produce N+1 state boundaries — so the trace records N+1.

^ Property 3 sounds pedantic. It isn't: the first version sampled position after the physics step and everything else before it, which made the first per-tick velocity 2.14x the second while the robot was accelerating from rest.

---

# The fix it found

Folding out of a trot: **6 of 17 falls**.

Decelerate through the policy first — ease commanded velocity to zero over 1 s, hold 0.5 s, *then* fold: **0 of 17**.

Commanding a lower velocity is in-distribution — walk-these-ways was trained across velocity commands, so the policy stops using the gait it knows.

^ Re-measured later across 85 seeded episodes: still 0%.

---

# Using it

```bash
swift run -c release sim list
swift run -c release sim run --scenario walk-only
swift run -c release sim run --scenario walk-then-stop
swift run -c release sim run --scenario walk-then-stop --seed 4242
```

```
scenario: walk-then-stop
episodes: 85
  fell                  rate 0.0%
  finalBaseHeight       min 0.077  p50 0.086  max 0.110
  forwardDistance       min 0.696  p50 1.229  max 1.957
```

`--seed` runs exactly the episode that failed.

---

# The demo

```bash
wendy run --yes --detach --no-restart \
  --dockerfile Dockerfile.go2-walk-policy-real \
  --env CONFIRM_REAL_MOTION=1 --device woof.local
```

```
walk budget: 2.20s for ~1.50m, assuming 0.681 m/s measured in SIM.
no motion-control service active -- already released.
stand-up starting pose: [..., -2.7227, ...]
stand-up sequence complete -- handing off to the soft-start ramp.
ramping to the policy's default pose over 3.0s.
walk budget reached (2.22s) — decelerating to a stop over 1.5s.
stopped — lying down over 3.5s.
lie-down complete — robot is folded on the ground. Stopping.
```

^ Note the starting pose: -2.7227 exactly. That's the measured -2.775 clamped, working as designed.

---

# What this does not tell you

- **The robot has no odometry.** `--walk-distance` is dead reckoning: commanded time × a speed measured *in sim*.
- **0.68 m/s is a sim number.** We do not yet have a validated real one.
- **The stop maneuver's own displacement is not repeatable** — 0.696 to 1.957 m across nearby budgets in sim.
- **Our one "too fast, too far" observation is contaminated** — a second app was commanding the robot at the same time.

^ Two controllers publishing LowCmd on the same topics is exactly what the checklist's "no competing controller" step exists to prevent. It also destroys any measurement taken during it.

---

# What's next

- **Baselines and thresholds** — a fall rate that goes back to 35% should fail CI, not sit in a report nobody runs
- **Dynamics randomization** — friction, mass, damping
- **Sensor noise and latency** — where sim-to-real is actually decided
- **Lidar odometry** — the only way to close the loop on distance and get a real speed to compare against 0.68

---

# [fit] Write it once.
# [fit] Measure it.
# [fit] Then trust it.

## swift-mujoco + RobotKit + Wendy

^ The order matters. Writing it once is the easy part; the measuring is what makes the trusting defensible.
