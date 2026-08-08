# Go2 Hardware Bring-up Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the safety-gated software for the Go2's first real-hardware motion — a passive observe-only connectivity check, then a bring-up tool that softly ramps to a stand pose with independent joint-limit, watchdog, and e-stop protection — culminating in a manual, human-supervised checklist. No autonomous execution of the actual first real-hardware run.

**Architecture:** Three small, pure, fully-unit-tested safety components (`SoftStartRamp`, `JointLimitClamp`, `Watchdog`) live in `RobotKitGo2` alongside `Go2JointMap`/`Go2Adapter`. Two new, minimal, purpose-built executables — `go2-observe` (subscribe-only, cannot publish) and `go2-hardware-bringup` (the one and only real motion: a soft-start stand) — wire them together using the already-proven `ROS2Transport`/`Go2Adapter` path `go2-demo`/`go2-policy-demo` already validated.

**Tech Stack:** Swift 6.3, existing `RobotKit`/`RobotKitGo2`/`RobotKitROS2` (all already in this repo, all unconditional/no MLX dependency).

## Global Constraints

- **The real Go2 joint position limits are exact values read directly from the actual Menagerie `go2.xml` model** (verified 2026-08-08 against `.cache/mujoco_menagerie/unitree_go2/go2.xml`'s `<default class="...">` blocks, not from memory): hip (`abduction` class) is `[-1.0472, 1.0472]` rad on every leg; thigh differs FRONT vs. REAR — `front_hip` class (`FR_thigh_joint`, `FL_thigh_joint`) is `[-1.5708, 3.4907]`, `back_hip` class (`RR_thigh_joint`, `RL_thigh_joint`) is `[-0.5236, 4.5379]` — these are genuinely different ranges, not a copy-paste of one into the other; calf (`knee` class) is `[-2.7227, -0.83776]` rad on every leg. All values in canonical (Unitree/firmware: FR, FL, RR, RL) order, matching `Go2JointMap.unitreeOrder`.
- **`kd` is never ramped, only `kp` and position.** Damping doesn't have the "sudden snap on a large position error" failure mode gain does.
- **The ramp reads the robot's ACTUAL starting pose from its first received `LowState`** — never assumes a starting pose. This is the entire safety rationale for the ramp; skipping this and assuming e.g. "starts at zero" would defeat the point.
- **`go2-observe` must have no code path that can construct or publish a `LowCmd`.** This is a hard architectural constraint, not a "don't call publish" convention — the capability must not exist in that binary at all.
- **`go2-hardware-bringup` has exactly one behavior: soft-start to `Go2JointMap.defaultStandPose`.** No mode flag, no alternate controller, no trained-policy option — that's explicitly out of scope for this plan.
- **Every commanded position passes through `JointLimitClamp.clamp` immediately before being packed into a `LowCmd`**, regardless of what the ramp computes — this is a second, independent layer against bugs in this code, not a substitute for the ramp being correct.
- **The watchdog and Ctrl-C (SIGINT) both stop publishing and exit — neither sends a "final safe command."** The absence of new commands is the safe state (matching whatever the robot's own firmware does on command loss).
- Build/test with `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`. All tasks in this plan need only plain `swift build`/`swift test` — no MLX, no `xcodebuild`, no MuJoCo/Menagerie model required (this plan touches only `RobotKit`/`RobotKitGo2`/`RobotKitROS2`, none of which depend on MuJoCo or the trained-policy stack).
- Spec: `docs/superpowers/specs/2026-08-08-go2-hardware-bringup-design.md`.

---

### Task 1: `SoftStartRamp`

**Files:**
- Create: `Sources/RobotKitGo2/SoftStartRamp.swift`
- Test: `Tests/RobotKitGo2Tests/SoftStartRampTests.swift`

**Interfaces:**
- Consumes: nothing (pure value type, no dependencies beyond stdlib arithmetic).
- Produces: `SoftStartRamp` with `init(startPose: [Double], targetPose: [Double], rampDuration: Double, startKp: Double, targetKp: Double, kd: Double)` and `func command(elapsed: Double) -> (positions: [Double], kp: Double)`.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/RobotKitGo2Tests/SoftStartRampTests.swift
import Testing

@testable import RobotKitGo2

@Test func atElapsedZeroCommandsExactlyTheStartPose() {
    let ramp = SoftStartRamp(
        startPose: [0.1, 0.2, 0.3], targetPose: [1.0, 2.0, 3.0], rampDuration: 3.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 0)
    #expect(positions == [0.1, 0.2, 0.3])
    #expect(kp == 2.0)
}

@Test func atElapsedEqualToRampDurationCommandsExactlyTheTargetPose() {
    let ramp = SoftStartRamp(
        startPose: [0.1, 0.2, 0.3], targetPose: [1.0, 2.0, 3.0], rampDuration: 3.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 3.0)
    #expect(positions == [1.0, 2.0, 3.0])
    #expect(kp == 20.0)
}

@Test func atHalfwayCommandsTheMidpoint() {
    let ramp = SoftStartRamp(
        startPose: [0.0, 0.0], targetPose: [2.0, 4.0], rampDuration: 2.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 1.0)
    #expect(abs(positions[0] - 1.0) < 1e-9)
    #expect(abs(positions[1] - 2.0) < 1e-9)
    #expect(abs(kp - 11.0) < 1e-9)
}

@Test func elapsedBeyondRampDurationHoldsAtTargetWithNoOvershoot() {
    let ramp = SoftStartRamp(
        startPose: [0.0], targetPose: [1.0], rampDuration: 1.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 100.0)
    #expect(positions == [1.0])
    #expect(kp == 20.0)
}

@Test func negativeElapsedHoldsAtStartWithNoUndershoot() {
    let ramp = SoftStartRamp(
        startPose: [0.0], targetPose: [1.0], rampDuration: 1.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: -5.0)
    #expect(positions == [0.0])
    #expect(kp == 2.0)
}

@Test func kdIsAccessibleAndFixed() {
    let ramp = SoftStartRamp(
        startPose: [0.0], targetPose: [1.0], rampDuration: 1.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    #expect(ramp.kd == 0.5)
}
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter SoftStartRampTests
```
Expected: FAIL to compile — `SoftStartRamp` doesn't exist.

- [ ] **Step 3: Write `SoftStartRamp.swift`**

```swift
// Sources/RobotKitGo2/SoftStartRamp.swift

/// Interpolates commanded joint positions and PD gain from a measured
/// starting pose to a target pose over a fixed time window, ramping `kp`
/// alongside — so the first real-hardware command is a gentle approach to
/// the target rather than an instant, full-gain position jump from whatever
/// pose the robot actually started in.
///
/// `kd` is not ramped: damping doesn't have the same "sudden snap on a large
/// position error" failure mode gain does, so it's held fixed throughout.
public struct SoftStartRamp {
    public let startPose: [Double]
    public let targetPose: [Double]
    public let rampDuration: Double
    public let startKp: Double
    public let targetKp: Double
    public let kd: Double

    public init(
        startPose: [Double], targetPose: [Double], rampDuration: Double,
        startKp: Double, targetKp: Double, kd: Double
    ) {
        precondition(
            startPose.count == targetPose.count,
            "SoftStartRamp: startPose (\(startPose.count)) and targetPose (\(targetPose.count)) "
                + "must have the same count")
        precondition(rampDuration > 0, "SoftStartRamp: rampDuration must be positive, got \(rampDuration)")
        self.startPose = startPose
        self.targetPose = targetPose
        self.rampDuration = rampDuration
        self.startKp = startKp
        self.targetKp = targetKp
        self.kd = kd
    }

    /// Positions and `kp` for `elapsed` seconds since the ramp began.
    /// Progress is clamped to `[0, 1]`, so `elapsed` before 0 holds at the
    /// start pose/gain and `elapsed` beyond `rampDuration` holds exactly at
    /// the target pose/gain — no overshoot past either end.
    public func command(elapsed: Double) -> (positions: [Double], kp: Double) {
        let progress = min(max(elapsed / rampDuration, 0), 1)
        let positions = zip(startPose, targetPose).map { start, target in
            start + (target - start) * progress
        }
        let kp = startKp + (targetKp - startKp) * progress
        return (positions, kp)
    }
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter SoftStartRampTests
```
Expected: PASS (6 tests).

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitGo2/SoftStartRamp.swift Tests/RobotKitGo2Tests/SoftStartRampTests.swift
git commit -m "feat: add SoftStartRamp for gentle real-hardware first motion"
```

---

### Task 2: `JointLimitClamp`

**Files:**
- Create: `Sources/RobotKitGo2/JointLimitClamp.swift`
- Test: `Tests/RobotKitGo2Tests/JointLimitClampTests.swift`

**Interfaces:**
- Consumes: `Go2JointMap.defaultStandPose` (existing, for one sanity-check test).
- Produces: `JointLimitClamp.limits: [(min: Double, max: Double)]` (12 entries, canonical order) and `JointLimitClamp.clamp(_ positions: [Double]) -> [Double]`.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/RobotKitGo2Tests/JointLimitClampTests.swift
import Testing

@testable import RobotKitGo2

@Test func limitsHasTwelveEntries() {
    #expect(JointLimitClamp.limits.count == 12)
}

@Test func frontAndRearThighLimitsDiffer() {
    // Index 1 = FR_thigh (front_hip class), index 7 = RR_thigh (back_hip
    // class) — a regression test against ever "simplifying" these two
    // genuinely-different ranges into one shared thigh range.
    #expect(JointLimitClamp.limits[1].min != JointLimitClamp.limits[7].min)
    #expect(JointLimitClamp.limits[1].max != JointLimitClamp.limits[7].max)
}

@Test func hipLimitIsTheSameOnEveryLeg() {
    for i in [0, 3, 6, 9] {
        #expect(JointLimitClamp.limits[i].min == -1.0472)
        #expect(JointLimitClamp.limits[i].max == 1.0472)
    }
}

@Test func calfLimitIsTheSameOnEveryLeg() {
    for i in [2, 5, 8, 11] {
        #expect(JointLimitClamp.limits[i].min == -2.7227)
        #expect(JointLimitClamp.limits[i].max == -0.83776)
    }
}

@Test func frontThighLimitMatchesTheVerifiedModelValue() {
    for i in [1, 4] {
        #expect(JointLimitClamp.limits[i].min == -1.5708)
        #expect(JointLimitClamp.limits[i].max == 3.4907)
    }
}

@Test func rearThighLimitMatchesTheVerifiedModelValue() {
    for i in [7, 10] {
        #expect(JointLimitClamp.limits[i].min == -0.5236)
        #expect(JointLimitClamp.limits[i].max == 4.5379)
    }
}

@Test func theDefaultStandPoseAlreadyPassesThroughUnchanged() {
    // Sanity check: a known-good, already-shipped pose must never be a
    // value this clamp would alter.
    let positions = Go2JointMap.defaultStandPose
    let clamped = JointLimitClamp.clamp(positions)
    #expect(clamped == positions)
}

@Test func valuesBelowMinimumAreClampedUp() {
    var positions = [Double](repeating: 0, count: 12)
    positions[1] = -10.0  // FR_thigh, min is -1.5708
    let clamped = JointLimitClamp.clamp(positions)
    #expect(clamped[1] == -1.5708)
}

@Test func valuesAboveMaximumAreClampedDown() {
    var positions = [Double](repeating: 0, count: 12)
    positions[7] = 10.0  // RR_thigh, max is 4.5379
    let clamped = JointLimitClamp.clamp(positions)
    #expect(clamped[7] == 4.5379)
}
```

- [ ] **Step 2: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter JointLimitClampTests
```
Expected: FAIL to compile — `JointLimitClamp` doesn't exist.

- [ ] **Step 3: Write `JointLimitClamp.swift`**

```swift
// Sources/RobotKitGo2/JointLimitClamp.swift

/// Clamps commanded joint positions to each joint's known-safe range,
/// independent of whatever the real robot's own firmware enforces — a
/// second, independent layer specifically against bugs in this codebase (a
/// bad interpolation, a NaN) reaching the robot.
public enum JointLimitClamp {
    /// Per-joint `(min, max)` position limits in canonical (Unitree/
    /// firmware: FR, FL, RR, RL) order, read directly from the real
    /// Menagerie `go2.xml` model's `<default class="...">` joint `range`
    /// attributes (verified 2026-08-08 against the actual XML, not from
    /// memory or a derived value): hip (`abduction` class) is ±1.0472 rad on
    /// every leg; thigh differs FRONT vs. REAR (`front_hip` class:
    /// -1.5708...3.4907; `back_hip` class: -0.5236...4.5379 — these are NOT
    /// the same range, and collapsing them to one shared thigh range would
    /// be silently wrong for whichever pair it didn't come from); calf
    /// (`knee` class) is -2.7227...-0.83776 on every leg.
    public static let limits: [(min: Double, max: Double)] = [
        (-1.0472, 1.0472),  // 0: FR_hip
        (-1.5708, 3.4907),  // 1: FR_thigh (front_hip)
        (-2.7227, -0.83776),  // 2: FR_calf
        (-1.0472, 1.0472),  // 3: FL_hip
        (-1.5708, 3.4907),  // 4: FL_thigh (front_hip)
        (-2.7227, -0.83776),  // 5: FL_calf
        (-1.0472, 1.0472),  // 6: RR_hip
        (-0.5236, 4.5379),  // 7: RR_thigh (back_hip)
        (-2.7227, -0.83776),  // 8: RR_calf
        (-1.0472, 1.0472),  // 9: RL_hip
        (-0.5236, 4.5379),  // 10: RL_thigh (back_hip)
        (-2.7227, -0.83776),  // 11: RL_calf
    ]

    public static func clamp(_ positions: [Double]) -> [Double] {
        precondition(
            positions.count == limits.count,
            "JointLimitClamp: expected \(limits.count) positions, got \(positions.count)")
        return zip(positions, limits).map { position, limit in
            min(max(position, limit.min), limit.max)
        }
    }
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter JointLimitClampTests
```
Expected: PASS (8 tests).

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitGo2/JointLimitClamp.swift Tests/RobotKitGo2Tests/JointLimitClampTests.swift
git commit -m "feat: add JointLimitClamp with verified real Go2 joint ranges"
```

---

### Task 3: `Watchdog`

**Files:**
- Create: `Sources/RobotKitGo2/Watchdog.swift`
- Test: `Tests/RobotKitGo2Tests/WatchdogTests.swift`

**Interfaces:**
- Consumes: `Foundation.Date` (for the default, non-test clock only).
- Produces: `Watchdog` (a class) with `init(timeout: Double, now: @escaping () -> Double = { Date().timeIntervalSinceReferenceDate })`, `func heartbeat()`, `var isStale: Bool`.

- [ ] **Step 1: Write the failing tests**

```swift
// Tests/RobotKitGo2Tests/WatchdogTests.swift
import Testing

@testable import RobotKitGo2

@Test func isNotStaleImmediatelyAfterConstruction() {
    let clock = 0.0
    let watchdog = Watchdog(timeout: 0.25, now: { clock })
    #expect(watchdog.isStale == false)
}

@Test func becomesStaleAfterTimeoutElapsesWithNoHeartbeat() {
    final class Clock { var value = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    clock.value = 0.3
    #expect(watchdog.isStale == true)
}

@Test func staysFreshExactlyAtTheTimeoutBoundary() {
    final class Clock { var value = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    clock.value = 0.25
    #expect(watchdog.isStale == false)  // "> timeout", not ">="
}

@Test func heartbeatResetsTheStaleClock() {
    final class Clock { var value = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    clock.value = 0.2
    watchdog.heartbeat()
    clock.value = 0.4
    #expect(watchdog.isStale == false)  // only 0.2s since the heartbeat at t=0.2
    clock.value = 0.46
    #expect(watchdog.isStale == true)  // 0.26s since heartbeat, past the 0.25s timeout
}
```

Note: the second, third, and fourth tests use a small mutable `Clock` class instead of a plain `var` captured by the `now` closure, because a `@Test func`'s local `var` captured by an `@escaping` closure requires the same `inout`-capture workaround — using a reference type sidesteps that cleanly and is the simplest correct pattern here.

- [ ] **Step 2: Run the tests to verify they fail**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter WatchdogTests
```
Expected: FAIL to compile — `Watchdog` doesn't exist.

- [ ] **Step 3: Write `Watchdog.swift`**

```swift
// Sources/RobotKitGo2/Watchdog.swift
import Foundation

/// Detects when incoming robot state has gone stale — no new update within
/// `timeout` seconds — so a control loop can stop commanding rather than
/// continuing to act on old information. A second, independent layer
/// alongside whatever command-timeout behavior the real robot's own
/// firmware has; this codebase's own protection should not depend on
/// firmware behavior it did not itself verify.
public final class Watchdog {
    public let timeout: Double
    private var lastHeartbeat: Double
    private let now: () -> Double

    /// `now` is injectable so tests can control elapsed time directly
    /// rather than sleeping in real wall-clock time.
    public init(timeout: Double, now: @escaping () -> Double = { Date().timeIntervalSinceReferenceDate }) {
        precondition(timeout > 0, "Watchdog: timeout must be positive, got \(timeout)")
        self.timeout = timeout
        self.now = now
        self.lastHeartbeat = now()
    }

    /// Call every time a new state update arrives.
    public func heartbeat() {
        lastHeartbeat = now()
    }

    /// `true` once more than `timeout` seconds have passed since the last
    /// `heartbeat()` call (or since construction, if none has happened yet).
    public var isStale: Bool {
        now() - lastHeartbeat > timeout
    }
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter WatchdogTests
```
Expected: PASS (4 tests).

- [ ] **Step 5: Run the full `RobotKitGo2Tests` suite to confirm no regression**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter RobotKitGo2Tests
```
Expected: PASS (all pre-existing tests plus the 18 new ones from Tasks 1-3).

- [ ] **Step 6: Commit**

```bash
git add Sources/RobotKitGo2/Watchdog.swift Tests/RobotKitGo2Tests/WatchdogTests.swift
git commit -m "feat: add Watchdog for stale-state detection"
```

---

### Task 4: `go2-observe`

**Files:**
- Modify: `Package.swift`
- Create: `Sources/go2-observe/main.swift`

**Interfaces:**
- Consumes: `ROS2Transport` (`RobotKitROS2`), `Go2Adapter`, generated `LowState` (`RobotKitGo2`), `RobotTime` (`RobotKit`).
- Produces: the `go2-observe` executable with `--domain <id>` (default `0`) and `--topic-state <name>` (default `lowstate`).

- [ ] **Step 1: Add the `Go2Observe` target**

In `Package.swift`, append to the unconditional `targets` array (after the existing `Go2PolicyDemo` entry):

```swift
    .executableTarget(
        name: "Go2Observe",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-observe"),
```

And to the unconditional `products` array (after `go2-policy-demo`):

```swift
    .executable(name: "go2-observe", targets: ["Go2Observe"]),
```

- [ ] **Step 2: Write `go2-observe/main.swift`**

```swift
// Sources/go2-observe/main.swift
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// Passive, read-only connectivity check against a real (or loopback) Go2:
// subscribes to LowState and prints a low-rate summary. NEVER constructs or
// publishes a LowCmd — there is no code path here that could command the
// robot, not just "isn't used." This is the first step of the hardware
// bring-up checklist: prove DDS discovery and message decoding work before
// anything is ever sent.

let arguments = Array(CommandLine.arguments.dropFirst())
var domainId: UInt32 = 0
var stateTopic = "lowstate"
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = UInt32(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    default: break
    }
    index += 1
}

print("[go2-observe] connecting (domain \(domainId), topic '\(stateTopic)')...")
let transport = try await ROS2Transport(
    nodeName: "go2_observe", transport: .ddsMulticast(domainId: domainId))
let states = try await transport.subscribe(LowState.self, topic: stateTopic)

let adapter = Go2Adapter()
var lastPrint: Double = 0
let printInterval: Double = 0.5

for await state in states {
    let now = Date().timeIntervalSinceReferenceDate
    guard now - lastPrint >= printInterval else { continue }
    lastPrint = now

    let observation = adapter.observation(from: state, stamp: RobotTime(seconds: now))
    let positions = observation.joints.map { String(format: "%.3f", $0.position) }.joined(separator: ", ")
    let q = observation.imu.orientation
    let contacts = observation.contacts.filter(\.inContact).count
    print("""
        [go2-observe] joints=[\(positions)] \
        quat=(w:\(String(format: "%.2f", q.0)), x:\(String(format: "%.2f", q.1)), \
        y:\(String(format: "%.2f", q.2)), z:\(String(format: "%.2f", q.3))) \
        contacts=\(contacts)/4
        """)
}

print("[go2-observe] state stream ended.")
await transport.shutdown()
```

- [ ] **Step 3: Build**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
```
Expected: succeeds. No `MUJOCO_RL_DEMO=1` needed — this target has no MLX or MuJoCo dependency at all.

- [ ] **Step 4: Manually verify against a real simulated DDS peer, and against no peer**

`go2-demo --mode loopback` already publishes genuine `LowState` over real DDS
on domain `0`, topic `lowstate` (and subscribes `lowcmd`) — the same domain
and topics `go2-observe` defaults to. Running `go2-observe` alongside it is a
real smoke test with actual simulated robot data flowing over the wire, not
just an idle/timeout check — this is the "also runnable against the existing
`RobotKitSim.Go2Simulator` loopback path" pre-hardware smoke test the design
calls for, using `go2-demo`'s own existing loopback harness as the
simulated peer rather than building a new one.

In one terminal:
```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-demo --mode loopback --steps 100000
```
In a second terminal, while that's running:
```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
timeout 5 swift run go2-observe || true
```
Expected: `go2-observe` prints joint/quat/contact lines with plausible,
changing values (the simulator's `StandController` holding a stand pose) —
not just the "connecting..." line with nothing after. `go2-observe` only
ever subscribes here; it has no effect on the loopback run alongside it.
Then stop the `go2-demo --mode loopback` process (Ctrl-C).

Separately, confirm the no-peer path is also clean:
```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
timeout 5 swift run go2-observe --domain 88 || true
```
Expected: prints the "connecting..." line, then waits (no `LowState` ever
arrives on an unused domain), and is killed cleanly by `timeout` after 5
seconds with no crash, no hang requiring `kill -9`, no stack trace.

- [ ] **Step 5: Commit**

```bash
git add Package.swift Sources/go2-observe
git commit -m "feat: add go2-observe, a passive real-Go2 connectivity check"
```

---

### Task 5: `go2-hardware-bringup` and the bring-up checklist

**Files:**
- Modify: `Package.swift`
- Create: `Sources/go2-hardware-bringup/main.swift`
- Create: `docs/go2-hardware-bringup-checklist.md`

**Interfaces:**
- Consumes: `SoftStartRamp`, `JointLimitClamp`, `Watchdog` (Tasks 1-3), `Go2JointMap.defaultStandPose`, `Go2Adapter` (existing), `ROS2Transport` (existing), `RobotTime`/`JointTarget`/`RobotCommand` (existing).
- Produces: the `go2-hardware-bringup` executable with `--domain <id>` (default `0`), `--topic-state <name>` (default `lowstate`), `--topic-command <name>` (default `lowcmd`). And the checklist document.

This task reuses `go2-demo`'s own proven concurrency shape for its control loop — a separate reader task storing the latest state in an actor, and a main loop on its own timer — specifically because a `for await state in states` loop blocks waiting for the next message and would never notice a stale-state or Ctrl-C condition if state genuinely stopped arriving. Decoupling "receiving" from "sending" (as `go2-demo`'s `loopback` mode already does) means the main loop's own timer checks the watchdog and the stop flag on every tick, independent of whether new state has arrived.

- [ ] **Step 1: Add the `Go2HardwareBringup` target**

In `Package.swift`, append to the unconditional `targets` array (after the `Go2Observe` entry from Task 4):

```swift
    .executableTarget(
        name: "Go2HardwareBringup",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-hardware-bringup"),
```

And to the unconditional `products` array (after `go2-observe`):

```swift
    .executable(name: "go2-hardware-bringup", targets: ["Go2HardwareBringup"]),
```

- [ ] **Step 2: Write `go2-hardware-bringup/main.swift`**

```swift
// Sources/go2-hardware-bringup/main.swift
import Dispatch
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// The one and only real-hardware motion this bring-up performs: read the
// robot's actual current pose from its first real LowState, then softly
// ramp to Go2JointMap.defaultStandPose over rampDuration seconds (position
// AND kp both ramped — see SoftStartRamp's doc comment for why), clamp
// every commanded position through JointLimitClamp regardless of what the
// ramp computes, and stop publishing (rather than send one more command) the
// instant Ctrl-C is pressed or LowState goes stale. This is deliberately
// the ONLY behavior this binary has — no mode flag, no other controller.

let arguments = Array(CommandLine.arguments.dropFirst())
var domainId: Int = 0
var stateTopic = "lowstate"
var commandTopic = "lowcmd"
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--topic-command": index += 1; if index < arguments.count { commandTopic = arguments[index] }
    default: break
    }
    index += 1
}

let rampDuration = 3.0
let startKp = 2.0
let targetKp = 20.0
let kd = 0.5
let watchdogTimeout = 0.25
let connectDeadline = 10.0

// A monotonic time source shared by the ramp's elapsed-time computation and
// the Watchdog's staleness check, so a wall-clock step (e.g. an NTP
// correction while joining the robot's WiFi network) can't jump `elapsed`
// past `rampDuration` on the next tick (collapsing the soft-start ramp into
// an instant full-gain jump) or perturb watchdog staleness detection.
// `ContinuousClock` doesn't stop across sleep either, which is irrelevant
// here but harmless.
let monotonicClock = ContinuousClock()
let monotonicClockStart = monotonicClock.now
func monotonicSeconds() -> Double {
    let elapsed = monotonicClock.now - monotonicClockStart
    return Double(elapsed.components.seconds)
        + Double(elapsed.components.attoseconds) / 1e18
}

/// Set by the SIGINT handler; checked once per main-loop tick so Ctrl-C
/// stops publishing and exits cleanly instead of killing the process
/// mid-command. A plain `NSLock`-guarded flag rather than an `actor`,
/// because a raw C signal handler (via `DispatchSource`, below) can't
/// `await` — it needs synchronous, immediate mutation.
final class StopFlag: @unchecked Sendable {
    private let lock = NSLock()
    private var value = false
    func set() { lock.lock(); value = true; lock.unlock() }
    func isSet() -> Bool { lock.lock(); defer { lock.unlock() }; return value }
}
let stopFlag = StopFlag()

// `signal(SIGINT, SIG_IGN)` first, so the default disposition (immediate
// process termination) never fires before DispatchSource gets a chance to
// run its handler — a well-known gotcha with Swift's Dispatch-based signal
// handling. The dispatch source's handler runs on the main queue, safely
// able to call into `stopFlag` without any of the async-signal-safety
// restrictions a raw `signal()` callback would be under.
signal(SIGINT, SIG_IGN)
let sigintSource = DispatchSource.makeSignalSource(signal: SIGINT, queue: .main)
sigintSource.setEventHandler {
    print("\n[go2-hardware-bringup] Ctrl-C received — stopping.")
    stopFlag.set()
}
sigintSource.resume()

print("[go2-hardware-bringup] connecting (domain \(domainId))...")
let transport = try await ROS2Transport(
    nodeName: "go2_hardware_bringup", transport: .ddsMulticast(domainId: domainId))
let states = try await transport.subscribe(LowState.self, topic: stateTopic)

/// Holds the most recently received state. An actor because the reader
/// task and the main loop below are different concurrency domains — a
/// plain `var` would be a data race Swift 6 rejects. Mirrors the
/// `LatestCommand` pattern `go2-demo`'s own `loopback` mode already uses.
actor LatestState {
    private var value: LowState?
    func store(_ state: LowState) { value = state }
    func current() -> LowState? { value }
}
let latestState = LatestState()
let adapter = Go2Adapter()
let watchdog = Watchdog(timeout: watchdogTimeout, now: monotonicSeconds)

let readerTask = Task {
    for await state in states {
        await latestState.store(state)
        watchdog.heartbeat()
    }
}

print("[go2-hardware-bringup] waiting for LowState — Ctrl-C to stop at any time.")

var ramp: SoftStartRamp?
var rampStart: Double = 0
let connectStart = monotonicSeconds()
var didLogPublishFailure = false

while !stopFlag.isSet() {
    guard let state = await latestState.current() else {
        // No LowState has ever arrived yet. DDS discovery over real WiFi
        // routinely takes longer than the watchdog's 250ms staleness
        // timeout, so — unlike the post-connect phase below — we do NOT
        // consult `watchdog.isStale` here; that would (and did) fire
        // before discovery could possibly complete. Instead we give
        // discovery a much more generous, separate deadline.
        if monotonicSeconds() - connectStart > connectDeadline {
            print(
                "[go2-hardware-bringup] never received a LowState within \(Int(connectDeadline))s — "
                    + "DDS discovery did not complete. Check --domain and --topic-state match the "
                    + "robot's actual configuration.")
            break
        }
        try? await Task.sleep(for: .milliseconds(20))
        continue
    }
    // Only now — after at least one LowState has actually been received —
    // does the watchdog's staleness check apply, for detecting a stream
    // that goes stale mid-ramp. By this point `watchdog.heartbeat()` has
    // already fired at least once (the reader task calls it immediately
    // after storing this very state), so `isStale` is meaningful here.
    if watchdog.isStale {
        print(
            "[go2-hardware-bringup] no LowState received in over \(watchdogTimeout)s — "
                + "stream went stale mid-run — stopping.")
        break
    }

    let now = monotonicSeconds()
    let observation = adapter.observation(from: state, stamp: RobotTime(seconds: now))

    let activeRamp: SoftStartRamp
    if let existing = ramp {
        activeRamp = existing
    } else {
        let startPose = observation.joints.map(\.position)
        print("[go2-hardware-bringup] starting pose: \(startPose)")
        activeRamp = SoftStartRamp(
            startPose: startPose, targetPose: Go2JointMap.defaultStandPose, rampDuration: rampDuration,
            startKp: startKp, targetKp: targetKp, kd: kd)
        ramp = activeRamp
        rampStart = now
        print("[go2-hardware-bringup] ramping to stand pose over \(rampDuration)s.")
    }

    let elapsed = now - rampStart
    let (rawPositions, kp) = activeRamp.command(elapsed: elapsed)
    let positions = JointLimitClamp.clamp(rawPositions)
    let targets = positions.map { JointTarget(position: $0, kp: kp, kd: kd) }
    let command = RobotCommand(stamp: RobotTime(seconds: now), joints: targets)
    let lowCmd = adapter.lowCmd(from: command)
    do {
        try await transport.publish(lowCmd, topic: commandTopic)
        didLogPublishFailure = false
    } catch {
        // Log only the first failure (or the first after a successful
        // publish) so a publish failure is distinguishable from "robot is
        // ignoring us" or "wrong topic" — without flooding the terminal at
        // 50Hz if every publish keeps failing.
        if !didLogPublishFailure {
            print("[go2-hardware-bringup] publish to \(commandTopic) failed: \(error)")
            didLogPublishFailure = true
        }
    }
    try? await Task.sleep(for: .milliseconds(20))  // 50 Hz
}

readerTask.cancel()
print("[go2-hardware-bringup] stopped publishing. Exiting.")
await transport.shutdown()
```

- [ ] **Step 3: Build**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
```
Expected: succeeds.

- [ ] **Step 4: Manually verify graceful behavior with no DDS peer present**

Unlike `go2-observe` (Task 4, Step 4), `go2-hardware-bringup` is not smoke-
tested against `go2-demo --mode loopback`: that harness's own `controlTask`
already publishes `LowCmd` on `lowcmd` for its own `StandController`, so
running `go2-hardware-bringup` alongside it would create two commanders
racing to publish the same topic — not a clean test of this binary in
isolation. Building a dedicated simulator-only DDS peer with no competing
controller isn't part of the approved design; the checklist's own manual,
supervised run against the real robot (or a future dedicated fixture, if
ever needed) is where this binary's full command-publishing path gets
proven end-to-end.

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
timeout 5 swift run go2-hardware-bringup --domain 88 || true
```
Expected: prints "connecting..." and "waiting for LowState...", then is killed cleanly by `timeout` after 5 seconds — no crash, no `kill -9` needed. Separately, run it again and confirm Ctrl-C works before the 5-second timeout:
```bash
swift run go2-hardware-bringup --domain 88
# (press Ctrl-C after a couple of seconds)
```
Expected: prints "Ctrl-C received — stopping." and "stopped publishing. Exiting." then returns to the shell prompt promptly (no hang). This confirms the SIGINT handling and the "no peer" idle path both work correctly — the full command-publishing path can only be verified against a real (or the bring-up checklist's) `LowState` source, which this task's manual step cannot safely fabricate.

- [ ] **Step 5: Write the bring-up checklist**

```markdown
# Go2 hardware bring-up checklist

Read this whole document before starting. Every step assumes the previous
one succeeded — do not skip ahead.

## 1. Physical check

- [ ] The robot is on a stand (feet off the ground) or in a clear, open area
      with no people or obstacles nearby it could contact if it moved
      unexpectedly.
- [ ] You know where the physical means of cutting power is, and it's within
      reach for the entire duration of this checklist.
- [ ] You will watch the robot continuously during step 4 — not the
      terminal, the robot.

## 2. Network check

- [ ] `ping woof.local` succeeds from this machine.
- [ ] This machine and the robot are confirmed on the same WiFi network.

## 3. Observe-only connectivity check (zero risk — never publishes)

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
- [ ] If nothing prints after a few seconds: STOP. Do not proceed to step 4.
      DDS discovery isn't completing — check the domain ID
      (`--domain <id>`, default `0`) and topic names
      (`--topic-state`, default `lowstate`) against what the robot is
      actually configured to use, and the network path from step 2, before
      trying again.

## 4. First real motion (the actual bring-up)

Only proceed here once step 3 fully checks out.

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-hardware-bringup
```

- [ ] You are watching the robot, not the terminal.
- [ ] One hand is near the physical means of cutting power.
- [ ] If anything looks wrong — unexpected motion, unexpected sound, any
      hesitation on your part about whether it looks right — press Ctrl-C
      immediately, or cut power if Ctrl-C doesn't stop it fast enough.
- [ ] The tool prints the pose it read as the starting point, then ramps to
      the stand pose over ~3 seconds, then holds.

## 5. After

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
```

- [ ] **Step 6: Run the full test suite to confirm no regression**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
swift test --skip MLXPolicyTrainingTests
```
Expected: both succeed, no regressions.

- [ ] **Step 7: Commit**

```bash
git add Package.swift Sources/go2-hardware-bringup docs/go2-hardware-bringup-checklist.md
git commit -m "feat: add go2-hardware-bringup with soft-start ramp, watchdog, and e-stop"
```
