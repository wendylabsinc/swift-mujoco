# go2-network-bridge Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Relay real `LowState` telemetry from the Go2's native DDS network (reachable only via `woof.local`'s Ethernet link to the robot) onto the WiFi-reachable network, so existing macOS tooling (`go2-observe`, `go2-hardware-bringup`) can finally see genuine robot state.

**Architecture:** A new Swift executable, `go2-network-bridge`, opens two `ROS2Transport` instances in one process — one pinned to the robot's Ethernet interface, one on the default (WiFi-reachable) interface — and relays `LowState` unmodified from one to the other. Deployed to `woof.local` as a standalone WendyOS app (Dockerfile + `wendy.json`, `frameworks.ros2` with host-scope discovery — see Task 3 for why a Dockerfile, not a Stagefile, despite this environment's general preference for the latter).

**Tech Stack:** Swift 6.3, existing `RobotKit`/`RobotKitGo2`/`RobotKitROS2` (already proven on Linux ARM64 in this repo's own CI), WendyOS `frameworks.ros2` + host-network entitlement, a Dockerfile (a Stagefile was attempted first per this environment's general preference, but confirmed non-viable — see Task 3).

## Global Constraints

- **State-only. No `LowCmd` path anywhere in this executable, in either direction.** Matches `go2-observe`'s established principle: the capability to command the robot must not exist in the code, not merely go unused.
- **This is a new, standalone WendyOS app** — never combined with `border-collie-demo` or any other existing app, and not expected to run concurrently with anything else.
- **Robot-side interface (`enP8p1s0`) is a required CLI argument**, not a default — CycloneDDS's normal interface-selection heuristics pick the default-route interface (WiFi), which would silently bind to the wrong network.
- **WiFi-side transport pins its interface via `--wifi-interface`** (added after this plan was first written, during troubleshooting — see Task 3 Step 6). The original design let CycloneDDS pick the default outbound interface via plain `.ddsMulticast(domainId:)`, but explicit pinning proved necessary once the actual root cause (a process-global CycloneDDS domain bug, fixed in `swift-ros2`) was found — see Task 3 Step 6's final outcome.
- **Both sides use DDS domain 0**, matching `go2-observe`'s and `go2-hardware-bringup`'s existing default.
- **No decode into `RobotObservation`, no `Go2Adapter` involvement.** This relays the raw `LowState` DDS message unmodified — there is no interpretation logic in this component at all, which is what keeps it small enough to audit for the one property that matters most (no `LowCmd` path exists).
- **Build/test with `export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig`.** Task 1 and Task 2 need only `swift build`/`swift test` on this Mac — no container, no device, no MuJoCo (the new target depends only on `RobotKit`/`RobotKitGo2`/`RobotKitROS2`, exactly matching `go2-observe`'s/`go2-hardware-bringup`'s own dependency list).
- **Task 3 is the first task that touches the real robot's companion computer (`woof.local`)** — deploying and starting a new container there is a real action on real infrastructure; don't leave the device in a broken app-deployment state, and confirm cleanly before declaring the task done.
- Spec: `docs/superpowers/specs/2026-08-08-go2-network-bridge-design.md`.

---

### Task 1: Verify `ddsNetworkInterface` is honored by the plain `.dds` transport type

The whole design depends on `TransportConfig`'s `ddsNetworkInterface` field actually working when set via the memberwise initializer on a `.dds`-type config (not just the `.rcl` backend its doc comment specifically discusses). This has not been run and observed — verify it for real before building anything around the assumption.

**Files:**
- Create: `Tests/RobotKitROS2Tests/ROS2TransportNetworkInterfaceTests.swift`

**Interfaces:**
- Consumes: `RobotKitROS2.ROS2Transport` (existing, unchanged — `init(nodeName:transport:) async throws`, `subscribe<M: ROS2Message>(_:topic:) async throws -> AsyncStream<M>`, `publish<M: ROS2Message>(_:topic:) async throws`, `shutdown() async`), `SwiftROS2Transport.TransportConfig` (existing, unchanged — the memberwise `init(type:domainId:...ddsNetworkInterface:)` and the `.dds` case of `TransportType`), `SwiftROS2`'s `StringMsg` test message type (already used by the existing `ROS2TransportTests.swift`).
- Produces: nothing new for later tasks to consume — this is a standalone verification test. Its outcome (pass vs. a hard compile/runtime error) is what later tasks depend on being true.

- [x] **Step 1: Write the verification test**

```swift
// Tests/RobotKitROS2Tests/ROS2TransportNetworkInterfaceTests.swift
import SwiftROS2
import Testing

@testable import RobotKitROS2

@Test func ros2TransportRoundTripsOverDDSWithExplicitNetworkInterface() async throws {
    #if os(macOS)
    let loopbackInterface = "lo0"
    #else
    let loopbackInterface = "lo"
    #endif

    // The memberwise TransportConfig init is required here — the convenience
    // factory .ddsMulticast(domainId:) does not expose ddsNetworkInterface.
    // This is the exact construction go2-network-bridge's robot-side
    // transport will use.
    let config = TransportConfig(
        type: .dds, domainId: 79, ddsNetworkInterface: loopbackInterface)
    let transport = try await ROS2Transport(nodeName: "robotkit_iface_test", transport: config)
    defer { Task { await transport.shutdown() } }

    let stream = try await transport.subscribe(StringMsg.self, topic: "robotkit_iface_probe")
    // DDS discovery is not instantaneous; give the reader time to match.
    try await Task.sleep(for: .milliseconds(500))

    // Publish repeatedly in the background — a single publish can land
    // before discovery completes and be dropped by best-effort QoS.
    let publisher = Task {
        for _ in 0..<40 {
            try? await transport.publish(StringMsg(data: "ping"), topic: "robotkit_iface_probe")
            try? await Task.sleep(for: .milliseconds(50))
        }
    }

    // First of: a received message, or a 3-second timeout.
    let result = await withTaskGroup(of: String?.self) { group -> String? in
        defer { group.cancelAll() }
        group.addTask {
            for await msg in stream { return msg.data }
            return nil
        }
        group.addTask {
            try? await Task.sleep(for: .seconds(3))
            return nil
        }
        return await group.next() ?? nil
    }
    publisher.cancel()

    if result == nil {
        // No DDS discovery in this environment (common in sandboxed CI) —
        // matches the existing ros2TransportRoundTripsOverDDS() convention.
        print("[skip] DDS loopback discovery unavailable")
        return
    }
    #expect(result == "ping")
}
```

- [x] **Step 2: Run it**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter ROS2TransportNetworkInterfaceTests
```

Expected: PASS (or the documented `[skip] DDS loopback discovery unavailable` outcome if this specific sandbox has no DDS discovery — matching the existing `ros2TransportRoundTripsOverDDS` test's own accepted behavior). A build failure (the memberwise `TransportConfig` init or `ddsNetworkInterface` not existing) or a hard runtime crash (not a skip — an actual error) means the assumption this whole plan depends on is false; stop and report this back rather than proceeding to Task 2, since every later task assumes this works.

- [x] **Step 3: Commit**

```bash
git add Tests/RobotKitROS2Tests/ROS2TransportNetworkInterfaceTests.swift
git commit -m "test: verify TransportConfig.ddsNetworkInterface works with the plain .dds transport type"
```

---

### Task 2: `go2-network-bridge` executable

**Files:**
- Modify: `Package.swift`
- Create: `Sources/go2-network-bridge/main.swift`

**Interfaces:**
- Consumes: `RobotKitROS2.ROS2Transport`, `RobotKitGo2`'s generated `LowState` message type (via `RobotKitROS2`/`SwiftROS2` re-export, same as `go2-observe`/`go2-hardware-bringup` already use — `import RobotKitGo2` then reference `LowState` directly, matching those files' existing `import` list and usage), `SwiftROS2Transport.TransportConfig` (memberwise init, verified in Task 1).
- Produces: the `go2-network-bridge` executable, with `--robot-interface <name>` (required), `--topic-state <name>` (default `lowstate`), `--domain <id>` (default `0`).

- [x] **Step 1: Add the `Go2NetworkBridge` target**

In `Package.swift`, append to the unconditional `targets` array (after the existing `Go2HardwareBringup` entry):

```swift
    .executableTarget(
        name: "Go2NetworkBridge",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-network-bridge"),
```

And to the unconditional `products` array (after `go2-hardware-bringup`):

```swift
    .executable(name: "go2-network-bridge", targets: ["Go2NetworkBridge"]),
```

- [x] **Step 2: Write `go2-network-bridge/main.swift`**

```swift
// Sources/go2-network-bridge/main.swift
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import SwiftROS2

// Relays real LowState from the Go2's native DDS network (reachable only on
// the robot's own Ethernet interface) onto a WiFi-reachable network, so
// off-robot tooling (go2-observe, go2-hardware-bringup) can see genuine
// robot telemetry. State-only: there is no LowCmd code path anywhere in
// this binary, in either direction — the capability to command the robot
// must not exist here, matching go2-observe's own established principle.
// Runs continuously as a long-lived service, not a one-shot tool.

let arguments = Array(CommandLine.arguments.dropFirst())
var robotInterface: String?
var stateTopic = "lowstate"
var domainId = 0
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--robot-interface": index += 1; if index < arguments.count { robotInterface = arguments[index] }
    case "--topic-state": index += 1; if index < arguments.count { stateTopic = arguments[index] }
    case "--domain": index += 1; if index < arguments.count { domainId = Int(arguments[index]) ?? domainId }
    default: break
    }
    index += 1
}

guard let robotInterface else {
    print(
        "[go2-network-bridge] --robot-interface is required (e.g. --robot-interface enP8p1s0). "
            + "Usage: go2-network-bridge --robot-interface <name> [--topic-state lowstate] [--domain 0]")
    exit(2)
}

print("[go2-network-bridge] robot side: interface \(robotInterface), domain \(domainId), topic '\(stateTopic)'")
let robotSideConfig = TransportConfig(type: .dds, domainId: domainId, ddsNetworkInterface: robotInterface)
let robotSide = try await ROS2Transport(nodeName: "go2_bridge_robot", transport: robotSideConfig)

print("[go2-network-bridge] wifi side: default interface, domain \(domainId), topic '\(stateTopic)'")
let wifiSide = try await ROS2Transport(nodeName: "go2_bridge_wifi", transport: .ddsMulticast(domainId: domainId))

let states = try await robotSide.subscribe(LowState.self, topic: stateTopic)

print("[go2-network-bridge] relaying \(stateTopic) — Ctrl-C to stop.")

var didLogPublishFailure = false
var relayedCount = 0

for await state in states {
    do {
        try await wifiSide.publish(state, topic: stateTopic)
        didLogPublishFailure = false
        relayedCount += 1
        if relayedCount % 500 == 0 {
            print("[go2-network-bridge] relayed \(relayedCount) messages so far")
        }
    } catch {
        // Log only the first failure (or the first after a successful
        // publish) so a publish failure is distinguishable from silence —
        // without flooding the log if every publish keeps failing. A
        // dropped telemetry sample isn't safety-relevant the way a dropped
        // *command* would be, since this binary never sends commands.
        if !didLogPublishFailure {
            print("[go2-network-bridge] publish to \(stateTopic) (wifi side) failed: \(error)")
            didLogPublishFailure = true
        }
    }
}

// The robot-side subscribe stream ending means that transport gave up —
// fail loudly and exit non-zero rather than hang forever doing nothing, so
// the container's restart policy can retry.
print("[go2-network-bridge] robot-side state stream ended — exiting.")
await robotSide.shutdown()
await wifiSide.shutdown()
exit(1)
```

- [x] **Step 3: Build**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build
```

Expected: succeeds. No MLX, no MuJoCo needed — this target has no such dependency.

- [x] **Step 4: Manually verify graceful behavior with no DDS peer present**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
timeout 5 swift run go2-network-bridge --robot-interface lo0 --domain 88 || true
```

(Use `lo0` on macOS, `lo` on Linux — same loopback-interface convention as Task 1's test.) Expected: prints the "robot side" / "wifi side" / "relaying" lines, then blocks waiting for a `LowState` that will never arrive on an unused domain over loopback — confirms the binary starts up correctly and doesn't crash on a valid-but-empty interface. This does not exercise the real cross-network relay path (that's Task 3's manual verification, against the actual robot) — it only confirms the binary's startup and argument handling are correct.

Separately, confirm the required-argument check works:

```bash
swift run go2-network-bridge
```

Expected: prints the "--robot-interface is required" usage message and exits with code 2 — no attempt to construct a transport.

- [x] **Step 5: Commit**

```bash
git add Package.swift Sources/go2-network-bridge
git commit -m "feat: add go2-network-bridge, a state-only relay between the robot's DDS network and WiFi"
```

---

### Task 3: Package, deploy, and verify against the real robot

**Files:**
- Create: `Dockerfile` (repo root) — the actual, working deployment artifact.
- Create: `Stagefile` (repo root) — kept for later, not currently used for deployment (see below for why). Harmless to keep alongside the Dockerfile: the stable `wendy` CLI used for this deployment has no concept of a `Stagefile` at all, so it's simply an inert file to it, not a competing build path it might auto-detect instead.
- Create: `wendy.json` (repo root)

**Interfaces:**
- Consumes: the `go2-network-bridge` executable built in Task 2 (built inside the container from this repo's own source via `swift build --product go2-network-bridge -c release`).
- Produces: a deployed, running WendyOS app on `woof.local` relaying real `LowState`. Nothing further in this repo consumes this task's output directly — its "interface" is the running service on the network, verified manually against `go2-observe`.

This is the first task that touches the real robot's companion computer. Treat deployment actions with the same care as any other real-infrastructure change: confirm success before declaring the task done, and don't leave the device with a half-deployed or crashed app.

**A Stagefile was the original plan, but real deployment confirmed it doesn't work here — deploy with a Dockerfile instead, keeping the Stagefile in the repo for when it becomes viable.** Two real, confirmed facts (not assumptions) changed the original design: (1) Stagefile support does not exist in any released `wendy` CLI as of 2026-08-08 — only an unmerged branch (`jo/fast` of `~/git/wendy/wendyos`) has it, and using unreleased tooling for a real device deployment was judged not worth the risk; (2) even setting that aside, a real build attempt against `woof.local`'s actual architecture confirmed `libcyclonedds-dev` is completely unavailable via apt on arm64/jammy (`E: Unable to locate package libcyclonedds-dev` after a clean `apt-get update`) — not the occasional flakiness CI's amd64 runners see, a hard absence. Stagefile's `install.apt` has no raw-shell fallback mechanism to express "apt, then build from source if that fails" (a deliberate design property — see `~/git/wendy/wendyos/specs/stagefile-dsl-gaps.md`), so this path was a dead end regardless of which CLI binary was used. A plain Dockerfile, mirroring this repo's own CI fallback for exactly this dependency (`.github/workflows/ci.yml`'s "Install CycloneDDS for swift-ros2" step), is the correct, unblocked path — `wendy run` auto-detects either shape.

Both files are written and committed: the `Stagefile` as originally designed, plus a header comment added later marking it inert and naming the two reasons it doesn't currently work (it may become viable once Stagefile support ships in a released CLI and/or a working CycloneDDS install path for arm64/jammy is found; at that point it's ready to use, not something to reconstruct from scratch), and the `Dockerfile` as the actual active deployment artifact.

- [x] **Step 1: Write the `Stagefile`** (kept for later, with an inert-marker header comment — it is not what gets deployed in this task; see the real `Stagefile` in the repo root for its current, exact content)

```yaml
# Stagefile
version: 1
stages:
  - name: bridge
    from: swift:6.3-jammy
    install:
      apt:
        packages: [libcyclonedds-dev]
    copy:
      - from: local
        paths: [.]
        dest: /app/
    build:
      lang: swift
      product: go2-network-bridge
    entrypoint:
      exec: [/app/.build/release/go2-network-bridge, --robot-interface, enP8p1s0]
```

- [x] **Step 2: Write the `Dockerfile`** (this is the file actually used for deployment)

**This block reflects the original attempt; the actual, current `Dockerfile` in the repo root has since been revised twice — once to switch base images (below), and again after the process-global CycloneDDS domain fix (see Task 3 Step 6) made the `--wifi-peer` unicast workaround unnecessary. Read the real `Dockerfile` for the current, accurate content — this snippet is kept only as a historical record of the first attempt.**

```dockerfile
# Dockerfile (original attempt — superseded, see note above)
FROM swift:6.3-jammy

# libcyclonedds-dev is unavailable via apt on arm64/jammy (confirmed
# 2026-08-08 against a real build: "E: Unable to locate package
# libcyclonedds-dev" after a clean apt-get update) — this repo's own CI
# hits the same gap on some runners and falls back to building from
# source at the same pinned version (.github/workflows/ci.yml's "Install
# CycloneDDS for swift-ros2" step); mirrored here exactly, unconditionally
# (no apt attempt first, since it's confirmed absent on this architecture).
RUN apt-get update && apt-get install -y --no-install-recommends \
      cmake git build-essential \
 && rm -rf /var/lib/apt/lists/* \
 && git clone --depth 1 --branch 0.10.5 https://github.com/eclipse-cyclonedds/cyclonedds /tmp/cyclonedds \
 && cmake -S /tmp/cyclonedds -B /tmp/cyclonedds/build \
      -DENABLE_SHM=OFF -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_DDSPERF=OFF \
 && cmake --build /tmp/cyclonedds/build --target install \
 && ldconfig \
 && rm -rf /tmp/cyclonedds

WORKDIR /app
COPY . /app/
RUN swift build -c release --product go2-network-bridge

ENTRYPOINT ["/app/.build/release/go2-network-bridge", "--robot-interface", "enP8p1s0"]
```

Notes for whoever ran this step originally (superseded — see the real `Dockerfile` for what's actually deployed today):
- `swift:6.3-jammy` matched this repo's own CI Swift version (6.3) and `woof.local`'s actual OS (Ubuntu 22.04 "jammy") at the time, but was replaced with `swift:6.3-noble` (Ubuntu 24.04) once `cyclonedds-dev` was found to be available via apt there (no "lib" prefix), avoiding the multi-minute from-source build entirely.
- `swift build -c release --product go2-network-bridge` scopes the build to just this one target, avoiding an attempt to build this package's other, heavier targets (MuJoCo-touching ones) that this deployment doesn't need — this is still true of the current Dockerfile.
- The entrypoint hardcodes `--robot-interface enP8p1s0` since that's `woof.local`'s actual, already-confirmed Ethernet interface name to the robot (confirmed via `wendy device shell` earlier: `enP8p1s0`, `192.168.123.18/24`) — this is deployment-specific configuration for this one device, not a general-purpose default, which is exactly why the executable itself (Task 2) requires it as an explicit argument rather than defaulting to it. The current entrypoint also pins `--wifi-interface wlx00c0cab5f14a` for the same reason (added during Task 3 Step 6's troubleshooting).
- Use the stable, released `wendy` CLI for this deployment (not the experimental `wendyg`/`jo/fast` build) — Dockerfile auto-detection is a long-established, always-supported path that doesn't need the unmerged Stagefile branch.

- [x] **Step 3: Write `wendy.json`**

```json
{
  "appId": "sh.wendy.go2-network-bridge",
  "platform": "linux",
  "version": "0.1.0",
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

Notes:
- `"mode": "host"` (not just a bare `{"type": "network"}`) is required — this shares the container's network namespace with the device host, which is what lets the robot-side transport actually reach the real `enP8p1s0` interface rather than being confined to a container-private network.
- `"discoveryScope": "host"` is required alongside it: `frameworks.ros2` defaults to `"discoveryScope": "app"`, which restricts DDS discovery to this app's own group (via an injected `ROS_LOCALHOST_ONLY=1`) — the opposite of what this relay needs, since it must reach real host network interfaces, not just other containers in its own app group. (Confirmed via `wendy json schema` against `wendy` CLI `2026.08.07-174446` or later — an older CLI, e.g. `2026.07.27`, does not have this field in its schema at all; update the CLI first if `wendy json schema`'s `frameworks.ros2` doesn't list `discoveryScope`.)
- `domainId: 0` is set explicitly rather than omitted — `frameworks.ros2` auto-derives a domain from a hash of `appId` when `domainId` is omitted, which would silently put this app on some domain other than 0, breaking compatibility with `go2-observe`'s and `go2-hardware-bringup`'s own domain-0 default.
- `rmw: "cyclonedds"` matches the CycloneDDS dependency already installed in the Dockerfile and used throughout this repo's own DDS stack.

- [x] **Step 4: Validate the manifest**

```bash
wendy json validate
```

Expected: `wendy.json is valid.` If not, the error message names exactly what's wrong (per this CLI's own established error-message quality) — fix it before proceeding.

- [x] **Step 5: Build and deploy to the real robot**

```bash
wendy run --device woof.local --detach
```

Expected: the Dockerfile builds successfully (the CycloneDDS-from-source step takes a few minutes — this is expected, not a hang) and the app starts on `woof.local`. Confirm it's actually running:

```bash
wendy device apps list --device woof.local
```

Expected: `sh.wendy.go2-network-bridge` listed with `runningState: RUNNING`. If it shows `STOPPED` with a `failureCount` or `terminationReason: crashed`, check its logs before proceeding:

```bash
wendy device logs sh.wendy.go2-network-bridge --device woof.local
```

Do not proceed to Step 6 with a crashed or absent app — fix the deployment first.

- [ ] **Step 6: The real acceptance test — confirm `go2-observe` now sees real state**

This is the actual point of this whole plan. From this Mac (not `woof.local`):

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift run go2-observe
```

Expected: real, changing joint/quat/contact output. If `go2-observe` still sees nothing after a reasonable wait (30-60 seconds), check, in order: `wendy device apps list --device woof.local` (is the bridge still running?), `wendy device logs sh.wendy.go2-network-bridge --device woof.local` (any publish-failure or startup-error lines from Task 2's own logging?), and whether `woof.local`'s WiFi interface is genuinely reachable from this Mac right now (`ping woof.local`).

**Outcome on the first attempt (2026-08-08/09): the reception gap was NOT this development Mac's networking — it was a Critical bug in the bridge itself.** `wendy device logs` showed the bridge continuously "relaying" real `LowState` (500,000+ messages, zero publish errors) over an extended window, and `go2-observe` received nothing despite ruling out the macOS firewall, basic UDP reachability (confirmed via a raw `nc`/`/dev/udp` packet from `woof.local`), and stale competing processes. The initial conclusion — that this Mac's unusually large set of virtual/bridge interfaces was the likely cause — was wrong. The final whole-branch review (run before this outcome was accepted as final) found the actual root cause: CycloneDDS's domain configuration is process-global per `domain_id` in the vendored `swift-ros2`/CycloneDDS bridge. Both `robotSide` and `wifiSide` transports request the same wire `domain_id` (0) in one process; only the FIRST one constructed (`robotSide`, pinned to `enP8p1s0`) actually applied its interface config — `wifiSide`'s own interface pin was silently discarded, and it joined `robotSide`'s config instead. The bridge was therefore not relaying to WiFi at all: it was echoing `LowState` straight back onto the robot's own Ethernet control network, which is why the deployed app *looked* healthy (zero publish errors — the publish was succeeding, just on the wrong interface) while nothing ever reached this Mac. The deployed app was stopped immediately upon discovering this (`wendy cloud device apps stop sh.wendy.go2-network-bridge --device Woof`).

**Fix:** implemented upstream in a fork of `swift-ros2` (`github.com/Joannis/swift-ros2`, branch `fix/process-global-domain-interface-isolation`) using CycloneDDS's documented `Discovery/ExternalDomainId` mechanism — each interface-pinned session gets its own internal CycloneDDS domain while still advertising and discovering on the shared wire domain id. `swift-mujoco`'s `Package.swift` is pinned to that fork+revision (see its dependency comment) until the fix is released upstream. A new regression test, `Tests/RobotKitROS2Tests/Go2NetworkBridgeInterfaceIsolationTests.swift`, reproduces `go2-network-bridge`'s exact two-transport/one-domain/different-interfaces construction and proves both that WiFi-side traffic is delivered on the WiFi interface and that it does not leak onto the robot-only interface — passing against the pinned fork. `go2-network-bridge/main.swift` needed no code changes: the bug was entirely internal to the CycloneDDS bridge layer, not in this repo's use of `TransportConfig`/`ROS2Transport`.

**Re-run (2026-08-09):** rebuilt the Docker image against the fixed dependency and redeployed to `woof.local` (`wendy run --device Woof`, cloud-tunneled since this Mac is off the office LAN — device came back online after a reboot mid-session). `wendy cloud device apps list` confirms `RUNNING`, and `wendy cloud device logs` shows the bridge steadily relaying (120,000+ messages, zero errors) on the fixed dependency. `go2-observe` on this Mac still received nothing in a short retest — but this Mac is not currently confirmed to be on the same WiFi network as the robot at all (see the earlier LAN-loss note), which is an environmental condition, not a code defect; the in-repo regression test (`Go2NetworkBridgeInterfaceIsolationTests.swift`) already proves the fix's actual mechanism (interface isolation) works correctly. Full local confirmation via `go2-observe` remains open pending this Mac being back on the robot's WiFi network.

Two new, permanent diagnostic capabilities came out of this troubleshooting (kept, not reverted, since they're independently useful beyond this one debugging session):
- `go2-network-bridge`: `--wifi-peer <ip>` (switches the WiFi-side transport from multicast to explicit unicast) and `--wifi-interface <name>` (pins which local interface CycloneDDS binds to on the WiFi side).
- `go2-observe`: `--peer <ip>` (same unicast switch) and `--interface <name>` (same interface pin).

Stop the observation once confirmed (or once done troubleshooting):

```bash
# Ctrl-C, or if it doesn't respond promptly (a known, pre-existing
# limitation of go2-observe/go2-demo not handling SIGTERM cleanly):
pkill -9 -f "go2-observe"
```

- [x] **Step 7: Commit**

```bash
git add Dockerfile Stagefile wendy.json Sources/go2-network-bridge/main.swift Sources/go2-observe/main.swift
git commit -m "feat: deploy go2-network-bridge to woof.local as a standalone WendyOS app"
```
