# go2-network-bridge: relaying the Go2's real DDS traffic across networks

## Context

`go2-observe` and `go2-hardware-bringup` (built earlier this session) run on a
Mac and expect real `unitree_go/LowState`/`LowCmd` DDS traffic on domain 0.
Once the physical Go2 (`woof.local`) came online, that traffic never arrived
— `go2-observe` sat connected with zero messages for 40+ seconds, twice.

Investigation via `wendy device shell` found the actual cause: it isn't a
domain ID or protocol problem. Unitree's own `unitree_ros2` documentation
confirms the Go2 already speaks real DDS natively — there is no proprietary
protocol to translate. The real problem is network topology. `woof.local`
(the robot's companion computer) has two interfaces:

- `enP8p1s0`, `192.168.123.18/24` — Ethernet, the robot's own internal
  network. The Go2's onboard controller publishes its genuine `LowState`
  here.
- a WiFi interface, `192.168.0.x` — the same network this Mac is on.

These are two physically separate network segments. DDS multicast discovery
and traffic don't cross that boundary on their own — `woof.local` can reach
both networks, but nothing relays between them, so the robot's real state
never reaches anything on the WiFi side.

An existing internal app, `ros2-go2` (three service containers: `camera`,
`motion`, `rc`), might already solve a version of this, but its behavior is
unverifiable in this session (no local manifest or cached image), and it was
deliberately not reused: `motion`/`rc` sound like they could carry command
capability that can't be audited from here.

## Goal

A minimal service running on `woof.local` that relays `LowState` from the
robot's native DDS network onto the WiFi-reachable network, so existing
macOS tooling can observe genuine robot telemetry. State-only for this
version — no `LowCmd` path exists in this component at all, matching
`go2-observe`'s own established principle: the capability to command the
robot must not exist in the code, not merely go unused. Bidirectional
relaying (accepting commands from the WiFi side and forwarding them to the
robot) is explicitly a separate, later piece of work.

## Foundations

This repo's own CI (`.github/workflows/ci.yml`) already builds and tests the
full `RobotKit`/`RobotKitGo2`/`RobotKitROS2` stack — including a real DDS
round trip in `go2-demo --mode loopback` — natively on `ubuntu-24.04-arm`
with Swift 6.3 and `libcyclonedds-dev`. `woof.local` runs Ubuntu 22.04
arm64, close enough to that already-proven configuration that this is a
low-risk foundation to build on, not a new platform bet.

`RobotKitROS2`'s `TransportConfig` (in the `swift-ros2` dependency) already
has a `ddsNetworkInterface: String?` field, settable via its memberwise
initializer, letting a single process pin different `ROS2Transport`
instances to different network interfaces — the specific capability this
whole design depends on.

## Architecture

A new executable, `go2-network-bridge`, added to this repo's `Package.swift`
the same way `go2-observe`/`go2-hardware-bringup` were: depends only on
`RobotKit`, `RobotKitGo2`, `RobotKitROS2` (no MuJoCo). It opens two
`ROS2Transport` instances in one process:

```
enP8p1s0 (robot's network)              WiFi interface (Mac-reachable network)
      │                                          │
ROS2Transport "robot side"            ROS2Transport "wifi side"
  TransportConfig(type: .dds,           .ddsMulticast(domainId: 0)
    domainId: 0,                          (no explicit interface — lets
    ddsNetworkInterface: <required        CycloneDDS pick its own default
    --robot-interface argument>)          outbound interface)
      │ subscribe(LowState)                       │ publish(LowState)
      └────────────────────► relay ───────────────┘
```

The robot-side interface is a required CLI argument
(`--robot-interface enP8p1s0`) rather than a default: CycloneDDS's normal
interface-selection heuristics pick the default-route interface, which on
`woof.local` is WiFi, not the robot's peer-only Ethernet link — an implicit
default would silently bind to the wrong network. The WiFi side deliberately
has no equivalent explicit interface, since that name (`wlx00c0cab5f14a`,
apparently MAC-address-derived) could change if the WiFi hardware ever does;
letting CycloneDDS pick the default outbound interface there is the more
robust choice. Both sides use DDS domain 0, matching `go2-observe`'s and
`go2-hardware-bringup`'s existing default.

Per message: subscribe the raw `LowState` value on the robot-side transport,
publish that same, unmodified value on the WiFi-side transport. No decode
into `RobotObservation`, no `Go2Adapter`, no joint remapping — this is pure
message forwarding between two networks, deliberately kept small enough to
audit at a glance for the one property that matters most: there is no code
path anywhere in this executable that constructs or forwards a `LowCmd`.

Packaged as a container and deployed to `woof.local` as a new, standalone
WendyOS app — scaffolded via `wendy init --language swift --target
wendyos`, run independently of (never combined with) `border-collie-demo` or
any other existing app. Its `wendy.json` needs a `frameworks.ros2` block,
which is what `wendy device ros2`'s own tooling looks for to recognize a
deployed ROS2 app container; the exact schema for that block is confirmed
during implementation, not assumed here.

### Explicitly unverified, flagged rather than assumed

Two things this design depends on but that haven't been directly exercised
yet, both called out as early implementation-plan verification steps rather
than silently assumed correct:

1. Whether `ddsNetworkInterface` is actually honored by the plain `.dds`
   transport type at runtime. The field exists on `TransportConfig` and is
   read from source, but its doc comment discusses the RCL backend
   specifically — the non-RCL `.dds` backend's actual behavior with this
   field has not been run and observed.
2. The exact `wendy.json` schema for a `frameworks.ros2` service block.

## Components

- **`Go2NetworkBridge`** (`Sources/go2-network-bridge/main.swift`) — the
  entire relay logic described above, plus CLI argument parsing
  (`--robot-interface` required, `--topic-state` optional override
  defaulting to `lowstate`).
- **Stagefile** (not a Dockerfile — Stagefiles build and run substantially
  faster in this deployment setup, and are the established preference for
  any new container in this environment) — Ubuntu 22.04 arm64 (matching
  `woof.local` exactly), Swift 6.3, `libcyclonedds-dev` (mirroring this
  repo's own CI dependency setup exactly), copies this repo in, builds the
  `go2-network-bridge` product.
- **`wendy.json`** — scaffolded via `wendy init`, with the `frameworks.ros2`
  block added.

## Data flow

Startup: construct both `ROS2Transport` instances, subscribe `LowState` on
the robot-side one. Steady state: for each `LowState` received, publish the
identical value on the WiFi-side transport. This runs continuously as a
long-lived service, not a one-shot tool — unlike `go2-observe` and
`go2-hardware-bringup`, there's no notion of a bounded run or a manual
end-of-session step; it's meant to keep running as long as the robot's
telemetry needs to be reachable from off-robot tooling.

## Error handling

- Either transport failing to construct (invalid interface name, DDS
  initialization failure) fails loudly and exits non-zero, letting the
  container's own restart policy retry — no silent fallback to a degraded
  mode.
- A single failed publish on the WiFi-side transport is logged (throttled:
  the first failure, or the first failure after a prior success — the same
  pattern already established in `go2-hardware-bringup`) and relaying
  continues; a dropped telemetry sample isn't safety-relevant the way a
  dropped *command* would be, since this component never sends commands at
  all.
- The subscribe stream itself ending (the robot-side transport gave up)
  logs clearly and exits non-zero, rather than silently hanging forever
  while doing nothing.

## Testing

Following the same convention already established for `go2-observe` and
`go2-hardware-bringup`: no dedicated unit test target for this thin
executable. The relay logic here has less branching than either of those
(no ramp, no clamp, no watchdog — just subscribe-then-republish), so the
same convention is even more clearly appropriate. Verification is manual and
end-to-end: run the bridge on `woof.local`, then run `go2-observe` from this
Mac against the WiFi-side domain, and confirm real `LowState` arrives — this
*is* the acceptance test for this entire piece of work, since it directly
resolves the actual problem that motivated building it.

## Out of scope

- A `LowCmd` relay path in either direction — this version is read-only,
  full stop. Bidirectional relaying (letting `go2-hardware-bringup` actually
  command the real robot through this bridge) is separate, later work, and
  will need its own explicit safety design given the stakes of anything that
  can move the robot.
- Reusing or modifying the existing `ros2-go2`, `go2-rc`, or
  `woof-control-agent` apps — deliberately building fresh, auditable code
  instead.
- Combining this app with `border-collie-demo` or any other existing
  deployment — this is a new, standalone app; they are not expected to run
  at the same time.
- Any change to `RobotKit`, `RobotKitGo2`, `RobotKitROS2`, `Go2Adapter`,
  `ROS2Transport`, or `TransportConfig` — this design only adds a new
  executable target that consumes their existing, already-reviewed public
  API.
