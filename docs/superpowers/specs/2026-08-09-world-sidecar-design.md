# World sidecar: design

## Goal

Make `wendy run --watch` usable for robotics by keeping the expensive-to-rebuild
state alive across redeploys. Today every watch iteration is a clean slate: the
container is torn down and rebuilt, so a mapped room, a task graph, and a
session's progress all vanish on each source edit. Rebuilding them means driving
the robot around again, which makes the fast-iteration loop useless for anything
that depends on accumulated world knowledge.

Two kinds of state are in scope, established by asking what actually hurts to
lose:

- **Maps / SLAM** — occupancy grids, room graphs, point clouds. Minutes of
  driving to rebuild.
- **Task / session state** — which rooms were visited, waypoint queues, mission
  progress, room labels.

Explicitly **out of scope**: live pose/odometry (stale within seconds; reloading
a 30-second-old pose is worse than starting fresh) and calibration/policy
checkpoints (already solved — they are read-only files baked into the image).

## Freshness requirement

State must be **live and zero-gap**: it never momentarily disappears, not even
for the duration of a redeploy. That rules out snapshot-and-reload designs where
the app writes state on shutdown and reads it at boot — `--watch` kills the
process without warning, and a checkpoint-based design loses whatever happened
since the last checkpoint.

The requirement is met by moving state **out of the process being iterated** into
a long-lived sidecar that `--watch` never restarts.

## Approach: world sidecar over a shared persist volume

Two Wendy apps:

| App | Contains | Lifecycle |
|---|---|---|
| `*-world` (sidecar) | Third-party SLAM node **and** the semantic/task store | Deployed once, `--detach`, left alone |
| the iterated app | Policy / behaviour code under active edit | `wendy run --watch` |

Both declare the same `persist` entitlement. The `name` field is documented in
the wendy.json schema as *"App ID — a shared namespace. Apps with the same ID
can access each other's data"*, which is the supported mechanism for two
separate apps to share one volume:

```json
{ "type": "persist", "name": "go2-world", "path": "/world" }
```

The sidecar serves gRPC on a unix socket at `/world/world.sock`; durable state
lives in SQLite at `/world/world.db`. No networking is involved, so this is
independent of the `network` entitlement mode and immune to port collisions on
`network: host`.

### Why SLAM moves into the sidecar

This is the load-bearing decision. Keeping the third-party SLAM node with the
iterated app means it dies on every redeploy, the map frame resets, and every
semantic anchor recorded against the old frame becomes silently wrong.
Co-locating SLAM with the store keeps the map frame continuous, so anchors stay
valid across redeploys without relocalization.

The metric map itself stays in SLAM's own persistence. The sidecar stores only
the frame identity and a **map epoch** (see below).

### Rejected alternatives (do not re-litigate)

- **Multi-service `wendy.json` with `dependsOn`.** `wendy run --service X` builds
  and runs "the named service **and its dependencies**", so a policy service
  depending on a worldmodel service would rebuild the sidecar on every watch
  iteration — precisely the failure being designed away. Two *apps*, not two
  services.
- **HTTP + JSON on localhost.** Simpler to write (Hummingbird / FastAPI, no
  codegen, curl-debuggable) but gives no schema enforcement across two
  independent implementations, and no server push — deltas would need polling or
  a bolted-on SSE/WebSocket layer.
- **SQLite on the shared volume with no server.** No IPC and no protocol, but it
  does not meet the zero-gap bar: in-memory derived state is still rebuilt at
  boot. Retained as the sidecar's *internal* durable substrate.

## Two parallel implementations

Swift and Python each get a complete, independent stack — server included.
Neither depends on the other at runtime; the `.proto` is the only shared
artifact. This keeps either ecosystem from constraining the other (notably,
Swift ROS 2 support is weaker than `rclpy`, so a Python-only SLAM stack must not
force the Swift example through a Python server).

### Swift (`swift-mujoco`)

| Unit | Job |
|---|---|
| `Protos/world/v1/world.proto` | Canonical schema |
| `Sources/WorldStoreCore` | State model + SQLite store. Pure logic: apply a mutation, produce a snapshot, load from disk. No gRPC, no ROS 2, no clock. |
| `Sources/wendy-world-server` | Wraps `WorldStoreCore` in a gRPC service on a unix socket. Owns socket lifecycle and the version handshake. |
| `Sources/RobotKitWorld` | Client. Connect-with-retry, snapshot, delta stream, write-through. Exposes an ordinary Swift observable model — callers never see gRPC. |

Follows the existing `wendy-worldsim-server` / `WorldSimServerCore` split in this
repo: executable thin, logic in a testable core library.

`go2-walk-policy-real` gains the `persist` entitlement and consumes
`RobotKitWorld`.

### Python (`samples/go2`)

| Unit | Job |
|---|---|
| `go2/world/proto/world.proto` | Copy of the canonical schema |
| `go2/world/store.py` | Model + SQLite store, same responsibilities as `WorldStoreCore` |
| `go2/world/server.py` | `grpcio` server on a unix socket |
| `go2/world/client.py` | Client |

Tests under `go2/tests/`, matching the existing pytest layout.

The Python example is a **self-contained demonstration of the pattern in that
repo**, not a feature of the existing `sh.wendy.examples.go2-fruit-hunter`
detector. It ships its own sidecar app and its own iterated client app. Wiring
the fruit-hunter's detections into the world store would be a reasonable follow-
up, but it is not part of this design and the fruit-hunter's `probe`/`parity`
services are left untouched.

## Contract

Four RPCs, deliberately small:

| RPC | Purpose |
|---|---|
| `Hello` | Version handshake. First call, always. |
| `GetSnapshot` | Full state plus a `snapshotId`. |
| `Subscribe` | Server-stream of deltas, resumable from a `snapshotId`. |
| `Apply` | Write, carrying a client-generated `mutationId`. Idempotent. |

State model:

- `Room { id, label, anchor: Pose, epoch }`
- `Waypoint { id, roomId, pose, status }`
- `Session { id, visitedRoomIds }`

### Map epoch

The sidecar tracks a monotonic **map epoch**, incremented whenever SLAM's map
resets. Every anchor records the epoch it was captured in. A client observing an
epoch bump knows its anchors predate the current map frame and must be
re-validated rather than silently trusted.

This is the one piece of the design that exists purely because the domain is
robotics: without it, a SLAM restart turns correct-looking coordinates into
confidently wrong ones.

## Failure handling

Three failure modes, each with a designed response. They are listed in the order
they will actually be hit.

### 1. Schema drift

You will edit the state model mid-session and leave a sidecar running last
week's schema. `Hello` compares a version constant; a mismatch returns
`FAILED_PRECONDITION` naming both versions. The client logs it and exits
non-zero rather than crash-looping quietly against a server it cannot talk to.

Escape hatch: `WORLD_RESET=1` on the sidecar truncates the store at boot.

### 2. Flapping client

`--watch` kills the iterated app mid-write, repeatedly, by design. `Apply`
dedupes on `mutationId`, with the dedupe-table insert and the mutation itself in
**one SQLite transaction**. A replayed mutation after a kill is a no-op; a kill
during a transaction rolls back whole. There is no reachable half-applied state.

### 3. Cold start ordering

The iterated app will boot before the sidecar exists — on first deploy, and
after any device reboot. The client retries with bounded exponential backoff
(100 ms → 5 s cap, ~60 s total), one log line per attempt, then exits non-zero
so the restart policy handles it instead of hanging silently.

The error text must name both the expected socket path **and** the persist
`name`, because a typo in the volume namespace presents identically to "sidecar
not running" — the mount simply resolves to a different, empty volume.

## Testing

**Per-language unit tests** over the store, with identical coverage on both
sides: idempotent replay, snapshot round-trip, epoch invalidation, and rollback
on a mid-transaction kill.

**Shared scenario table** — the mechanism that keeps two independent
implementations honest. One declarative sequence of applies, kills, and replays,
executed against both servers via their respective clients, asserting identical
resulting snapshots. Divergence between the Swift and Python stores is the
failure mode this design is most exposed to, and this is the only thing that
catches it.

**Local integration** over a temp-directory unix socket, so neither example
requires a device to test.

**On-device smoke test**: deploy the sidecar, `wendy run --watch` the app, edit a
source file, confirm rooms and session state survive the redeploy.

## Implementation decomposition

This spec covers two independent stacks in two repositories and is deliberately
too large for a single implementation plan. It decomposes into three pieces, in
order:

1. **The contract** — `world.proto`, the version constant, and the shared
   scenario table as data. Small, and both stacks depend on it.
2. **Swift stack** — `swift-mujoco`, branch `world-sidecar`.
3. **Python stack** — `samples`, branch `world-sidecar`, under `go2/`.

Pieces 2 and 3 are genuinely parallel once piece 1 exists: they share no code and
no build. Each gets its own plan.

## To verify during planning

Two mechanical questions that affect layout and are not yet settled. Both need a
real answer before implementation, not an assumption:

1. **Concurrent apps from one directory.** `wendy run` reads `wendy.json`, not
   `wendy.<name>.json`. This repo's existing pattern is to copy the desired
   variant into `wendy.json` — the `wendy.json` at HEAD is byte-identical to
   `wendy.go2-walk-policy-real.json`. Running two apps concurrently therefore
   needs the sidecar in its own directory with its own `wendy.json`, deployed
   via `--prefix`. Confirm how `--prefix` interacts with the build context when
   the build needs sources rooted elsewhere — the Swift case (package at the
   repo root) is the harder one, but the same question applies to
   `samples/go2`, which already has a `wendy.json` for the fruit-hunter app.
2. **Persist volume sharing in practice.** The schema documents `name` as a
   shared namespace across apps. Confirm on-device that two distinct `appId`s
   with the same persist `name` genuinely see the same mount, and that a unix
   socket created by one is connectable by the other (ownership and permissions
   across containers).

## Build tooling note

Both examples use Dockerfiles, not Stagefiles, despite the general preference
for Stagefiles. This repo's `Stagefile.go2-walk-policy-real` records why:
Stagefile support does not exist in any released `wendy` CLI, only an unmerged
branch that additionally expects the file named `build.stagefile.yaml`.
Revisit once that ships.
