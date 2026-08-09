# World Sidecar Contract Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Prove the two unverified platform assumptions the world sidecar rests on, then author the language-neutral contract (schema, version constant, drift guard, shared scenario table) that the Swift and Python stacks both implement.

**Architecture:** A throwaway two-app spike establishes that two distinct `appId`s sharing a `persist` namespace see one mount and can talk over a unix socket on it, and that `wendy run --prefix` deploys an app from a subdirectory. Once proven, this plan produces `world.proto` (four RPCs, one `oneof` mutation type), a SHA-256 drift guard so the two repos' copies cannot silently diverge, and a declarative JSON scenario table that both implementations execute to prove they behave identically.

**Tech Stack:** Protocol Buffers (proto3), gRPC, Wendy CLI, Alpine + socat (spike only), shell + sha256sum.

## Global Constraints

- Spec: `docs/superpowers/specs/2026-08-09-world-sidecar-design.md`. Read it before Task 1.
- Persist entitlement is exactly `{ "type": "persist", "name": "<namespace>", "path": "/world" }`. The `name` is a cross-app shared namespace; both apps in a pair MUST use the identical string or they silently get different empty volumes.
- Real deployments use `Dockerfile`, never `Stagefile` — Stagefile support does not exist in any released `wendy` CLI.
- Runtime paths are fixed: unix socket `/world/world.sock`, SQLite `/world/world.db`.
- Proto package is `world.v1`. Schema version constant starts at `1` and is bumped on **any** incompatible change.
- Spike device is `wendy-studio-jetson-agx-orin.local` ("Agx Thor") — an ARM64 Jetson, NOT the Go2 (`woof.local`). No robot motion is involved anywhere in this plan.
- The released `wendy` CLI could not authenticate on this machine (see the spike README). Commands below were run with the locally-built dev binary at `~/git/wendy/wendyos/go/bin/wendy`. Substitute whichever binary authenticates.
- All work happens in the `world-sidecar` branch of `swift-mujoco`, worktree at `.worktrees/world-sidecar`.

---

### Task 1: Volume-sharing and `--prefix` spike

Proves both open questions from the spec. Everything downstream assumes this passes; if it fails, stop and redesign the IPC transport rather than continuing.

**Files:**
- Create: `Spikes/world-volume/README.md`
- Create: `Spikes/world-volume/server/wendy.json`
- Create: `Spikes/world-volume/server/Dockerfile`
- Create: `Spikes/world-volume/client/wendy.json`
- Create: `Spikes/world-volume/client/Dockerfile`

**Interfaces:**
- Consumes: nothing.
- Produces: a recorded yes/no answer in `Spikes/world-volume/README.md` for (a) cross-app persist sharing, (b) unix socket connectable across containers, (c) `wendy run --prefix <dir>` deploying from a subdirectory. Task 2 onward assume all three are "yes".

- [x] **Step 1: Write the server app**

`Spikes/world-volume/server/wendy.json`:

```json
{
  "appId": "sh.wendy.world-spike-server",
  "platform": "linux",
  "version": "0.1.0",
  "entitlements": [
    { "type": "persist", "name": "world-spike", "path": "/world" }
  ]
}
```

`Spikes/world-volume/server/Dockerfile`:

```dockerfile
FROM alpine:3.20
RUN apk add --no-cache socat
CMD ["sh", "-c", "\
  rm -f /world/world.sock && \
  echo server-was-here > /world/server.txt && \
  echo 'server: listening on /world/world.sock' && \
  socat UNIX-LISTEN:/world/world.sock,fork SYSTEM:'echo pong-from-server'"]
```

- [x] **Step 2: Write the client app**

`Spikes/world-volume/client/wendy.json` — note the identical persist `name`, different `appId`:

```json
{
  "appId": "sh.wendy.world-spike-client",
  "platform": "linux",
  "version": "0.1.0",
  "entitlements": [
    { "type": "persist", "name": "world-spike", "path": "/world" }
  ]
}
```

`Spikes/world-volume/client/Dockerfile`:

```dockerfile
FROM alpine:3.20
RUN apk add --no-cache socat
CMD ["sh", "-c", "\
  echo '--- /world contents as seen by client ---'; ls -la /world; \
  echo '--- file written by the other app ---'; cat /world/server.txt || echo 'MISSING: volume is NOT shared'; \
  for i in $(seq 1 30); do \
    if [ -S /world/world.sock ]; then \
      echo ping | socat - UNIX-CONNECT:/world/world.sock && echo 'RESULT: socket-ok' && exit 0; \
      echo 'RESULT: socket present but not connectable'; exit 1; \
    fi; \
    echo \"waiting for socket ($i/30)\"; sleep 1; \
  done; \
  echo 'RESULT: socket never appeared'; exit 1"]
```

- [x] **Step 3: Deploy the server via `--prefix`**

Run:
```bash
wendy run --prefix Spikes/world-volume/server \
  --device wendy-studio-jetson-agx-orin.local --detach -y
```
Expected: build succeeds and the container starts. If `--prefix` cannot resolve the Dockerfile or build context, record that failure — it is finding (c).

- [x] **Step 4: Run the client and read the verdict**

Run:
```bash
wendy run --prefix Spikes/world-volume/client \
  --device wendy-studio-jetson-agx-orin.local -y
```

Expected output contains, in order:
- `server-was-here` (proves the volume is shared across two `appId`s)
- `RESULT: socket-ok` (proves the socket is connectable across containers)

Any other `RESULT:` line, or `MISSING: volume is NOT shared`, is a failed spike.

- [x] **Step 5: Record findings**

Write `Spikes/world-volume/README.md` stating what was run, the exact device, the CLI version (`wendy --version`), and a yes/no for each of (a), (b), (c) — with the observed output pasted in. If any answer is "no", stop the plan here and report; the gRPC-over-unix-socket transport is not viable as designed.

- [x] **Step 6: Tear down the spike apps**

Run:
`device apps remove` prompts on a TTY and has no `-y`; use `--force`.
`--delete-volumes` also drops the `world-spike` volume, which nothing else uses.

```bash
D=wendy-studio-jetson-agx-orin.local
wendy device apps remove sh.wendy.world-spike-client --device $D --force --cleanup --delete-volumes
wendy device apps remove sh.wendy.world-spike-server --device $D --force --cleanup --delete-volumes
```

Note the client exits 0 on success and the default restart policy restarts it,
so it will show as `CRASH_LOOPING` with `exitCode: 0` until removed. That is
expected, not a failure.

- [x] **Step 7: Commit**

```bash
git add Spikes/world-volume
git commit -m "spike: prove cross-app persist sharing and unix socket IPC"
```

---

### Task 2: `world.proto`

**Files:**
- Create: `Protos/world/v1/world.proto`

**Interfaces:**
- Consumes: Task 1's confirmation that the transport is viable.
- Produces: the `world.v1` package. Every symbol below is relied on by both language stacks — `World` service with `Hello`/`GetSnapshot`/`Subscribe`/`Apply`; messages `Pose`, `Room`, `Waypoint`, `Session`, `Snapshot`, `Mutation`, `Delta`, `SubscribeResponse`, `HelloRequest`/`HelloResponse`, `GetSnapshotRequest`, `SubscribeRequest`, `ApplyRequest`/`ApplyResponse`; enum `WaypointStatus`; and the constant `SCHEMA_VERSION = 1` recorded in the header comment.

- [ ] **Step 1: Write the file**

`Protos/world/v1/world.proto`:

```proto
syntax = "proto3";

package world.v1;

// SCHEMA_VERSION = 1
//
// Bump on ANY incompatible change. Each implementation hard-codes this
// number and sends it in HelloRequest; the server rejects a mismatch with
// FAILED_PRECONDITION rather than letting the two sides silently disagree
// about the shape of the world.

message Pose {
  double x = 1;
  double y = 2;
  double z = 3;
  double qx = 4;
  double qy = 5;
  double qz = 6;
  double qw = 7;
}

message Room {
  string id = 1;
  string label = 2;
  Pose anchor = 3;
  // The map epoch this anchor was captured in. If it is older than the
  // snapshot's map_epoch, the anchor predates a SLAM map reset and its
  // coordinates must be re-validated before use.
  uint64 epoch = 4;
}

enum WaypointStatus {
  WAYPOINT_STATUS_UNSPECIFIED = 0;
  WAYPOINT_STATUS_PENDING = 1;
  WAYPOINT_STATUS_REACHED = 2;
  WAYPOINT_STATUS_FAILED = 3;
}

message Waypoint {
  string id = 1;
  string room_id = 2;
  Pose pose = 3;
  WaypointStatus status = 4;
  uint64 epoch = 5;
}

message Session {
  string id = 1;
  repeated string visited_room_ids = 2;
}

message Snapshot {
  uint64 snapshot_id = 1;
  uint64 map_epoch = 2;
  string map_frame_id = 3;
  repeated Room rooms = 4;
  repeated Waypoint waypoints = 5;
  Session session = 6;
}

message UpsertRoom { Room room = 1; }
message UpsertWaypoint { Waypoint waypoint = 1; }
message SetWaypointStatus {
  string waypoint_id = 1;
  WaypointStatus status = 2;
}
message MarkRoomVisited { string room_id = 1; }
message BumpMapEpoch { string map_frame_id = 1; }

message Mutation {
  oneof kind {
    UpsertRoom upsert_room = 1;
    UpsertWaypoint upsert_waypoint = 2;
    SetWaypointStatus set_waypoint_status = 3;
    MarkRoomVisited mark_room_visited = 4;
    BumpMapEpoch bump_map_epoch = 5;
  }
}

message Delta {
  uint64 snapshot_id = 1;
  Mutation mutation = 2;
}

message HelloRequest {
  uint32 schema_version = 1;
  string client_name = 2;
}

message HelloResponse {
  uint32 schema_version = 1;
  string server_name = 2;
}

message GetSnapshotRequest {}

message SubscribeRequest {
  // Resume after this snapshot_id. Zero means "send a full resync first".
  uint64 from_snapshot_id = 1;
}

message SubscribeResponse {
  oneof kind {
    // Sent when from_snapshot_id is no longer replayable (or was zero).
    // Replaces the client's entire state; deltas follow.
    Snapshot resync = 1;
    Delta delta = 2;
  }
}

message ApplyRequest {
  // Client-generated, stable across retries. The server dedupes on this
  // in the same transaction as the mutation, so replaying a mutation
  // after the client was killed mid-write is a no-op.
  string mutation_id = 1;
  Mutation mutation = 2;
}

message ApplyResponse {
  uint64 snapshot_id = 1;
  // True when this mutation_id had already been applied.
  bool deduplicated = 2;
}

service World {
  rpc Hello(HelloRequest) returns (HelloResponse);
  rpc GetSnapshot(GetSnapshotRequest) returns (Snapshot);
  rpc Subscribe(SubscribeRequest) returns (stream SubscribeResponse);
  rpc Apply(ApplyRequest) returns (ApplyResponse);
}
```

- [ ] **Step 2: Verify it compiles**

Run:
```bash
protoc --proto_path=Protos --descriptor_set_out=/dev/null Protos/world/v1/world.proto
```
Expected: no output, exit 0. If `protoc` is missing, install it (`brew install protobuf`) — both stacks need it for codegen anyway.

- [ ] **Step 3: Commit**

```bash
git add Protos/world/v1/world.proto
git commit -m "feat: world.v1 contract"
```

---

### Task 3: Proto drift guard

The two repos hold independent copies of `world.proto`. The runtime `Hello` handshake catches drift only once both sides are deployed; this catches it at commit time.

**Files:**
- Create: `Protos/world/v1/world.proto.sha256`
- Create: `Scripts/check-proto-sha.sh`

**Interfaces:**
- Consumes: `Protos/world/v1/world.proto` from Task 2.
- Produces: `Scripts/check-proto-sha.sh`, a zero-argument script exiting 0 on match and 1 on mismatch. The Python stack copies this script verbatim and adjusts only the two paths at the top.

- [ ] **Step 1: Write the failing check**

`Scripts/check-proto-sha.sh`:

```bash
#!/usr/bin/env bash
# Fails when world.proto no longer matches its recorded hash.
#
# The Swift and Python stacks keep independent copies of this schema. The
# recorded hash is the same string in both repos, so a change on one side
# that is not mirrored on the other turns this red instead of surfacing
# later as a confusing FAILED_PRECONDITION on a device.
set -euo pipefail

PROTO="Protos/world/v1/world.proto"
RECORDED="Protos/world/v1/world.proto.sha256"

actual="$(shasum -a 256 "$PROTO" | awk '{print $1}')"
expected="$(tr -d '[:space:]' < "$RECORDED")"

if [ "$actual" != "$expected" ]; then
  echo "world.proto drift detected" >&2
  echo "  expected: $expected" >&2
  echo "  actual:   $actual" >&2
  echo "" >&2
  echo "If this change is intentional: bump SCHEMA_VERSION in world.proto," >&2
  echo "mirror the file into the other repo, and update BOTH .sha256 files" >&2
  echo "with: shasum -a 256 $PROTO | awk '{print \$1}' > $RECORDED" >&2
  exit 1
fi

echo "world.proto matches recorded hash ($expected)"
```

- [ ] **Step 2: Run it and watch it fail**

Run:
```bash
chmod +x Scripts/check-proto-sha.sh
touch Protos/world/v1/world.proto.sha256
./Scripts/check-proto-sha.sh
```
Expected: FAIL with `world.proto drift detected` and an empty `expected:` value.

- [ ] **Step 3: Record the real hash**

Run:
```bash
shasum -a 256 Protos/world/v1/world.proto | awk '{print $1}' \
  > Protos/world/v1/world.proto.sha256
```

- [ ] **Step 4: Run it and watch it pass**

Run: `./Scripts/check-proto-sha.sh`
Expected: PASS, printing `world.proto matches recorded hash (<hash>)`.

- [ ] **Step 5: Prove it actually catches drift**

Run:
The proto is still untracked at this point, so `git checkout` cannot restore it —
use a copy.

```bash
cp Protos/world/v1/world.proto /tmp/world.proto.bak
printf '\n// drift test\n' >> Protos/world/v1/world.proto
./Scripts/check-proto-sha.sh >/dev/null 2>&1 && echo "BAD: guard did not fire" || echo "correctly detected drift"
cp /tmp/world.proto.bak Protos/world/v1/world.proto
./Scripts/check-proto-sha.sh
```
Expected: `correctly detected drift`, then the last command passes again.

- [ ] **Step 6: Commit**

```bash
git add Scripts/check-proto-sha.sh Protos/world/v1/world.proto.sha256
git commit -m "test: guard world.proto against cross-repo drift"
```

---

### Task 4: Shared scenario table

The one artifact that catches divergence between two independently written stores. It is data, not code, so both implementations execute the identical sequence.

**Files:**
- Create: `Protos/world/v1/scenarios.json`
- Create: `Protos/world/v1/SCENARIOS.md`

**Interfaces:**
- Consumes: the `Mutation` shape from Task 2.
- Produces: `scenarios.json`, an array of scenario objects. Each has `name` (string) and `steps` (array). Step `op` is one of `apply`, `restart`, `expectApply`, `expectSnapshot`. Both stacks build a runner against exactly these four ops and no others.

- [ ] **Step 1: Write the semantics doc**

`Protos/world/v1/SCENARIOS.md`:

```markdown
# Shared scenario table

`scenarios.json` is executed identically by the Swift and Python store
implementations. It exists because the two stores are written
independently, and divergence between them is the failure mode this
design is most exposed to.

Each scenario is `{ "name": string, "steps": [Step] }`.

**Every scenario starts from an empty store.** The runner creates a fresh
database per scenario and discards it afterwards. Scenarios never share
state, and their order is not significant.

## Steps

| `op` | Fields | Meaning |
|---|---|---|
| `apply` | `mutationId`, `mutation` | Apply a mutation through the store's normal write path. |
| `restart` | — | Drop all in-memory state and reopen the store from disk. Simulates a `--watch` kill. Must NOT delete the database. |
| `expectApply` | `mutationId`, `mutation`, `deduplicated` | Apply, then assert `ApplyResponse.deduplicated` equals the given boolean. |
| `expectSnapshot` | `mapEpoch`, `rooms`, `waypoints`, `visitedRoomIds` | Assert the current snapshot matches. `rooms` and `waypoints` compare as sets keyed by `id`; ordering is not asserted. |

`mutation` objects use the proto3 JSON mapping of `world.v1.Mutation`
(lowerCamelCase field names), so both stacks can decode them with their
generated types rather than hand-rolled parsing.

Snapshot IDs are deliberately never asserted: they are an implementation
detail and the two stacks are free to number them differently, so long as
they increase monotonically.

## Two behaviours the scenarios pin down deliberately

- **`markRoomVisited` does not require the room to exist.** The
  `dedupe-survives-restart` scenario marks `lab` visited with no room in
  the store and expects `visitedRoomIds: ["lab"]`. Visited-tracking is a
  session-level list of IDs, not a foreign key. An implementation that
  rejects or drops unknown room IDs fails this scenario, which is the
  intent.
- **Dedupe ignores the payload.** In `replayed-mutation-id-is-a-noop` the
  replay carries a *different* room label under the same `mutationId`,
  and the original label must survive. `mutationId` alone decides
  identity; the mutation body is not compared.
```

- [ ] **Step 2: Write the scenarios**

`Protos/world/v1/scenarios.json`:

```json
[
  {
    "name": "apply-then-snapshot",
    "steps": [
      {
        "op": "apply",
        "mutationId": "m1",
        "mutation": {
          "upsertRoom": {
            "room": {
              "id": "kitchen",
              "label": "Kitchen",
              "anchor": { "x": 1.0, "y": 2.0, "z": 0.0, "qw": 1.0 },
              "epoch": "0"
            }
          }
        }
      },
      {
        "op": "expectSnapshot",
        "mapEpoch": "0",
        "rooms": [{ "id": "kitchen", "label": "Kitchen", "epoch": "0" }],
        "waypoints": [],
        "visitedRoomIds": []
      }
    ]
  },
  {
    "name": "replayed-mutation-id-is-a-noop",
    "steps": [
      {
        "op": "apply",
        "mutationId": "m1",
        "mutation": {
          "upsertRoom": {
            "room": { "id": "hall", "label": "Hall", "epoch": "0" }
          }
        }
      },
      {
        "op": "expectApply",
        "mutationId": "m1",
        "mutation": {
          "upsertRoom": {
            "room": { "id": "hall", "label": "RENAMED", "epoch": "0" }
          }
        },
        "deduplicated": true
      },
      {
        "op": "expectSnapshot",
        "mapEpoch": "0",
        "rooms": [{ "id": "hall", "label": "Hall", "epoch": "0" }],
        "waypoints": [],
        "visitedRoomIds": []
      }
    ]
  },
  {
    "name": "state-survives-restart",
    "steps": [
      {
        "op": "apply",
        "mutationId": "m1",
        "mutation": {
          "upsertRoom": {
            "room": { "id": "lab", "label": "Lab", "epoch": "0" }
          }
        }
      },
      { "op": "restart" },
      {
        "op": "expectSnapshot",
        "mapEpoch": "0",
        "rooms": [{ "id": "lab", "label": "Lab", "epoch": "0" }],
        "waypoints": [],
        "visitedRoomIds": []
      }
    ]
  },
  {
    "name": "dedupe-survives-restart",
    "steps": [
      {
        "op": "apply",
        "mutationId": "m1",
        "mutation": {
          "markRoomVisited": { "roomId": "lab" }
        }
      },
      { "op": "restart" },
      {
        "op": "expectApply",
        "mutationId": "m1",
        "mutation": { "markRoomVisited": { "roomId": "lab" } },
        "deduplicated": true
      },
      {
        "op": "expectSnapshot",
        "mapEpoch": "0",
        "rooms": [],
        "waypoints": [],
        "visitedRoomIds": ["lab"]
      }
    ]
  },
  {
    "name": "epoch-bump-is-recorded",
    "steps": [
      {
        "op": "apply",
        "mutationId": "m1",
        "mutation": {
          "upsertRoom": {
            "room": { "id": "den", "label": "Den", "epoch": "0" }
          }
        }
      },
      {
        "op": "apply",
        "mutationId": "m2",
        "mutation": { "bumpMapEpoch": { "mapFrameId": "map_2" } }
      },
      {
        "op": "expectSnapshot",
        "mapEpoch": "1",
        "rooms": [{ "id": "den", "label": "Den", "epoch": "0" }],
        "waypoints": [],
        "visitedRoomIds": []
      }
    ]
  },
  {
    "name": "waypoint-status-transitions",
    "steps": [
      {
        "op": "apply",
        "mutationId": "m1",
        "mutation": {
          "upsertWaypoint": {
            "waypoint": {
              "id": "w1",
              "roomId": "kitchen",
              "status": "WAYPOINT_STATUS_PENDING",
              "epoch": "0"
            }
          }
        }
      },
      {
        "op": "apply",
        "mutationId": "m2",
        "mutation": {
          "setWaypointStatus": {
            "waypointId": "w1",
            "status": "WAYPOINT_STATUS_REACHED"
          }
        }
      },
      { "op": "restart" },
      {
        "op": "expectSnapshot",
        "mapEpoch": "0",
        "rooms": [],
        "waypoints": [
          {
            "id": "w1",
            "roomId": "kitchen",
            "status": "WAYPOINT_STATUS_REACHED",
            "epoch": "0"
          }
        ],
        "visitedRoomIds": []
      }
    ]
  }
]
```

- [ ] **Step 3: Verify the JSON parses**

Run:
```bash
python3 -c "import json;d=json.load(open('Protos/world/v1/scenarios.json'));print(len(d),'scenarios:',[s['name'] for s in d])"
```
Expected: `6 scenarios: ['apply-then-snapshot', 'replayed-mutation-id-is-a-noop', 'state-survives-restart', 'dedupe-survives-restart', 'epoch-bump-is-recorded', 'waypoint-status-transitions']`

- [ ] **Step 4: Verify every step uses a documented op**

Run:
```bash
python3 -c "
import json
ok={'apply','restart','expectApply','expectSnapshot'}
d=json.load(open('Protos/world/v1/scenarios.json'))
bad=[(s['name'],st['op']) for s in d for st in s['steps'] if st['op'] not in ok]
print('undocumented ops:',bad) if bad else print('all ops documented')
"
```
Expected: `all ops documented`

- [ ] **Step 5: Commit**

```bash
git add Protos/world/v1/scenarios.json Protos/world/v1/SCENARIOS.md
git commit -m "test: shared scenario table for cross-language store parity"
```

---

## Done when

- The spike's three findings are recorded in `Spikes/world-volume/README.md`, all "yes".
- `./Scripts/check-proto-sha.sh` passes.
- `scenarios.json` parses and uses only documented ops.
- The spike apps are removed from `wendyos-jolly-auk.local`.

## Follow-on plans

Blocked on this one; parallel with each other:

- `2026-08-09-world-sidecar-swift.md` — `WorldStoreCore`, `wendy-world-server`, `RobotKitWorld`, in `swift-mujoco`.
- `2026-08-09-world-sidecar-python.md` — `go2/world/{store,server,client}.py`, in `samples`.

Both must re-run the Task 1 spike against their actual target device before relying on the transport there; the spike was proven on `wendyos-jolly-auk.local` only.
