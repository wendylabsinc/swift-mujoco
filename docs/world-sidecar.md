# World sidecar (Swift)

Keeps mapped rooms and task state alive across `wendy run --watch` redeploys.
Design: `docs/superpowers/specs/2026-08-09-world-sidecar-design.md`.

Two apps sharing one `persist` volume. The sidecar owns the state and is
deployed once; the app you iterate on connects to it over a unix socket on that
volume and is redeployed as often as you like.

| Target | What it is |
|---|---|
| `WorldModel` | The domain model. No SQLite, no gRPC — the client links this without either. |
| `WorldStoreCore` | SQLite-backed durable store. Idempotent writes, survives process death. |
| `WorldServerCore` / `WendyWorldServer` | gRPC over a unix socket. |
| `RobotKitWorld` | Client. Callers see rooms and mutations, never gRPC. |
| `WorldDemo` | A stand-in for your iterated app. Records one room per run. |

## Run it locally (no device)

```bash
# terminal 1 — the sidecar
swift build --product WendyWorldServer --product WorldDemo
WORLD_SOCKET=/tmp/world.sock WORLD_DB=/tmp/world.db .build/debug/WendyWorldServer

# terminal 2 — the "redeployed" app, run it repeatedly
WORLD_SOCKET=/tmp/world.sock .build/debug/WorldDemo
WORLD_SOCKET=/tmp/world.sock .build/debug/WorldDemo
```

The room count climbs on each run. Kill and restart the sidecar and it still
climbs — the state is on disk, not in the process.

## Run it on a device

`wendy run` reads `wendy.json`, not `wendy.<name>.json`, so deploying each app
means copying its config into place first. This repo already works that way for
`go2-network-bridge` and `go2-walk-policy-real`. The two apps run concurrently
on the device; only the deploy step is sequential.

```bash
# 1. the sidecar — deploy once, then leave it alone
cp wendy.world-sidecar.json wendy.json
wendy run --dockerfile Dockerfile.world-sidecar --detach

# 2. the iterated app
cp wendy.world-demo.json wendy.json
wendy run --dockerfile Dockerfile.world-demo --watch
```

Now edit any source file. `--watch` rebuilds and redeploys the demo, the
sidecar is untouched, and the room count grows across redeploys instead of
resetting to one.

## Things that will bite

- **The two `persist` names must match exactly.** Both apps declare
  `{"type": "persist", "name": "go2-world", "path": "/world"}`. A typo mounts a
  different, empty volume, which presents identically to "the sidecar isn't
  running". The client's timeout message says so for that reason.
- **`--watch` runs detached.** Use `wendy device logs sh.wendy.go2-world-demo`
  to watch output.
- **Schema changes need both sides redeployed.** `Hello` compares a version
  constant and refuses a mismatch, naming both versions. After changing
  `world.proto`: bump `SCHEMA_VERSION`, run `Scripts/generate-protos.sh`, mirror
  the file into the Python repo, and update both `.sha256` files —
  `Scripts/check-proto-sha.sh` fails until you do.
- **Starting over.** `WORLD_RESET=1` on the sidecar deletes the store at boot.
- **Cold start is retried, not ordered.** The demo will start before the sidecar
  exists on a first deploy; the client retries with bounded backoff (~60s) and
  then exits non-zero rather than hanging.

## Regenerating protobuf code

Generated sources are checked in so building needs no protoc.

```bash
Scripts/generate-protos.sh   # needs protoc, protoc-gen-swift, protoc-gen-grpc-swift-2
Scripts/check-proto-sha.sh   # fails if world.proto drifts from its recorded hash
```
