# world-volume spike: findings

Throwaway spike proving the platform assumptions the world sidecar design
rests on. See `docs/superpowers/specs/2026-08-09-world-sidecar-design.md`
("To verify during planning") and Task 1 of
`docs/superpowers/plans/2026-08-09-world-sidecar-contract.md`.

## What was run

| | |
|---|---|
| Date | 2026-08-09 |
| Device | `wendy-studio-jetson-agx-orin.local` ("Agx Thor"), linux/arm64 |
| CLI | locally-built dev binary at `~/git/wendy/wendyos/go/bin/wendy` (`wendy version dev`) |
| Apps | `sh.wendy.world-spike-server` and `sh.wendy.world-spike-client`, distinct `appId`s, identical persist `name: world-spike` mounted at `/world` |

Commands:

```bash
wendy run --prefix Spikes/world-volume/server \
  --device wendy-studio-jetson-agx-orin.local --detach -y
wendy run --prefix Spikes/world-volume/client \
  --device wendy-studio-jetson-agx-orin.local -y
```

## Findings

**(a) Do two distinct `appId`s sharing a persist `name` see the same mount? — YES**

The client listed `/world` and found `server.txt`, written by the other app,
with the expected contents:

```
--- /world contents as seen by client ---
total 12
drwxr-xr-x    2 root     root          4096 Aug  9 22:19 .
drwxr-xr-x    1 root     root          4096 Aug  9 22:20 ..
-rw-r--r--    1 root     root            16 Aug  9 22:19 server.txt
srwxr-xr-x    1 root     root             0 Aug  9 22:19 world.sock
--- file written by the other app ---
server-was-here
```

**(b) Is a unix socket on that volume connectable across containers? — YES**

```
pong-from-server
RESULT: socket-ok
```

**(c) Does `wendy run --prefix <dir>` deploy an app from a subdirectory? — YES**

Both apps built and deployed from their own subdirectory, each with its own
`wendy.json` and `Dockerfile`, with no interference from the repo-root
`wendy.json`. This is the mechanism that lets the sidecar and the iterated
app coexist as two apps in one repo.

## Caveats

- **Root-to-root only.** Both containers ran as root, and the socket is
  `srwxr-xr-x root root`. This spike does **not** establish that a non-root
  app can connect. If either real app ever drops privileges, re-test —
  socket permissions are the likely failure point.
- **Released CLI untested.** The released `wendy` (`2026.08.07-174446`)
  could not authenticate on this machine at all: every device returned
  `Unauthorized` with `failed to find any PEM data in key input`, and
  `wendy auth refresh-certs` could not self-heal because it needs the
  corrupt key to authenticate. The dev binary was used instead. Nothing
  here suggests a capability difference — `--prefix` is documented in the
  released CLI's `run --help` — but it was not exercised.
- **One device, one OS image.** Proven on an AGX Orin only. Re-run against
  the Go2's own device before relying on the transport there.

## Teardown

Both apps were removed with `--force --cleanup --delete-volumes`, which also
dropped the `world-spike` volume and the container images. `wendy device apps
list` confirms no `world-spike` app remains on the device.

Two CLI details worth knowing, both hit during teardown:

- `device apps remove` has no `-y`; it takes `--force`. Without a TTY it fails
  with `could not open a new TTY`.
- The client exits 0 on success, and the default restart policy restarts it, so
  it reports as `CRASH_LOOPING` with `exitCode: 0` until removed. That is the
  expected end state for a one-shot app, not a failure.
