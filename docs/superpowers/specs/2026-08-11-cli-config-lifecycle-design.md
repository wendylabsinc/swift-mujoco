# CLI, configuration and lifecycle: three libraries, one refactor

## Context

Every executable in this repo hand-rolls three things: argument parsing,
environment reads, and SIGINT handling. All three are copy-pasted across
roughly seven `main.swift` files, and all three have produced real defects.

**Argument parsing.** The final review of the sim harness found two
Important bugs in `sim`, both demonstrated by running the binary:
`--seeds 1 --from 50` printed a report that looked authoritative while
silently discarding `--from`, and `--seeds notanumber` exited 0 having
quietly used the default. Both came from the same shape —
`Double(arguments[index]) ?? default` — which treats "flag present but
unparsable" identically to "flag absent". That shape is duplicated across
every executable here. Most of them also have no `--help` at all, which
matters for tools operated next to a robot.

**Signal handling.** Each hardware tool carries ~30 lines of
`signal(SIGINT, SIG_IGN)` plus a `DispatchSource` signal source plus an
`@unchecked Sendable` `NSLock`-guarded `StopFlag`, and drives its work from
unstructured `Task {}`s that this repo's own lint rules flag
(`swift-unstructured-task`). Only SIGINT is handled: `wendy device apps
stop` sends SIGTERM, which hits the default disposition and kills the
process with no log line and no transport shutdown.

## Goal

Replace all three with libraries, without weakening any safety property
the hand-rolled versions currently provide — and fix the two latent
defects the refactor would otherwise preserve.

## Libraries

| Concern | Library |
| --- | --- |
| CLI surface | `swift-argument-parser` |
| Environment and file config | `swift-configuration` |
| Signals, shutdown, structured tasks | `swift-service-lifecycle` |

`swift-configuration` also ships a `CommandLineArgumentsProvider`. It is
deliberately **not** used: ArgumentParser owns the CLI surface, and
Configuration layers env and files underneath it. Two libraries parsing the
same argv is a source of precedence surprises for no gain.

---

## Safety constraints

These are the reason this document exists. Each one is a way the obvious
implementation is wrong.

### 1. The real-motion confirmation never enters layered configuration

`--confirm-real-motion` / `CONFIRM_REAL_MOTION` gates whether a binary may
command a live quadruped. Its safety property is that a present human
supplies it per invocation — the existing code says so explicitly: *"do not
set this as a standing default in any Dockerfile/Stagefile/deployment
manifest."*

`swift-configuration` is layered precedence by design: environment, then
files, then directory providers, then defaults. Expressing the gate as

```swift
config.bool(forKey: "confirm.real.motion", default: false)   // NEVER
```

would let a JSON file, a mounted config directory, or a helpfully-added
default arm a robot — and it would pass review, because it looks like every
other setting.

**The gate stays an explicit, un-layered read of exactly two sources** (the
ArgumentParser flag and a direct environment read), outside the
`ConfigReader`, with a comment stating why. Everything else — `--domain`,
`--topic-state`, `--topic-command`, walk budget defaults, `--speed` — may
be layered freely.

### 2. Graceful shutdown means stop publishing and send nothing

The documented e-stop philosophy is that Ctrl-C stops the command stream
mid-flight and sends **no** final command — not a zero-torque command, not
a safe pose. The robot holds its last commanded targets until its own
firmware timeout. This is deliberate and is described to operators in
`docs/go2-walk-policy-real-checklist.md`.

`withGracefulShutdownHandler` invites the opposite instinct: flush, drain,
send one last tidy thing. **No shutdown handler in these executables may
publish.** A "return to a safe pose on shutdown" would be a physical
behaviour change affecting a real robot, introduced under the guise of
cleanup.

### 3. `try? await Task.sleep` swallows cancellation

Every control loop currently paces itself with `try? await Task.sleep(...)`
and stops via `StopFlag`. Under a `ServiceGroup`, **cancellation is the
stop signal** — and `try?` discards it, so the loops would keep running
through shutdown. The refactor is inert unless these become `try await`
(letting cancellation propagate) or explicit `Task.isCancelled` checks.

This must land in the same change as the `ServiceGroup` adoption. A
refactor that looks correct and silently does nothing is worse than no
refactor.

### 4. Shutdown ordering is a safety property

The control loop must stop publishing **before** the DDS transport is torn
down. Today that ordering is incidental. `ServiceGroup` shuts services down
in reverse start order, which makes it explicit and reviewable: transport
starts first and stops last.

### 5. SIGTERM is gained, not assumed

Adding `.sigterm` to `gracefulShutdownSignals` changes what `wendy device
apps stop` does: from an abrupt kill to a clean stop with a log line. The
physical outcome is unchanged (publishing ceases either way), but the
*diagnosis* improves, which given how much of this project has been "why
did it stop" is the point.

---

## Shape

Each hardware executable becomes a small set of `Service` conformers run by
one `ServiceGroup`:

```
ServiceGroup
├── TransportService     starts first, stops last
├── StateReaderService   the LowState subscription loop
├── MotionWatchService   the 1Hz reclaim poll (hardware tools only)
└── ControlLoopService   stand-up -> ramp -> policy -> stop -> lie down
```

`StopFlag`, the `DispatchSource` signal source, and the unstructured
`Task {}`s all disappear. `ControlLoopService.run()` observes cancellation
directly.

The existing abort paths keep their current meanings and remain distinct
from a signal-driven shutdown: the `LowState` watchdog, the fall detector,
and `MotionControlWatch` each stop the loop for their own reason and log
it. None of them publishes on the way out either.

## Non-goals

- No behaviour change to any control sequence: stand-up, soft-start ramp,
  policy handoff, deceleration and lie-down keep their current timings,
  gains and poses.
- No change to what reaches the motors. `JointLimitClamp` stays exactly
  where it is.
- `swift-configuration` does not reach `go2-walk-policy-real` in the first
  pass. That binary is the only one proven end-to-end on hardware, and it
  gains new dependencies last.

## Sequencing

1. **`sim`** — no safety implications, the largest argument surface, and
   where the parsing bugs actually occurred. ArgumentParser subcommands
   replace its hand-rolled `list`/`run` dispatch. Proves the shape.
2. **Dev tools** — `go2-demo`, `go2-policy-demo`, `go2-walk-policy-demo`,
   `go2-observe`. ArgumentParser, plus Configuration where env reads exist.
3. **`go2-network-bridge`** — first deployed binary to get ServiceLifecycle,
   and it never publishes `LowCmd` in either direction, so a lifecycle
   mistake there cannot move a robot.
4. **`go2-hardware-bringup`**, then **`go2-walk-policy-real`** — last, with
   constraint 1 carved out and constraints 2-4 explicitly verified.

Each step keeps `swift build` and `swift test` green, and steps 3-4 are
validated on hardware only under the existing checklist.

## Open question

`swift-configuration` and `swift-service-lifecycle` both need to build for
linux/arm64 inside the deployed container image. Both are pure Swift and
expected to be fine, but "expected to be fine" is how the MLX-on-Linux
claim in this repo got written, and that turned out to be two documents
disagreeing for months. Verify by building, at step 3, before either
reaches a hardware tool.
