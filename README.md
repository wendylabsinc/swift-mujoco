# swift-mujoco

Swift bindings for the MuJoCo physics engine.

## Prerequisites
Install MuJoCo (headers + shared lib) from the pip wheel. The system Python may not have
a `mujoco` wheel available (e.g. Python 3.14) — use a Python 3.12 environment via `uv`:

    uv venv --python 3.12 .venv-mujoco
    uv pip install --python .venv-mujoco/bin/python mujoco
    PYTHON=.venv-mujoco/bin/python MUJOCO_PREFIX="$HOME/.local" ./Scripts/install-mujoco.sh

This installs headers/lib into `$HOME/.local` (no `sudo` required) and writes
`$HOME/.local/lib/pkgconfig/mujoco.pc`.

Requires macOS 26+ on Apple platforms: `Package.swift` declares
`.macOS(.v26)` package-wide because `MuJoCo`'s `Mat3` uses `InlineArray`,
which needs macOS 26 (see [Allocation behaviour](#allocation-behaviour)
below for the full rationale). Linux is unaffected — `platforms:` only
constrains Apple platforms, and Linux is where this actually deploys.

## Build & test
    export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
    swift build
    swift test --skip MLXPolicyTrainingTests

`MLXPolicyTrainingTests` needs Xcode's build system — see
[RL sample (MLX-Swift)](#rl-sample-mlx-swift) below.

## What's here

- `MuJoCo` — Swift bindings: model/data, physics, sensors, raycasting, offscreen
  rendering, spec composition.
- `WendyMuJoCo` — JSON scene/state streaming for the Wendy Sim tab, plus
  Menagerie model resolution.
- `mujoco-rl-demo` — REINFORCE and PPO trained against a cartpole balance
  task using [MLX-Swift](https://github.com/ml-explore/mlx-swift). macOS
  only (MLX is Metal-backed); the target and its `mlx-swift` dependency are
  gated behind the `MUJOCO_RL_DEMO=1` environment variable in
  `Package.swift` — not `#if os(macOS)` (see
  [RL sample (MLX-Swift)](#rl-sample-mlx-swift) below for why) — so a
  default build never sees them.
- `RobotKit` — sim-to-real framework: canonical robot state/command types, the
  observation encoder and action decoder that define the sim-to-real contract,
  transports, and the control loop; also hosts the shared `Environment`
  protocol and run-mode signaling (`RunMode`/`RunModeKey`) used by the
  cartpole and Go2 RL demos. Rollout collection itself lives in
  `Sources/MuJoCoRLEnv/Rollout.swift`, not here. `RobotKitGo2` adds Unitree
  Go2 messages, CRC, and the adapter; `RobotKitSim` drives a MuJoCo Go2 that
  speaks the robot's own wire messages; `RobotKitROS2` provides the DDS
  transport.
- `RobotKitTraining` — `Go2TrainingEnv`, an `Environment` conformance
  wrapping `RobotKitSim.Go2Simulator` for RL training, plus
  `Go2TrainingObservation` (the policy-input vector, built from
  `RobotKit.ObservationEncoder`'s output), `Go2PolicyScaling` (the
  observation-scale factors shared by training and inference), and
  `Go2PolicyController` (a `RobotKit.Controller` running a trained
  policy's mean action at inference time, used by `go2-policy-demo`).
  `Go2PolicyController` lives here rather than in the `go2-policy-demo`
  executable itself because this repo's demo executables have no test
  targets of their own — putting it in a library target is what makes it
  testable at all. Unlike the MLX-Swift targets below, it has no MLX
  dependency and is not gated behind `MUJOCO_RL_DEMO=1` — like `RobotKitSim`,
  it builds and its tests are registered unconditionally. Unlike
  `RobotKitSimTests` (which runs against a small synthetic fixture with no
  external dependency), `RobotKitTrainingTests` constructs a real
  `Go2TrainingEnv` and needs the real Go2 Menagerie model fetched into
  `.cache/mujoco_menagerie` first — see the fetch commands in
  [Sim-to-real demo (Go2)](#sim-to-real-demo-go2).
- `go2-policy-demo` — runs a trained Go2 locomotion policy (a checkpoint
  produced by `go2-locomotion-demo --learn`) through the same
  `RobotRuntime`/DDS wire path `go2-demo` proves matches real hardware, in
  both `--mode sim` and `--mode loopback`. Unconditional — no MLX dependency,
  since inference only needs `MuJoCoRLEnv.policyForward`'s plain-array
  forward pass, not the MLX-backed trainer.
- `MLXPolicyTraining` — MLX-Swift policy/value networks and PPO training
  step shared by `mujoco-rl-demo` and `go2-locomotion-demo`. macOS only
  (MLX is Metal-backed), gated behind `MUJOCO_RL_DEMO=1` in `Package.swift`
  alongside the other RL-demo targets, not `#if os(macOS)`.
- `go2-locomotion-demo` — trains a Go2 locomotion policy via PPO and runs it
  live. See [Go2 locomotion demo (MLX-Swift)](#go2-locomotion-demo-mlx-swift)
  below. macOS only, same reason as `mujoco-rl-demo`.
- `go2-observe` — a passive, read-only connectivity check against a real (or
  loopback) Go2: subscribes to `LowState` and prints a low-rate summary.
  Never constructs or publishes a `LowCmd`. The first step of the hardware
  bring-up checklist — see
  [Hardware bring-up (Go2)](#hardware-bring-up-go2) below.
- `go2-hardware-bringup` — the actual first-motion tool for a real Go2: reads
  the robot's measured starting pose from its first real `LowState`, then
  soft-starts to `Go2JointMap.defaultStandPose` over a few seconds and holds.
  Only ever run under the supervised checklist. See
  [Hardware bring-up (Go2)](#hardware-bring-up-go2) below.
- `go2-network-bridge` — a state-only relay deployed to the Go2's own
  companion computer: subscribes to real `LowState` on the robot's Ethernet
  DDS network (a segment the robot's WiFi is not bridged onto) and republishes
  it unmodified onto WiFi, so off-robot tooling like `go2-observe` can see it.
  No `LowCmd` code path exists in this binary, in either direction. See
  [Hardware bring-up (Go2)](#hardware-bring-up-go2) below.
- `go2-walk-policy-demo` — runs the ported `walk-these-ways-go2` locomotion
  policy (see `Go2WalkPolicy`) against `Go2Simulator` in sim and prints the
  forward displacement/fall outcome; a human-watchable counterpart to the
  automated `Go2WalkPolicySimRunnerTests` proof that the port walks forward
  ≥1m without falling. Unconditional — no MLX dependency.
- `sim` — runs declared simulation scenarios across a sweep of seeded
  conditions and reports percentile metrics (distance, fall rate, final
  base height, peak joint velocity). This is where the numbers in
  `go2-walk-policy-real`'s `--walk-distance` conversion and the checklist's
  warnings come from — measured, seeded and reproducible. Every episode is
  reproducible from its seed, which failed episodes report. Use
  `-c release`.

      swift run -c release sim list
      swift run -c release sim run --scenario walk-then-stop
      swift run -c release sim run --scenario walk-budget-sweep
      swift run -c release sim run --scenario walk-only
      swift run -c release sim run --scenario walk-then-stop --seed 4242

  Three scenarios: `walk-then-stop` sweeps the same `walkSteps` axis
  `walk-budget-sweep` does, but over a different range and with jitter
  applied -- `walk-then-stop` covers 108...140 by 2 (2.16-2.80s budgets)
  across 5 jittered seeds, while `walk-budget-sweep` covers 50...500 by 50
  (1-10s budgets) with a single unjittered seed, reproducing the original
  deterministic measurements; `walk-only` is axis-free -- no budget, no
  stop, just walking for a fixed episode length -- for a walking-speed
  measurement the other two cannot give cleanly, since they always end by
  decelerating and folding.

- `go2-walk-policy-real` — runs the same ported policy against a real (or
  loopback) Go2 over DDS, reusing `go2-hardware-bringup`'s soft-start ramp,
  joint-limit clamp, and watchdog, plus a policy-specific fall detector. A
  new capability class (autonomous walking commands, not a fixed stand
  pose) — refuses to publish any `LowCmd` without an explicit
  `--confirm-real-motion` flag. Only ever run under the supervised
  checklist: [`docs/go2-walk-policy-real-checklist.md`](docs/go2-walk-policy-real-checklist.md).

### Sensors

    let imu = model.sensor(named: "imu-gyro")!
    data.withSensorValues(imu) { v in /* v: UnsafeBufferPointer<Double>, no allocation */ }
    switch imu.kind { case .gyro: ...; default: ... }

### Raycasting / lidar

    let pattern = LidarPattern(azimuthCount: 180, elevationCount: 16,
                               azimuthSpanRadians: 2 * .pi,
                               elevationSpanRadians: .pi / 2)
    let batch = MjRayBatch(capacity: pattern.rayCount)
    let hits = batch.cast(model: model, data: data,
                          origin: data.sitePos(lidarSite),
                          directions: pattern.directions)

### Offscreen cameras

Requires a GL implementation at runtime. On Linux install `libegl1` and, for
CPU-only rendering, `libgl1-mesa-dri`, then set `EGL_PLATFORM=surfaceless` and
`LIBGL_ALWAYS_SOFTWARE=1`. Check `MjOffscreenRenderer.isAvailable` to degrade
gracefully where there is none.

    let r = try MjOffscreenRenderer(model: model, width: 640, height: 480)
    let frame = try r.render(data: data, cameraId: camId)
    // frame.rgb  : [UInt8], w*h*3, rgb8, top-down
    // frame.depth: [Float], w*h, metres, top-down, .infinity where nothing was hit

## CI

`.github/workflows/ci.yml` builds and tests on Linux (amd64 + arm64, via Mesa
llvmpipe software rendering) and macOS on every push to `main` and every pull
request. The Linux job sets `SWIFT_MUJOCO_REQUIRE_GL=1` so a runner that loses
its GL stack fails the build instead of silently skipping the render tests.

## Allocation behaviour

The hot paths are allocation-free; the ergonomic paths are not, and each says which
it is. The rule of thumb: anything returning `[Double]` allocates, anything
returning a value type or taking caller storage does not.

| Instead of | Use | Why |
|---|---|---|
| `data.qpos` | `data.qposSpan`, or `withQpos { }` | the Array is rebuilt per access |
| `data.xmat(i)` / `bodyMat(i)` | `data.bodyMatrix(i)` → `Mat3` | `Mat3` stores nine scalars inline |
| `geomXmat`/`siteMat`/`camMat` | `geomMatrix`/`siteMatrix`/`camMatrix` | same |
| `data.getFullState()` | `data.readFullState(into:)` | reuse one buffer across an MPC loop |
| `renderer.render(data:cameraId:)` | `render(data:cameraId:into:)` + `FrameBuffer` | ~1.7 MB/frame at 640×480 otherwise |

`Vec3`/`Quat`/`Mat3` arithmetic is `@inlinable`, so it inlines into consumer code
rather than crossing a module boundary per operation.

`Mat3` stores its nine doubles in an `InlineArray` (`[9 of Double]`) — fixed-size,
no indirection, no refcount. `InlineArray` is `@available(macOS 26, *)`, which is
why the package declares `platforms: [.macOS(.v26)]`; **Linux is unaffected**, since
`platforms:` only constrains Apple platforms, and Linux is where this actually
deploys. CI's macOS job therefore needs a `macos-26` runner or newer.

Two `InlineArray` quirks that surface in the API: it is not a `Collection` (index
`m` directly, or use `Mat3.span`/`Mat3.array`) and it has no `Equatable`
conformance, so `Mat3.==` is written out rather than synthesised.

### `Span` accessors are experimental

`qposSpan`, `qvelSpan`, `qaccSpan`, `ctrlSpan`, `sensordataSpan` and
`sensorValuesSpan(_:)` return a borrowed `Span`, which the compiler prevents from
outliving the `MjData` — stronger than the `with*` closures, which hand out an
`UnsafeBufferPointer` you are merely asked not to escape.

**Calling them needs nothing special.** *Building this package* does: producing a
`Span` from a class wrapping a raw C pointer currently needs the `Lifetimes`
experimental feature, the underscored `@_lifetime`, and the stdlib-internal
`_overrideLifetime`. All three live in `Sources/MuJoCo/MjSpan.swift` and nowhere
else, so if a toolchain changes their spelling that one file can be deleted without
touching the rest of the library. That is also why the `with*` closure accessors
remain — the primary hot-path API does not depend on unstable spellings.

Note that `Span` is not a `Collection` in Swift 6.3: no `map`/`reduce`/`first`, no
`Array(span)`. Iterate `for i in span.indices`.

## Concurrency

Structured only — no detached tasks, no `DispatchQueue`, no completion handlers.
`collectBatch` fans rollouts out over a `TaskGroup`.

`MjModel`, `MjData`, `MjSpec`, `MjRayBatch`, `MjOffscreenRenderer` and `Handle` are
deliberately **not** `Sendable`: they wrap mutable C state that is unsafe to touch
from two isolation domains. Keep each on one. Everything that is *data* —
`Vec3`, `Mat3`, `Quat`, `RayHit`, `Contact`, `RenderedFrame`, `FrameBuffer`,
`PolicyWeights`, `LidarPattern`, the `*Info` structs — is a `Sendable` value type
and crosses freely.

`Handle` has two forms of the frame pump. Use `syncAsync()` from a `Task`: while the
sim is paused it suspends, whereas `sync()` parks the calling thread with
`Thread.sleep` and would hold a cooperative-pool thread (one per core) for the whole
pause. `syncAsync()` is also cancellation-aware.

## RL sample (MLX-Swift)

The RL demo target is **opt-in**, behind `MUJOCO_RL_DEMO=1`. It is not gated on
`#if os(macOS)`, because a manifest's `#if os(...)` describes the machine running
SwiftPM rather than the build target — so on a Mac cross-compiling for Linux
ARM64 (what `wendy run` does when building a Swift app for a device) that branch
was true and dragged Metal-only `mlx-swift` into a Linux build graph. Without the
variable, `MujocoRLDemo`, `MujocoRLDemoTests` and the `mlx-swift` dependency are
absent from the package entirely.

Because the dependency is conditional, `Package.resolved` only carries pins for
the default (RL-demo-off) configuration. Building with `MUJOCO_RL_DEMO=1` adds
`mlx-swift` pins locally — **don't commit that diff**; it gets pruned again by the
next default build. `mlx-swift` is pinned `exact:` in `Package.swift` so the
opt-in build stays reproducible without them.

`mlx-swift` also can't execute at runtime under plain `swift build`/`swift run`
— SwiftPM's command-line build can't compile the Metal shaders it needs
(see [mlx-swift's README](https://github.com/ml-explore/mlx-swift#readme)).
Build and run it via `xcodebuild` instead:

    export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
    export MUJOCO_RL_DEMO=1
    xcodebuild build -scheme mujoco-rl-demo -destination 'platform=macOS' -derivedDataPath .build-xcode
    .build-xcode/Build/Products/Debug/mujoco-rl-demo reinforce   # or: ppo

Trains a Gaussian policy to balance a cartpole. Rollout collection runs
`CartpoleEnv` episodes in parallel across a `TaskGroup`. Each worker owns its own
`MjData`; the compiled `MjModel` is shared process-wide, because compiling it per
episode (which writes and re-parses a temp MJCF file) cost more than the physics
it was setting up. Sharing is sound because `mj_step` takes `mjModel` as `const`
— but `MjModel`'s lazy introspection caches are mutable, so they are pre-warmed
on a single thread before the model is published and only ever read afterwards.
MLX is only used for the actual gradient step — action sampling during rollout is
a hand-rolled Swift forward pass over a plain snapshot of the policy weights, in
`Sources/MuJoCoRLEnv/`.

`MLXPolicyTrainingTests` (the tests covering the MLX-dependent pieces) can't run
under plain `swift test` for the same reason — verify them locally with

    xcodebuild test -scheme swift-mujoco-Package -destination 'platform=macOS' \
      -skipPackagePluginValidation

(`-skipPackagePluginValidation` is required for the whole-package scheme
specifically: it builds `WorldSimServerCore`, which uses the
`JSONSchemaPlugin` build-tool plugin, and a headless `xcodebuild` invocation
with no prior DerivedData has no way to grant that plugin's one-time trust
approval otherwise — confirmed by running the command above both with and
without the flag. Single-target schemes that don't touch
`WorldSimServerCore`, like `mujoco-rl-demo` and `go2-locomotion-demo`
themselves, build fine without it.)

CI runs `swift test --skip MLXPolicyTrainingTests` and never executes this
target's tests.

## Go2 locomotion demo (MLX-Swift)

`go2-locomotion-demo` wires `RobotKit` + `MuJoCoRLEnv` + `MLXPolicyTraining` +
`RobotKitTraining` into a runnable PPO training/inference loop for a
MuJoCo-simulated Unitree Go2 quadruped, trained against the same
`RobotKitSim.Go2Simulator` the sim-to-real demo below proves matches real
hardware's wire protocol. Like `mujoco-rl-demo` above, it links
`MLXPolicyTraining` (MLX-Swift, Metal-backed), so it needs `xcodebuild` for
the same reason — a plain `swift build`/`swift run` compiles it fine but
fails at runtime (`MLX error: Failed to load the default metallib`) because
SwiftPM's command-line build can't compile the Metal shaders MLX needs.

`Go2TrainingEnv` (used underneath by both `--learn` and inference below)
resolves a real Go2 Menagerie model with no fetch-on-demand fallback — fetch
it first with the one-time commands in
[Sim-to-real demo (Go2)](#sim-to-real-demo-go2), or both commands below abort
with a `preconditionFailure`.

    export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
    xcodebuild build -scheme go2-locomotion-demo -destination 'platform=macOS' -derivedDataPath .build-xcode
    .build-xcode/Build/Products/Debug/go2-locomotion-demo --learn   # train
    .build-xcode/Build/Products/Debug/go2-locomotion-demo           # run inference from the checkpoint

Unlike the whole-package test command above, building just the
`go2-locomotion-demo` scheme does **not** need `-skipPackagePluginValidation`
— this target doesn't depend on `WorldSimServerCore`/`JSONSchemaPlugin` at
all (see the WorldSim paragraph below), so there's no plugin to validate.

`--learn` trains a Go2 locomotion policy via PPO (`PPOTrainer`, in
`MLXPolicyTraining`) against `Go2TrainingEnv`, checkpointing weights to
`go2-policy-checkpoint.json` every 20 iterations and on exit. Without
`--learn`, it loads that checkpoint and runs the policy live. **The
checkpoint path is relative to the current working directory**, not to the
binary — `--learn` and the inference run both need to be invoked from the
same directory, or inference will report `No checkpoint at <path> — run
with --learn first.` and refuse to start.

Both modes stream the running sim into `WendyMuJoCo.WorldSimRecorder`'s slot
files for the Sim tab, exactly like `mujoco-live-demo`. Unlike
`mujoco-live-demo`, though, `go2-locomotion-demo` does **not** host the
WorldSim HTTP router itself (it has no `WorldSimServerCore` dependency at
all) — to actually watch it in the Sim tab you need a separately running
`wendy-worldsim-server` (`swift run wendy-worldsim-server`, or the
`xcodebuild`-built equivalent) serving those slot files.

## Sim-to-real demo (Go2)

    # one-time: fetch the Go2 model
    git clone --depth 1 --filter=blob:none --sparse \
      https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
    git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2

    swift run go2-demo --mode sim        # in-process, no serialization
    swift run go2-demo --mode loopback   # same code over real DDS

Both modes run the identical controller, encoder, decoder, and adapter. In
`loopback` the simulator publishes genuine `unitree_go/LowState` on `/lowstate`
and consumes `/lowcmd`, so the vendor-message path that will face hardware —
CDR serialization, the Unitree CRC, and the FR/FL/RR/RL leg-order remap — is
exercised without a robot.

Note the two joint orders in play: MuJoCo's Menagerie model declares legs
FL, FR, RL, RR, while Unitree firmware indexes motors FR, FL, RR, RL.
`RobotKit`'s canonical order is the firmware's, and `Go2JointMap` is the single
place the two are reconciled.

## Running a trained policy (go2-policy-demo)

    # one-time: fetch the Go2 model (see "Sim-to-real demo (Go2)" above)
    # one-time: train a checkpoint (see "Go2 locomotion demo" above)

    swift run go2-policy-demo --checkpoint go2-policy-checkpoint.json --mode sim
    swift run go2-policy-demo --checkpoint go2-policy-checkpoint.json --mode loopback

Unlike `go2-demo`'s `StandController`, this runs the trained policy's own
mean action every control tick, using `Go2TrainingEnv`'s training-time pose
and per-joint action scale (via `Go2PolicyController`) rather than Phase 1's
stand pose — so the checkpoint sees the same inputs it was trained against,
whether driven in-process or over real DDS.

## Hardware bring-up (Go2)

Bringing a real Go2 up under this codebase's control for the first time is a
supervised, step-by-step process — read and follow
[`docs/go2-hardware-bringup-checklist.md`](docs/go2-hardware-bringup-checklist.md)
in full before running anything against real hardware. It covers, in order: a
physical safety check, a network check, disabling the robot's own factory
motion controller (required — running both controllers at once defeats this
tool's soft-start safety guarantee entirely), a zero-risk observe-only
connectivity check (`go2-observe`), and only then the actual first motion
(`go2-hardware-bringup`).

    swift run go2-observe             # read-only; never publishes a command
    swift run go2-hardware-bringup    # soft-starts to the stand pose and holds

Both accept `--domain <id>` (default `0`) and `--topic-state <name>`
(default `lowstate`); `go2-hardware-bringup` additionally accepts
`--topic-command <name>` (default `lowcmd`).

If the DDS network the robot's `LowState` actually lives on isn't reachable
from where `go2-observe`/`go2-hardware-bringup` run (e.g. the robot's
companion computer has a WiFi network separate from the Ethernet segment its
own controller uses — the case this codebase was built against), deploy
`go2-network-bridge` to the companion computer first (see its `Dockerfile` +
`wendy.json`) so real state actually reaches WiFi. `go2-observe` and
`go2-network-bridge` both also accept `--peer`/`--wifi-peer <ip>` (switch
from multicast to explicit unicast discovery) and
`--interface`/`--wifi-interface <name>` (pin the local network interface
CycloneDDS binds to) — diagnostics for networks where multicast isn't
forwarded, or hosts with multiple active interfaces where automatic
selection picks the wrong one.
