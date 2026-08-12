# MLX-on-CUDA on an NVIDIA DGX Spark — integration spike

**Branch:** `jo/mlx-cuda-spark`
**Question:** can this repo's MLX-based Swift RL training stack run on a DGX Spark
(arm64, GB10 Grace Blackwell) through mlx-swift's Linux CUDA backend?

This is an exploratory spike. The valuable output is a precise account of what
works, what does not, and exactly where it stops.

**Headline: yes — and as of 2026-08-12 it is not just a build claim.** Swift MLX
code ran on a DGX Spark's GB10 GPU through mlx-swift's CUDA backend and trained a
small MLP, loss 0.822506 → 0.166592 over 2000 Adam steps in 36.1s. The GPU is
established positively rather than inferred (§8.3). Getting there needed one
upstream fix — a `waitpid` deadlock in mlx-swift's `encuda` transpiler, now
`wendylabsinc/mlx-swift#3` — after which the intended Stagefile build path works
with no parallelism cap.

The rest of this document is the record of how that was established, written
before it succeeded. §§1–7 are left as they were; §8 is the outcome. Two things
in the earlier sections are now historical rather than current: §4.4's `encuda`
deadlock is fixed at the source, and §7.1's proposed `jobs:` Stagefile-schema
change is not needed. Both are called out in §8.2.

The one thing still open is **MuJoCo on arm64 Linux**, which
`go2-locomotion-demo --learn` needs and which is an independent packaging
problem, not an MLX one (§7.2, §8.6).

---

## 1. The target device

> **Hostname note.** This section records `spark-edeb.local`, the Spark this
> spike started on. That host has since left the network and the work was
> finished on **`spark-3011.local`**, which reports the same values in every
> field below except an incidental few MiB of `memTotalBytes`. The table stands
> as measured; every *command* in this document has been repointed. See §8.

`wendy device info --device spark-3011.local`, the fields that matter:

| field | value |
| --- | --- |
| `cpuArchitecture` | `arm64` |
| `cpuCount` | 20 |
| `gpuVendor` | `nvidia` |
| `gpuArch` | **`sm_121`** |
| `cudaVersion` | `13.0.3` |
| `os` / `osVersion` | `ubuntu` / `24.04` |
| `memTotalBytes` | 130663821312 (≈122 GiB unified) |
| `diskTotalBytes` | 4031871553536 (≈3.7 TiB, ≈2.5 TiB free) |

`sm_121` is GB10 (Grace Blackwell). Worth stating plainly because two nearby
numbers are wrong: `sm_87` is Jetson Orin (a *different* device on this network)
and `sm_110` is Thor. No tooling here has an `sm_121` profile yet — see §5.5.

---

## 2. Result summary

| # | Step | Result |
| --- | --- | --- |
| 1 | `swift build` + `swift test` pass **without** `MUJOCO_RL_DEMO=1` | **PASS** — build clean, 485 tests pass, re-verified after every change |
| 2 | `MUJOCO_RL_DEMO=1 swift build` on macOS against the local mlx-swift fork | **PASS** — `Build complete! (140.25s)` |
| 3 | mlx-swift compiles for **linux/arm64** with `SPM_CUDA=1` in a container | **PASS** — `Build of product 'MLX' complete! (726.10s)`, 0 errors |
| 4 | Something MLX-backed runs on the Spark and touches the GPU | **PASS** — see §8. `Device(gpu, 0)`, three `/dev/nvidia*` nodes open by the process, `libcuda.so.595.58.03` mapped, 48–64× over CPU on the same matmul. (This row read NOT REACHED until 2026-08-12; §4.4 is the record of why and is left standing.) |
| 5 | A small MLX training loop on the Spark's GPU | **PASS** — see §8. 2000 Adam steps in 36.1s, loss 0.822506 → 0.166592 |
| 6 | `go2-locomotion-demo --learn` on the Spark | **not attempted** — needs MuJoCo on arm64 Linux, an independent packaging problem. Assessment in §7.2 |

---

## 3. What changed, and why

### 3.1 `Package.swift` — mlx-swift is now a local path dependency

Before:

```swift
dependencies.append(.package(url: "https://github.com/ml-explore/mlx-swift", exact: "0.31.6"))
```

After:

```swift
let mlxSwiftPath =
    ProcessInfo.processInfo.environment["MLX_SWIFT_PATH"] ?? "../mlx-swift"
dependencies.append(.package(path: mlxSwiftPath))
```

The local checkout (`/Users/joannisorlandos/git/wendy/mlx-swift`, branch `main`,
`d7213f9` = `0.31.6-46-gd7213f9`) carries a `CompiledFunction` compile-cache fix
that is in no release, and it is the checkout the CUDA work needs to be able to
edit.

The surrounding comment was also corrected. It justified the `MUJOCO_RL_DEMO=1`
gate by calling mlx-swift "Metal-only", which is no longer true. **The gate
itself is still right and still load-bearing** — it exists because `#if os(...)`
in a *manifest* describes the machine running SwiftPM, not the build target, so
a Mac cross-compiling for Linux ARM64 would otherwise pull MLX into a Linux
build graph. That reasoning is untouched by which GPU backends exist. The wrong
justification was corrected in place rather than deleted, because it is exactly
the kind of claim that gets re-derived if the correction is not explicit.

### 3.2 `Dockerfile.mlx-cuda-probe` — the local linux/arm64 CUDA toolchain

A near-verbatim copy of the reference image from mlx-swift's own CUDA PR
(`ml-explore/mlx-swift#413` →
`github.com/gmondada/cuda-toolkit-docker/blob/main/Dockerfile.ubuntu24`).
Not a deployment image; it exists to answer step 3 quickly and locally, and it is
the environment every "verified" claim below was verified in.

### 3.3 `Deploy/mlx-cuda-spark/` — a standalone Stagefile project

Four files: `Package.swift`, `Sources/mlx-cuda-smoke/main.swift`,
`build.stagefile.yaml`, `wendy.json`. Its only dependency is mlx-swift.

Standalone for three reasons that bite simultaneously:

- **The Stagefile filename constraint.** The wendy CLI detects a Stagefile only
  at the literal name `build.stagefile.yaml`, one per project directory, and a
  detected Stagefile outranks a Dockerfile in the same directory. This repo
  already parks two Stagefiles under non-magic names (`Stagefile`,
  `Stagefile.go2-walk-policy-real`) for exactly this reason. A third at the root
  under the magic name would silently change what a bare `wendy run` builds.
  `wendy run --prefix Deploy/mlx-cuda-spark` gives the spike its own project
  directory and **leaves every existing build path untouched**.
- **Build-context scope.** A Stagefile's `copy: from: local` paths resolve inside
  the project directory, which is also the Docker build context. Nothing outside
  `Deploy/mlx-cuda-spark` is reachable — not `../../Sources`, and not the sibling
  `mlx-swift` checkout. That is why the deployed package resolves mlx-swift from
  its *remote* URL by default, with `MLX_SWIFT_PATH` to override locally.
- **Attribution.** The root package needs MuJoCo, a pkg-config system library.
  MuJoCo-on-arm64-Linux is a separate porting problem; pulling it in would mean a
  failure here could not be blamed on MLX with any confidence.

### 3.4 `.gitignore`

`Dockerfile.generated` and `Dockerfile.generated.dockerignore` — the wendy CLI
writes these next to a Stagefile on every build. `build.stagefile.lock.yaml` *is*
committed: it pins the two base-image digests and the download checksums.

---

## 4. Step-by-step findings

### 4.1 Step 1 — the default build never depends on MLX ✅

```
$ export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
$ swift build     # Build complete! (9.32s)
$ swift test      # Test run with 485 tests in 2 suites passed after 13.639 seconds.
```

Re-run after every change on this branch, including after adding
`Deploy/mlx-cuda-spark/` (a nested `Package.swift` inside the repo is invisible
to the root package — SwiftPM only walks declared target paths).

### 4.2 Step 2 — the repoint itself is harmless ✅

```
$ MUJOCO_RL_DEMO=1 swift build     # Build complete! (140.25s)
```

Note for whoever runs the demo next: the resulting **macOS CLI binary cannot
run** MLX from SwiftPM —

```
MLX error: Failed to load the default metallib. library not found ...
    at Source/Cmlx/mlx-c/mlx/c/stream.cpp:115
```

The Metal shader bundle is not laid down next to a SwiftPM CLI product. This is
pre-existing, unrelated to this branch, and is why the `Makefile` drives the demo
through `xcodebuild` rather than `swift run`. It does not affect Linux/CUDA,
which has no metallib at all.

### 4.3 Step 3 — mlx-swift builds for linux/arm64 with CUDA ✅

This was the open question, and it passes.

```
$ docker build --platform linux/arm64 -f Dockerfile.mlx-cuda-probe -t mlx-cuda-probe:arm64 .
$ docker run --rm --platform linux/arm64 -v <mlx-swift-copy>:/workspace/mlx-swift \
    mlx-cuda-probe:arm64 bash -lc 'cd /workspace/mlx-swift && SPM_CUDA=1 swift build --product MLX --jobs 2'
...
[684/690] Linking Example1
[685/690] Linking CustomFunctionExampleSimple
[688/690] Linking CustomFunctionExample
[689/690] Linking Benchmarks
Build of product 'MLX' complete! (726.10s)
```

Zero `error:` lines. Only pre-existing warnings from `MLXNN/Module.swift`
(`conditional downcast from 'T?' to 'T' does nothing`), which are present on
macOS too.

Linking is the part that could plausibly have failed on arm64 and did not:
`Example1`, `Tutorial`, `Benchmarks` and both custom-function examples all
linked against `-lcudnn -lcublas -lcublasLt -lnvrtc -lcudart -lcuda` plus
`-lgfortran -lblas -llapack -lopenblas`.

### 4.4 Step 4 — blocked by an intermittent deadlock in mlx-swift's `encuda` ⛔

The Stagefile compiles correctly and the image builds up to the Swift step. What
stops it is a hang inside mlx-swift's CUDA transpiler.

**Symptom.** The build sits at ~0% CPU indefinitely. After 19 minutes:

```
$ docker exec buildx_buildkit_wendy-oci0 ps -eo pid,stat,comm
  PID STAT COMMAND
52085 S    encuda-tool
52088 Z    nvcc            <-- zombie, never reaped

$ cat /proc/52085/wchan
hrtimer_nanosleep

$ ls -l /proc/52085/fd
0  -> /dev/null
10 -> pipe:[1333051]     (read end)
11 -> pipe:[1333051]     (WRITE end of the same pipe)
12 -> pipe:[1333052]
13 -> pipe:[1333052]
...                       (this pattern repeats for ~10 pipes)
```

`encuda-tool` holds **both ends** of the pipes it is reading from, so the read
can never see EOF even though the `nvcc` child has already exited. The parent
never `waitpid`s the child (hence the zombie) and sits in a sleep loop.

The file it stalled on:

```
.../Source/Cmlx/mlx/mlx/backend/cuda/conv/gemm_conv.cu
 -o .../plugins/outputs/mlx-swift/Cmlx/destination/CudaBuild/mlx/mlx/backend/cuda/conv/gemm_conv.cpp
```

**It is not that file, and not the build configuration.** Invoking `encuda`
directly on `gemm_conv.cu` with the identical arguments completes in seconds,
with both a debug-built and a release-built `encuda-tool`:

```
### debug   rc=0 elapsed=3s outsize=15317560
### release rc=0 elapsed=2s outsize=15317560
```

And the transpiled `gemm_conv.cpp` (15.5 MB) was in fact fully written before the
hang. So `encuda` finishes its work and then fails to exit. The distinguishing
variable is **parallelism**: the clean run in §4.3 used `--jobs 2` and transpiled
all 96 `.cu` files; the Stagefile-generated `swift build` passes no `--jobs`, so
SwiftPM uses every core on the host.

**A second failure mode this exposes.** When the hung `encuda-tool` is killed,
`swift build` exits **0** without having built the product. Because the generated
Dockerfile chains with `&&`:

```dockerfile
RUN ... swift build ... --product 'mlx-cuda-smoke' \
    && BIN="$(swift build ... --show-bin-path)" \
    && mkdir -p .build/release \
    && find "$BIN" -mindepth 1 -maxdepth 1 \( -type f -o -name '*.bundle' \) -exec cp -a '{}' .build/release/ ';'
```

…the `RUN` succeeds, BuildKit **caches the layer as good**, and the failure
surfaces one stage later as a confusing missing-file error:

```
#23 [smoke 4/5] COPY --from=builder /app/.build/release/mlx-cuda-smoke /app/mlx-cuda-smoke
#23 ERROR: failed to calculate checksum of ref ...: "/app/.build/release/mlx-cuda-smoke": not found
```

Inspecting the cached builder stage confirms it: `/app/.build/release` contains
only `encuda-tool` and `description.json` — the *plugin tool* products — and not
`mlx-cuda-smoke`. A poisoned cache entry like this must be busted by changing an
input to the stage (touching `Deploy/mlx-cuda-spark/Package.swift` is enough, and
preserves the SwiftPM cache mounts, so the retry resumes rather than restarting).

#### The deadlock is specific to the BuildKit sandbox

The same build, run under a plain `docker run` in `Dockerfile.mlx-cuda-probe`
with `--jobs 2`, **does not hang**. It transpiled all 96 `.cu` files and
compiled the entire CUDA backend and the MLX Swift modules — 381 of 383 build
steps — before stopping on a single error, and that error is in *our own* source,
not in MLX:

```
[380/382] Compiling MLX ArrayAt.swift
[381/383] Compiling mlx_cuda_smoke main.swift
/build/Sources/mlx-cuda-smoke/main.swift:22:12: error: reference to var 'stdout'
    is not concurrency-safe because it involves shared mutable state
20 | func emit(_ message: String) {
21 |     print(message)
22 |     fflush(stdout)
   |            `- error: reference to var 'stdout' ...
/usr/include/stdio.h:150:14: note: var declared here
150 | extern FILE *stdout;		/* Standard output stream.  */
```

That is a Linux-only Swift 6 error — glibc's `stdout` is a plain mutable global,
where Darwin imports it differently — so the macOS build in §4.2 could not have
caught it. It is **fixed** (`FileHandle.standardOutput.write`), but the fixed
binary has not been rebuilt or deployed.

Two conclusions follow, and they are the useful part of this section:

1. **Nothing in mlx-swift's CUDA backend blocks this.** The dependent-package
   build — MLX, the full CUDA backend, and an application linking against it —
   goes all the way through on linux/arm64 outside BuildKit.
2. **The deadlock is environmental, not parallelism.** The second hang was in
   `encuda link`, which is a *single* invocation, so "too many jobs" is not the
   explanation. The distinguishing variable is the BuildKit RUN sandbox: two
   hangs in two BuildKit builds, zero hangs across two plain `docker run` builds
   of the same sources.

#### Where step 4 actually stands

**Not reached, and not for a CUDA reason.** What remains is mechanical: rebuild
with the one-line `stdout` fix, stage the binary into
`Deploy/mlx-cuda-spark/prebuilt/`, and deploy with

```
wendy run --yes --detach --device spark-3011.local \
  --prefix Deploy/mlx-cuda-spark --dockerfile Dockerfile.prebuilt
```

`Dockerfile.prebuilt` exists for exactly this and is the documented workaround
(an explicitly requested `--dockerfile` outranks a detected Stagefile, so the
Stagefile stays the intended path). **No MLX code has been run on the Spark, and
no claim is made here that it works** — only that nothing found so far says it
will not.

### 4.5 Step 5 — not attempted

Gated on step 4. The MuJoCo assessment that would matter for it is in §7.2.

---

## 5. Things worth knowing that were not obvious

### 5.1 mlx-swift's SwiftPM CUDA path is developed on arm64, not x86_64

The prior assumption was that the CUDA backend is x86_64-only. That is true of
mlx-swift's **CI**, which hard-fails on anything else:

```bash
# .github/scripts/setup-linux-cuda.sh
export ARCH=$(uname -m)
if [[ "$ARCH" != "x86_64" ]]; then
    echo "Error: This script is intended for x86_64 arch only."
```

…and that CI job builds via **CMake**, not SwiftPM. There is no CI coverage of
the `SPM_CUDA=1` SwiftPM path at all, on any architecture — which is consistent
with the flake in §4.4 having gone unnoticed.

But the reference environment the SwiftPM CUDA PR points at is
`FROM --platform=linux/arm64 ubuntu:24.04` with the CUDA `sbsa` (ARM64 server)
repo and an aarch64 Swift toolchain. The SwiftPM CUDA path was developed *on*
aarch64. "Untested by CI" is not "unsupported by design".

### 5.2 `encuda` is part of mlx-swift, not the toolchain

`Plugins/CudaBuild/plugin.swift` does `context.tool(named: "encuda")`, and
`encuda` is in neither the Swift toolchain nor `PATH`. It is an
`.executableTarget` **inside mlx-swift itself** (`Source/Encuda`), built from
source as part of the package graph. No extra install step is needed. The
manifest is `swift-tools-version: 6.3;(experimentalCGen)`, which is what lets a
plugin feed generated C++ back into a target — hence the Swift 6.3 floor.

Its job: scan for `.cu` files, run `encuda compile` on each to produce `.cpp`
(driving `nvcc` and `clang++`), then `encuda link` to produce `__cuda_link.cpp`.
mlx has **96 `.cu` files**, and this transpile step — not the Swift compile —
dominates the build (~12 of the 726 seconds' worth of wall time at `--jobs 2`,
and it is where the hang lives).

### 5.3 CUTLASS and cudnn-frontend are hard requirements, and ship nowhere

mlx's CUDA backend includes them directly:

```
mlx/backend/cuda/cutlass_utils.cuh:                #include <cutlass/bfloat16.h>
mlx/backend/cuda/gemms/grouped_gemm_unaligned.cu:  #include <cutlass/gemm/device/gemm_grouped.h>
mlx/backend/cuda/quantized/fp_quantize.cu:         #include <cutlass/float8.h>
```

Neither the CUDA toolkit nor `nvidia/cuda:*-devel` provides them; the reference
Dockerfile `git clone`s both onto `CPLUS_INCLUDE_PATH`. Any containerisation has
to do the same. Commits pinned here:

| | commit |
| --- | --- |
| NVIDIA/cutlass | `dcf215af68a2d08d305076c152a06f201728cd53` |
| NVIDIA/cudnn-frontend | `a4b25874dd45ebb13350c3a5c987ec829d701d9a` |

### 5.4 CUDA 13.2 toolkit, on a 13.0 driver

mlx-swift#413 states CUDA **13.2+** is required — CUDA 12's clang support is too
limited for the CGen path. The Spark reports `cudaVersion 13.0.3`, but that is
the *driver*. CUDA 13.x minor-version compatibility lets a 13.2-toolkit binary
run against a 13.0 driver, so the container carries 13.2 and the host driver is
left alone. Note also the repo path: NVIDIA publishes aarch64 server packages
under `.../ubuntu2404/sbsa/`; the `arm64` path is Jetson/L4T and is a different
package set.

### 5.5 wendy's `cuda:` Stagefile stage cannot be used here

`cuda:` is a bare boolean, not a block, and it resolves a per-architecture
profile from the device's `gpu_arch`. Two independent blockers:

- **No `sm_121` profile.** `internal/stagefile/gpu/profile.go` has exactly one
  entry, `sm_87` (Jetson Orin → CUDA 12.6 → the `pypi.jetson-ai-lab.io/jp6/cu126`
  wheel index). `--gpu-arch sm_121` hard-errors:

  ```
  no CUDA profile for GPU architecture "sm_121" (known: sm_87); a stage
  declaring cuda: cannot be built for it — install the wheels explicitly with
  install.pip[].index instead
  ```

- **It is a Python mechanism.** What `cuda: true` emits is a pip `--index-url`, a
  set of `nvidia-*-cu12` runtime wheels, an `ldconfig` pass over them, and
  `LD_LIBRARY_PATH`. None of that helps a Swift build, which needs CUDA *headers*
  and `nvcc` at build time.

So `build.stagefile.yaml` here contains no `cuda:` key; the toolchain comes from
an `nvidia/cuda:*-devel` base image, which is what the error above recommends.
Adding an `sm_121` profile is a ~5-line change to that `profiles` map, but it
would only help Python workloads.

### 5.6 Stagefile has no raw-shell escape hatch — and did not need one

There is deliberately no `run:` step. Everything this build needs turned out to
be expressible in typed fields:

| need | field used |
| --- | --- |
| `SPM_CUDA=1` in scope for `swift build` | stage `env:` (emitted as `ENV` before the build `RUN`) |
| Swift toolchain tarball | `download[]` with `extract: tar.gz` + `sha256` |
| CUTLASS / cudnn-frontend | `download[]` against GitHub commit tarballs (sha256 auto-pinned into the lockfile) |
| CUDA toolkit | the base image, via `from:` |
| root for the injected NVIDIA device nodes | `user: root` |

Two things are *not* expressible, and both cost something here:

- **`--jobs`** — `build:` accepts only `lang`/`profile`/`product`/`script`. That
  is precisely the knob that would work around §4.4.
- **`-Xswiftc -static-stdlib`** — so the runtime stage has to copy
  `usr/lib/swift/linux` out of the builder explicitly.

### 5.7 `COPY` of a directory copies its contents

`copy:` entries are split one-per-tree (`paths: [Package.swift]` → `/app/`, then
`paths: [Sources]` → `/app/Sources`) rather than combined. A single entry landing
both on `/app/` would splat `Sources/mlx-cuda-smoke` into `/app` and SwiftPM
would not find the target. `Stagefile.go2-walk-policy-real` splits for the same
reason.

---

## 6. Reproducing this

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
cd /path/to/swift-mujoco            # or the jo/mlx-cuda-spark worktree

# Step 1 — the default build must never depend on MLX
swift build && swift test

# Step 2 — the repoint is harmless on macOS
MUJOCO_RL_DEMO=1 swift build

# Step 3 — the load-bearing one: mlx-swift for linux/arm64 with CUDA.
docker build --platform linux/arm64 -f Dockerfile.mlx-cuda-probe -t mlx-cuda-probe:arm64 .
# copy the checkout without .build/.git so the host's macOS artifacts don't leak in
mkdir -p /tmp/mlx-swift-linux
(cd ../mlx-swift && tar cf - --exclude=.build --exclude=.git .) | (cd /tmp/mlx-swift-linux && tar xf -)
docker run --rm --platform linux/arm64 -v /tmp/mlx-swift-linux:/workspace/mlx-swift \
  mlx-cuda-probe:arm64 \
  bash -lc 'cd /workspace/mlx-swift && SPM_CUDA=1 swift build --product MLX --jobs 2'

# Step 4 — build + deploy the GPU smoke test to the Spark
wendy run --yes --detach --device spark-3011.local --prefix Deploy/mlx-cuda-spark
wendy --json device logs --app sh.wendy.mlx-cuda-smoke --device spark-3011.local
```

Diagnosing a stall (§4.4) — if the build sits at ~0% CPU:

```bash
docker stats --no-stream buildx_buildkit_wendy-oci0
docker exec buildx_buildkit_wendy-oci0 sh -c 'ps -eo pid,stat,comm | grep -E "encuda|nvcc"'
# a Z (zombie) nvcc next to a sleeping encuda-tool is the signature
```

Reproducing the *non*-failure, to prove the file is innocent:

```bash
docker run --rm --platform linux/arm64 -v /tmp/mlx-swift-linux:/workspace/mlx-swift \
  mlx-cuda-probe:arm64 bash -lc '
    S=/workspace/mlx-swift/Source/Cmlx
    /workspace/mlx-swift/.build/debug/encuda-tool compile --std c++20 --incremental \
      --clangpp /opt/swift/usr/bin/clang++ \
      -I $S -I $S/mlx -I $S/mlx-c -I $S/json/single_include/nlohmann -I $S/fmt/include \
      $S/mlx/mlx/backend/cuda/conv/gemm_conv.cu -o /tmp/out.cpp'
```

---

## 7. What it would take to finish

### 7.1 The `encuda` deadlock (the only thing between here and step 4)

Ranked by effort:

1. **Cap SwiftPM's parallelism.** The clean run used `--jobs 2` and never hung.
   The Stagefile `build:` field cannot express `--jobs`, so this needs either a
   `jobs:` field added to wendy's Stagefile schema
   (`go/internal/stagefile/spec/spec.go` + `codegen/codegen.go`), or falling back
   to a hand-written `Dockerfile` for this one project. The latter is a
   ~20-minute change and is the pragmatic unblock.
2. **Retry.** It is a race, not a deterministic failure — but note that a
   poisoned BuildKit cache entry (§4.4) must be busted first, or the retry will
   cheerfully reuse the bad layer.
3. **Fix it upstream.** The real bug is in mlx-swift's `Source/Encuda`: it must
   close the write ends of the pipes it hands to the child before reading, and
   must reap the child. This is worth reporting to ml-explore — it is invisible
   to their CI because their CI builds with CMake, not SwiftPM (§5.1). A fix
   belongs in the local fork, which is already the dependency (§3.1).

### 7.2 MuJoCo on the Spark, for step 5

Assessed but not attempted. It looks *easier* than expected and is a genuinely
independent problem:

- `Scripts/install-mujoco.sh` installs MuJoCo from the **`mujoco` pip wheel** and
  already has a `Linux` branch (it drops `libmujoco.so.<ver>`, symlinks it, and
  writes `mujoco.pc`). aarch64 manylinux wheels exist, so there is likely no
  from-source build.
- The blocker is packaging, not porting: that script is **raw shell**, and the
  Stagefile DSL has no way to run it (§5.6). Step 5 via Stagefile would need
  either the `install.pip` + `download` fields to be stretched into doing the
  same job, or a hand-written Dockerfile.
- `go2-locomotion-demo --learn` additionally needs the Go2 Menagerie model at
  `.cache/mujoco_menagerie`, which is gitignored, so it has to be fetched inside
  the image or mounted as a volume.

**If MuJoCo turns out to be the blocker rather than MLX, that is a different
question from the one this spike asked.** The MLX-on-CUDA question is answered:
it compiles for arm64.

### 7.3 Smaller follow-ups

- The macOS metallib issue in §4.2 makes `swift run` unusable for any MLX CLI
  product on macOS. Unrelated to this branch, but it will keep biting.
- The image is large (CUDA devel base + Swift toolchain). If iteration speed
  matters, the builder stage is a good candidate for a prebuilt, pushed base
  image rather than being rebuilt per deploy.

---

## 8. 2026-08-12 — it runs, on the GPU, and it trains

Steps 4 and 5 are done. MLX-backed Swift ran on a DGX Spark through mlx-swift's
CUDA backend, provably on the GPU, and trained a small MLP with the loss going
down. §§1–7 above are left exactly as written; this section only adds what
changed and what was observed.

### 8.1 The target host changed: `spark-3011.local`

`spark-edeb.local` (§1) left the network. The work was finished on
**`spark-3011.local`**, which `wendy device info` reports as the same class of
machine: `arm64`, 20 cores, `gpuVendor nvidia`, `gpuArch` **`sm_121`**,
`cudaVersion 13.0.3`, `ubuntu 24.04`, `memTotalBytes 130663165952` (≈122 GiB
unified) — identical to §1's table in every field but a few incidental MiB of
memory. Every *command* in this document now names the new host; §1's measured
table is left as it was measured, with a pointer.

### 8.2 The Stagefile is the build path again — no `--jobs` cap needed

`Dockerfile.prebuilt` was **not** used. The build ran through
`build.stagefile.yaml` exactly as intended:

```
$ wendy run --yes --detach --device spark-3011.local --prefix Deploy/mlx-cuda-spark
multiple container build files detected; using "Dockerfile.generated". Use --dockerfile to select explicitly.
Building image (OCI layout) for linux/arm64...
✓ Built & pushed (0 cached, 0 rebuilt) in 8m21.776s
Diffing 16 layer(s) against device...
Application sh.wendy.mlx-cuda-smoke running in detached mode.
```

That matters because §7.1 ranked "cap SwiftPM's parallelism" as the pragmatic
unblock and §5.6 noted the Stagefile schema cannot express `--jobs`. Neither was
needed. The `encuda` deadlock is fixed at the source instead —
`wendylabsinc/mlx-swift` branch `fix/encuda-waitpid-deadlock`
(open PR wendylabsinc/mlx-swift#3), two commits:

| commit | change |
| --- | --- |
| `4f33073` | Reap `encuda`'s child processes with `waitpid` instead of polling `Process.isRunning` |
| `a4e1d2d` | Don't read `terminationStatus` before Foundation has published it |

`Deploy/mlx-cuda-spark/Package.swift` pins that branch by *remote* URL, which is
the only way the fix reaches the container — the BuildKit context cannot see the
local checkout. **So the §4.4 workaround is now dead code kept only as a record;
the `jobs:` Stagefile-schema change proposed in §7.1 is not needed.**

### 8.3 The GPU evidence

This is the part that had to be established positively, because a silent CPU
fallback produces logs that read as success. Four independent signals, from the
program's own output:

```
mlx-cuda-smoke: default device = Device(gpu, 0)
mlx-cuda-smoke: gpu matmul[0,0] = 1024.0
mlx-cuda-smoke: cpu matmul[0,0] = 1024.0
mlx-cuda-smoke: max |gpu - cpu| = 0.0
mlx-cuda-smoke: nvidia device nodes open by this process = ["/dev/nvidia-uvm", "/dev/nvidia0", "/dev/nvidiactl"]
mlx-cuda-smoke: cuda libraries mapped = ["libcuda.so.595.58.03"]
mlx-cuda-smoke: 4096^3 matmul — gpu 0.008s, cpu 0.511s, speedup 64.4x
```

The load-bearing one is the third. `Device.defaultDevice()` only reports what MLX
was *built* with, and a timing ratio is circumstantial; the open `/dev/nvidia*`
nodes are what the process is actually *holding*. libcuda opens `/dev/nvidiactl`,
`/dev/nvidia0` and `/dev/nvidia-uvm` as a side effect of creating a context,
nothing else in the program opens a device node, and a CPU fallback would leave
that list empty. `libcuda.so.595.58.03` is the **host** driver, injected by the
NVIDIA container runtime that the `gpu` entitlement in `wendy.json` arranges —
the image deliberately links the stub at build time and never ships a libcuda.

A second run after the container's restart policy relaunched it reproduced all of
it, with `speedup 48.7x` rather than `64.4x`.

#### `wendy device top` is *not* usable as evidence here — a trap worth recording

During the run, `wendy --json device top --device spark-3011.local` reported:

```
gpus: [{'index': 0, 'name': 'NVIDIA GB10', 'utilPercent': 95, 'tempC': 71, 'powerW': 51.94}]
```

which looks like exactly the corroboration you would want, and it is worthless.
`spark-3011.local` is a shared machine with other GPU containers already on it
(`yolo26x-coco-hour-challenge`, `wendy-console-edge-detector`,
`sh.wendy.examples.claude-on-device`, …). Stopping `mlx-cuda-smoke` and
re-sampling:

```
BASELINE (app stopped) gpus: [{'index': 0, 'name': 'NVIDIA GB10', 'utilPercent': 90, 'tempC': 69, 'powerW': 52.4}]
```

90% with our app *not running*. The host-wide utilisation figure cannot be
attributed to this process at all, and a 95%-during / 90%-after pair would have
been reported as a positive result by anyone who did not take the baseline.
**Per-process attribution is the only kind that counts on a shared device**,
which is why the in-process `/proc/self/fd` check is in the program rather than
being left to `nvidia-smi`. (`wendy device shell -- nvidia-smi
--query-compute-apps=...` would have given per-PID attribution but refuses to run
without a TTY: `✗ device shell requires an interactive terminal`.)

### 8.4 The training run

A 3-layer MLP (32→1024→1024→1, ReLU) fit to a fixed nonlinear target
(`sin(u) + 0.5·u·v/d` over two fixed random projections) with Adam(1e-3),
batch 8192, 2000 steps, synthetic data resampled every step. Seconds of compute,
not a benchmark. The claim is the loss curve:

| step | loss |
| --- | --- |
| 1 | 0.822506 |
| 200 | 0.610547 |
| 500 | 0.547453 |
| 800 | 0.398999 |
| 1100 | 0.298266 |
| 1400 | 0.221147 |
| 1700 | 0.196906 |
| 2000 | **0.166592** |

```
mlx-cuda-smoke: training done — 2000 steps in 36.1s (55.4 steps/s)
mlx-cuda-smoke: loss 0.822506 -> 0.166592
mlx-cuda-smoke: mlx memory = Peak: 440M  Active: 144M  Cache: 360M
mlx-cuda-smoke: OK — trained an MLP on the Spark's GPU and the loss went down
```

Monotone-ish decline with the small upticks you would expect from freshly sampled
batches (1400→1500, 1800→1900), a ~4.9× reduction overall, and 440 MB peak on a
122 GiB unified-memory device. The program asserts `lastLoss < firstLoss` and
exits non-zero otherwise, so "it exited 0" and "it trained" are the same claim
here rather than two different ones.

### 8.5 The default build still does not depend on MLX

Re-verified on this branch after every change in this section:

```
$ export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
$ swift build                     # Build complete! (9.75s)
$ swift test                      # Test run with 485 tests in 2 suites passed after 12.758 seconds.
$ swift package show-dependencies | grep -ci mlx    # 0
```

The `MUJOCO_RL_DEMO=1` gate holds, and `Deploy/mlx-cuda-spark` remains invisible
to the root package.

### 8.6 What remains

- **MuJoCo on arm64 Linux** — the only thing between here and
  `go2-locomotion-demo --learn`, and explicitly a different question from the one
  this spike asked. §7.2 stands unchanged: the likely path is the aarch64
  `mujoco` manylinux wheel, and the blocker is that `Scripts/install-mujoco.sh`
  is raw shell with no Stagefile expression (§5.6). Not attempted here.
- **Land wendylabsinc/mlx-swift#3.** The whole Spark path depends on that branch.
  It is also worth taking upstream to ml-explore — their CI builds with CMake, so
  the SwiftPM `encuda` path has no coverage at all (§5.1) and this deadlock was
  invisible to them.
- **Build time.** 8m21s here was a warm BuildKit cache; a cold build is ~12–20
  minutes dominated by transpiling mlx's 96 `.cu` files. §7.3's suggestion of a
  prebuilt pushed builder base image is the fix if iteration speed starts to
  matter.
- **`sm_121` in wendy's CUDA profile table** (§5.5) is still absent. It did not
  block anything here, because a Swift build needs headers and `nvcc` from the
  base image rather than pip wheels — it would only help Python workloads.
- The app was left **stopped** on `spark-3011.local`. Its restart policy relaunches
  it on start, so it trains in a loop until stopped; `wendy device apps stop
  sh.wendy.mlx-cuda-smoke` is how it was quieted.
