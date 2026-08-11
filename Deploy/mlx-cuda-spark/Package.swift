// swift-tools-version: 6.3
import Foundation
import PackageDescription

// A deliberately standalone package, not a product of the root swift-mujoco
// package. See docs/mlx-cuda-spark-spike.md for the full reasoning; the short
// version is three constraints that collide:
//
//  - The wendy CLI finds a Stagefile only at the literal name
//    `build.stagefile.yaml`, one per project directory. The root of this repo
//    already has two Stagefiles parked under other names for exactly that
//    reason, and putting a third at the root under the magic name would take
//    go2-network-bridge off its build path and change what a bare
//    `wendy run` in this repo does. `wendy run --prefix Deploy/mlx-cuda-spark`
//    gives this spike its own project directory instead, and leaves every
//    existing build path untouched.
//  - A Stagefile's `copy: from: local` paths resolve inside that project
//    directory, which is also the Docker build context. So this package can
//    only see files under Deploy/mlx-cuda-spark — it cannot reach ../../Sources
//    and it cannot reach the sibling mlx-swift checkout.
//  - The root package needs MuJoCo (a pkg-config system library) to build at
//    all. MuJoCo-on-arm64-Linux is a second, independent porting problem, and
//    dragging it in would mean a failure here could not be attributed to MLX.
//
// Hence: the smallest possible package that depends on nothing but mlx-swift.
//
// Dependency source. By default the *remote* package at the same version the
// root package used to pin, because that is what a container build can reach —
// the local fork at ../../../mlx-swift is outside the build context. Point
// MLX_SWIFT_PATH at a checkout to build against the fork locally instead:
//
//     MLX_SWIFT_PATH=../../../mlx-swift swift build
//
// 0.31.6 is not an arbitrary pin: it is the first tag that contains
// ml-explore/mlx-swift#413, the PR that added the SwiftPM CUDA build (the
// `Plugins/CudaBuild` plugin and the `SPM_CUDA` arm of mlx-swift's manifest).
// An older tag would have no CUDA support to test.
//
// KNOWN FLAKE, if this build appears to stall for many minutes at 0% CPU:
// mlx-swift's `encuda` CUDA transpiler intermittently deadlocks. It finishes
// its work — the .cpp output is written in full — and then never exits: its
// `nvcc` child becomes a zombie that is never reaped, and encuda sits in a
// sleep loop holding the write ends of the pipes it is reading, so the read
// never sees EOF. Verified not to be file-specific or configuration-specific:
// the file it stalled on (mlx/backend/cuda/conv/gemm_conv.cu) transpiles in
// 2-3s when encuda is invoked on it directly, with both debug- and
// release-built encuda. It appears to be a race that shows up under the high
// job counts SwiftPM uses when it sees all the host's cores; a `--jobs 2`
// build of the same tree completed all 96 .cu files. See
// docs/mlx-cuda-spark-spike.md §4.
let mlxSwift: Package.Dependency =
    if let path = ProcessInfo.processInfo.environment["MLX_SWIFT_PATH"] {
        .package(path: path)
    } else {
        .package(url: "https://github.com/ml-explore/mlx-swift", exact: "0.31.6")
    }

let package = Package(
    name: "mlx-cuda-smoke",
    platforms: [.macOS("15.0")],
    products: [
        .executable(name: "mlx-cuda-smoke", targets: ["mlx-cuda-smoke"])
    ],
    dependencies: [mlxSwift],
    targets: [
        .executableTarget(
            name: "mlx-cuda-smoke",
            dependencies: [.product(name: "MLX", package: "mlx-swift")],
            path: "Sources/mlx-cuda-smoke"
        )
    ]
)
