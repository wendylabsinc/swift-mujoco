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
// Dependency source. By default the *remote* fork, because that is what a
// container build can reach — the local checkout at ../../../mlx-swift is
// outside the build context. Point MLX_SWIFT_PATH at a checkout to build
// against it locally instead:
//
//     MLX_SWIFT_PATH=../../../mlx-swift swift build
//
// Why a branch of the fork, and not the upstream `exact: "0.31.6"` this used to
// pin. 0.31.6 is the first tag containing ml-explore/mlx-swift#413, the PR that
// added the SwiftPM CUDA build (`Plugins/CudaBuild` and the `SPM_CUDA` arm of
// mlx-swift's manifest), so it is the oldest tag with any CUDA support at all —
// but it also carries the `encuda` deadlock that stopped this spike the first
// time round: `encuda` finished transpiling and then never exited, because it
// polled `Process.isRunning` in a sleep loop that never terminated on aarch64
// Linux while its `nvcc` child sat unreaped as a zombie.
//
// `fix/encuda-waitpid-deadlock` (wendylabsinc/mlx-swift#3) is that tree plus the
// fix — `waitpid` in place of the polling loop. Pinning the branch here is the
// whole point: the *container* build is where the deadlock reproduced, and a
// remote pin is the only way the fix reaches it, since the build context cannot
// see the local checkout. See docs/mlx-cuda-spark-spike.md §4.4 and §8.
let mlxSwift: Package.Dependency =
    if let path = ProcessInfo.processInfo.environment["MLX_SWIFT_PATH"] {
        .package(path: path)
    } else {
        .package(
            url: "https://github.com/wendylabsinc/mlx-swift",
            branch: "fix/encuda-waitpid-deadlock")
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
            dependencies: [
                .product(name: "MLX", package: "mlx-swift"),
                // For the training phase: layers and Adam. MLXRandom is not
                // listed — it is a deprecated shim, and `MLXRandom.seed`/
                // `MLXRandom.normal` come from `import MLX` now.
                .product(name: "MLXNN", package: "mlx-swift"),
                .product(name: "MLXOptimizers", package: "mlx-swift"),
            ],
            path: "Sources/mlx-cuda-smoke"
        )
    ]
)
