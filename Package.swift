// swift-tools-version: 6.3
import Foundation
import PackageDescription

var targets: [Target] = [
    .systemLibrary(name: "CMuJoCo", path: "Sources/CMuJoCo", pkgConfig: "mujoco"),
    .target(
        name: "CMuJoCoGL",
        cSettings: [
            .define("GL_SILENCE_DEPRECATION", to: "1", .when(platforms: [.macOS]))
        ],
        linkerSettings: [
            .linkedFramework("OpenGL", .when(platforms: [.macOS]))
        ]
    ),
    .target(
        name: "MuJoCo",
        dependencies: ["CMuJoCo", "CMuJoCoGL"],
        swiftSettings: [
            // Needed to *produce* a Span from our own accessors: the lifetime
            // dependency that ties the returned Span to `self` is still spelled
            // with the underscored `@_lifetime` and gated behind this feature in
            // Swift 6.3. Consuming a Span needs neither.
            .enableExperimentalFeature("Lifetimes")
        ]
    ),
    .executableTarget(name: "MujocoDemo", dependencies: ["MuJoCo", "WendyMuJoCo"], path: "Sources/mujoco-demo"),
    // CMuJoCo is a direct test dependency so the quaternion tests can compare the
    // Swift helpers against mju_subQuat/mju_negQuat/mju_rotVecQuat themselves,
    // rather than against a second Swift reimplementation of the same formula.
    .testTarget(name: "MuJoCoTests", dependencies: ["MuJoCo", "CMuJoCo"]),
    .target(name: "WendyMuJoCo", dependencies: ["MuJoCo", "CMuJoCo"]),
    .testTarget(name: "WendyMuJoCoTests", dependencies: ["WendyMuJoCo", "MuJoCo"]),
    .target(name: "MuJoCoRLEnv", dependencies: ["MuJoCo", "RobotKit"]),
    .testTarget(name: "MuJoCoRLEnvTests", dependencies: ["MuJoCoRLEnv", "MuJoCo"]),
    .target(
        name: "RobotKit",
        dependencies: [.product(name: "SwiftROS2", package: "swift-ros2")],
        path: "Sources/RobotKit"
    ),
    .testTarget(name: "RobotKitTests", dependencies: ["RobotKit"]),
    .target(name: "RobotKitGo2", dependencies: [
        "RobotKit",
        "RobotKitROS2",
        .product(name: "SwiftROS2", package: "swift-ros2"),
    ]),
    .testTarget(name: "RobotKitGo2Tests", dependencies: ["RobotKitGo2", "RobotKit", "RobotKitROS2"]),
    .target(name: "RobotKitSim", dependencies: ["RobotKit", "RobotKitGo2", "MuJoCo", "CMuJoCo"]),
    .testTarget(name: "RobotKitSimTests", dependencies: [
        "RobotKitSim", "RobotKitGo2", "RobotKit", "MuJoCo",
        .product(name: "SwiftROS2", package: "swift-ros2"),
    ]),
    .target(name: "RobotKitROS2", dependencies: [
        "RobotKit",
        .product(name: "SwiftROS2", package: "swift-ros2"),
    ]),
    .testTarget(name: "RobotKitROS2Tests", dependencies: ["RobotKitROS2", "RobotKit"]),
    .target(name: "RobotKitTraining", dependencies: ["RobotKit", "RobotKitGo2", "RobotKitSim", "MuJoCoRLEnv", "MuJoCo"]),
    .testTarget(name: "RobotKitTrainingTests", dependencies: [
        "RobotKitTraining", "RobotKitSim", "RobotKitGo2", "RobotKit", "MuJoCoRLEnv", "MuJoCo",
    ]),
    .target(
        name: "WorldSimServerCore",
        dependencies: [
            "WendyMuJoCo",
            .product(name: "Hummingbird", package: "hummingbird"),
            .product(name: "NIOCore", package: "swift-nio"),
        ],
        path: "Sources/WorldSimServerCore",
        plugins: [.plugin(name: "JSONSchemaPlugin", package: "swift-json-schema")]
    ),
    .executableTarget(
        name: "WendyWorldSimServer",
        dependencies: ["WendyMuJoCo", "WorldSimServerCore",
                      .product(name: "Hummingbird", package: "hummingbird")],
        path: "Sources/wendy-worldsim-server"
    ),
    .testTarget(
        name: "WendyWorldSimServerTests",
        dependencies: [
            "WorldSimServerCore",
            .product(name: "HummingbirdTesting", package: "hummingbird"),
            .product(name: "NIOCore", package: "swift-nio"),
            .product(name: "NIOFoundationCompat", package: "swift-nio"),
        ]
    ),
    .executableTarget(
        name: "MujocoLiveDemo",
        dependencies: ["MuJoCo", "WendyMuJoCo", "WorldSimServerCore",
                      .product(name: "Hummingbird", package: "hummingbird")],
        path: "Sources/mujoco-live-demo"
    ),
    .executableTarget(
        name: "Go2SceneDemo",
        dependencies: ["MuJoCo", "WendyMuJoCo"],
        path: "Sources/go2-scene-demo"
    ),
    .executableTarget(
        name: "Go2LiveDemo",
        dependencies: ["MuJoCo", "WendyMuJoCo", "WorldSimServerCore",
                      .product(name: "Hummingbird", package: "hummingbird")],
        path: "Sources/go2-live-demo"
    ),
    .executableTarget(
        name: "Go2Demo",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitSim", "RobotKitROS2"],
        path: "Sources/go2-demo"),
    .executableTarget(
        name: "Go2PolicyDemo",
        dependencies: [
            "RobotKit", "RobotKitGo2", "RobotKitSim", "RobotKitROS2", "RobotKitTraining", "MuJoCoRLEnv",
        ],
        path: "Sources/go2-policy-demo"),
    .executableTarget(
        name: "Go2Observe",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-observe"),
    .executableTarget(
        name: "Go2HardwareBringup",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-hardware-bringup"),
    .executableTarget(
        name: "Go2NetworkBridge",
        dependencies: ["RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-network-bridge"),
    .target(name: "Go2WalkPolicy", dependencies: ["RobotKit", "RobotKitGo2"]),
    .testTarget(name: "Go2WalkPolicyTests", dependencies: ["Go2WalkPolicy"]),
    .target(
        name: "Go2WalkPolicySim",
        dependencies: ["Go2WalkPolicy", "RobotKit", "RobotKitGo2", "RobotKitSim", "MuJoCo", "SimHarness"]),
    .testTarget(name: "Go2WalkPolicySimTests", dependencies: ["Go2WalkPolicySim"]),
    .target(name: "SimHarness"),
    .testTarget(name: "SimHarnessTests", dependencies: ["SimHarness"]),
    .target(name: "SimHarnessGo2", dependencies: ["SimHarness", "Go2WalkPolicy", "Go2WalkPolicySim"]),
    .testTarget(name: "SimHarnessGo2Tests", dependencies: ["SimHarnessGo2"]),
    .executableTarget(
        name: "Go2WalkPolicyDemo", dependencies: ["Go2WalkPolicySim"], path: "Sources/go2-walk-policy-demo"),
    .executableTarget(
        name: "Sim", dependencies: ["SimHarness", "SimHarnessGo2", "Go2WalkPolicySim"],
        path: "Sources/sim"),
    .executableTarget(
        name: "Go2WalkPolicyReal",
        dependencies: ["Go2WalkPolicy", "RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-walk-policy-real"),
]

var products: [Product] = [
    .library(name: "MuJoCo", targets: ["MuJoCo"]),
    .executable(name: "mujoco-demo", targets: ["MujocoDemo"]),
    .library(name: "WendyMuJoCo", targets: ["WendyMuJoCo"]),
    .library(name: "WorldSimServerCore", targets: ["WorldSimServerCore"]),
    .executable(name: "wendy-worldsim-server", targets: ["WendyWorldSimServer"]),
    .executable(name: "mujoco-live-demo", targets: ["MujocoLiveDemo"]),
    .executable(name: "go2-scene-demo", targets: ["Go2SceneDemo"]),
    .executable(name: "go2-live-demo", targets: ["Go2LiveDemo"]),
    .library(name: "RobotKit", targets: ["RobotKit"]),
    .executable(name: "go2-demo", targets: ["Go2Demo"]),
    .executable(name: "go2-policy-demo", targets: ["Go2PolicyDemo"]),
    .executable(name: "go2-observe", targets: ["Go2Observe"]),
    .executable(name: "go2-hardware-bringup", targets: ["Go2HardwareBringup"]),
    .executable(name: "go2-network-bridge", targets: ["Go2NetworkBridge"]),
    .executable(name: "go2-walk-policy-demo", targets: ["Go2WalkPolicyDemo"]),
    .executable(name: "sim", targets: ["Sim"]),
    .executable(name: "go2-walk-policy-real", targets: ["Go2WalkPolicyReal"]),
]

var dependencies: [Package.Dependency] = [
    .package(url: "https://github.com/hummingbird-project/hummingbird.git", from: "2.0.0"),
    .package(url: "https://github.com/wendylabsinc/swift-json-schema.git", from: "0.1.0"),
    // Referenced directly (ByteBuffer in Routes.swift, Data(buffer:) in RoutesTests.swift) —
    // SPM requires a package to be listed here to use its products, even though Hummingbird
    // already depends on it transitively.
    .package(url: "https://github.com/apple/swift-nio.git", from: "2.60.0"),
    // Pinned to a fork+commit, not the "from: 1.3.0" upstream release, because
    // it carries a real fix not yet released upstream (PR pending):
    // CycloneDDS domain config was process-global per domain_id, so two
    // ROS2Transport instances on the same domain in one process but with
    // different ddsNetworkInterface pins would silently share the first's
    // interface binding — this caused go2-network-bridge to echo LowState
    // back onto the robot's own control network instead of relaying it to
    // WiFi. See https://github.com/Joannis/swift-ros2/tree/fix/process-global-domain-interface-isolation.
    // Revert to the upstream `from:` once the fix is released.
    .package(url: "https://github.com/Joannis/swift-ros2", revision: "c17f74929d1debb1fe9c06ca24bbf3314944e271"),
]

// The MLX-backed RL demo is opt-in via `MUJOCO_RL_DEMO=1`, NOT `#if os(macOS)`.
//
// A manifest's `#if os(...)` describes the machine *running SwiftPM*, not the
// build target. On a Mac cross-compiling for Linux ARM64 — exactly what
// `wendy run` does when it builds a Swift app for a device — `#if os(macOS)` is
// true, so MujocoRLDemo and mlx-swift were pulled into a Linux build graph and
// broke it. Linux CI never caught this because Linux CI builds *on* Linux,
// where the branch is correctly skipped.
//
// (This comment used to justify the gate by calling mlx-swift "Metal-only".
// That is no longer true — mlx-swift has had a Linux CUDA backend since
// ml-explore/mlx-swift#413, see docs/mlx-cuda-spark-spike.md. The gate is
// still right and still load-bearing, but the reason is the host-vs-target
// confusion above, not the absence of a non-Metal backend.)
//
// Build it with:  MUJOCO_RL_DEMO=1 swift build
let buildRLDemo = ProcessInfo.processInfo.environment["MUJOCO_RL_DEMO"] == "1"

if buildRLDemo {
// A local *path* dependency, overridable with MLX_SWIFT_PATH, rather than the
// previous `exact: "0.31.6"` remote pin. The checkout it points at carries a
// CompiledFunction compile-cache fix that is in no release, and it is where
// the CUDA-backend porting work happens — iterating on that needs a checkout
// we can edit, not a tag.
//
// The old `exact:` was there because Package.resolved only carries pins for
// the *default* configuration, so a `from:` range would leave this opt-in
// build unpinned. A path dependency has the same property for the opposite
// reason — it is never pinned at all — so nothing is lost: reproducibility of
// this target now comes from the checkout's own git revision, which is
// recorded in the spike doc.
let mlxSwiftPath =
    ProcessInfo.processInfo.environment["MLX_SWIFT_PATH"] ?? "../mlx-swift"
dependencies.append(.package(path: mlxSwiftPath))

targets.append(
    .target(
        name: "MLXPolicyTraining",
        dependencies: [
            "MuJoCoRLEnv",
            .product(name: "MLX", package: "mlx-swift"),
            .product(name: "MLXNN", package: "mlx-swift"),
            .product(name: "MLXOptimizers", package: "mlx-swift"),
        ],
        path: "Sources/MLXPolicyTraining"
    )
)
targets.append(.testTarget(name: "MLXPolicyTrainingTests", dependencies: ["MLXPolicyTraining", "MuJoCoRLEnv"]))
targets.append(
    .executableTarget(
        name: "MujocoRLDemo",
        dependencies: ["MuJoCoRLEnv", "MLXPolicyTraining"],
        path: "Sources/mujoco-rl-demo"
    )
)
products.append(.library(name: "MLXPolicyTraining", targets: ["MLXPolicyTraining"]))
products.append(.executable(name: "mujoco-rl-demo", targets: ["MujocoRLDemo"]))

targets.append(
    .executableTarget(
        name: "Go2LocomotionDemo",
        dependencies: ["MuJoCoRLEnv", "MLXPolicyTraining", "RobotKitTraining", "RobotKit",
                      "WendyMuJoCo", "MuJoCo"],
        path: "Sources/go2-locomotion-demo"
    )
)
products.append(.executable(name: "go2-locomotion-demo", targets: ["Go2LocomotionDemo"]))
}

let package = Package(
    name: "swift-mujoco",
    platforms: [.macOS(.v26)],
    products: products,
    dependencies: dependencies,
    targets: targets
)
