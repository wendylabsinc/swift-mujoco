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
        .product(name: "SwiftROS2", package: "swift-ros2"),
    ]),
    .testTarget(name: "RobotKitGo2Tests", dependencies: ["RobotKitGo2", "RobotKit"]),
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
        dependencies: ["Go2WalkPolicy", "RobotKit", "RobotKitGo2", "RobotKitSim", "MuJoCo"]),
    .testTarget(name: "Go2WalkPolicySimTests", dependencies: ["Go2WalkPolicySim"]),
    .executableTarget(
        name: "Go2WalkPolicyDemo", dependencies: ["Go2WalkPolicySim"], path: "Sources/go2-walk-policy-demo"),
    .executableTarget(
        name: "Go2WalkPolicyReal",
        dependencies: ["Go2WalkPolicy", "RobotKit", "RobotKitGo2", "RobotKitROS2"],
        path: "Sources/go2-walk-policy-real"),
    // The world sidecar's durable store. Deliberately depends on nothing but
    // SQLite: no gRPC, no ROS 2, no clock. Everything the server layer needs
    // to be correct about — idempotent replay, restart survival, map epochs —
    // is decided here, where it can be tested without a device.
    .systemLibrary(name: "CSQLite", path: "Sources/CSQLite"),
    // The domain model lives apart from the store so the client can speak it
    // without linking SQLite: RobotKitWorld needs Room and Waypoint, not a
    // database.
    .target(name: "WorldModel"),
    .target(name: "WorldStoreCore", dependencies: ["WorldModel", "CSQLite"]),
    .testTarget(name: "WorldStoreCoreTests", dependencies: ["WorldStoreCore", "WorldModel"]),
    // Generated from Protos/world/v1/world.proto. Checked in rather than
    // produced by a build plugin so the drift guard has a file to hash and so
    // building needs no protoc. Regenerate with Scripts/generate-protos.sh.
    .target(
        name: "WorldProtos",
        dependencies: [
            "WorldModel",
            .product(name: "GRPCCore", package: "grpc-swift-2"),
            .product(name: "GRPCProtobuf", package: "grpc-swift-protobuf"),
            .product(name: "SwiftProtobuf", package: "swift-protobuf"),
        ]),
    .target(
        name: "RobotKitWorld",
        dependencies: [
            "WorldModel", "WorldProtos",
            .product(name: "GRPCCore", package: "grpc-swift-2"),
            .product(name: "GRPCNIOTransportHTTP2", package: "grpc-swift-nio-transport"),
        ]),
    // Server logic lives in a library and the executable stays thin, matching
    // this repo's WorldSimServerCore / wendy-worldsim-server split — it is what
    // lets the integration tests drive a real server in-process.
    .target(
        name: "WorldServerCore",
        dependencies: [
            "WorldStoreCore", "WorldProtos",
            .product(name: "GRPCCore", package: "grpc-swift-2"),
            .product(name: "GRPCNIOTransportHTTP2", package: "grpc-swift-nio-transport"),
        ]),
    .executableTarget(
        name: "WendyWorldServer",
        dependencies: [
            "WorldServerCore", "WorldStoreCore", "WorldProtos",
            .product(name: "GRPCCore", package: "grpc-swift-2"),
            .product(name: "GRPCNIOTransportHTTP2", package: "grpc-swift-nio-transport"),
            .product(name: "Logging", package: "swift-log"),
        ],
        path: "Sources/wendy-world-server"),
    .executableTarget(
        name: "WorldDemo",
        dependencies: [
            "RobotKitWorld", "WorldModel",
            .product(name: "Logging", package: "swift-log"),
        ],
        path: "Sources/world-demo"),
    .testTarget(
        name: "RobotKitWorldTests",
        dependencies: [
            "RobotKitWorld", "WorldServerCore", "WorldStoreCore", "WorldProtos", "WorldModel",
            .product(name: "GRPCCore", package: "grpc-swift-2"),
            .product(name: "GRPCNIOTransportHTTP2", package: "grpc-swift-nio-transport"),
        ]),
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
    .executable(name: "go2-walk-policy-real", targets: ["Go2WalkPolicyReal"]),
    // Exposed for external consumers (the go2-patrol template, and any future
    // one) that need the Go2 motion stack or the world sidecar without
    // depending on this package's internal target graph. Each of these
    // already builds today as an internal-only target — this makes no
    // behavior change, only visibility.
    .library(name: "RobotKitGo2", targets: ["RobotKitGo2"]),
    .library(name: "RobotKitROS2", targets: ["RobotKitROS2"]),
    .library(name: "RobotKitSim", targets: ["RobotKitSim"]),
    .library(name: "Go2WalkPolicy", targets: ["Go2WalkPolicy"]),
    .library(name: "Go2WalkPolicySim", targets: ["Go2WalkPolicySim"]),
    .library(name: "WorldModel", targets: ["WorldModel"]),
    .library(name: "WorldStoreCore", targets: ["WorldStoreCore"]),
    .library(name: "WorldProtos", targets: ["WorldProtos"]),
    .library(name: "RobotKitWorld", targets: ["RobotKitWorld"]),
    .library(name: "WorldServerCore", targets: ["WorldServerCore"]),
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
    // The world sidecar's transport. Generated code needs GRPCCore +
    // GRPCProtobuf + SwiftProtobuf; the NIO transport supplies the unix-domain
    // socket server and client, which is the whole point — the sidecar is
    // reached over a socket on a shared persist volume, never over the network.
    .package(url: "https://github.com/grpc/grpc-swift-2.git", from: "2.0.0"),
    .package(url: "https://github.com/grpc/grpc-swift-protobuf.git", from: "2.0.0"),
    .package(url: "https://github.com/grpc/grpc-swift-nio-transport.git", from: "2.0.0"),
    .package(url: "https://github.com/apple/swift-protobuf.git", from: "1.28.0"),
    .package(url: "https://github.com/apple/swift-log.git", from: "1.5.0"),
]

// The MLX-backed RL demo is opt-in via `MUJOCO_RL_DEMO=1`, NOT `#if os(macOS)`.
//
// A manifest's `#if os(...)` describes the machine *running SwiftPM*, not the
// build target. On a Mac cross-compiling for Linux ARM64 — exactly what
// `wendy run` does when it builds a Swift app for a device — `#if os(macOS)` is
// true, so MujocoRLDemo and mlx-swift (Metal-only) were pulled into a Linux
// build graph and broke it. Linux CI never caught this because Linux CI builds
// *on* Linux, where the branch is correctly skipped.
//
// Build it with:  MUJOCO_RL_DEMO=1 swift build
let buildRLDemo = ProcessInfo.processInfo.environment["MUJOCO_RL_DEMO"] == "1"

if buildRLDemo {
// Pinned exactly rather than `from:` because this dependency is conditional:
// Package.resolved only carries pins for the *default* configuration, so a
// range here would leave the opt-in build unpinned and non-reproducible.
dependencies.append(.package(url: "https://github.com/ml-explore/mlx-swift", exact: "0.31.6"))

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
