// Sources/RobotKitTraining/Go2TrainingEnv.swift
import Foundation
import MuJoCo
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2
import RobotKitSim

/// A Go2 locomotion training environment, built directly on
/// `RobotKitSim.Go2Simulator` — the same simulator `go2-demo` already proves
/// speaks the real Unitree wire protocol byte-for-byte. Supersedes the
/// earlier `Go2Kit` stack's `Go2Environment`, which used an independently
/// implemented (never wire-protocol-validated) simulator and encoder.
///
/// Not `Sendable`: it owns a `Go2Simulator`, itself not `Sendable`. Each
/// parallel rollout worker (see `MuJoCoRLEnv.collectBatch`) constructs its
/// own instance via `makeEnvironment()`, never sharing one across a task
/// boundary.
///
/// One thing deliberately NOT ported from `Go2Kit`: its software PD-torque
/// clamp (uniform ±23.5 N·m across every joint). `Go2Simulator` applies no
/// such clamp — torque is bounded only by whatever `ctrlrange` the loaded
/// MuJoCo model declares per actuator. The real Menagerie Go2 model declares
/// asymmetric limits (~±23.7 N·m for hip/thigh, ~±45.43 N·m for the
/// calf/knee), so the calf joint in particular has roughly double the
/// torque authority it had under the old uniform software clamp.
public final class Go2TrainingEnv: Environment {
    public typealias Observation = Go2TrainingObservation
    public typealias Action = [Float]

    /// PD-nominal pose used as both the observation's joint-position
    /// baseline and the action decoder's zero-action target — ported
    /// verbatim from the earlier `Go2Kit` stack's `Go2Environment.defaultPos`,
    /// which trained to convergence with these exact values. Deliberately
    /// NOT `Go2JointMap.defaultStandPose` (Phase 1's separate, untested-for-
    /// training Menagerie `home` keyframe).
    public static let defaultPose: [Double] = Array(repeating: [0.0, 0.8, -1.5], count: 4).flatMap { $0 }
    /// Per-joint action scale (hip, thigh, calf), ported from `Go2Kit`'s
    /// `actionScale` — a smaller scale on the hip joint than thigh/calf was
    /// part of what made the original PPO run converge. `RobotKit`'s
    /// `ActionDecoder.scale` is a single uniform `Double`, so this is
    /// applied to the raw action before handing it to a `scale: 1.0`
    /// decoder, rather than by modifying `ActionDecoder`.
    public static let actionScale: [Double] = Array(repeating: [0.125, 0.25, 0.25], count: 4).flatMap { $0 }
    public static let spawnHeight = 0.32
    public static let fallHeightThreshold = 0.18
    public static let fallUprightThreshold = 0.5
    private static let kp = 20.0
    private static let kd = 0.5

    private let sim: Go2Simulator
    private var encoder: ObservationEncoder
    private let decoder: ActionDecoder
    private let adapter = Go2Adapter()
    private let commandedVelocity: (Double, Double, Double)

    /// Resolved (and, on a cold cache, git-sparse-checked-out) path to the
    /// sensor-wrapped Go2 model — see `Go2SimModel`. A `static let`
    /// initializer runs at most once process-wide no matter how many
    /// parallel rollout workers race to first-access it, so the filesystem
    /// scan (and possible one-time `git clone`) never repeats across the
    /// thousands of `Go2TrainingEnv` constructions a training run performs.
    private static let modelXMLPath: String = {
        let searchDirs = [
            FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
            NSHomeDirectory() + "/.cache/mujoco_menagerie",
        ]
        guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
            preconditionFailure("""
                Menagerie Go2 not found in \(searchDirs). Fetch it with:
                  git clone --depth 1 --filter=blob:none --sparse \\
                    https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
                  git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
                """)
        }
        guard let wrapper = try? Go2SimModel.writeWrapper(besideScene: scene) else {
            preconditionFailure("failed to write Go2 sensor wrapper XML beside \(scene)")
        }
        return wrapper
    }()

    public init(commandedVelocity: (Double, Double, Double) = (0, 0, 0)) throws {
        self.sim = try Go2Simulator(modelXMLPath: Self.modelXMLPath)
        self.encoder = ObservationEncoder(defaultPose: Self.defaultPose, jointCount: Go2Adapter.jointCount)
        self.decoder = ActionDecoder(defaultPose: Self.defaultPose, scale: 1.0, kp: Self.kp, kd: Self.kd)
        self.commandedVelocity = commandedVelocity
    }

    public func reset() -> Go2TrainingObservation {
        sim.reset(baseHeight: Self.spawnHeight, jointPositions: Self.defaultPose)
        encoder.reset()
        return currentObservation()
    }

    public func act(_ action: [Float]) -> Go2TrainingObservation {
        var scaledAction = [Float](repeating: 0, count: Go2Adapter.jointCount)
        for i in 0..<Go2Adapter.jointCount {
            scaledAction[i] = Float(Self.actionScale[i]) * action[i]
        }
        let command = decoder.decode(scaledAction, stamp: RobotTime(seconds: sim.time))
        let cmd = adapter.lowCmd(from: command)
        for _ in 0..<Go2Simulator.controlDecimation {
            sim.applyLowCmd(cmd)
            sim.step()
        }
        // Note the *raw* (unscaled) action, matching the earlier `Go2Kit`
        // stack's `previousAction` field — the encoder's `33..<45` segment
        // is the policy's own last output, not the per-joint-scaled command
        // that was actually applied to the actuators.
        encoder.noteAction(action)
        return currentObservation()
    }

    public var isTerminated: Bool {
        sim.baseHeight < Self.fallHeightThreshold || sim.upright < Self.fallUprightThreshold
    }

    // Forwarded from `Go2Simulator` for Task 4's inference-loop
    // `WendyMuJoCo.WorldSimRecorder` streaming.
    public var mjModel: MjModel { sim.mjModel }
    public var mjData: MjData { sim.mjData }

    private func currentObservation() -> Go2TrainingObservation {
        let robotObservation = adapter.observation(
            from: sim.lowState(), stamp: RobotTime(seconds: sim.time))
        let rawEncoded = encoder.encode(robotObservation, commandedVelocity: commandedVelocity)
        return Go2TrainingObservation(
            rawEncoded: rawEncoded, baseHeight: sim.baseHeight, upright: sim.upright,
            baseLinearVelocity: sim.baseLinearVelocity,
            baseAngularVelocity: robotObservation.imu.angularVelocity,
            commandedVelocity: commandedVelocity)
    }
}
