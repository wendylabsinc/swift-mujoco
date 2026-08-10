// Sources/go2-policy-demo/main.swift
import Foundation
import MuJoCoRLEnv
import RobotKit
import RobotKitGo2
import RobotKitROS2
import RobotKitSim
import RobotKitTraining
import SwiftROS2

// Runs a trained Go2 locomotion policy through the same sim/loopback wire
// path go2-demo already proves matches real hardware — the actual Phase 2
// deliverable ("policy trained in sim, running in loopback"). Unlike
// go2-demo's StandController, this needs the training-time pose/scale
// configuration (Go2TrainingEnv.defaultPose, per-joint action scale via
// Go2PolicyController, and Go2PolicyScaling's observation scale factors)
// rather than Phase 1's stand pose — feeding a trained policy through the
// wrong configuration wouldn't crash, it would just silently behave nothing
// like what was trained.

let arguments = Array(CommandLine.arguments.dropFirst())
var mode = "sim"
var steps = 2000
var checkpointPath: String?
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--mode": index += 1; if index < arguments.count { mode = arguments[index] }
    case "--steps": index += 1; if index < arguments.count { steps = Int(arguments[index]) ?? steps }
    case "--checkpoint": index += 1; if index < arguments.count { checkpointPath = arguments[index] }
    default: break
    }
    index += 1
}

guard let checkpointPath else {
    print("Usage: go2-policy-demo --checkpoint <path> [--mode sim|loopback] [--steps N]")
    exit(2)
}

let weights: PolicyWeights
do {
    weights = try loadCheckpoint(from: URL(fileURLWithPath: checkpointPath))
} catch {
    print("[go2-policy-demo] failed to load checkpoint at \(checkpointPath): \(error)")
    exit(2)
}

guard weights.inputDimensions == 45, weights.actionDimensions == 12 else {
    print("[go2-policy-demo] checkpoint at \(checkpointPath) has \(weights.inputDimensions)→\(weights.actionDimensions) dimensions; this demo needs 45→12")
    exit(2)
}

let searchDirs = [
    FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
    NSHomeDirectory() + "/.cache/mujoco_menagerie",
]

func makeSimulator() throws -> Go2Simulator {
    if let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) {
        let wrapper = try Go2SimModel.writeWrapper(besideScene: scene)
        print("[go2-policy-demo] model: \(wrapper)")
        return try Go2Simulator(modelXMLPath: wrapper)
    }
    print("""
        [go2-policy-demo] Menagerie Go2 not found in \(searchDirs).
        Fetch it with:
          git clone --depth 1 --filter=blob:none --sparse \\
            https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
          git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
        """)
    exit(2)
}

func makeRuntime() -> RobotRuntime<Go2PolicyController> {
    RobotRuntime(
        controller: Go2PolicyController(weights: weights),
        encoder: ObservationEncoder(defaultPose: Go2TrainingEnv.defaultPose, jointCount: 12),
        decoder: ActionDecoder(
            defaultPose: Go2TrainingEnv.defaultPose, scale: Go2TrainingEnv.actionScale, kp: 20, kd: 0.5),
        commandedVelocity: (0, 0, 0))
}

let adapter = Go2Adapter()

switch mode {
case "sim":
    let sim = try makeSimulator()
    sim.reset(baseHeight: Go2TrainingEnv.spawnHeight, jointPositions: Go2TrainingEnv.defaultPose)
    var runtime = makeRuntime()
    var command = LowCmd()

    for step in 0..<steps {
        if step % Go2Simulator.controlDecimation == 0 {
            let observation = adapter.observation(
                from: sim.lowState(), stamp: RobotTime(seconds: sim.time))
            command = adapter.lowCmd(from: runtime.tick(observation: observation))
            if step % 500 == 0 {
                print("[sim] t=\(String(format: "%.2f", sim.time))s baseHeight=\(String(format: "%.3f", sim.baseHeight)) contacts=\(observation.contacts.filter(\.inContact).count)/4")
            }
        }
        sim.applyLowCmd(command)
        sim.step()
    }
    print("[sim] done after \(String(format: "%.2f", sim.time))s")

case "loopback":
    let sim = try makeSimulator()
    sim.reset(baseHeight: Go2TrainingEnv.spawnHeight, jointPositions: Go2TrainingEnv.defaultPose)

    let simTransport = try await ROS2Transport(
        nodeName: "go2_policy_sim", transport: .ddsMulticast(domainId: 0))
    let controlTransport = try await ROS2Transport(
        nodeName: "go2_policy_control", transport: .ddsMulticast(domainId: 0))

    let commands = try await simTransport.subscribe(LowCmd.self, topic: "lowcmd")
    let states = try await controlTransport.subscribe(LowState.self, topic: "lowstate")
    try await Task.sleep(for: .milliseconds(500))

    actor LatestCommand {
        private var value: LowCmd?
        private var received = 0
        func store(_ cmd: LowCmd) {
            value = cmd
            received += 1
        }
        func current() -> LowCmd? { value }
        func count() -> Int { received }
    }
    let latest = LatestCommand()

    let controlTask = Task {
        var runtime = makeRuntime()
        for await state in states {
            let observation = adapter.observation(
                from: state, stamp: RobotTime(seconds: Double(state.tick) / 1000.0))
            let command = adapter.lowCmd(from: runtime.tick(observation: observation))
            try? await controlTransport.publish(command, topic: "lowcmd")
        }
    }

    let commandReader = Task {
        for await cmd in commands { await latest.store(cmd) }
    }

    for step in 0..<steps {
        if step % Go2Simulator.controlDecimation == 0 {
            var state = sim.lowState()
            state.tick = UInt32(sim.time * 1000)
            try await simTransport.publish(state, topic: "lowstate")
            try await Task.sleep(for: .milliseconds(2))
            if step % 500 == 0 {
                let n = await latest.count()
                print("[loopback] t=\(String(format: "%.2f", sim.time))s commandsReceived=\(n)")
            }
        }
        if let cmd = await latest.current() { sim.applyLowCmd(cmd) }
        sim.step()
    }

    let totalReceived = await latest.count()
    controlTask.cancel()
    commandReader.cancel()
    await simTransport.shutdown()
    await controlTransport.shutdown()

    if totalReceived == 0 {
        print("[loopback] FAILED: no LowCmd ever arrived over DDS")
        exit(1)
    }
    print("""
        [loopback] done — \(totalReceived) commands flowed over DDS \
        for \(String(format: "%.2f", sim.time))s of simulated time
        """)

default:
    print("Unknown mode '\(mode)'. Usage: go2-policy-demo --checkpoint <path> --mode sim|loopback [--steps N]")
    exit(2)
}
