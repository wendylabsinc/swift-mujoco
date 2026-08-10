// Sources/go2-demo/main.swift
import Foundation
import RobotKit
import RobotKitGo2
import RobotKitROS2
import RobotKitSim
import SwiftROS2

// Same controller, same encoder, same decoder, same adapter in both modes.
// Only where LowState comes from and where LowCmd goes differs.

let arguments = Array(CommandLine.arguments.dropFirst())
var mode = "sim"
var steps = 2000
var index = 0
while index < arguments.count {
    switch arguments[index] {
    case "--mode": index += 1; if index < arguments.count { mode = arguments[index] }
    case "--steps": index += 1; if index < arguments.count { steps = Int(arguments[index]) ?? steps }
    default: break
    }
    index += 1
}

let searchDirs = [
    FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
    NSHomeDirectory() + "/.cache/mujoco_menagerie",
]

func makeSimulator() throws -> Go2Simulator {
    if let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) {
        let wrapper = try Go2SimModel.writeWrapper(besideScene: scene)
        print("[go2-demo] model: \(wrapper)")
        return try Go2Simulator(modelXMLPath: wrapper)
    }
    print("""
        [go2-demo] Menagerie Go2 not found in \(searchDirs).
        Fetch it with:
          git clone --depth 1 --filter=blob:none --sparse \\
            https://github.com/google-deepmind/mujoco_menagerie .cache/mujoco_menagerie
          git -C .cache/mujoco_menagerie sparse-checkout add unitree_go2
        """)
    exit(2)
}

func makeRuntime() -> RobotRuntime<StandController> {
    RobotRuntime(
        controller: StandController(),
        encoder: ObservationEncoder(defaultPose: Go2JointMap.defaultStandPose, jointCount: 12),
        decoder: ActionDecoder(
            defaultPose: Go2JointMap.defaultStandPose, scale: 0.25, kp: 20, kd: 0.5),
        commandedVelocity: (0, 0, 0))
}

let adapter = Go2Adapter()

switch mode {
case "sim":
    // In-process: state and command both cross an `InProcessTransport`, the
    // same `MessageTransport` protocol `loopback` mode uses for real DDS — so
    // "one control pipeline, two transports" is actually true for the
    // transport too, not just for the encoder/decoder/adapter it carries.
    let sim = try makeSimulator()
    sim.reset()
    let transport = InProcessTransport()

    let received = try await runGo2SimulationLoop(
        sim: sim, deviceTransport: transport, controlTransport: transport,
        makeRuntime: makeRuntime, adapter: adapter, steps: steps,
        onTick: { step, observation in
            if step % 500 == 0 {
                let height = observation.joints[1].position
                print("[sim] t=\(String(format: "%.2f", sim.time))s FR_thigh=\(String(format: "%.3f", height)) contacts=\(observation.contacts.filter(\.inContact).count)/4")
            }
        })
    print("[sim] done — \(received) commands processed in-process, \(String(format: "%.2f", sim.time))s simulated")

case "loopback":
    // Over real DDS: the simulator publishes genuine unitree_go messages on
    // /lowstate and consumes /lowcmd, exactly as hardware does. The control
    // half below never learns that its peer is a simulator.
    let sim = try makeSimulator()
    sim.reset()

    let simTransport = try await ROS2Transport(
        nodeName: "go2_sim", transport: .ddsMulticast(domainId: 0))
    let controlTransport = try await ROS2Transport(
        nodeName: "go2_control", transport: .ddsMulticast(domainId: 0))
    try await Task.sleep(for: .milliseconds(500))  // let DDS discovery settle

    let totalReceived = try await runGo2SimulationLoop(
        sim: sim, deviceTransport: simTransport, controlTransport: controlTransport,
        makeRuntime: makeRuntime, adapter: adapter, steps: steps,
        onTick: { step, _ in
            if step % 500 == 0 {
                print("[loopback] t=\(String(format: "%.2f", sim.time))s")
            }
        })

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
    print("Unknown mode '\(mode)'. Usage: go2-demo --mode sim|loopback [--steps N]")
    exit(2)
}
