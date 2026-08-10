// Sources/RobotKitSim/Go2SimulationLoop.swift
import RobotKit
import RobotKitGo2
import SwiftROS2

/// Holds the most recent command from the wire. An actor because the reader
/// task and the simulation loop in `runGo2SimulationLoop` are different
/// concurrency domains — a plain `var` would be a data race that Swift 6
/// rejects. (Swift does not allow a type declaration nested inside a generic
/// function, hence file scope rather than local to `runGo2SimulationLoop`.)
private actor LatestCommand {
    private var value: LowCmd?
    private var received = 0
    func store(_ cmd: LowCmd) {
        value = cmd
        received += 1
    }
    func current() -> LowCmd? { value }
    func count() -> Int { received }
}

/// Runs the simulator's device side and a control loop against each other
/// through `MessageTransport`, so that swapping `InProcessTransport` for a
/// pair of `ROS2Transport`s is the only difference between an in-process run
/// and a real DDS loopback — the control pipeline itself is identical code.
///
/// `deviceTransport` and `controlTransport` may be the same instance: a
/// single `InProcessTransport` already routes both directions internally, the
/// way two `ROS2Transport` nodes route through the DDS bus between them.
///
/// Returns the number of `LowCmd`s the device side received back over the
/// transport — zero only if nothing was ever listening on `commandTopic`.
public func runGo2SimulationLoop<C: Controller>(
    sim: Go2Simulator,
    deviceTransport: some MessageTransport,
    controlTransport: some MessageTransport,
    makeRuntime: @escaping @Sendable () -> RobotRuntime<C>,
    adapter: Go2Adapter,
    steps: Int,
    stateTopic: String = "lowstate",
    commandTopic: String = "lowcmd",
    // Not `@Sendable`: it's called synchronously in the stepping loop below,
    // never handed to a `group.addTask` child task, so it never crosses an
    // isolation boundary — and callers need to capture non-Sendable state
    // like `sim` in it for logging.
    onTick: ((Int, RobotObservation) -> Void)? = nil
) async throws -> Int {
    let commands = try await deviceTransport.subscribe(LowCmd.self, topic: commandTopic)
    let states = try await controlTransport.subscribe(LowState.self, topic: stateTopic)

    let latest = LatestCommand()

    try await withThrowingTaskGroup(of: Void.self) { group in
        // Control side: state in, command out. The entire point of this
        // function is that this is the ONLY control pipeline — sim and
        // loopback modes both run through it, differing only in which
        // transport delivered `states`. Runs until cancelled below.
        group.addTask {
            var runtime = makeRuntime()
            for await state in states {
                let observation = adapter.observation(
                    from: state, stamp: RobotTime(seconds: Double(state.tick) / 1000.0))
                let command = adapter.lowCmd(from: runtime.tick(observation: observation))
                try? await controlTransport.publish(command, topic: commandTopic)
            }
        }

        // Exactly one consumer of `commands` — an AsyncStream splits between
        // multiple consumers rather than fanning out. Also runs until
        // cancelled below.
        group.addTask {
            for await cmd in commands { await latest.store(cmd) }
        }

        defer { group.cancelAll() }

        // Runs directly in this task rather than as a child task: unlike
        // everything else this function touches, `Go2Simulator` is
        // deliberately not `Sendable` (it owns `MjModel`/`MjData` and must
        // stay on a single isolation domain), so it can never cross into a
        // `group.addTask` closure. This loop is what determines when the
        // function returns; the two consumers above run until cancelled here.
        for step in 0..<steps {
            if step % Go2Simulator.controlDecimation == 0 {
                var state = sim.lowState()
                state.tick = UInt32(sim.time * 1000)
                try await deviceTransport.publish(state, topic: stateTopic)
                try await Task.sleep(for: .milliseconds(2))  // yield so the reply can land
                onTick?(step, adapter.observation(from: state, stamp: RobotTime(seconds: sim.time)))
            }
            if let cmd = await latest.current() { sim.applyLowCmd(cmd) }
            sim.step()
        }
    }

    return await latest.count()
}
