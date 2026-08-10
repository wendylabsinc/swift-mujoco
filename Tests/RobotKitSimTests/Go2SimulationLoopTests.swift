// Tests/RobotKitSimTests/Go2SimulationLoopTests.swift
import RobotKit
import RobotKitGo2
import Testing

@testable import RobotKitSim

@Test func loopDeliversCommandsThroughTheTransportNotDirectCalls() async throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset()
    let transport = InProcessTransport()

    let received = try await runGo2SimulationLoop(
        sim: sim,
        deviceTransport: transport,
        controlTransport: transport,
        makeRuntime: {
            RobotRuntime(
                controller: StandController(),
                encoder: ObservationEncoder(defaultPose: Go2JointMap.defaultStandPose, jointCount: 12),
                decoder: ActionDecoder(
                    defaultPose: Go2JointMap.defaultStandPose, scale: 0.25, kp: 20, kd: 0.5),
                commandedVelocity: (0, 0, 0))
        },
        adapter: Go2Adapter(),
        steps: Go2Simulator.controlDecimation * 5
    )

    // Only reachable if the control side actually received LowState over the
    // transport and the device side actually received LowCmd back — a direct
    // (non-transport) call path would never populate this count.
    #expect(received > 0)
    #expect(sim.time > 0)
}

@Test func loopReportsZeroWhenNoControlSideIsListening() async throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset()
    // Two independent transports: the device publishes into one that nothing
    // reads, so no command can ever come back — proving `received` reflects
    // real delivery rather than a hard-coded step count.
    let deviceTransport = InProcessTransport()
    let unconnectedControlTransport = InProcessTransport()

    let received = try await runGo2SimulationLoop(
        sim: sim,
        deviceTransport: deviceTransport,
        controlTransport: unconnectedControlTransport,
        makeRuntime: {
            RobotRuntime(
                controller: StandController(),
                encoder: ObservationEncoder(defaultPose: Go2JointMap.defaultStandPose, jointCount: 12),
                decoder: ActionDecoder(
                    defaultPose: Go2JointMap.defaultStandPose, scale: 0.25, kp: 20, kd: 0.5),
                commandedVelocity: (0, 0, 0))
        },
        adapter: Go2Adapter(),
        steps: Go2Simulator.controlDecimation * 3
    )

    #expect(received == 0)
}
