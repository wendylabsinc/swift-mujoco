// Tests/RobotKitSimTests/Go2SimulatorTrainingAccessorsTests.swift
import RobotKit
import RobotKitGo2
import Testing

@testable import RobotKitSim

@Test func resetToPoseSetsTheRequestedBaseHeight() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.35, jointPositions: [Double](repeating: 0, count: 12))
    #expect(abs(sim.baseHeight - 0.35) < 1e-9)
}

@Test func resetToPoseSetsExactJointPositions() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    let pose = [0.0, 0.5, -1.0, 0.0, 0.5, -1.0, 0.0, 0.5, -1.0, 0.0, 0.5, -1.0]
    sim.reset(baseHeight: 0.4, jointPositions: pose)
    let state = sim.lowState()
    for i in 0..<12 {
        #expect(abs(Double(state.motorState[i].q) - pose[i]) < 1e-9)
    }
}

@Test func uprightIsOneWhenLevel() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    #expect(abs(sim.upright - 1.0) < 1e-9)
}

@Test func baseLinearVelocityIsZeroAtRest() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    let v = sim.baseLinearVelocity
    #expect(abs(v.0) < 1e-9)
    #expect(abs(v.1) < 1e-9)
    #expect(abs(v.2) < 1e-9)
}

@Test func baseHeightTracksTheBaseAsItFalls() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    // 0.6, not the fixture's resting height (~0.42): at baseHeight 0.4 with
    // every joint at 0, the feet's leg length (0.2 + 0.2 m) puts the foot
    // sphere center exactly at the floor plane, embedding it by its own
    // radius. The contact solver then spends the first ~50 steps recovering
    // that penetration — pushing the base *up* to ~0.421 and holding it
    // there as a (locally) stable standing pose — rather than letting
    // gravity pull it down, which is what this test means to exercise.
    // Starting clear of the ground avoids that confound: it free-falls
    // uniformly under gravity with no contact force yet acting on it.
    sim.reset(baseHeight: 0.6, jointPositions: [Double](repeating: 0, count: 12))
    // No PD command applied — gravity pulls the base down; a plain physics
    // step (no actuation) is enough to move `baseHeight` off its reset value.
    for _ in 0..<50 { sim.step() }
    #expect(sim.baseHeight < 0.6)
}

@Test func mjModelAndMjDataAreExposedReadOnly() throws {
    let sim = try Go2Simulator(modelXML: QuadrupedFixture.xml)
    sim.reset(baseHeight: 0.4, jointPositions: [Double](repeating: 0, count: 12))
    #expect(sim.mjModel.joints.count > 0)
    #expect(sim.mjData.time == 0)
}
