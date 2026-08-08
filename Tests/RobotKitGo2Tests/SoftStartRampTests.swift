// Tests/RobotKitGo2Tests/SoftStartRampTests.swift
import Testing

@testable import RobotKitGo2

@Test func atElapsedZeroCommandsExactlyTheStartPose() {
    let ramp = SoftStartRamp(
        startPose: [0.1, 0.2, 0.3], targetPose: [1.0, 2.0, 3.0], rampDuration: 3.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 0)
    #expect(positions == [0.1, 0.2, 0.3])
    #expect(kp == 2.0)
}

@Test func atElapsedEqualToRampDurationCommandsExactlyTheTargetPose() {
    let ramp = SoftStartRamp(
        startPose: [0.1, 0.2, 0.3], targetPose: [1.0, 2.0, 3.0], rampDuration: 3.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 3.0)
    #expect(positions == [1.0, 2.0, 3.0])
    #expect(kp == 20.0)
}

@Test func atHalfwayCommandsTheMidpoint() {
    let ramp = SoftStartRamp(
        startPose: [0.0, 0.0], targetPose: [2.0, 4.0], rampDuration: 2.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 1.0)
    #expect(abs(positions[0] - 1.0) < 1e-9)
    #expect(abs(positions[1] - 2.0) < 1e-9)
    #expect(abs(kp - 11.0) < 1e-9)
}

@Test func elapsedBeyondRampDurationHoldsAtTargetWithNoOvershoot() {
    let ramp = SoftStartRamp(
        startPose: [0.0], targetPose: [1.0], rampDuration: 1.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: 100.0)
    #expect(positions == [1.0])
    #expect(kp == 20.0)
}

@Test func negativeElapsedHoldsAtStartWithNoUndershoot() {
    let ramp = SoftStartRamp(
        startPose: [0.0], targetPose: [1.0], rampDuration: 1.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    let (positions, kp) = ramp.command(elapsed: -5.0)
    #expect(positions == [0.0])
    #expect(kp == 2.0)
}

@Test func kdIsAccessibleAndFixed() {
    let ramp = SoftStartRamp(
        startPose: [0.0], targetPose: [1.0], rampDuration: 1.0,
        startKp: 2.0, targetKp: 20.0, kd: 0.5)
    #expect(ramp.kd == 0.5)
}
