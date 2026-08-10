// Sources/Go2WalkPolicySim/Go2StandUpSimRunner.swift
import Go2WalkPolicy
import RobotKit
import RobotKitGo2
import RobotKitSim

public struct Go2StandUpSimResult {
    public let endedStanding: Bool
    public let fell: Bool
}

/// Proves Go2StandUpSequence brings a lying-flat Go2 to a stable stand in
/// MuJoCo sim, before it's ever tried on the real robot. This cannot
/// simulate MotionSwitcherClient.releaseMode() (sim has no such service)
/// or exactly match real motor/contact dynamics -- it's a gate against a
/// badly-wrong joint trajectory, not a substitute for the real-hardware
/// staged tests the design spec describes.
public final class Go2StandUpSimRunner {
    private let simulator: Go2Simulator
    private static let controlPeriodSeconds = 0.02  // 50 Hz

    public init(modelXMLPath: String) throws {
        simulator = try Go2Simulator(modelXMLPath: modelXMLPath)
    }

    public func run() -> Go2StandUpSimResult {
        // "Lying flat": base low to the ground, legs folded near the
        // stand-up sequence's own phase-1 starting assumption. There is
        // no single canonical "lying flat" pose in this codebase yet --
        // approximate it with a low base height and calf/thigh joints
        // folded close to their range limits (see JointLimitClamp.limits
        // for the real per-joint bounds), which is a reasonable, safe
        // starting condition to prove the sequence's trajectory against.
        let lyingFlatPose: [Double] = [
            0.0, 1.4, -2.6,
            0.0, 1.4, -2.6,
            -0.2, 1.4, -2.6,
            0.2, 1.4, -2.6,
        ]
        simulator.reset(baseHeight: 0.10, jointPositions: lyingFlatPose)

        // `startPose: lyingFlatPose` is the sim's stand-in for the real
        // executables' measured starting pose (their first LowState's joint
        // positions) -- here it's exactly what the simulator was just reset
        // to, so phase 1 interpolates from the robot's true current pose,
        // same as on hardware.
        let sequence = Go2StandUpSequence(startPose: lyingFlatPose)
        var elapsed = 0.0
        var fell = false

        while elapsed <= sequence.totalDuration + 1.0 {
            let gravity = projectedGravityFromSimulator()
            if -gravity.2 < 0.5 {  // more than ~60 degrees from vertical
                fell = true
                break
            }

            let (positions, kp, kd) = sequence.command(elapsed: elapsed)
            let clampedPositions = JointLimitClamp.clamp(positions)
            let targets = clampedPositions.map { JointTarget(position: $0, kp: kp, kd: kd) }
            let command = RobotCommand(
                stamp: RobotTime(seconds: elapsed), joints: targets)
            let lowCmd = Go2Adapter().lowCmd(from: command)
            simulator.applyLowCmd(lowCmd)

            for _ in 0..<Int(Self.controlPeriodSeconds / 0.002) {
                simulator.step()
            }
            elapsed += Self.controlPeriodSeconds
        }

        let endedStanding = !fell && simulator.baseHeight > 0.20 && simulator.upright > 0.8
        return Go2StandUpSimResult(endedStanding: endedStanding, fell: fell)
    }

    private func projectedGravityFromSimulator() -> (Double, Double, Double) {
        let state = simulator.lowState()
        let orientation = (
            Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
            Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])
        )
        return projectedGravity(orientation: orientation)
    }
}
