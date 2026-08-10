/// Builds one 70-dim single-step observation, in the exact order
/// `Go2WalkPolicyNetwork` was trained on. All joint-ordered parameters
/// (`jointPositions`, `jointVelocities`, `lastClippedAction`,
/// `secondToLastClippedAction`) are in `Go2JointMap.mujocoOrder`.
public enum Go2WalkPolicyObservationBuilder {
    static let obsScaleDofPos: Float = 1.0
    static let obsScaleDofVel: Float = 0.05

    public static func buildStep(
        projectedGravity: (Double, Double, Double), jointPositions: [Float], jointVelocities: [Float],
        lastClippedAction: [Float], secondToLastClippedAction: [Float], elapsedSeconds: Double,
        velocity: Go2WalkPolicyVelocityCommand = .trotForward
    ) -> [Float] {
        precondition(jointPositions.count == 12 && jointVelocities.count == 12)
        precondition(lastClippedAction.count == 12 && secondToLastClippedAction.count == 12)

        // Splice the caller's velocity into the command's first three slots;
        // the remaining 12 (gait shape) come from the fixed trotting
        // defaults, unchanged.
        let commandRaw =
            [velocity.forwardVelocity, velocity.lateralVelocity, velocity.yawVelocity]
            + Array(Go2WalkPolicyGaitCommand.raw.dropFirst(3))
        let commandScaled = zip(commandRaw, Go2WalkPolicyGaitCommand.scale).map(*)

        let jointPosDelta = zip(jointPositions, Go2WalkPolicyAction.defaultJointPositions)
            .map { ($0 - $1) * obsScaleDofPos }
        let jointVelScaled = jointVelocities.map { $0 * obsScaleDofVel }
        let clockInputs = Go2WalkPolicyGaitClock.clockInputs(
            elapsedSeconds: elapsedSeconds, gaitFrequencyHz: Go2WalkPolicyGaitCommand.gaitFrequencyHz)

        var step: [Float] = []
        step.reserveCapacity(Go2WalkPolicyObservationHistory.stepDimension)
        step.append(Float(projectedGravity.0))
        step.append(Float(projectedGravity.1))
        step.append(Float(projectedGravity.2))
        step.append(contentsOf: commandScaled)
        step.append(contentsOf: jointPosDelta)
        step.append(contentsOf: jointVelScaled)
        step.append(contentsOf: lastClippedAction)
        step.append(contentsOf: secondToLastClippedAction)
        step.append(contentsOf: clockInputs)
        precondition(step.count == Go2WalkPolicyObservationHistory.stepDimension)
        return step
    }
}
