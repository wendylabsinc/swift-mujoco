// Sources/RobotKitGo2/SoftStartRamp.swift

/// Interpolates commanded joint positions and PD gain from a measured
/// starting pose to a target pose over a fixed time window, ramping `kp`
/// alongside — so the first real-hardware command is a gentle approach to
/// the target rather than an instant, full-gain position jump from whatever
/// pose the robot actually started in.
///
/// `kd` is not ramped: damping doesn't have the same "sudden snap on a large
/// position error" failure mode gain does, so it's held fixed throughout.
public struct SoftStartRamp {
    public let startPose: [Double]
    public let targetPose: [Double]
    public let rampDuration: Double
    public let startKp: Double
    public let targetKp: Double
    public let kd: Double

    public init(
        startPose: [Double], targetPose: [Double], rampDuration: Double,
        startKp: Double, targetKp: Double, kd: Double
    ) {
        precondition(
            startPose.count == targetPose.count,
            "SoftStartRamp: startPose (\(startPose.count)) and targetPose (\(targetPose.count)) "
                + "must have the same count")
        precondition(rampDuration > 0, "SoftStartRamp: rampDuration must be positive, got \(rampDuration)")
        self.startPose = startPose
        self.targetPose = targetPose
        self.rampDuration = rampDuration
        self.startKp = startKp
        self.targetKp = targetKp
        self.kd = kd
    }

    /// Positions and `kp` for `elapsed` seconds since the ramp began.
    /// Progress is clamped to `[0, 1]`, so `elapsed` before 0 holds at the
    /// start pose/gain and `elapsed` beyond `rampDuration` holds exactly at
    /// the target pose/gain — no overshoot past either end.
    public func command(elapsed: Double) -> (positions: [Double], kp: Double) {
        let progress = min(max(elapsed / rampDuration, 0), 1)
        let positions = zip(startPose, targetPose).map { start, target in
            start + (target - start) * progress
        }
        let kp = startKp + (targetKp - startKp) * progress
        return (positions, kp)
    }
}
