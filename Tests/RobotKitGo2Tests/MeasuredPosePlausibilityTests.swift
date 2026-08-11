// Tests/RobotKitGo2Tests/MeasuredPosePlausibilityTests.swift
import Testing

@testable import RobotKitGo2

/// A pose lying folded on the ground, as measured off a real Go2 on
/// 2026-08-11. All four calves rest ~0.05 rad BEYOND the Menagerie model's
/// declared lower limit of -2.7227.
private let measuredFoldedPose: [Double] = [
    0.0, 1.24, -2.768,
    0.0, 1.24, -2.768,
    0.0, 1.24, -2.775,
    0.0, 1.24, -2.775,
]

/// The case that motivated this: the real robot's resting pose is outside
/// the model's *command* limits, and refusing to start because of it is
/// wrong. A measured pose is an observation, not a command -- the model's
/// ranges are conservative and the hardware does not have to honour them.
@Test func realRobotsFoldedRestingPoseIsPlausible() {
    #expect(JointLimitClamp.implausibleMeasuredJoints(measuredFoldedPose).isEmpty)
}

/// The check still has to earn its keep: it exists to catch a garbage
/// LowState, and an all-zero read is the canonical one. Zero is 0.84 rad
/// above the calf's upper limit, far outside any hardware tolerance.
@Test func anAllZeroPoseIsImplausible() {
    let implausible = JointLimitClamp.implausibleMeasuredJoints([Double](repeating: 0, count: 12))
    #expect(!implausible.isEmpty)
    // Every calf should be flagged; hips legitimately sit at 0.
    #expect(implausible.contains { $0.index == 2 })
    #expect(implausible.contains { $0.index == 5 })
    #expect(implausible.contains { $0.index == 8 })
    #expect(implausible.contains { $0.index == 11 })
}

@Test func aNonFinitePositionIsImplausible() {
    var pose = measuredFoldedPose
    pose[4] = .nan
    let implausible = JointLimitClamp.implausibleMeasuredJoints(pose)
    #expect(implausible.count == 1)
    #expect(implausible[0].index == 4)
    #expect(implausible[0].reason.contains("finite"))
}

/// The tolerance is bounded, not open-ended -- a wildly-out-of-range read
/// is still rejected.
@Test func aWildlyOutOfRangePositionIsImplausible() {
    var pose = measuredFoldedPose
    pose[2] = -6.0
    #expect(JointLimitClamp.implausibleMeasuredJoints(pose).contains { $0.index == 2 })
}

/// The tolerance must comfortably cover what the hardware actually does.
/// Unitree's calf range reaches about -2.82 against the model's -2.7227,
/// so anything inside the hardware range has to pass.
@Test func theToleranceCoversTheHardwaresFullCalfRange() {
    var pose = measuredFoldedPose
    for calf in [2, 5, 8, 11] { pose[calf] = -2.82 }
    #expect(JointLimitClamp.implausibleMeasuredJoints(pose).isEmpty)
}

/// Clamping is what makes accepting an out-of-model observation safe: the
/// pose is used as an interpolation ORIGIN, and every value that reaches a
/// motor still goes through the unchanged command limits.
@Test func clampingBringsAMeasuredPoseBackInsideTheCommandLimits() {
    let clamped = JointLimitClamp.clamp(measuredFoldedPose)
    for (position, limit) in zip(clamped, JointLimitClamp.limits) {
        #expect(position >= limit.min)
        #expect(position <= limit.max)
    }
    // And it barely moves -- 0.05 rad on the calves, nothing elsewhere.
    #expect(abs(clamped[2] - measuredFoldedPose[2]) < 0.06)
    #expect(clamped[0] == measuredFoldedPose[0])
}
