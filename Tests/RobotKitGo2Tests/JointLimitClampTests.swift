// Tests/RobotKitGo2Tests/JointLimitClampTests.swift
import Testing

@testable import RobotKitGo2

@Test func limitsHasTwelveEntries() {
    #expect(JointLimitClamp.limits.count == 12)
}

@Test func frontAndRearThighLimitsDiffer() {
    // Index 1 = FR_thigh (front_hip class), index 7 = RR_thigh (back_hip
    // class) — a regression test against ever "simplifying" these two
    // genuinely-different ranges into one shared thigh range.
    #expect(JointLimitClamp.limits[1].min != JointLimitClamp.limits[7].min)
    #expect(JointLimitClamp.limits[1].max != JointLimitClamp.limits[7].max)
}

@Test func hipLimitIsTheSameOnEveryLeg() {
    for i in [0, 3, 6, 9] {
        #expect(JointLimitClamp.limits[i].min == -1.0472)
        #expect(JointLimitClamp.limits[i].max == 1.0472)
    }
}

@Test func calfLimitIsTheSameOnEveryLeg() {
    for i in [2, 5, 8, 11] {
        #expect(JointLimitClamp.limits[i].min == -2.7227)
        #expect(JointLimitClamp.limits[i].max == -0.83776)
    }
}

@Test func frontThighLimitMatchesTheVerifiedModelValue() {
    for i in [1, 4] {
        #expect(JointLimitClamp.limits[i].min == -1.5708)
        #expect(JointLimitClamp.limits[i].max == 3.4907)
    }
}

@Test func rearThighLimitMatchesTheVerifiedModelValue() {
    for i in [7, 10] {
        #expect(JointLimitClamp.limits[i].min == -0.5236)
        #expect(JointLimitClamp.limits[i].max == 4.5379)
    }
}

@Test func theDefaultStandPoseAlreadyPassesThroughUnchanged() {
    // Sanity check: a known-good, already-shipped pose must never be a
    // value this clamp would alter.
    let positions = Go2JointMap.defaultStandPose
    let clamped = JointLimitClamp.clamp(positions)
    #expect(clamped == positions)
}

@Test func valuesBelowMinimumAreClampedUp() {
    var positions = [Double](repeating: 0, count: 12)
    positions[1] = -10.0  // FR_thigh, min is -1.5708
    let clamped = JointLimitClamp.clamp(positions)
    #expect(clamped[1] == -1.5708)
}

@Test func valuesAboveMaximumAreClampedDown() {
    var positions = [Double](repeating: 0, count: 12)
    positions[7] = 10.0  // RR_thigh, max is 4.5379
    let clamped = JointLimitClamp.clamp(positions)
    #expect(clamped[7] == 4.5379)
}
