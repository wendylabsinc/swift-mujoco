// Tests/RobotKitGo2Tests/Go2WeightBearingCheckTests.swift
import RobotKit
import Testing

@testable import RobotKitGo2

/// Builds a `RobotObservation` with a uniform per-leg joint triple
/// (hip, thigh, calf, in `Go2JointMap.unitreeOrder`) and a per-foot load.
private func observation(
    perLeg: (hip: Double, thigh: Double, calf: Double),
    footForces: [Double]
) -> RobotObservation {
    let joints = (0..<4).flatMap { _ in
        [perLeg.hip, perLeg.thigh, perLeg.calf].map {
            JointReading(position: $0, velocity: 0, effort: 0)
        }
    }
    return RobotObservation(
        stamp: RobotTime(seconds: 0),
        joints: joints,
        imu: IMUReading(
            orientation: (1, 0, 0, 0),
            angularVelocity: (0, 0, 0),
            linearAcceleration: (0, 0, 0)),
        contacts: footForces.map {
            ContactReading(normalForce: $0, inContact: $0 > 1)
        })
}

/// The dangerous case this backstop exists for: `releaseMode()` drops all
/// torque immediately, so a robot standing under its own weight collapses
/// from standing height.
@Test func robotStandingOnAllFourFeetIsBearingWeight() {
    let standing = observation(
        perLeg: (hip: 0.0, thigh: 0.9, calf: -1.8),  // Go2JointMap.defaultStandPose
        footForces: [80, 80, 80, 80])
    #expect(Go2WeightBearingCheck.isBearingWeight(standing))
}

/// Lying flat on the ground with legs folded -- the state `L2+B` leaves the
/// robot in, and the state the stand-up sequence is designed to start from.
@Test func robotLyingFoldedOnTheGroundIsNotBearingWeight() {
    let lying = observation(
        perLeg: (hip: 0.0, thigh: 1.36, calf: -2.65),  // Go2StandUpSequence.targetPos1, tucked
        footForces: [0, 0, 0, 0])
    #expect(!Go2WeightBearingCheck.isBearingWeight(lying))
}

/// go2-hardware-bringup's own checklist requires the robot on a stand with
/// all four feet hanging free. The legs are extended there, not folded, so a
/// joint-angle-only check would wrongly refuse this explicitly-supported
/// setup -- the unloaded feet are what distinguish it from standing.
@Test func robotHungOnAStandWithFeetClearIsNotBearingWeight() {
    let hung = observation(
        perLeg: (hip: 0.0, thigh: 0.9, calf: -1.8),  // standing joint angles...
        footForces: [0, 0, 0, 0])  // ...but nothing under the feet
    #expect(!Go2WeightBearingCheck.isBearingWeight(hung))
}

/// Lying flat but with a foot resting against something. Loaded feet alone
/// must not trip the refusal, or the robot could never be released from the
/// floor.
@Test func robotFoldedOnTheGroundWithALoadedFootIsNotBearingWeight() {
    let lyingTouching = observation(
        perLeg: (hip: 0.0, thigh: 1.36, calf: -2.65),
        footForces: [80, 80, 80, 80])
    #expect(!Go2WeightBearingCheck.isBearingWeight(lyingTouching))
}

/// A single loaded foot under an otherwise standing robot is not enough to
/// call it weight-bearing -- a standing quadruped rests on at least three.
@Test func robotWithOnlyOneLoadedFootIsNotBearingWeight() {
    let oneFoot = observation(
        perLeg: (hip: 0.0, thigh: 0.9, calf: -1.8),
        footForces: [80, 0, 0, 0])
    #expect(!Go2WeightBearingCheck.isBearingWeight(oneFoot))
}

/// An observation that isn't a Go2's 12 joints / 4 feet can't be judged, and
/// this gate must never report "safe" for input it doesn't understand.
@Test func malformedObservationIsTreatedAsBearingWeight() {
    let truncated = RobotObservation(
        stamp: RobotTime(seconds: 0),
        joints: [JointReading(position: 0, velocity: 0, effort: 0)],
        imu: IMUReading(
            orientation: (1, 0, 0, 0), angularVelocity: (0, 0, 0), linearAcceleration: (0, 0, 0)),
        contacts: [])
    #expect(Go2WeightBearingCheck.isBearingWeight(truncated))
}
