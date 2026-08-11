// Sources/RobotKitGo2/Go2WeightBearingCheck.swift
import RobotKit

/// Answers one narrow question: **does the robot look like it is standing
/// under its own weight right now?**
///
/// This exists because `MotionSwitcherClient.releaseMode()` drops all motor
/// torque the instant it succeeds -- Unitree's own documentation puts it as
/// "the motors are no longer actively actuated... the robot... would simply
/// collapse". Releasing a robot that is lying on the ground (or hung on a
/// stand with its feet clear) is harmless; releasing one that is standing
/// drops it from standing height.
///
/// **What this is not.** It is a backstop against the obviously dangerous
/// case, not a proof that releasing is safe. It cannot see whether a human
/// is standing next to the robot, whether the floor is clear, or whether
/// the robot is balanced on something it shouldn't be. The operator
/// checklist and the explicit `--confirm-real-motion` flag remain the
/// primary controls; this only refuses the one state a machine can
/// recognise on its own.
///
/// **Why not check for damping mode instead?** Because the robot does not
/// report it. `motion_switcher`'s `CheckMode` names the motion *service*
/// that is loaded (e.g. `mcf`) and returns the identical answer whether
/// that service is actively standing or limp after `L2+B`. Unitree's own
/// `go2_stand_example.cpp` accordingly never string-compares the mode name;
/// it treats any non-empty name as "a service is active". Posture has to
/// come from `LowState`, which is what this reads.
public enum Go2WeightBearingCheck {
    /// Calf angle (radians) above which a leg is extended far enough to be
    /// holding the robot up.
    ///
    /// Bounded by this codebase's own reference poses, both in
    /// `Go2JointMap.unitreeOrder`: a standing Go2 carries its calf joints
    /// between `Go2StandUpSequence.targetPos2`'s -1.3 (bent-knee stand) and
    /// `Go2JointMap.defaultStandPose`'s -1.8, while a folded, lying robot
    /// sits near `Go2StandUpSequence.targetPos1`'s -2.65 (legs tucked).
    /// -2.2 is the midpoint of that gap, so neither posture lands near the
    /// boundary.
    static let standingCalfThreshold: Double = -2.2

    /// How many feet must be loaded before the robot counts as standing on
    /// them. A standing quadruped rests on at least three; fewer than that
    /// is a robot leaning or brushing against something, not one whose
    /// weight the motors are holding up.
    static let loadedFeetForStanding: Int = 3

    /// - Parameter observation: a Go2 observation in
    ///   `Go2JointMap.unitreeOrder` (12 joints, 4 feet) -- i.e. what
    ///   `Go2Adapter` produces from a real `LowState`.
    /// - Returns: `true` when the robot appears to be standing under its own
    ///   weight, and so must not be released. Returns `true` for any
    ///   observation this cannot interpret: an unreadable posture is never
    ///   reported as safe.
    public static func isBearingWeight(_ observation: RobotObservation) -> Bool {
        guard observation.joints.count == 12, observation.contacts.count == 4 else {
            return true
        }

        let loadedFeet = observation.contacts.count { $0.inContact }
        guard loadedFeet >= loadedFeetForStanding else { return false }

        // Calf is the third joint of each leg triple (hip, thigh, calf).
        let extendedLegs = (0..<4).count { leg in
            observation.joints[leg * 3 + 2].position > standingCalfThreshold
        }
        return extendedLegs >= loadedFeetForStanding
    }
}
