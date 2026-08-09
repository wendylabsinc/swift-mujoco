import RobotKitGo2

/// Converts 12-element joint arrays between `Go2JointMap.mujocoOrder` (the
/// ported policy's native order) and `Go2JointMap.unitreeOrder` (everything
/// else in this repo: `RobotObservation`, `RobotCommand`,
/// `Go2Simulator.lowState()`/`applyLowCmd()`, real `LowState`/`LowCmd`).
public enum Go2WalkPolicyJointOrder {
    /// `mujocoOrdered` (indexed by `Go2JointMap.mujocoOrder`) permuted into
    /// `Go2JointMap.unitreeOrder`.
    public static func toUnitreeOrder<T>(_ mujocoOrdered: [T]) -> [T] {
        precondition(mujocoOrdered.count == 12, "expected 12 joints, got \(mujocoOrdered.count)")
        return (0..<12).map { mujocoOrdered[Go2JointMap.mujocoToUnitree[$0]] }
    }

    /// `unitreeOrdered` (indexed by `Go2JointMap.unitreeOrder`) permuted
    /// into `Go2JointMap.mujocoOrder`.
    public static func toMujocoOrder<T>(_ unitreeOrdered: [T]) -> [T] {
        precondition(unitreeOrdered.count == 12, "expected 12 joints, got \(unitreeOrdered.count)")
        return (0..<12).map { unitreeOrdered[Go2JointMap.unitreeToMuJoCo[$0]] }
    }
}
