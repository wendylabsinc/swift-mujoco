// Sources/RobotKitGo2/MotionSwitcherApiId.swift

/// api_id constants for the `motion_switcher` service, from Unitree's own
/// `include/unitree/robot/b2/motion_switcher/motion_switcher_api.hpp`.
public enum MotionSwitcherApiId {
    public static let checkMode: Int64 = 1001
    public static let selectMode: Int64 = 1002
    public static let releaseMode: Int64 = 1003
    public static let setSilent: Int64 = 1004
    public static let getSilent: Int64 = 1005
}
