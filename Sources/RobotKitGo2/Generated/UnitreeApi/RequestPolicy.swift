// Sources/RobotKitGo2/Generated/UnitreeApi/RequestPolicy.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestPolicy: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestPolicy", typeHash: "")

    public var priority: Int32
    public var noreply: Bool

    public init(priority: Int32 = 0, noreply: Bool = false) {
        self.priority = priority
        self.noreply = noreply
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt32(priority)
        encoder.writeBool(noreply)
    }

    public init(from decoder: CDRDecoder) throws {
        self.priority = try decoder.readInt32()
        self.noreply = try decoder.readBool()
    }
}
