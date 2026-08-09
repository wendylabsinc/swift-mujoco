// Sources/RobotKitGo2/Generated/UnitreeApi/RequestLease.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestLease: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestLease", typeHash: "")

    public var id: Int64

    public init(id: Int64 = 0) {
        self.id = id
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt64(id)
    }

    public init(from decoder: CDRDecoder) throws {
        self.id = try decoder.readInt64()
    }
}
