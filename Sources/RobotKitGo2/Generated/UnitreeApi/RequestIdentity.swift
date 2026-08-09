// Sources/RobotKitGo2/Generated/UnitreeApi/RequestIdentity.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestIdentity: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestIdentity", typeHash: "")

    public var id: Int64
    public var apiId: Int64

    public init(id: Int64 = 0, apiId: Int64 = 0) {
        self.id = id
        self.apiId = apiId
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt64(id)
        encoder.writeInt64(apiId)
    }

    public init(from decoder: CDRDecoder) throws {
        self.id = try decoder.readInt64()
        self.apiId = try decoder.readInt64()
    }
}
