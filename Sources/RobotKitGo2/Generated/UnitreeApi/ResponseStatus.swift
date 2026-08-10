// Sources/RobotKitGo2/Generated/UnitreeApi/ResponseStatus.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct ResponseStatus: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/ResponseStatus", typeHash: "")

    public var code: Int32

    public init(code: Int32 = 0) {
        self.code = code
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt32(code)
    }

    public init(from decoder: CDRDecoder) throws {
        self.code = try decoder.readInt32()
    }
}
