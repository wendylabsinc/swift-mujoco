// Sources/RobotKitGo2/Generated/UnitreeApi/Request.swift
import SwiftROS2CDR
import SwiftROS2Messages

/// unitree_api/msg/Request -- the generic request envelope Unitree's
/// "API" services (motion_switcher, sport, etc.) all use. See
/// MotionSwitcherApiId for the api_id values this codebase currently uses.
public struct Request: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/Request", typeHash: "")

    public var header: RequestHeader
    public var parameter: String
    public var binary: [UInt8]

    public init(header: RequestHeader = RequestHeader(), parameter: String = "", binary: [UInt8] = []) {
        self.header = header
        self.parameter = parameter
        self.binary = binary
    }

    public func encode(to encoder: CDREncoder) throws {
        try header.encode(to: encoder)
        encoder.writeString(parameter)
        encoder.writeUInt8Sequence(binary)
    }

    public init(from decoder: CDRDecoder) throws {
        self.header = try RequestHeader(from: decoder)
        self.parameter = try decoder.readString()
        self.binary = Array(try decoder.readUInt8Sequence())
    }
}
