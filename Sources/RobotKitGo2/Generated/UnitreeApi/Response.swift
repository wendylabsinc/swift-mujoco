// Sources/RobotKitGo2/Generated/UnitreeApi/Response.swift
import SwiftROS2CDR
import SwiftROS2Messages

/// unitree_api/msg/Response -- the generic response envelope matching Request.
public struct Response: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/Response", typeHash: "")

    public var header: ResponseHeader
    public var data: String
    public var binary: [UInt8]

    public init(header: ResponseHeader = ResponseHeader(), data: String = "", binary: [UInt8] = []) {
        self.header = header
        self.data = data
        self.binary = binary
    }

    public func encode(to encoder: CDREncoder) throws {
        try header.encode(to: encoder)
        encoder.writeString(data)
        encoder.writeUInt8Sequence(binary)
    }

    public init(from decoder: CDRDecoder) throws {
        self.header = try ResponseHeader(from: decoder)
        self.data = try decoder.readString()
        self.binary = Array(try decoder.readUInt8Sequence())
    }
}
