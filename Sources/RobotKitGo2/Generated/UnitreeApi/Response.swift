// Sources/RobotKitGo2/Generated/UnitreeApi/Response.swift
import SwiftROS2CDR
import SwiftROS2Messages

/// unitree_api/msg/Response -- the generic response envelope matching Request.
///
/// Mirrors `unitree_api::msg::dds_::Response_` (`ResponseHeader_ header;
/// std::string data; std::vector<uint8_t> binary`). Note that Unitree's ROS 2
/// mirror package declares `int8[] binary` in `Response.msg` while the C++
/// and Python IDL both use `sequence<uint8>`; the two are wire-identical
/// (one byte each behind a uint32 length), and the DDS-side definition is
/// the one that matters here. See ``Request`` for why `typeHash` is empty.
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
