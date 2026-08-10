// Sources/RobotKitGo2/Generated/UnitreeApi/ResponseHeader.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct ResponseHeader: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/ResponseHeader", typeHash: "")

    public var identity: RequestIdentity
    public var status: ResponseStatus

    public init(identity: RequestIdentity = RequestIdentity(), status: ResponseStatus = ResponseStatus()) {
        self.identity = identity
        self.status = status
    }

    public func encode(to encoder: CDREncoder) throws {
        try identity.encode(to: encoder)
        try status.encode(to: encoder)
    }

    public init(from decoder: CDRDecoder) throws {
        self.identity = try RequestIdentity(from: decoder)
        self.status = try ResponseStatus(from: decoder)
    }
}
