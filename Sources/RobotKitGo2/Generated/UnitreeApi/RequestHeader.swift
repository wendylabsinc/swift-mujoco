// Sources/RobotKitGo2/Generated/UnitreeApi/RequestHeader.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestHeader: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestHeader", typeHash: "")

    public var identity: RequestIdentity
    public var lease: RequestLease
    public var policy: RequestPolicy

    public init(
        identity: RequestIdentity = RequestIdentity(), lease: RequestLease = RequestLease(),
        policy: RequestPolicy = RequestPolicy()
    ) {
        self.identity = identity
        self.lease = lease
        self.policy = policy
    }

    public func encode(to encoder: CDREncoder) throws {
        try identity.encode(to: encoder)
        try lease.encode(to: encoder)
        try policy.encode(to: encoder)
    }

    public init(from decoder: CDRDecoder) throws {
        self.identity = try RequestIdentity(from: decoder)
        self.lease = try RequestLease(from: decoder)
        self.policy = try RequestPolicy(from: decoder)
    }
}
