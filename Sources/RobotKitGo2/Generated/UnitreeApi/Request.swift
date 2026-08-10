// Sources/RobotKitGo2/Generated/UnitreeApi/Request.swift
import SwiftROS2CDR
import SwiftROS2Messages

/// unitree_api/msg/Request -- the generic request envelope Unitree's
/// "API" services (motion_switcher, sport, etc.) all use. See
/// MotionSwitcherApiId for the api_id values this codebase currently uses.
///
/// Field order and types are those of `unitree_api::msg::dds_::Request_` in
/// `unitree_sdk2`'s `include/unitree/robot/internal/internal_idl_decl/`
/// (`RequestHeader_ header; std::string parameter; std::vector<uint8_t>
/// binary`), which is `@final` with sequential ids -- i.e. plain CDR, no
/// DHEADER/EMHEADER, members in declaration order.
///
/// **On the empty `typeHash`** (all eight `UnitreeApi` types): this is
/// correct and deliberate, not unfinished work. Three independent reasons,
/// in case anyone is tempted to "fix" it:
///
/// 1. A type hash is never a DDS matching criterion. CycloneDDS's entire
///    endpoint-matching predicate (`ddsi_qos_match_mask_p`) never reads
///    USER_DATA, and `DDSI_QP_USER_DATA` is absent from `DDSI_QP_RXO_MASK`.
///    `rmw_cyclonedds_cpp` only writes the hash into USER_DATA and reads it
///    back into its graph cache to serve `ros2 topic info --verbose`; a
///    missing `typehash=` key is an explicitly supported case there
///    (`parse_type_hash_from_user_data` returns OK on a missing key).
///    Matching is topic name + type name string + RxO QoS, nothing else.
/// 2. The robot is not a ROS 2 node. `unitree_sdk2` links `ddsc`/`ddscxx`
///    only -- no rmw, no rosidl -- so the motion_switcher service has no
///    RIHS01 hash to agree with in the first place.
/// 3. This codebase's `ROS2Transport` runs `distro: .humble`, and
///    `ROS2Node` drops the hash (`context.distro.supportsTypeHash ?
///    typeInfo.typeHash : nil`) before it can reach USER_DATA. `LowCmd`'s
///    real `RIHS01_...` literal is equally inert on this path.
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
