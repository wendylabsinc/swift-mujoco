/// The world model, mirroring `world.v1` in Protos/world/v1/world.proto.
///
/// These are native Swift types rather than generated protobuf ones on purpose:
/// the store is meant to be testable without gRPC, protoc, or a device. The
/// server layer translates between these and the wire types; nothing in this
/// module knows the wire exists.

public struct Pose: Sendable, Equatable {
    public var x: Double
    public var y: Double
    public var z: Double
    public var qx: Double
    public var qy: Double
    public var qz: Double
    public var qw: Double

    public init(
        x: Double = 0, y: Double = 0, z: Double = 0,
        qx: Double = 0, qy: Double = 0, qz: Double = 0, qw: Double = 0
    ) {
        self.x = x
        self.y = y
        self.z = z
        self.qx = qx
        self.qy = qy
        self.qz = qz
        self.qw = qw
    }
}

public struct Room: Sendable, Equatable {
    public var id: String
    public var label: String
    public var anchor: Pose
    /// The map epoch this anchor was captured in. When it trails the snapshot's
    /// `mapEpoch`, the anchor predates a SLAM map reset and its coordinates must
    /// be re-validated rather than trusted.
    public var epoch: UInt64

    public init(id: String, label: String, anchor: Pose = Pose(), epoch: UInt64 = 0) {
        self.id = id
        self.label = label
        self.anchor = anchor
        self.epoch = epoch
    }
}

public enum WaypointStatus: Int32, Sendable, CaseIterable {
    case unspecified = 0
    case pending = 1
    case reached = 2
    case failed = 3
}

public struct Waypoint: Sendable, Equatable {
    public var id: String
    public var roomId: String
    public var pose: Pose
    public var status: WaypointStatus
    public var epoch: UInt64

    public init(
        id: String, roomId: String, pose: Pose = Pose(),
        status: WaypointStatus = .unspecified, epoch: UInt64 = 0
    ) {
        self.id = id
        self.roomId = roomId
        self.pose = pose
        self.status = status
        self.epoch = epoch
    }
}

public struct Session: Sendable, Equatable {
    public var id: String
    /// A set, not a log: marking the same room twice leaves one entry, and the
    /// order rooms were visited in is not retained.
    public var visitedRoomIds: [String]

    public init(id: String, visitedRoomIds: [String] = []) {
        self.id = id
        self.visitedRoomIds = visitedRoomIds
    }
}

public struct Snapshot: Sendable, Equatable {
    /// Monotonic. Increases on every mutation that is actually applied, and not
    /// on one that dedupes. Never compared across implementations.
    public var snapshotId: UInt64
    public var mapEpoch: UInt64
    public var mapFrameId: String
    public var rooms: [Room]
    public var waypoints: [Waypoint]
    public var session: Session

    public init(
        snapshotId: UInt64, mapEpoch: UInt64, mapFrameId: String,
        rooms: [Room], waypoints: [Waypoint], session: Session
    ) {
        self.snapshotId = snapshotId
        self.mapEpoch = mapEpoch
        self.mapFrameId = mapFrameId
        self.rooms = rooms
        self.waypoints = waypoints
        self.session = session
    }
}

public enum Mutation: Sendable, Equatable {
    case upsertRoom(Room)
    case upsertWaypoint(Waypoint)
    /// Ignored when the waypoint does not exist. Not an error: a mutation
    /// replayed after a restart must never fail merely because ordering differs.
    case setWaypointStatus(waypointId: String, status: WaypointStatus)
    /// Accepted even when the room does not exist — visited-tracking is a
    /// session-level list of IDs, not a foreign key.
    case markRoomVisited(roomId: String)
    case bumpMapEpoch(mapFrameId: String)
}

public struct ApplyResult: Sendable, Equatable {
    public var snapshotId: UInt64
    /// True when this `mutationId` had already been applied and the store was
    /// left untouched.
    public var deduplicated: Bool

    public init(snapshotId: UInt64, deduplicated: Bool) {
        self.snapshotId = snapshotId
        self.deduplicated = deduplicated
    }
}

public struct WorldStoreError: Error, CustomStringConvertible {
    public let description: String

    public init(_ description: String) {
        self.description = description
    }
}
