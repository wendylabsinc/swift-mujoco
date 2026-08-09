import WorldModel

/// Translation between the wire types generated from world.proto and the
/// domain model.
///
/// This is the only place the two vocabularies meet. The store never sees a
/// wire type and the generated code never sees a domain type, which is what
/// lets `WorldStoreCore` be tested without protoc and lets the model change
/// shape without regenerating anything.
///
/// Hand-written, and deliberately outside `Sources/WorldProtos/world/` so that
/// `Scripts/generate-protos.sh` (which wipes that subdirectory) cannot delete it.

// MARK: - Pose

extension Pose {
    public init(_ proto: World_V1_Pose) {
        self.init(x: proto.x, y: proto.y, z: proto.z, qx: proto.qx, qy: proto.qy, qz: proto.qz, qw: proto.qw)
    }

    public var proto: World_V1_Pose {
        var out = World_V1_Pose()
        out.x = x
        out.y = y
        out.z = z
        out.qx = qx
        out.qy = qy
        out.qz = qz
        out.qw = qw
        return out
    }
}

// MARK: - WaypointStatus

extension WaypointStatus {
    public init(_ proto: World_V1_WaypointStatus) {
        switch proto {
        case .pending: self = .pending
        case .reached: self = .reached
        case .failed: self = .failed
        // Both `.unspecified` and `.UNRECOGNIZED` — a value added by a newer
        // peer — land here. An unknown status is not an error: the Hello
        // handshake is what rejects an incompatible peer, and decoding must not
        // crash before it gets the chance to run.
        default: self = .unspecified
        }
    }

    public var proto: World_V1_WaypointStatus {
        switch self {
        case .unspecified: .unspecified
        case .pending: .pending
        case .reached: .reached
        case .failed: .failed
        }
    }
}

// MARK: - Room

extension Room {
    public init(_ proto: World_V1_Room) {
        self.init(
            id: proto.id, label: proto.label, anchor: Pose(proto.anchor), epoch: proto.epoch)
    }

    public var proto: World_V1_Room {
        var out = World_V1_Room()
        out.id = id
        out.label = label
        out.anchor = anchor.proto
        out.epoch = epoch
        return out
    }
}

// MARK: - Waypoint

extension Waypoint {
    public init(_ proto: World_V1_Waypoint) {
        self.init(
            id: proto.id, roomId: proto.roomID, pose: Pose(proto.pose),
            status: WaypointStatus(proto.status), epoch: proto.epoch)
    }

    public var proto: World_V1_Waypoint {
        var out = World_V1_Waypoint()
        out.id = id
        out.roomID = roomId
        out.pose = pose.proto
        out.status = status.proto
        out.epoch = epoch
        return out
    }
}

// MARK: - Session

extension Session {
    public init(_ proto: World_V1_Session) {
        self.init(id: proto.id, visitedRoomIds: proto.visitedRoomIds)
    }

    public var proto: World_V1_Session {
        var out = World_V1_Session()
        out.id = id
        out.visitedRoomIds = visitedRoomIds
        return out
    }
}

// MARK: - Snapshot

extension Snapshot {
    public init(_ proto: World_V1_Snapshot) {
        self.init(
            snapshotId: proto.snapshotID,
            mapEpoch: proto.mapEpoch,
            mapFrameId: proto.mapFrameID,
            rooms: proto.rooms.map(Room.init),
            waypoints: proto.waypoints.map(Waypoint.init),
            session: Session(proto.session))
    }

    public var proto: World_V1_Snapshot {
        var out = World_V1_Snapshot()
        out.snapshotID = snapshotId
        out.mapEpoch = mapEpoch
        out.mapFrameID = mapFrameId
        out.rooms = rooms.map(\.proto)
        out.waypoints = waypoints.map(\.proto)
        out.session = session.proto
        return out
    }
}

// MARK: - Mutation

public struct UnknownMutationError: Error, CustomStringConvertible {
    public let description =
        "Mutation has no recognised oneof field set — the peer is probably running a newer schema"
}

extension Mutation {
    /// - Throws: `UnknownMutationError` when the oneof is unset, which means a
    ///   peer sent a mutation kind this build does not know about.
    public init(_ proto: World_V1_Mutation) throws {
        switch proto.kind {
        case .upsertRoom(let body):
            self = .upsertRoom(Room(body.room))
        case .upsertWaypoint(let body):
            self = .upsertWaypoint(Waypoint(body.waypoint))
        case .setWaypointStatus(let body):
            self = .setWaypointStatus(
                waypointId: body.waypointID, status: WaypointStatus(body.status))
        case .markRoomVisited(let body):
            self = .markRoomVisited(roomId: body.roomID)
        case .bumpMapEpoch(let body):
            self = .bumpMapEpoch(mapFrameId: body.mapFrameID)
        case .none:
            throw UnknownMutationError()
        }
    }

    public var proto: World_V1_Mutation {
        var out = World_V1_Mutation()
        switch self {
        case .upsertRoom(let room):
            var body = World_V1_UpsertRoom()
            body.room = room.proto
            out.kind = .upsertRoom(body)
        case .upsertWaypoint(let waypoint):
            var body = World_V1_UpsertWaypoint()
            body.waypoint = waypoint.proto
            out.kind = .upsertWaypoint(body)
        case .setWaypointStatus(let waypointId, let status):
            var body = World_V1_SetWaypointStatus()
            body.waypointID = waypointId
            body.status = status.proto
            out.kind = .setWaypointStatus(body)
        case .markRoomVisited(let roomId):
            var body = World_V1_MarkRoomVisited()
            body.roomID = roomId
            out.kind = .markRoomVisited(body)
        case .bumpMapEpoch(let mapFrameId):
            var body = World_V1_BumpMapEpoch()
            body.mapFrameID = mapFrameId
            out.kind = .bumpMapEpoch(body)
        }
        return out
    }
}

/// The schema version both sides send in `Hello`. Must match the
/// `SCHEMA_VERSION` comment at the top of world.proto.
public let worldSchemaVersion: UInt32 = 1
