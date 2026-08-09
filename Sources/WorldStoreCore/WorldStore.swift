import CSQLite

@_exported import WorldModel

/// SQLite-backed durable world state.
///
/// The two properties everything else depends on:
///
/// - **Idempotent.** Every write carries a caller-generated `mutationId`. The
///   dedupe insert and the mutation itself share one transaction, so replaying
///   a write after the caller was killed mid-flight is a no-op, and a kill
///   during the transaction rolls back whole. There is no reachable
///   half-applied state.
/// - **Durable across process death.** `wendy run --watch` kills the app on
///   every source edit. Reopening the same file must restore everything,
///   including the dedupe table — otherwise a replayed mutation would apply
///   twice.
public final class WorldStore {
    private var db: OpaquePointer?

    private enum MetaKey {
        static let snapshotId = "snapshot_id"
        static let mapEpoch = "map_epoch"
        static let mapFrameId = "map_frame_id"
        static let sessionId = "session_id"
    }

    /// Opens (creating if absent) the store at `path`.
    public init(path: String) throws {
        var handle: OpaquePointer?
        let flags = SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX
        guard sqlite3_open_v2(path, &handle, flags, nil) == SQLITE_OK, let handle else {
            let message = handle.map { String(cString: sqlite3_errmsg($0)) } ?? "unknown error"
            sqlite3_close_v2(handle)
            throw WorldStoreError("opening \(path): \(message)")
        }
        self.db = handle
        try migrate()
    }

    deinit { sqlite3_close_v2(db) }

    public func close() {
        sqlite3_close_v2(db)
        db = nil
    }

    // MARK: - Schema

    private func migrate() throws {
        // WAL so a reader (snapshot) never blocks the writer (apply). Durable
        // across process death, which is the whole point; it is only unsafe
        // across *host* death, and the map is rebuildable in that case.
        try exec("PRAGMA journal_mode=WAL")
        try exec("PRAGMA synchronous=NORMAL")
        try exec(
            """
            CREATE TABLE IF NOT EXISTS meta (
                key TEXT PRIMARY KEY,
                value TEXT NOT NULL
            )
            """)
        try exec(
            """
            CREATE TABLE IF NOT EXISTS mutations (
                mutation_id TEXT PRIMARY KEY,
                snapshot_id INTEGER NOT NULL
            )
            """)
        try exec(
            """
            CREATE TABLE IF NOT EXISTS rooms (
                id TEXT PRIMARY KEY,
                label TEXT NOT NULL,
                x REAL NOT NULL, y REAL NOT NULL, z REAL NOT NULL,
                qx REAL NOT NULL, qy REAL NOT NULL, qz REAL NOT NULL, qw REAL NOT NULL,
                epoch INTEGER NOT NULL
            )
            """)
        try exec(
            """
            CREATE TABLE IF NOT EXISTS waypoints (
                id TEXT PRIMARY KEY,
                room_id TEXT NOT NULL,
                x REAL NOT NULL, y REAL NOT NULL, z REAL NOT NULL,
                qx REAL NOT NULL, qy REAL NOT NULL, qz REAL NOT NULL, qw REAL NOT NULL,
                status INTEGER NOT NULL,
                epoch INTEGER NOT NULL
            )
            """)
        try exec(
            """
            CREATE TABLE IF NOT EXISTS visited (
                room_id TEXT PRIMARY KEY
            )
            """)

        try seedMeta(MetaKey.snapshotId, "0")
        try seedMeta(MetaKey.mapEpoch, "0")
        try seedMeta(MetaKey.mapFrameId, "map")
        // A single long-lived session. Sessions do not rotate yet; when they
        // need to, this becomes a row in a sessions table rather than a meta key.
        try seedMeta(MetaKey.sessionId, "session")
    }

    private func seedMeta(_ key: String, _ value: String) throws {
        let statement = try prepare("INSERT OR IGNORE INTO meta (key, value) VALUES (?, ?)")
        defer { sqlite3_finalize(statement) }
        try bind(statement, 1, key)
        try bind(statement, 2, value)
        try step(statement)
    }

    // MARK: - Writing

    /// Applies `mutation` unless `mutationId` was already applied.
    public func apply(mutationId: String, mutation: Mutation) throws -> ApplyResult {
        try exec("BEGIN IMMEDIATE")
        do {
            let current = try readUInt64(MetaKey.snapshotId)
            let next = current + 1

            // The dedupe claim goes first and in the same transaction as the
            // effect. If this insert is a no-op the mutation has already been
            // applied, and the payload is deliberately not compared — the
            // mutation id alone decides identity.
            let claim = try prepare(
                "INSERT OR IGNORE INTO mutations (mutation_id, snapshot_id) VALUES (?, ?)")
            defer { sqlite3_finalize(claim) }
            try bind(claim, 1, mutationId)
            try bind(claim, 2, Int64(bitPattern: next))
            try step(claim)

            if sqlite3_changes(db) == 0 {
                try exec("COMMIT")
                return ApplyResult(snapshotId: current, deduplicated: true)
            }

            try applyEffect(mutation)
            try writeMeta(MetaKey.snapshotId, String(next))
            try exec("COMMIT")
            return ApplyResult(snapshotId: next, deduplicated: false)
        } catch {
            try? exec("ROLLBACK")
            throw error
        }
    }

    private func applyEffect(_ mutation: Mutation) throws {
        switch mutation {
        case .upsertRoom(let room):
            let statement = try prepare(
                """
                INSERT INTO rooms (id, label, x, y, z, qx, qy, qz, qw, epoch)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    label = excluded.label,
                    x = excluded.x, y = excluded.y, z = excluded.z,
                    qx = excluded.qx, qy = excluded.qy, qz = excluded.qz, qw = excluded.qw,
                    epoch = excluded.epoch
                """)
            defer { sqlite3_finalize(statement) }
            try bind(statement, 1, room.id)
            try bind(statement, 2, room.label)
            try bind(statement, pose: room.anchor, startingAt: 3)
            try bind(statement, 10, Int64(bitPattern: room.epoch))
            try step(statement)

        case .upsertWaypoint(let waypoint):
            let statement = try prepare(
                """
                INSERT INTO waypoints (id, room_id, x, y, z, qx, qy, qz, qw, status, epoch)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(id) DO UPDATE SET
                    room_id = excluded.room_id,
                    x = excluded.x, y = excluded.y, z = excluded.z,
                    qx = excluded.qx, qy = excluded.qy, qz = excluded.qz, qw = excluded.qw,
                    status = excluded.status,
                    epoch = excluded.epoch
                """)
            defer { sqlite3_finalize(statement) }
            try bind(statement, 1, waypoint.id)
            try bind(statement, 2, waypoint.roomId)
            try bind(statement, pose: waypoint.pose, startingAt: 3)
            try bind(statement, 10, Int64(waypoint.status.rawValue))
            try bind(statement, 11, Int64(bitPattern: waypoint.epoch))
            try step(statement)

        case .setWaypointStatus(let waypointId, let status):
            // Deliberately a no-op when the waypoint is absent. See SCENARIOS.md.
            let statement = try prepare("UPDATE waypoints SET status = ? WHERE id = ?")
            defer { sqlite3_finalize(statement) }
            try bind(statement, 1, Int64(status.rawValue))
            try bind(statement, 2, waypointId)
            try step(statement)

        case .markRoomVisited(let roomId):
            // No foreign key to rooms: an unknown room id is legitimate.
            let statement = try prepare("INSERT OR IGNORE INTO visited (room_id) VALUES (?)")
            defer { sqlite3_finalize(statement) }
            try bind(statement, 1, roomId)
            try step(statement)

        case .bumpMapEpoch(let mapFrameId):
            let epoch = try readUInt64(MetaKey.mapEpoch)
            try writeMeta(MetaKey.mapEpoch, String(epoch + 1))
            try writeMeta(MetaKey.mapFrameId, mapFrameId)
        }
    }

    // MARK: - Reading

    public func snapshot() throws -> Snapshot {
        Snapshot(
            snapshotId: try readUInt64(MetaKey.snapshotId),
            mapEpoch: try readUInt64(MetaKey.mapEpoch),
            mapFrameId: try readMeta(MetaKey.mapFrameId) ?? "map",
            rooms: try readRooms(),
            waypoints: try readWaypoints(),
            session: Session(
                id: try readMeta(MetaKey.sessionId) ?? "session",
                visitedRoomIds: try readVisitedRoomIds()))
    }

    private func readRooms() throws -> [Room] {
        let statement = try prepare(
            "SELECT id, label, x, y, z, qx, qy, qz, qw, epoch FROM rooms ORDER BY id")
        defer { sqlite3_finalize(statement) }

        var rooms: [Room] = []
        while try stepRow(statement) {
            rooms.append(
                Room(
                    id: text(statement, 0), label: text(statement, 1),
                    anchor: pose(statement, startingAt: 2),
                    epoch: UInt64(bitPattern: sqlite3_column_int64(statement, 9))))
        }
        return rooms
    }

    private func readWaypoints() throws -> [Waypoint] {
        let statement = try prepare(
            "SELECT id, room_id, x, y, z, qx, qy, qz, qw, status, epoch FROM waypoints ORDER BY id")
        defer { sqlite3_finalize(statement) }

        var waypoints: [Waypoint] = []
        while try stepRow(statement) {
            let raw = Int32(truncatingIfNeeded: sqlite3_column_int64(statement, 9))
            waypoints.append(
                Waypoint(
                    id: text(statement, 0), roomId: text(statement, 1),
                    pose: pose(statement, startingAt: 2),
                    status: WaypointStatus(rawValue: raw) ?? .unspecified,
                    epoch: UInt64(bitPattern: sqlite3_column_int64(statement, 10))))
        }
        return waypoints
    }

    private func readVisitedRoomIds() throws -> [String] {
        let statement = try prepare("SELECT room_id FROM visited ORDER BY room_id")
        defer { sqlite3_finalize(statement) }

        var ids: [String] = []
        while try stepRow(statement) {
            ids.append(text(statement, 0))
        }
        return ids
    }

    // MARK: - Meta helpers

    private func readMeta(_ key: String) throws -> String? {
        let statement = try prepare("SELECT value FROM meta WHERE key = ?")
        defer { sqlite3_finalize(statement) }
        try bind(statement, 1, key)
        return try stepRow(statement) ? text(statement, 0) : nil
    }

    private func readUInt64(_ key: String) throws -> UInt64 {
        guard let raw = try readMeta(key), let value = UInt64(raw) else {
            throw WorldStoreError("meta key '\(key)' missing or not a uint64")
        }
        return value
    }

    private func writeMeta(_ key: String, _ value: String) throws {
        let statement = try prepare(
            """
            INSERT INTO meta (key, value) VALUES (?, ?)
            ON CONFLICT(key) DO UPDATE SET value = excluded.value
            """)
        defer { sqlite3_finalize(statement) }
        try bind(statement, 1, key)
        try bind(statement, 2, value)
        try step(statement)
    }

    // MARK: - SQLite plumbing

    private func exec(_ sql: String) throws {
        // The errmsg out-parameter is deliberately nil: it would hand back a
        // malloc'd buffer this code would have to own and free, and
        // sqlite3_errmsg gives the same text off the connection.
        guard sqlite3_exec(db, sql, nil, nil, nil) == SQLITE_OK else {
            throw WorldStoreError("\(sql): \(lastErrorMessage)")
        }
    }

    private func prepare(_ sql: String) throws -> OpaquePointer? {
        var statement: OpaquePointer?
        guard sqlite3_prepare_v2(db, sql, -1, &statement, nil) == SQLITE_OK else {
            throw WorldStoreError("preparing \(sql): \(lastErrorMessage)")
        }
        return statement
    }

    private func step(_ statement: OpaquePointer?) throws {
        let code = sqlite3_step(statement)
        guard code == SQLITE_DONE || code == SQLITE_ROW else {
            throw WorldStoreError("stepping: \(lastErrorMessage)")
        }
    }

    private func stepRow(_ statement: OpaquePointer?) throws -> Bool {
        let code = sqlite3_step(statement)
        switch code {
        case SQLITE_ROW: return true
        case SQLITE_DONE: return false
        default: throw WorldStoreError("stepping: \(lastErrorMessage)")
        }
    }

    private func bind(_ statement: OpaquePointer?, _ index: Int32, _ value: String) throws {
        // SQLITE_TRANSIENT: sqlite copies the bytes, so the Swift String's
        // buffer does not need to outlive this call.
        let transient = unsafeBitCast(-1, to: sqlite3_destructor_type.self)
        guard sqlite3_bind_text(statement, index, value, -1, transient) == SQLITE_OK else {
            throw WorldStoreError("binding text at \(index): \(lastErrorMessage)")
        }
    }

    private func bind(_ statement: OpaquePointer?, _ index: Int32, _ value: Int64) throws {
        guard sqlite3_bind_int64(statement, index, value) == SQLITE_OK else {
            throw WorldStoreError("binding int at \(index): \(lastErrorMessage)")
        }
    }

    private func bind(_ statement: OpaquePointer?, _ index: Int32, _ value: Double) throws {
        guard sqlite3_bind_double(statement, index, value) == SQLITE_OK else {
            throw WorldStoreError("binding double at \(index): \(lastErrorMessage)")
        }
    }

    private func bind(_ statement: OpaquePointer?, pose: Pose, startingAt index: Int32) throws {
        try bind(statement, index, pose.x)
        try bind(statement, index + 1, pose.y)
        try bind(statement, index + 2, pose.z)
        try bind(statement, index + 3, pose.qx)
        try bind(statement, index + 4, pose.qy)
        try bind(statement, index + 5, pose.qz)
        try bind(statement, index + 6, pose.qw)
    }

    private func text(_ statement: OpaquePointer?, _ column: Int32) -> String {
        guard let cString = sqlite3_column_text(statement, column) else { return "" }
        return String(cString: cString)
    }

    private func pose(_ statement: OpaquePointer?, startingAt column: Int32) -> Pose {
        Pose(
            x: sqlite3_column_double(statement, column),
            y: sqlite3_column_double(statement, column + 1),
            z: sqlite3_column_double(statement, column + 2),
            qx: sqlite3_column_double(statement, column + 3),
            qy: sqlite3_column_double(statement, column + 4),
            qz: sqlite3_column_double(statement, column + 5),
            qw: sqlite3_column_double(statement, column + 6))
    }

    private var lastErrorMessage: String {
        db.map { String(cString: sqlite3_errmsg($0)) } ?? "no database handle"
    }
}
