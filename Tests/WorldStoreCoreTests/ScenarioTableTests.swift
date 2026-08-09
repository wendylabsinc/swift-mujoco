import Foundation
import Testing

@testable import WorldStoreCore

// Runs Protos/world/v1/scenarios.json — the same file the Python store runs.
// Divergence between the two implementations is the failure mode this design
// is most exposed to, and this is the only thing that catches it. See
// Protos/world/v1/SCENARIOS.md for the step semantics these assertions encode.
//
// The table is decoded into typed steps rather than a bag of optionals, so a
// malformed scenario fails at decode with a message naming the problem instead
// of crashing on a force-unwrap somewhere in the runner.

// MARK: - Scenario table decoding

private struct Scenario: Decodable, Sendable, CustomStringConvertible {
    let name: String
    let steps: [Step]

    var description: String { name }
}

private struct Expectation: Sendable {
    let mapEpoch: UInt64
    let rooms: [ExpectedRoom]
    let waypoints: [ExpectedWaypoint]
    let visitedRoomIds: [String]
}

private struct ExpectedRoom: Decodable, Sendable {
    let id: String
    let label: String
    let epoch: String
}

private struct ExpectedWaypoint: Decodable, Sendable {
    let id: String
    let roomId: String
    let status: String
    let epoch: String
}

private enum Step: Decodable, Sendable {
    case apply(mutationId: String, mutation: Mutation)
    case restart
    case expectApply(mutationId: String, mutation: Mutation, deduplicated: Bool)
    case expectSnapshot(Expectation)

    private enum CodingKeys: String, CodingKey {
        case op, mutationId, mutation, deduplicated
        case mapEpoch, rooms, waypoints, visitedRoomIds
    }

    init(from decoder: any Decoder) throws {
        let container = try decoder.container(keyedBy: CodingKeys.self)
        let op = try container.decode(String.self, forKey: .op)

        switch op {
        case "apply":
            self = .apply(
                mutationId: try container.decode(String.self, forKey: .mutationId),
                mutation: try container.decode(MutationJSON.self, forKey: .mutation).mutation(at: decoder.codingPath))

        case "restart":
            self = .restart

        case "expectApply":
            self = .expectApply(
                mutationId: try container.decode(String.self, forKey: .mutationId),
                mutation: try container.decode(MutationJSON.self, forKey: .mutation).mutation(at: decoder.codingPath),
                deduplicated: try container.decode(Bool.self, forKey: .deduplicated))

        case "expectSnapshot":
            // uint64 crosses proto3 JSON as a string; parse rather than trust.
            let rawEpoch = try container.decode(String.self, forKey: .mapEpoch)
            guard let mapEpoch = UInt64(rawEpoch) else {
                throw DecodingError.dataCorruptedError(
                    forKey: .mapEpoch, in: container,
                    debugDescription: "mapEpoch '\(rawEpoch)' is not a uint64")
            }
            self = .expectSnapshot(
                Expectation(
                    mapEpoch: mapEpoch,
                    rooms: try container.decode([ExpectedRoom].self, forKey: .rooms),
                    waypoints: try container.decode([ExpectedWaypoint].self, forKey: .waypoints),
                    visitedRoomIds: try container.decode([String].self, forKey: .visitedRoomIds)))

        default:
            throw DecodingError.dataCorruptedError(
                forKey: .op, in: container,
                debugDescription: "unknown op '\(op)' — see Protos/world/v1/SCENARIOS.md")
        }
    }

    var label: String {
        switch self {
        case .apply: "apply"
        case .restart: "restart"
        case .expectApply: "expectApply"
        case .expectSnapshot: "expectSnapshot"
        }
    }
}

private struct PoseJSON: Decodable, Sendable {
    let x: Double?
    let y: Double?
    let z: Double?
    let qx: Double?
    let qy: Double?
    let qz: Double?
    let qw: Double?

    var pose: Pose {
        Pose(x: x ?? 0, y: y ?? 0, z: z ?? 0, qx: qx ?? 0, qy: qy ?? 0, qz: qz ?? 0, qw: qw ?? 0)
    }
}

private struct RoomJSON: Decodable, Sendable {
    let id: String
    let label: String?
    let anchor: PoseJSON?
    let epoch: String?

    var room: Room {
        Room(
            id: id, label: label ?? "", anchor: anchor?.pose ?? Pose(),
            epoch: UInt64(epoch ?? "0") ?? 0)
    }
}

private struct WaypointJSON: Decodable, Sendable {
    let id: String
    let roomId: String?
    let pose: PoseJSON?
    let status: String?
    let epoch: String?

    var waypoint: Waypoint {
        Waypoint(
            id: id, roomId: roomId ?? "", pose: pose?.pose ?? Pose(),
            status: WaypointStatus(protoName: status ?? "WAYPOINT_STATUS_UNSPECIFIED"),
            epoch: UInt64(epoch ?? "0") ?? 0)
    }
}

private struct MutationJSON: Decodable, Sendable {
    struct UpsertRoomJSON: Decodable, Sendable { let room: RoomJSON }
    struct UpsertWaypointJSON: Decodable, Sendable { let waypoint: WaypointJSON }
    struct SetWaypointStatusJSON: Decodable, Sendable {
        let waypointId: String
        let status: String
    }
    struct MarkRoomVisitedJSON: Decodable, Sendable { let roomId: String }
    struct BumpMapEpochJSON: Decodable, Sendable { let mapFrameId: String }

    let upsertRoom: UpsertRoomJSON?
    let upsertWaypoint: UpsertWaypointJSON?
    let setWaypointStatus: SetWaypointStatusJSON?
    let markRoomVisited: MarkRoomVisitedJSON?
    let bumpMapEpoch: BumpMapEpochJSON?

    func mutation(at codingPath: [any CodingKey]) throws -> Mutation {
        if let m = upsertRoom { return .upsertRoom(m.room.room) }
        if let m = upsertWaypoint { return .upsertWaypoint(m.waypoint.waypoint) }
        if let m = setWaypointStatus {
            return .setWaypointStatus(
                waypointId: m.waypointId, status: WaypointStatus(protoName: m.status))
        }
        if let m = markRoomVisited { return .markRoomVisited(roomId: m.roomId) }
        if let m = bumpMapEpoch { return .bumpMapEpoch(mapFrameId: m.mapFrameId) }
        throw DecodingError.dataCorrupted(
            .init(
                codingPath: codingPath,
                debugDescription: "Mutation has no recognised oneof field set"))
    }
}

extension WaypointStatus {
    fileprivate init(protoName: String) {
        switch protoName {
        case "WAYPOINT_STATUS_PENDING": self = .pending
        case "WAYPOINT_STATUS_REACHED": self = .reached
        case "WAYPOINT_STATUS_FAILED": self = .failed
        default: self = .unspecified
        }
    }

    fileprivate var protoName: String {
        switch self {
        case .unspecified: "WAYPOINT_STATUS_UNSPECIFIED"
        case .pending: "WAYPOINT_STATUS_PENDING"
        case .reached: "WAYPOINT_STATUS_REACHED"
        case .failed: "WAYPOINT_STATUS_FAILED"
        }
    }
}

// MARK: - Locating the table

/// The scenario table lives at the repo root, shared with the Python stack, so
/// it is found relative to this file rather than copied in as a test resource —
/// a copy is exactly the drift the table exists to prevent.
private func scenarioTableURL() -> URL {
    URL(fileURLWithPath: #filePath)
        .deletingLastPathComponent()  // WorldStoreCoreTests
        .deletingLastPathComponent()  // Tests
        .deletingLastPathComponent()  // repo root
        .appendingPathComponent("Protos/world/v1/scenarios.json")
}

private func loadScenarios() throws -> [Scenario] {
    let data = try Data(contentsOf: scenarioTableURL())
    return try JSONDecoder().decode([Scenario].self, from: data)
}

// MARK: - The runner

@Test(arguments: try loadScenarios())
private func scenario(_ scenario: Scenario) throws {
    let directory = FileManager.default.temporaryDirectory
        .appendingPathComponent("world-store-\(UUID().uuidString)")
    try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(at: directory) }

    let path = directory.appendingPathComponent("world.db").path
    var store = try WorldStore(path: path)
    defer { store.close() }

    for (index, step) in scenario.steps.enumerated() {
        let context = "\(scenario.name) step \(index) (\(step.label))"

        switch step {
        case .apply(let mutationId, let mutation):
            _ = try store.apply(mutationId: mutationId, mutation: mutation)

        case .restart:
            // Must reopen the same file: this simulates a --watch kill, not a
            // fresh deployment. A store that loses state here is the entire
            // bug the sidecar exists to prevent.
            store.close()
            store = try WorldStore(path: path)

        case .expectApply(let mutationId, let mutation, let deduplicated):
            let result = try store.apply(mutationId: mutationId, mutation: mutation)
            #expect(
                result.deduplicated == deduplicated,
                "\(context): expected deduplicated=\(deduplicated)")

        case .expectSnapshot(let expectation):
            assertSnapshot(try store.snapshot(), matches: expectation, context: context)
        }
    }
}

private func assertSnapshot(
    _ snapshot: Snapshot, matches expectation: Expectation, context: String
) {
    #expect(
        snapshot.mapEpoch == expectation.mapEpoch,
        "\(context): mapEpoch \(snapshot.mapEpoch) != \(expectation.mapEpoch)")

    // Exhaustive, not a subset match: an entity in the store but absent from
    // the expectation is a failure.
    #expect(
        snapshot.rooms.count == expectation.rooms.count,
        "\(context): expected \(expectation.rooms.count) room(s), got \(snapshot.rooms.map(\.id))")
    for expected in expectation.rooms {
        guard let actual = snapshot.rooms.first(where: { $0.id == expected.id }) else {
            Issue.record("\(context): missing room '\(expected.id)'")
            continue
        }
        #expect(actual.label == expected.label, "\(context): room '\(expected.id)' label")
        #expect(String(actual.epoch) == expected.epoch, "\(context): room '\(expected.id)' epoch")
    }

    #expect(
        snapshot.waypoints.count == expectation.waypoints.count,
        "\(context): expected \(expectation.waypoints.count) waypoint(s), got \(snapshot.waypoints.map(\.id))"
    )
    for expected in expectation.waypoints {
        guard let actual = snapshot.waypoints.first(where: { $0.id == expected.id }) else {
            Issue.record("\(context): missing waypoint '\(expected.id)'")
            continue
        }
        #expect(actual.roomId == expected.roomId, "\(context): waypoint '\(expected.id)' roomId")
        #expect(
            actual.status.protoName == expected.status,
            "\(context): waypoint '\(expected.id)' status")
        #expect(
            String(actual.epoch) == expected.epoch, "\(context): waypoint '\(expected.id)' epoch")
    }

    // A set, not a list: SCENARIOS.md does not assert visit order.
    #expect(
        Set(snapshot.session.visitedRoomIds) == Set(expectation.visitedRoomIds),
        "\(context): visitedRoomIds \(snapshot.session.visitedRoomIds) != \(expectation.visitedRoomIds)"
    )
}
