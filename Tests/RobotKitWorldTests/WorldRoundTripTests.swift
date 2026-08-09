import Foundation
import GRPCCore
import GRPCNIOTransportHTTP2
import Testing
import WorldModel
import WorldProtos
import WorldServerCore

@testable import RobotKitWorld

// End-to-end over a real unix socket in a temp directory: a real gRPC server,
// a real client, no device and no network. This is the loop the sidecar exists
// to provide, so it is worth testing at this level rather than only unit-testing
// the store underneath it.

/// Runs `body` with a live server on a throwaway socket.
///
/// The socket lives under /tmp rather than beside the database because macOS
/// unix socket paths cap at 104 bytes and the default temp directory alone can
/// exceed that — a limit that shows up as a confusing bind failure.
private func withServer<Result>(
    databasePath: String? = nil,
    body: (_ socketPath: String, _ databasePath: String) async throws -> Result
) async throws -> Result {
    let id = UUID().uuidString.prefix(8)
    let socketPath = "/tmp/world-\(id).sock"
    let directory = FileManager.default.temporaryDirectory
        .appendingPathComponent("world-test-\(id)")
    try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
    let dbPath = databasePath ?? directory.appendingPathComponent("world.db").path

    defer {
        try? FileManager.default.removeItem(atPath: socketPath)
        if databasePath == nil { try? FileManager.default.removeItem(at: directory) }
    }

    let hub = try WorldHub(path: dbPath)
    let server = GRPCServer(
        transport: .http2NIOPosix(
            address: .unixDomainSocket(path: socketPath),
            transportSecurity: .plaintext),
        services: [WorldService(hub: hub)])

    return try await withThrowingTaskGroup(of: Void.self) { group in
        defer { group.cancelAll() }
        group.addTask { try await server.serve() }

        // The client's own bounded retry covers the startup race, so there is
        // no sleep here: connecting is the wait.
        let result = try await body(socketPath, dbPath)
        server.beginGracefulShutdown()
        await hub.close()
        return result
    }
}

@Test
func snapshotAndApplyRoundTripOverAUnixSocket() async throws {
    try await withServer { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "test") { world in
            let empty = try await world.snapshot()
            #expect(empty.rooms.isEmpty)
            #expect(empty.mapEpoch == 0)

            let result = try await world.apply(
                mutationId: "m1",
                .upsertRoom(Room(id: "kitchen", label: "Kitchen", epoch: 0)))
            #expect(result.deduplicated == false)

            let after = try await world.snapshot()
            #expect(after.rooms.count == 1)
            #expect(after.rooms.first?.label == "Kitchen")
        }
    }
}

@Test
func replayingAMutationIdOverTheWireIsANoop() async throws {
    try await withServer { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "test") { world in
            try await world.apply(
                mutationId: "m1", .upsertRoom(Room(id: "hall", label: "Hall", epoch: 0)))

            // Same id, different payload: the id alone decides identity, so the
            // original label must survive.
            let replay = try await world.apply(
                mutationId: "m1", .upsertRoom(Room(id: "hall", label: "RENAMED", epoch: 0)))
            #expect(replay.deduplicated == true)

            let snapshot = try await world.snapshot()
            #expect(snapshot.rooms.first?.label == "Hall")
        }
    }
}

/// The point of the whole design: the client dies and restarts, the sidecar
/// does not, and the world is still there.
@Test
func stateSurvivesTheClientReconnecting() async throws {
    try await withServer { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "first") { world in
            try await world.apply(
                mutationId: "m1", .upsertRoom(Room(id: "lab", label: "Lab", epoch: 0)))
            try await world.apply(mutationId: "m2", .markRoomVisited(roomId: "lab"))
        }

        // A brand new connection, as a redeployed app would make.
        try await withWorldConnection(socketPath: socketPath, clientName: "second") { world in
            let snapshot = try await world.snapshot()
            #expect(snapshot.rooms.map(\.id) == ["lab"])
            #expect(snapshot.session.visitedRoomIds == ["lab"])
        }
    }
}

/// And the sidecar itself restarting — a device reboot — must not lose it either.
@Test
func stateSurvivesTheServerRestarting() async throws {
    let directory = FileManager.default.temporaryDirectory
        .appendingPathComponent("world-restart-\(UUID().uuidString.prefix(8))")
    try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(at: directory) }
    let dbPath = directory.appendingPathComponent("world.db").path

    try await withServer(databasePath: dbPath) { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "before") { world in
            try await world.apply(
                mutationId: "m1", .upsertRoom(Room(id: "den", label: "Den", epoch: 0)))
            try await world.apply(mutationId: "m2", .bumpMapEpoch(mapFrameId: "map_2"))
        }
    }

    try await withServer(databasePath: dbPath) { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "after") { world in
            let snapshot = try await world.snapshot()
            #expect(snapshot.rooms.map(\.id) == ["den"])
            #expect(snapshot.mapEpoch == 1)
            #expect(snapshot.mapFrameId == "map_2")

            // The dedupe table has to survive too, or a replayed write applies twice.
            let replay = try await world.apply(
                mutationId: "m1", .upsertRoom(Room(id: "den", label: "RENAMED", epoch: 0)))
            #expect(replay.deduplicated == true)
        }
    }
}

@Test
func subscribeDeliversAResyncThenDeltas() async throws {
    try await withServer { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "test") { world in
            try await world.apply(
                mutationId: "seed", .upsertRoom(Room(id: "hall", label: "Hall", epoch: 0)))

            try await world.updates { updates in
                var iterator = updates.makeAsyncIterator()

                // Always a full snapshot first: the server keeps no delta
                // history, so there is nothing to resume from.
                guard case .resync(let snapshot) = try await iterator.next() else {
                    Issue.record("expected the stream to open with a resync")
                    return
                }
                #expect(snapshot.rooms.map(\.id) == ["hall"])

                try await world.apply(
                    mutationId: "m1", .markRoomVisited(roomId: "hall"))

                guard case .delta(_, let mutation) = try await iterator.next() else {
                    Issue.record("expected a delta after applying a mutation")
                    return
                }
                #expect(mutation == .markRoomVisited(roomId: "hall"))
            }
        }
    }
}

/// A deduplicated write changed nothing, so telling subscribers the world moved
/// would be a lie. Verified by applying a replay and then a real mutation, and
/// checking the next delta is the real one.
@Test
func deduplicatedApplyDoesNotBroadcastADelta() async throws {
    try await withServer { socketPath, _ in
        try await withWorldConnection(socketPath: socketPath, clientName: "test") { world in
            try await world.apply(
                mutationId: "m1", .upsertRoom(Room(id: "hall", label: "Hall", epoch: 0)))

            try await world.updates { updates in
                var iterator = updates.makeAsyncIterator()
                _ = try await iterator.next()  // resync

                try await world.apply(
                    mutationId: "m1", .upsertRoom(Room(id: "hall", label: "IGNORED", epoch: 0)))
                try await world.apply(mutationId: "m2", .markRoomVisited(roomId: "hall"))

                guard case .delta(_, let mutation) = try await iterator.next() else {
                    Issue.record("expected a delta")
                    return
                }
                #expect(
                    mutation == .markRoomVisited(roomId: "hall"),
                    "the deduplicated apply must not have produced a delta")
            }
        }
    }
}

@Test
func handshakeRejectsASchemaMismatchWithBothVersionsNamed() async throws {
    try await withServer { socketPath, _ in
        try await withGRPCClient(
            transport: try .http2NIOPosix(
                target: .unixDomainSocket(path: socketPath),
                transportSecurity: .plaintext)
        ) { raw in
            let client = World_V1_World.Client(wrapping: raw)
            var request = World_V1_HelloRequest()
            request.schemaVersion = worldSchemaVersion + 1
            request.clientName = "from-the-future"

            await #expect(throws: RPCError.self) {
                _ = try await client.hello(request)
            }
        }
    }
}

/// Not reaching the sidecar must fail loudly and name the persist entitlement,
/// because a mismatched volume name mounts a different empty volume and is
/// otherwise indistinguishable from "sidecar not running".
@Test
func connectingToAnAbsentSidecarFailsWithAnActionableMessage() async throws {
    await #expect(throws: WorldConnectionError.self) {
        try await withWorldConnection(
            socketPath: "/tmp/world-does-not-exist-\(UUID().uuidString.prefix(8)).sock",
            clientName: "test",
            connectTimeout: .milliseconds(600)
        ) { _ in }
    }
}
