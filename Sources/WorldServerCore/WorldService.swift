import GRPCCore
import WorldProtos
import WorldStoreCore

/// The gRPC surface over `WorldHub`.
public struct WorldService: World_V1_World.SimpleServiceProtocol {
    let hub: WorldHub

    public init(hub: WorldHub) {
        self.hub = hub
    }

    /// Rejects a peer built against a different schema, loudly.
    ///
    /// This is the failure that actually happens in practice: the state model
    /// gets edited mid-session while a sidecar from last week is still running.
    /// Failing here with both versions named beats letting the two sides
    /// silently disagree about the shape of the world.
    public func hello(
        request: World_V1_HelloRequest, context: ServerContext
    ) async throws -> World_V1_HelloResponse {
        guard request.schemaVersion == worldSchemaVersion else {
            throw RPCError(
                code: .failedPrecondition,
                message: """
                    world schema mismatch: client '\(request.clientName)' speaks \
                    version \(request.schemaVersion), this server speaks \
                    \(worldSchemaVersion). Redeploy both sides from the same \
                    world.proto, or set WORLD_RESET=1 on the sidecar to start over.
                    """)
        }

        var response = World_V1_HelloResponse()
        response.schemaVersion = worldSchemaVersion
        response.serverName = "wendy-world-server"
        return response
    }

    public func getSnapshot(
        request: World_V1_GetSnapshotRequest, context: ServerContext
    ) async throws -> World_V1_Snapshot {
        try await hub.snapshot().proto
    }

    public func subscribe(
        request: World_V1_SubscribeRequest,
        response: RPCWriter<World_V1_SubscribeResponse>,
        context: ServerContext
    ) async throws {
        let (id, stream) = try await hub.subscribe()

        // Unsubscribing is itself async, so it cannot go in a `defer` without
        // an unstructured Task that would outlive this RPC's cancellation.
        // Both exits are spelled out instead.
        do {
            for await message in stream {
                try await response.write(message)
            }
        } catch {
            await hub.unsubscribe(id)
            throw error
        }
        await hub.unsubscribe(id)
    }

    public func apply(
        request: World_V1_ApplyRequest, context: ServerContext
    ) async throws -> World_V1_ApplyResponse {
        guard !request.mutationID.isEmpty else {
            throw RPCError(
                code: .invalidArgument,
                message: "mutation_id is required — it is what makes a replayed write a no-op")
        }

        let mutation: Mutation
        do {
            mutation = try Mutation(request.mutation)
        } catch {
            throw RPCError(code: .invalidArgument, message: String(describing: error))
        }

        let result = try await hub.apply(mutationId: request.mutationID, mutation: mutation)

        var response = World_V1_ApplyResponse()
        response.snapshotID = result.snapshotId
        response.deduplicated = result.deduplicated
        return response
    }
}
