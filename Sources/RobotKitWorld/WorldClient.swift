import GRPCCore
import GRPCNIOTransportHTTP2
import WorldModel
import WorldProtos

/// A connection to the world sidecar.
///
/// Callers see rooms, waypoints, and mutations — never gRPC. Swapping the
/// transport, or the wire schema, should not reach the policy code that uses
/// this.
public struct WorldConnection: Sendable {
    private let client: World_V1_World.Client<HTTP2ClientTransport.Posix>

    init(client: World_V1_World.Client<HTTP2ClientTransport.Posix>) {
        self.client = client
    }

    public func snapshot() async throws -> Snapshot {
        Snapshot(try await client.getSnapshot(World_V1_GetSnapshotRequest()))
    }

    /// Applies a mutation.
    ///
    /// `mutationId` must be stable across retries of the *same* logical write:
    /// it is what makes a replay after a `--watch` kill a no-op. Generating a
    /// fresh id on retry defeats the entire dedupe mechanism.
    @discardableResult
    public func apply(mutationId: String, _ mutation: Mutation) async throws -> ApplyResult {
        var request = World_V1_ApplyRequest()
        request.mutationID = mutationId
        request.mutation = mutation.proto

        let response = try await client.apply(request)
        return ApplyResult(
            snapshotId: response.snapshotID, deduplicated: response.deduplicated)
    }

    /// Streams world updates.
    ///
    /// The first element is always `.resync`, carrying a full snapshot: the
    /// server keeps no delta history, so there is nothing to resume from.
    public func updates<Result: Sendable>(
        _ body: @escaping @Sendable (any AsyncSequence<WorldUpdate, any Error>) async throws ->
            Result
    ) async throws -> Result {
        try await client.subscribe(World_V1_SubscribeRequest()) { response in
            try await body(response.messages.map(WorldUpdate.init))
        }
    }
}

public enum WorldUpdate: Sendable {
    /// Replaces the caller's entire view of the world.
    case resync(Snapshot)
    case delta(snapshotId: UInt64, mutation: Mutation)
    /// A kind this build does not understand, which means the peer is newer.
    /// Surfaced rather than dropped so callers can decide whether to keep going.
    case unrecognised

    init(_ proto: World_V1_SubscribeResponse) {
        switch proto.kind {
        case .resync(let snapshot):
            self = .resync(Snapshot(snapshot))
        case .delta(let delta):
            guard let mutation = try? Mutation(delta.mutation) else {
                self = .unrecognised
                return
            }
            self = .delta(snapshotId: delta.snapshotID, mutation: mutation)
        case .none:
            self = .unrecognised
        }
    }
}

public struct WorldConnectionError: Error, CustomStringConvertible {
    public let description: String
}

/// Connects to the sidecar, completes the version handshake, and runs `body`.
///
/// Retries the handshake with bounded backoff, because on a fresh deploy or
/// after a reboot this app will start before the sidecar exists. Giving up is
/// deliberate: exiting non-zero lets the restart policy handle it, which is
/// better than a process that appears healthy while silently doing nothing.
public func withWorldConnection<Result: Sendable>(
    socketPath: String,
    clientName: String,
    connectTimeout: Duration = .seconds(60),
    body: @Sendable (WorldConnection) async throws -> Result
) async throws -> Result {
    try await withGRPCClient(
        transport: try .http2NIOPosix(
            target: .unixDomainSocket(path: socketPath),
            transportSecurity: .plaintext)
    ) { rawClient in
        let client = World_V1_World.Client(wrapping: rawClient)
        let connection = WorldConnection(client: client)

        try await handshake(
            client: client, clientName: clientName, socketPath: socketPath,
            timeout: connectTimeout)
        return try await body(connection)
    }
}

private func handshake(
    client: World_V1_World.Client<HTTP2ClientTransport.Posix>,
    clientName: String,
    socketPath: String,
    timeout: Duration
) async throws {
    var request = World_V1_HelloRequest()
    request.schemaVersion = worldSchemaVersion
    request.clientName = clientName

    var delay = Duration.milliseconds(100)
    let deadline = ContinuousClock.now.advanced(by: timeout)
    var lastError: (any Error)?

    while ContinuousClock.now < deadline {
        do {
            let response = try await client.hello(request)
            guard response.schemaVersion == worldSchemaVersion else {
                // Not retryable: waiting will not make the versions agree.
                throw WorldConnectionError(
                    description: """
                        world schema mismatch: this client speaks \
                        \(worldSchemaVersion), the sidecar speaks \
                        \(response.schemaVersion). Redeploy both from the same \
                        world.proto.
                        """)
            }
            return
        } catch let error as WorldConnectionError {
            throw error
        } catch let error as RPCError where error.code == .failedPrecondition {
            // The server rejected the handshake outright — its message already
            // names both versions, and retrying cannot help.
            throw WorldConnectionError(description: error.message)
        } catch {
            lastError = error
            try await Task.sleep(for: delay)
            delay = min(delay * 2, .seconds(5))
        }
    }

    throw WorldConnectionError(
        description: """
            could not reach the world sidecar at \(socketPath) within \(timeout). \
            Check the sidecar app is running and that both apps declare the same \
            persist entitlement name — a mismatched name mounts a different, \
            empty volume and looks exactly like this. Last error: \
            \(lastError.map(String.init(describing:)) ?? "none")
            """)
}
