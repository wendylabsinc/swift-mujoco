import WorldProtos
import WorldStoreCore

/// Serialises access to the store and fans applied mutations out to subscribers.
///
/// The store is a plain class with no internal locking — deliberately, so it
/// stays testable as pure logic. This actor is where it becomes safe to share
/// between concurrent RPCs.
public actor WorldHub {
    private let store: WorldStore
    private var subscribers: [Int: AsyncStream<World_V1_SubscribeResponse>.Continuation] = [:]
    private var nextSubscriberID = 0

    public init(path: String) throws {
        self.store = try WorldStore(path: path)
    }

    public func snapshot() throws -> Snapshot {
        try store.snapshot()
    }

    public func apply(mutationId: String, mutation: Mutation) throws -> ApplyResult {
        let result = try store.apply(mutationId: mutationId, mutation: mutation)

        // A deduplicated apply changed nothing, so broadcasting it would tell
        // subscribers the world moved when it did not.
        if !result.deduplicated {
            var delta = World_V1_Delta()
            delta.snapshotID = result.snapshotId
            delta.mutation = mutation.proto

            var message = World_V1_SubscribeResponse()
            message.kind = .delta(delta)

            for continuation in subscribers.values {
                continuation.yield(message)
            }
        }
        return result
    }

    /// Registers a subscriber and hands back its stream.
    ///
    /// The first message is always a full resync: this server keeps no delta
    /// history, so `from_snapshot_id` can never be replayed. world.proto
    /// documents resync as the answer in exactly that case, which is why the
    /// stream is a `oneof` rather than bare deltas.
    public func subscribe() throws -> (id: Int, stream: AsyncStream<World_V1_SubscribeResponse>) {
        let id = nextSubscriberID
        nextSubscriberID += 1

        var resync = World_V1_SubscribeResponse()
        resync.kind = .resync(try store.snapshot().proto)

        let (stream, continuation) = AsyncStream<World_V1_SubscribeResponse>.makeStream()
        continuation.yield(resync)
        subscribers[id] = continuation
        return (id, stream)
    }

    public func unsubscribe(_ id: Int) {
        subscribers.removeValue(forKey: id)?.finish()
    }

    public func close() {
        for continuation in subscribers.values { continuation.finish() }
        subscribers.removeAll()
        store.close()
    }
}
