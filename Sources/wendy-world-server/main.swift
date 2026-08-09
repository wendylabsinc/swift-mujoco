import Foundation
import GRPCCore
import GRPCNIOTransportHTTP2
import Logging
import WorldProtos
import WorldServerCore
import WorldStoreCore

/// The world sidecar.
///
/// Serves gRPC over a unix socket on a shared `persist` volume, so a consumer
/// needs only the socket — not read/write on this process's database. Nothing
/// here touches the network.
///
/// Environment:
///   WORLD_SOCKET  socket path      (default /world/world.sock)
///   WORLD_DB      database path    (default /world/world.db)
///   WORLD_RESET   "1" deletes the database at boot, the documented escape
///                 hatch when a schema change has stranded an old store

let logger = Logger(label: "sh.wendy.world-server")

let environment = ProcessInfo.processInfo.environment
let socketPath = environment["WORLD_SOCKET"] ?? "/world/world.sock"
let databasePath = environment["WORLD_DB"] ?? "/world/world.db"

if environment["WORLD_RESET"] == "1" {
    for suffix in ["", "-wal", "-shm"] {
        try? FileManager.default.removeItem(atPath: databasePath + suffix)
    }
    logger.warning("WORLD_RESET=1 — deleted the store", metadata: ["db": "\(databasePath)"])
}

// A provider that died without cleaning up leaves a socket file behind that
// accepts open() but refuses connect(). Binding would then fail with "address
// already in use" on a socket nobody is listening to, so it goes first.
if FileManager.default.fileExists(atPath: socketPath) {
    try FileManager.default.removeItem(atPath: socketPath)
    logger.info("removed stale socket", metadata: ["socket": "\(socketPath)"])
}

let hub = try WorldHub(path: databasePath)
let server = GRPCServer(
    transport: .http2NIOPosix(
        address: .unixDomainSocket(path: socketPath),
        transportSecurity: .plaintext),
    services: [WorldService(hub: hub)])

logger.info(
    "listening",
    metadata: [
        "schemaVersion": "\(worldSchemaVersion)",
        "db": "\(databasePath)",
        "socket": "\(socketPath)",
    ])
try await server.serve()
