import Foundation
import Logging
import RobotKitWorld
import WorldModel

/// A stand-in for the app you actually iterate on under `wendy run --watch`.
///
/// Every run it records one more room and prints everything it has ever
/// recorded. Edit any source file, let `--watch` redeploy, and the room count
/// keeps climbing instead of resetting — which is the entire point of the
/// sidecar. Without it, this would print "1 room" forever.

let logger = Logger(label: "sh.wendy.world-demo")

let environment = ProcessInfo.processInfo.environment
let socketPath = environment["WORLD_SOCKET"] ?? "/world/world.sock"

try await withWorldConnection(socketPath: socketPath, clientName: "world-demo") { world in
    let before = try await world.snapshot()
    let index = before.rooms.count

    // The mutation id is derived from state, not from a clock or a UUID, so a
    // replay after a mid-write kill is a genuine no-op rather than a new room.
    try await world.apply(
        mutationId: "demo-room-\(index)",
        .upsertRoom(
            Room(
                id: "room-\(index)",
                label: "Room \(index)",
                anchor: Pose(x: Double(index), y: 0, z: 0, qw: 1),
                epoch: before.mapEpoch)))

    let after = try await world.snapshot()
    logger.info(
        "world state",
        metadata: [
            "roomsBefore": "\(before.rooms.count)",
            "roomsAfter": "\(after.rooms.count)",
            "mapEpoch": "\(after.mapEpoch)",
            "snapshotId": "\(after.snapshotId)",
        ])
    for room in after.rooms {
        logger.info("room", metadata: ["id": "\(room.id)", "label": "\(room.label)"])
    }

    if after.rooms.count > 1 {
        logger.info("state survived a previous run — the sidecar is doing its job")
    } else {
        logger.info("first run; redeploy this app and the room count should grow")
    }
}
