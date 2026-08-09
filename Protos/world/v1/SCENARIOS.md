# Shared scenario table

`scenarios.json` is executed identically by the Swift and Python store
implementations. It exists because the two stores are written
independently, and divergence between them is the failure mode this
design is most exposed to.

Each scenario is `{ "name": string, "steps": [Step] }`.

**Every scenario starts from an empty store.** The runner creates a fresh
database per scenario and discards it afterwards. Scenarios never share
state, and their order is not significant.

## Steps

| `op` | Fields | Meaning |
|---|---|---|
| `apply` | `mutationId`, `mutation` | Apply a mutation through the store's normal write path. |
| `restart` | — | Drop all in-memory state and reopen the store from disk. Simulates a `--watch` kill. Must NOT delete the database. |
| `expectApply` | `mutationId`, `mutation`, `deduplicated` | Apply, then assert `ApplyResponse.deduplicated` equals the given boolean. |
| `expectSnapshot` | `mapEpoch`, `rooms`, `waypoints`, `visitedRoomIds` | Assert the current snapshot matches. `rooms` and `waypoints` compare as sets keyed by `id`; ordering is not asserted. |

`mutation` objects use the proto3 JSON mapping of `world.v1.Mutation`
(lowerCamelCase field names), so both stacks can decode them with their
generated types rather than hand-rolled parsing.

Snapshot IDs are deliberately never asserted: they are an implementation
detail and the two stacks are free to number them differently, so long as
they increase monotonically.

## Two behaviours the scenarios pin down deliberately

- **`markRoomVisited` does not require the room to exist.** The
  `dedupe-survives-restart` scenario marks `lab` visited with no room in
  the store and expects `visitedRoomIds: ["lab"]`. Visited-tracking is a
  session-level list of IDs, not a foreign key. An implementation that
  rejects or drops unknown room IDs fails this scenario, which is the
  intent.
- **Dedupe ignores the payload.** In `replayed-mutation-id-is-a-noop` the
  replay carries a *different* room label under the same `mutationId`,
  and the original label must survive. `mutationId` alone decides
  identity; the mutation body is not compared.
- **Unknown-entity mutations are asymmetric, on purpose.**
  `markRoomVisited` on a room that does not exist is *accepted*, but
  `setWaypointStatus` on a waypoint that does not exist is *ignored*
  (`set-status-on-unknown-waypoint-is-ignored`). These are not
  inconsistent: visited-tracking appends an ID to a session-level list
  and needs no entity, whereas setting a status mutates a field on an
  entity that isn't there. Neither is an error — a mutation replayed
  after a restart must never fail just because ordering differs.
- **`markRoomVisited` is a set, not a log.** Marking the same room twice
  leaves one entry (`visited-room-ids-do-not-duplicate`).

## Comparison rules for `expectSnapshot`

Only the fields named in the step are asserted. Within them:

- `rooms` — matched by `id`. For each expected room, the `label` and
  `epoch` must match. `anchor` is not asserted (float comparison across
  two languages is not worth the flakiness; the store never modifies it).
- `waypoints` — matched by `id`. `roomId`, `status`, and `epoch` must match.
- `visitedRoomIds` — compared as a set, not a list. Order is not asserted.
- `mapEpoch` — exact.

An entity present in the store but absent from the expectation is a
failure: the lists are exhaustive, not a subset match.
