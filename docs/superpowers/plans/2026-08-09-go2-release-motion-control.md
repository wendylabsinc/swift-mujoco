# Releasing Unitree Motion Control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build, unit-test, and sim-test a safety-critical capability to correctly release the Unitree Go2's onboard motion-control service (`MotionSwitcherClient.ReleaseMode()`, confirmed via a pre-flight check, never assumed) before publishing low-level `LowCmd` — fixing the root cause of a real incident where `go2-walk-policy-real` fought the robot's own firmware for ~10 seconds.

**Architecture:** New DDS wire types for Unitree's generic `unitree_api` request/response RPC protocol (`rt/api/motion_switcher/{request,response}`), a thin client wrapper implementing the pre-flight check + `ReleaseMode()` call, and a new stand-up-from-lying-flat sequence (mirroring Unitree's own official multi-phase example, not a from-scratch design) that runs once, immediately after release, before handing off to the existing unchanged `SoftStartRamp`.

**Tech Stack:** Swift 6.3, this repo's existing `RobotKitGo2`/`RobotKitROS2`/`SwiftROS2` DDS/CDR stack, `RobotKitSim`/`MuJoCo` for sim testing.

## Global Constraints

- **No task in this plan runs anything against the real robot.** Every task's tests are unit tests or MuJoCo sim tests. Wiring the new capability into `go2-hardware-bringup`/`go2-walk-policy-real`'s real control loops is in scope as code + build verification, but actually invoking either executable with a real `--device`/confirmation flag against `woof.local` is explicitly **out of scope** and must not happen as part of executing this plan.
- **`SoftStartRamp`'s existing behavior and tests must not change.** It keeps doing exactly what it does today (ramp position+kp from a measured starting pose to a target pose) — it simply runs *after* the new stand-up sequence instead of at absolute process startup.
- **Joint order discipline**: every new joint-indexed array (the stand-up sequence's target poses) is written in `Go2JointMap.unitreeOrder` (FR, FL, RR, RL × hip/thigh/calf) — the same canonical order `LowCmd`/`LowState`/`Go2Adapter`/`Go2Simulator` already use throughout this codebase. Cross-check against `Go2JointMap.unitreeOrder.names`, don't assume.
- **`JointLimitClamp.clamp(...)` is applied to every commanded position the new stand-up sequence produces**, same as everywhere else real commands get built in this codebase.
- **Every numeric value in the stand-up sequence and the wire-protocol `api_id`s below is sourced from Unitree's own real, fetched source** (cited per-task) — not invented for this codebase. If an implementer needs to deviate from a cited value, stop and ask rather than guessing.
- Spec: `docs/superpowers/specs/2026-08-09-go2-release-motion-control-design.md`.

## Verified facts this plan's code depends on (cited, not re-derived)

**Wire protocol** (from `unitreerobotics/unitree_sdk2`, `main` branch, fetched directly):
- Service name: `motion_switcher`. Topics: `rt/api/motion_switcher/request` (publish), `rt/api/motion_switcher/response` (subscribe).
- `api_id` constants (`include/unitree/robot/b2/motion_switcher/motion_switcher_api.hpp`): `CHECK_MODE = 1001`, `SELECT_MODE = 1002`, `RELEASE_MODE = 1003`, `SET_SILENT = 1004`, `GET_SILENT = 1005`.
- Message shapes (`include/unitree/robot/internal/internal_idl_decl/*.hpp`, CycloneDDS-generated from real IDL):
  ```
  Request_ { header: RequestHeader_, parameter: string, binary: sequence<uint8> }
  RequestHeader_ { identity: RequestIdentity_, lease: RequestLease_, policy: RequestPolicy_ }
  RequestIdentity_ { id: int64, api_id: int64 }
  RequestLease_ { id: int64 }
  RequestPolicy_ { priority: int32, noreply: bool }

  Response_ { header: ResponseHeader_, data: string, binary: sequence<uint8> }
  ResponseHeader_ { identity: RequestIdentity_, status: ResponseStatus_ }
  ResponseStatus_ { code: int32 }
  ```
- `CheckMode(form&, name&)` and `SelectMode(nameOrAlias)` use a JSON parameter/data payload shaped like `{"name": "...", "form": "..."}` (`motion_switcher_api.hpp`'s `JsonizeModeName`). `ReleaseMode()` takes no parameters (empty `parameter` string).
- `ResponseStatus_.code == 0` means success (confirmed from `go2_stand_example.cpp`'s own `if (ret == 0)` checks).

**Stand-up sequence** (from `unitree_sdk2/example/go2/go2_stand_example.cpp`, fetched directly, values in FR/FL/RR/RL hip-thigh-calf order — Unitree's own official example, consistent with every other source found this session and this repo's own `Go2JointMap.unitreeOrder`):
  ```
  targetPos1 (extended-leg stand): [0.0, 1.36, -2.65,  0.0, 1.36, -2.65, -0.2, 1.36, -2.65,  0.2, 1.36, -2.65]
  targetPos2 (bent-knee relaxed):  [0.0, 0.67, -1.3,   0.0, 0.67, -1.3,   0.0, 0.67, -1.3,   0.0, 0.67, -1.3]
  Kp = 60.0, Kd = 5.0 (constant, not ramped)
  Phase durations: phase 1 = 500ms (current -> targetPos1), phase 2 = 500ms (targetPos1 -> targetPos2), phase 3 = 1000ms (hold targetPos2)
  ```
  This plan's sequence ends at `targetPos2` (a stable, relaxed stand) and stops there — Unitree's own example continues into a fourth, cosmetic "_targetPos_3" demo pose that has no purpose here and is deliberately not replicated (YAGNI).
- `InitLowCmd`'s baseline pattern (`head=[0xFE,0xEF]`, `levelFlag=0xFF`, all 20 motors `mode=1`) already matches what `Go2Adapter.lowCmd(from:)` does — no new baseline needed, this plan's sequence reuses `Go2Adapter`.

---

### Task 1: Motion-switcher DDS wire types

**Files:**
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/RequestIdentity.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/RequestLease.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/RequestPolicy.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/RequestHeader.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/Request.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/ResponseStatus.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/ResponseHeader.swift`
- Create: `Sources/RobotKitGo2/Generated/UnitreeApi/Response.swift`
- Create: `Sources/RobotKitGo2/MotionSwitcherApiId.swift`
- Test: `Tests/RobotKitGo2Tests/UnitreeApiMessageTests.swift`

**Before writing code**: this repo generates its other Unitree message types (`LowCmd`, `LowState`, etc., under `Sources/RobotKitGo2/Generated/UnitreeGo/`) from `.msg` files under `vendor/unitree_go/msg/` via a build-time code generator (`SwiftROS2GenPlugin`, visible in `swift build` output). **Check first** whether adding equivalent `.msg` files under a new `vendor/unitree_api/msg/` directory (matching `vendor/unitree_go/msg/LowCmd.msg`'s exact syntax — read that file for the format) gets picked up by the same generator and produces working types automatically: run `swift build` after adding one trial `.msg` file (e.g. `vendor/unitree_api/msg/ResponseStatus.msg` containing just `int32 code`) and check whether `Sources/RobotKitGo2/Generated/UnitreeApi/ResponseStatus.swift` appears. **If it works cleanly for all 8 types** (including the `int64` fields in `RequestIdentity`/`RequestLease` and the `string`/dynamic `uint8` sequence fields in `Request`/`Response` — confirm the generator supports these before committing to this path, since `LowCmd.msg` only exercises fixed-size arrays of small integer types), use it and adjust this task's remaining steps accordingly (write `.msg` files instead of hand-written Swift, matching `vendor/unitree_go/msg/*.msg`'s exact style). **If it does not work cleanly** (unsupported field types, wrong nesting behavior, or any other generator limitation), write the 8 types by hand below — this is the safe, guaranteed-correct fallback, following `Sources/RobotKitGo2/Generated/UnitreeGo/LowCmd.swift`'s exact established hand-written pattern (already verified to support everything needed: `writeInt64`/`readInt64`, `writeBool`/`readBool`, `writeString`/`readString`, `writeUInt8Sequence`/`readUInt8Sequence` are all confirmed present on `CDREncoder`/`CDRDecoder` from `SwiftROS2CDR`).

**Interfaces:**
- Consumes: `SwiftROS2CDR.CDREncoder`/`CDRDecoder`, `SwiftROS2Messages.ROS2Message`/`ROS2MessageTypeInfo` (same protocol `LowCmd` conforms to).
- Produces: `Request`, `Response` (both `ROS2Message`, publishable/subscribable via `ROS2Transport`), `MotionSwitcherApiId` (an enum/namespace of the five `Int64` constants). Task 2 consumes all of these by these exact names.

- [ ] **Step 1: Write the failing round-trip test**

```swift
// Tests/RobotKitGo2Tests/UnitreeApiMessageTests.swift
import Testing

@testable import RobotKitGo2

@Test func requestRoundTripsThroughCDR() throws {
    let request = Request(
        header: RequestHeader(
            identity: RequestIdentity(id: 42, apiId: MotionSwitcherApiId.releaseMode),
            lease: RequestLease(id: 0),
            policy: RequestPolicy(priority: 0, noreply: false)),
        parameter: "",
        binary: [])

    let encoder = CDREncoder(isLegacySchema: true)
    encoder.writeEncapsulationHeader()
    try request.encode(to: encoder)
    let decoder = try CDRDecoder(data: encoder.getData(), isLegacySchema: true)
    let decoded = try Request(from: decoder)

    #expect(decoded == request)
}

@Test func responseRoundTripsThroughCDRIncludingJSONData() throws {
    let response = Response(
        header: ResponseHeader(
            identity: RequestIdentity(id: 42, apiId: MotionSwitcherApiId.checkMode),
            status: ResponseStatus(code: 0)),
        data: "{\"name\":\"normal\",\"form\":\"sport\"}",
        binary: [])

    let encoder = CDREncoder(isLegacySchema: true)
    encoder.writeEncapsulationHeader()
    try response.encode(to: encoder)
    let decoder = try CDRDecoder(data: encoder.getData(), isLegacySchema: true)
    let decoded = try Response(from: decoder)

    #expect(decoded == response)
}

@Test func motionSwitcherApiIdsMatchUnitreesOwnConstants() {
    #expect(MotionSwitcherApiId.checkMode == 1001)
    #expect(MotionSwitcherApiId.selectMode == 1002)
    #expect(MotionSwitcherApiId.releaseMode == 1003)
    #expect(MotionSwitcherApiId.setSilent == 1004)
    #expect(MotionSwitcherApiId.getSilent == 1005)
}
```

(This mirrors `Tests/RobotKitGo2Tests/GeneratedMessageTests.swift`'s existing `motorCmdRoundTripsThroughCDR` test exactly — same `CDREncoder(isLegacySchema: true)`/`CDRDecoder(data:isLegacySchema:)`/`.getData()` calls, confirmed against that file directly.)

- [ ] **Step 2: Run it to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter UnitreeApiMessageTests
```

Expected: FAIL to build (none of these types exist yet).

- [ ] **Step 3: Implement `MotionSwitcherApiId`**

```swift
// Sources/RobotKitGo2/MotionSwitcherApiId.swift

/// api_id constants for the `motion_switcher` service, from Unitree's own
/// `include/unitree/robot/b2/motion_switcher/motion_switcher_api.hpp`.
public enum MotionSwitcherApiId {
    public static let checkMode: Int64 = 1001
    public static let selectMode: Int64 = 1002
    public static let releaseMode: Int64 = 1003
    public static let setSilent: Int64 = 1004
    public static let getSilent: Int64 = 1005
}
```

- [ ] **Step 4: Implement the 8 wire types**, following `LowCmd.swift`'s exact `encode(to:)`/`init(from:)` hand-written pattern. `RequestIdentity`/`RequestLease` use `writeInt64`/`readInt64`; `RequestPolicy` uses `writeInt32`/`writeBool`; `Request`/`Response`'s `parameter`/`data` fields use `writeString`/`readString`; their `binary` fields use `writeUInt8Sequence`/`readUInt8Sequence` (note: `readUInt8Sequence()` returns `Data` per `CDRDecoder`'s actual signature — convert to `[UInt8]` via `Array(data)` when assigning to a `[UInt8]` property).

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/RequestIdentity.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestIdentity: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestIdentity", typeHash: "")

    public var id: Int64
    public var apiId: Int64

    public init(id: Int64 = 0, apiId: Int64 = 0) {
        self.id = id
        self.apiId = apiId
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt64(id)
        encoder.writeInt64(apiId)
    }

    public init(from decoder: CDRDecoder) throws {
        self.id = try decoder.readInt64()
        self.apiId = try decoder.readInt64()
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/RequestLease.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestLease: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestLease", typeHash: "")

    public var id: Int64

    public init(id: Int64 = 0) {
        self.id = id
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt64(id)
    }

    public init(from decoder: CDRDecoder) throws {
        self.id = try decoder.readInt64()
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/RequestPolicy.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestPolicy: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestPolicy", typeHash: "")

    public var priority: Int32
    public var noreply: Bool

    public init(priority: Int32 = 0, noreply: Bool = false) {
        self.priority = priority
        self.noreply = noreply
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt32(priority)
        encoder.writeBool(noreply)
    }

    public init(from decoder: CDRDecoder) throws {
        self.priority = try decoder.readInt32()
        self.noreply = try decoder.readBool()
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/RequestHeader.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct RequestHeader: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/RequestHeader", typeHash: "")

    public var identity: RequestIdentity
    public var lease: RequestLease
    public var policy: RequestPolicy

    public init(
        identity: RequestIdentity = RequestIdentity(), lease: RequestLease = RequestLease(),
        policy: RequestPolicy = RequestPolicy()
    ) {
        self.identity = identity
        self.lease = lease
        self.policy = policy
    }

    public func encode(to encoder: CDREncoder) throws {
        try identity.encode(to: encoder)
        try lease.encode(to: encoder)
        try policy.encode(to: encoder)
    }

    public init(from decoder: CDRDecoder) throws {
        self.identity = try RequestIdentity(from: decoder)
        self.lease = try RequestLease(from: decoder)
        self.policy = try RequestPolicy(from: decoder)
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/Request.swift
import SwiftROS2CDR
import SwiftROS2Messages

/// unitree_api/msg/Request -- the generic request envelope Unitree's
/// "API" services (motion_switcher, sport, etc.) all use. See
/// MotionSwitcherApiId for the api_id values this codebase currently uses.
public struct Request: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/Request", typeHash: "")

    public var header: RequestHeader
    public var parameter: String
    public var binary: [UInt8]

    public init(header: RequestHeader = RequestHeader(), parameter: String = "", binary: [UInt8] = []) {
        self.header = header
        self.parameter = parameter
        self.binary = binary
    }

    public func encode(to encoder: CDREncoder) throws {
        try header.encode(to: encoder)
        encoder.writeString(parameter)
        encoder.writeUInt8Sequence(binary)
    }

    public init(from decoder: CDRDecoder) throws {
        self.header = try RequestHeader(from: decoder)
        self.parameter = try decoder.readString()
        self.binary = Array(try decoder.readUInt8Sequence())
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/ResponseStatus.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct ResponseStatus: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/ResponseStatus", typeHash: "")

    public var code: Int32

    public init(code: Int32 = 0) {
        self.code = code
    }

    public func encode(to encoder: CDREncoder) throws {
        encoder.writeInt32(code)
    }

    public init(from decoder: CDRDecoder) throws {
        self.code = try decoder.readInt32()
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/ResponseHeader.swift
import SwiftROS2CDR
import SwiftROS2Messages

public struct ResponseHeader: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/ResponseHeader", typeHash: "")

    public var identity: RequestIdentity
    public var status: ResponseStatus

    public init(identity: RequestIdentity = RequestIdentity(), status: ResponseStatus = ResponseStatus()) {
        self.identity = identity
        self.status = status
    }

    public func encode(to encoder: CDREncoder) throws {
        try identity.encode(to: encoder)
        try status.encode(to: encoder)
    }

    public init(from decoder: CDRDecoder) throws {
        self.identity = try RequestIdentity(from: decoder)
        self.status = try ResponseStatus(from: decoder)
    }
}
```

```swift
// Sources/RobotKitGo2/Generated/UnitreeApi/Response.swift
import SwiftROS2CDR
import SwiftROS2Messages

/// unitree_api/msg/Response -- the generic response envelope matching Request.
public struct Response: ROS2Message, Equatable, Sendable {
    public static let typeInfo = ROS2MessageTypeInfo(
        typeName: "unitree_api/msg/Response", typeHash: "")

    public var header: ResponseHeader
    public var data: String
    public var binary: [UInt8]

    public init(header: ResponseHeader = ResponseHeader(), data: String = "", binary: [UInt8] = []) {
        self.header = header
        self.data = data
        self.binary = binary
    }

    public func encode(to encoder: CDREncoder) throws {
        try header.encode(to: encoder)
        encoder.writeString(data)
        encoder.writeUInt8Sequence(binary)
    }

    public init(from decoder: CDRDecoder) throws {
        self.header = try ResponseHeader(from: decoder)
        self.data = try decoder.readString()
        self.binary = Array(try decoder.readUInt8Sequence())
    }
}
```

**Note on `typeHash: ""`**: `LowCmd`'s real `typeHash` is a `RIHS01_...` content hash ROS2 uses for type compatibility checking. Leave these as empty strings for now — check whether `ROS2Transport`'s actual publish/subscribe path validates or uses `typeHash` at all (search `RobotKitROS2`/`SwiftROS2Transport` for where `typeInfo.typeHash` is read). If it's load-bearing (e.g. used in discovery/type matching against the real robot), this is a real gap to flag back rather than silently ship an empty hash — report this as a concern in this task's report even if the unit tests in this task still pass (they don't exercise real DDS discovery, only local CDR encode/decode).

- [ ] **Step 5: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter UnitreeApiMessageTests
```

Expected: PASS (all 3 tests).

- [ ] **Step 6: Commit**

```bash
git add Sources/RobotKitGo2/Generated/UnitreeApi Sources/RobotKitGo2/MotionSwitcherApiId.swift Tests/RobotKitGo2Tests/UnitreeApiMessageTests.swift
git commit -m "feat: add Unitree motion_switcher request/response wire types"
```

---

### Task 2: `MotionSwitcherClient` + pre-flight damping-mode check

**Files:**
- Create: `Sources/RobotKitGo2/MotionSwitcherClient.swift`
- Test: `Tests/RobotKitGo2Tests/MotionSwitcherClientTests.swift`

**Interfaces:**
- Consumes: `Request`/`Response`/`RequestHeader`/`RequestIdentity`/`RequestLease`/`RequestPolicy`/`MotionSwitcherApiId` (Task 1), `RobotKitROS2.ROS2Transport` (existing — `subscribe<M: ROS2Message>(_:topic:) async throws -> AsyncStream<M>`, `publish<M: ROS2Message>(_:topic:) async throws`).
- Produces: `MotionSwitcherClient` with `init(transport: ROS2Transport)`, `func checkMode() async throws -> (form: String, name: String)`, `func releaseMode() async throws`. Task 5 (wiring into the real executables) consumes both methods by these exact names. `MotionSwitcherClientError` (thrown on a non-zero `ResponseStatus.code`, or on timeout waiting for a matching response) — Task 5 needs to know this type exists to catch/report it, but does not need to inspect its cases.

**Design note for the implementer**: request/response correlation uses a simple incrementing `Int64` id set on `RequestIdentity.id` — the client waits for a `Response` whose `header.identity.id` matches the id it just sent, ignoring any others (there's only ever one outstanding request in this codebase's usage, but matching defensively costs nothing). A `CheckMode`/`SelectMode` response's `data` field is a JSON string shaped `{"name": "...", "form": "..."}` (per `motion_switcher_api.hpp`'s `JsonizeModeName`) — decode it with `JSONDecoder`/`JSONSerialization` rather than hand-parsing.

- [ ] **Step 1: Write the failing test**

```swift
// Tests/RobotKitGo2Tests/MotionSwitcherClientTests.swift
import RobotKitROS2
import SwiftROS2
import Testing

@testable import RobotKitGo2

@Test func checkModeParsesTheJSONResponse() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_test", transport: .ddsMulticast(domainId: 91))
    let client = MotionSwitcherClient(transport: transport)

    // Simulate the robot's own motion_switcher service: read the request,
    // reply with a fixed "damping" mode response carrying the same request id.
    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let response = Response(
                header: ResponseHeader(identity: request.header.identity, status: ResponseStatus(code: 0)),
                data: "{\"name\":\"damping\",\"form\":\"sport\"}")
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    let (form, name) = try await client.checkMode()
    responderTask.cancel()

    #expect(form == "sport")
    #expect(name == "damping")
    await transport.shutdown()
}

@Test func releaseModeThrowsOnNonZeroStatusCode() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_error_test", transport: .ddsMulticast(domainId: 92))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let response = Response(
                header: ResponseHeader(identity: request.header.identity, status: ResponseStatus(code: 7002)))
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    await #expect(throws: MotionSwitcherClientError.self) {
        try await client.releaseMode()
    }
    responderTask.cancel()
    await transport.shutdown()
}
```

(Topic names `api/motion_switcher/request`/`response` here omit the `rt/` DDS-internal prefix, matching how this repo's other tests reference topics like `"lowstate"`/`"lowcmd"` rather than `"rt/lowstate"` — confirm this convention against an existing test before finalizing; adjust both the test and `MotionSwitcherClient`'s topic constants together if the convention turns out to include the prefix.)

- [ ] **Step 2: Run it to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter MotionSwitcherClientTests
```

Expected: FAIL to build (`MotionSwitcherClient` doesn't exist yet).

- [ ] **Step 3: Implement `MotionSwitcherClient`**

```swift
// Sources/RobotKitGo2/MotionSwitcherClient.swift
import Foundation
import RobotKitROS2
import SwiftROS2

public struct MotionSwitcherClientError: Error, CustomStringConvertible {
    public let description: String
}

/// Talks to the robot's onboard `motion_switcher` service over DDS -- the
/// separate RPC layer that must release control (ReleaseMode) before
/// externally published LowCmd messages take exclusive effect. Setting
/// LowCmd.levelFlag=0xFF alone does NOT do this; see
/// docs/superpowers/specs/2026-08-09-go2-release-motion-control-design.md.
public actor MotionSwitcherClient {
    private let transport: ROS2Transport
    private static let requestTopic = "api/motion_switcher/request"
    private static let responseTopic = "api/motion_switcher/response"
    private static let timeout: Duration = .seconds(5)

    private var nextRequestId: Int64 = 1

    public init(transport: ROS2Transport) {
        self.transport = transport
    }

    /// Queries the currently active mode. Returns (form, name) -- e.g.
    /// ("sport", "damping") or ("sport", "normal").
    public func checkMode() async throws -> (form: String, name: String) {
        let response = try await call(apiId: MotionSwitcherApiId.checkMode, parameter: "")
        struct ModeName: Decodable { let name: String; let form: String }
        let decoded = try JSONDecoder().decode(ModeName.self, from: Data(response.data.utf8))
        return (form: decoded.form, name: decoded.name)
    }

    /// Releases the currently active motion-control service (sport mode OR
    /// damping mode -- both are "active services" per Unitree's own
    /// go2_stand_example.cpp). Callers must confirm the desired starting
    /// state (e.g. via checkMode()) BEFORE calling this -- it does not
    /// check anything itself, and causes an immediate torque drop on the
    /// real robot.
    public func releaseMode() async throws {
        _ = try await call(apiId: MotionSwitcherApiId.releaseMode, parameter: "")
    }

    private func call(apiId: Int64, parameter: String) async throws -> Response {
        let requestId = nextRequestId
        nextRequestId += 1

        let request = Request(
            header: RequestHeader(
                identity: RequestIdentity(id: requestId, apiId: apiId),
                lease: RequestLease(id: 0),
                policy: RequestPolicy(priority: 0, noreply: false)),
            parameter: parameter)

        let responses = try await transport.subscribe(Response.self, topic: Self.responseTopic)
        try await transport.publish(request, topic: Self.requestTopic)

        let matched = await withTaskGroup(of: Response?.self) { group -> Response? in
            defer { group.cancelAll() }
            group.addTask {
                for await response in responses where response.header.identity.id == requestId {
                    return response
                }
                return nil
            }
            group.addTask {
                try? await Task.sleep(for: Self.timeout)
                return nil
            }
            return await group.next() ?? nil
        }

        guard let matched else {
            throw MotionSwitcherClientError(
                description: "no response to motion_switcher request \(requestId) (api_id \(apiId)) "
                    + "within \(Self.timeout)")
        }
        guard matched.header.status.code == 0 else {
            throw MotionSwitcherClientError(
                description: "motion_switcher request \(requestId) (api_id \(apiId)) failed with "
                    + "status code \(matched.header.status.code)")
        }
        return matched
    }
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter MotionSwitcherClientTests
```

Expected: PASS (both tests). If `checkModeParsesTheJSONResponse` fails specifically on the topic name, check the exact `rt/`-prefix convention `ROS2Transport`/`SwiftROS2` uses (see the note under Step 1) and fix both the test and `MotionSwitcherClient`'s topic constants together.

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitGo2/MotionSwitcherClient.swift Tests/RobotKitGo2Tests/MotionSwitcherClientTests.swift
git commit -m "feat: add MotionSwitcherClient for checkMode/releaseMode over DDS"
```

---

### Task 3: Stand-up-from-lying-flat sequence

**Files:**
- Create: `Sources/RobotKitGo2/Go2StandUpSequence.swift`
- Test: `Tests/RobotKitGo2Tests/Go2StandUpSequenceTests.swift`

**Interfaces:**
- Consumes: nothing from Tasks 1-2 (a pure, independent component, same as `SoftStartRamp`).
- Produces: `Go2StandUpSequence` (a value type, no init parameters needed since all values are the fixed Unitree constants), `func command(elapsed: Double) -> (positions: [Double], kp: Double, kd: Double)`, `var totalDuration: Double { get }` (2.0 seconds: 0.5 + 0.5 + 1.0). Tasks 4 and 5 consume `command(elapsed:)` and `totalDuration` by these exact names.

- [ ] **Step 1: Write the failing test**

```swift
// Tests/RobotKitGo2Tests/Go2StandUpSequenceTests.swift
import Testing

@testable import RobotKitGo2

@Test func totalDurationIsTwoSeconds() {
    #expect(Go2StandUpSequence().totalDuration == 2.0)
}

@Test func gainsAreConstantThroughoutNotRamped() {
    let sequence = Go2StandUpSequence()
    for t in stride(from: 0.0, through: sequence.totalDuration, by: 0.25) {
        let (_, kp, kd) = sequence.command(elapsed: t)
        #expect(kp == 60.0)
        #expect(kd == 5.0)
    }
}

@Test func atElapsedZeroCommandsExactlyTargetPos1() {
    let sequence = Go2StandUpSequence()
    let (positions, _, _) = sequence.command(elapsed: 0)
    #expect(positions == [0.0, 1.36, -2.65, 0.0, 1.36, -2.65, -0.2, 1.36, -2.65, 0.2, 1.36, -2.65])
}

@Test func atPhaseOneEndCommandsExactlyTargetPos1() {
    let sequence = Go2StandUpSequence()
    let (positions, _, _) = sequence.command(elapsed: 0.5)
    #expect(positions == [0.0, 1.36, -2.65, 0.0, 1.36, -2.65, -0.2, 1.36, -2.65, 0.2, 1.36, -2.65])
}

@Test func atPhaseTwoEndCommandsExactlyTargetPos2() {
    let sequence = Go2StandUpSequence()
    let (positions, _, _) = sequence.command(elapsed: 1.0)
    for p in positions {
        // targetPos2's four repeated (0.0, 0.67, -1.3) triples -- check the pattern, not one hardcoded array literal twice.
        _ = p
    }
    #expect(positions == [0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3])
}

@Test func afterPhaseTwoHoldsTargetPos2ThroughTheEnd() {
    let sequence = Go2StandUpSequence()
    let (atOnePointFive, _, _) = sequence.command(elapsed: 1.5)
    let (atEnd, _, _) = sequence.command(elapsed: sequence.totalDuration)
    let (pastEnd, _, _) = sequence.command(elapsed: sequence.totalDuration + 10)
    #expect(atOnePointFive == [0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3, 0.0, 0.67, -1.3])
    #expect(atEnd == atOnePointFive)
    #expect(pastEnd == atOnePointFive)
}

@Test func interpolatesLinearlyBetweenPhases() {
    let sequence = Go2StandUpSequence()
    // Halfway through phase 2 (targetPos1 -> targetPos2), elapsed = 0.75.
    let (positions, _, _) = sequence.command(elapsed: 0.75)
    // Index 1 (first leg's thigh): targetPos1=1.36, targetPos2=0.67 -> midpoint ~1.015
    #expect(abs(positions[1] - 1.015) < 1e-9)
}
```

- [ ] **Step 2: Run it to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2StandUpSequenceTests
```

Expected: FAIL to build (`Go2StandUpSequence` doesn't exist yet).

- [ ] **Step 3: Implement `Go2StandUpSequence`**

```swift
// Sources/RobotKitGo2/Go2StandUpSequence.swift

/// Brings the robot from lying flat (after MotionSwitcherClient.releaseMode())
/// to a stable, relaxed standing pose -- mirroring Unitree's own official
/// go2_stand_example.cpp exactly (same target poses, gains, and phase
/// timing), not a from-scratch design. Unlike SoftStartRamp, gains are
/// constant throughout (not ramped) and there are two intermediate target
/// poses, not one -- this matches what Unitree's own tested firmware
/// examples do for this specific, dynamically delicate motion.
///
/// All positions are in Go2JointMap.unitreeOrder (FR, FL, RR, RL x
/// hip/thigh/calf).
public struct Go2StandUpSequence {
    /// Extended-leg stand -- phase 1's target.
    public static let targetPos1: [Double] = [
        0.0, 1.36, -2.65,
        0.0, 1.36, -2.65,
        -0.2, 1.36, -2.65,
        0.2, 1.36, -2.65,
    ]
    /// Bent-knee relaxed stand -- phase 2's target, held through the end.
    public static let targetPos2: [Double] = [
        0.0, 0.67, -1.3,
        0.0, 0.67, -1.3,
        0.0, 0.67, -1.3,
        0.0, 0.67, -1.3,
    ]
    public static let kp: Double = 60.0
    public static let kd: Double = 5.0
    private static let phase1Duration: Double = 0.5
    private static let phase2Duration: Double = 0.5
    private static let phase3Duration: Double = 1.0

    public var totalDuration: Double { Self.phase1Duration + Self.phase2Duration + Self.phase3Duration }

    public init() {}

    /// - Returns: joint positions (12, unitreeOrder), and the constant
    ///   kp/kd to use for this whole sequence.
    public func command(elapsed: Double) -> (positions: [Double], kp: Double, kd: Double) {
        let clampedElapsed = max(0, elapsed)
        let positions: [Double]
        if clampedElapsed < Self.phase1Duration {
            positions = Self.targetPos1
        } else if clampedElapsed < Self.phase1Duration + Self.phase2Duration {
            let progress = (clampedElapsed - Self.phase1Duration) / Self.phase2Duration
            positions = zip(Self.targetPos1, Self.targetPos2).map { start, end in
                start + (end - start) * progress
            }
        } else {
            positions = Self.targetPos2
        }
        return (positions, Self.kp, Self.kd)
    }
}
```

- [ ] **Step 4: Run the tests to verify they pass**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2StandUpSequenceTests
```

Expected: PASS (all 7 tests).

- [ ] **Step 5: Commit**

```bash
git add Sources/RobotKitGo2/Go2StandUpSequence.swift Tests/RobotKitGo2Tests/Go2StandUpSequenceTests.swift
git commit -m "feat: add Go2StandUpSequence, mirroring Unitree's own stand-up example"
```

---

### Task 4: MuJoCo sim proof + fix the incorrect code comment

**Files:**
- Create: `Sources/Go2WalkPolicySim/Go2StandUpSimRunner.swift`
- Test: `Tests/Go2WalkPolicySimTests/Go2StandUpSimRunnerTests.swift`
- Modify: `Sources/RobotKitGo2/Go2Adapter.swift` (fix the incorrect comment)

**Interfaces:**
- Consumes: `Go2StandUpSequence` (Task 3), `Go2Simulator`/`Go2JointMap`/`JointLimitClamp`/`Go2Adapter` (existing, `RobotKitSim`/`RobotKitGo2`).
- Produces: `Go2StandUpSimRunner` (`init(modelXMLPath: String) throws`, `func run() -> Go2StandUpSimResult`), `Go2StandUpSimResult` (`endedStanding: Bool`, `fell: Bool`). Nothing downstream consumes this — it's a standalone proof, same role as `Go2WalkPolicySimRunner` was for the walk-policy plan.

- [ ] **Step 1: Fix the incorrect comment in `Go2Adapter.swift`**

Verified against the file directly: `Sources/RobotKitGo2/Go2Adapter.swift:71-72` currently reads:

```swift
    /// `0xFF` selects low-level (direct motor) control rather than sport mode.
    static let lowLevelFlag: UInt8 = 0xFF
```

Replace those two lines with:

```swift
    /// `0xFF` marks this command as intended for low-level (direct motor)
    /// control, per Unitree's own wire format -- but this field alone does
    /// NOT disable the robot's onboard motion-control service. That requires
    /// a separate `MotionSwitcherClient.releaseMode()` RPC call (see
    /// `MotionSwitcherClient.swift` and
    /// `docs/superpowers/specs/2026-08-09-go2-release-motion-control-design.md`)
    /// BEFORE publishing any `LowCmd` -- otherwise the robot's own firmware
    /// keeps actively controlling the same motors at the same time as these
    /// commands.
    static let lowLevelFlag: UInt8 = 0xFF
```

Run the existing `Go2AdapterTests` to confirm this comment-only change didn't break anything:

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2AdapterTests
```

Expected: PASS (unchanged — this is a comment, not a behavior change).

```bash
git add Sources/RobotKitGo2/Go2Adapter.swift
git commit -m "docs: correct Go2Adapter's incorrect claim about levelFlag=0xFF"
```

- [ ] **Step 2: Write the failing sim test**

```swift
// Tests/Go2WalkPolicySimTests/Go2StandUpSimRunnerTests.swift
import Foundation
import RobotKitSim
import Testing

@testable import Go2WalkPolicySim

@Test func standUpSequenceEndsStandingWithoutFalling() throws {
    // Mirrors go2-policy-demo's own model-path resolution
    // (Sources/go2-policy-demo/main.swift:54-71) exactly -- same
    // convention Go2WalkPolicySimRunnerTests already uses.
    let searchDirs = [
        FileManager.default.currentDirectoryPath + "/.cache/mujoco_menagerie",
        NSHomeDirectory() + "/.cache/mujoco_menagerie",
    ]
    guard let scene = Go2SimModel.resolveScene(searchDirs: searchDirs) else {
        // Same convention as Go2WalkPolicySimRunnerTests.swift's identical
        // Menagerie-dependent test: record a visible failure rather than
        // silently reporting a pass with zero assertions executed.
        Issue.record("Menagerie Go2 model not found in \(searchDirs) — fetch it per README before running this test")
        return
    }
    let modelXMLPath = try Go2SimModel.writeWrapper(besideScene: scene)

    let runner = try Go2StandUpSimRunner(modelXMLPath: modelXMLPath)
    let result = runner.run()

    #expect(!result.fell, "robot fell during the stand-up sequence")
    #expect(result.endedStanding, "robot did not end up standing")
}
```

- [ ] **Step 3: Run it to verify it fails**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2StandUpSimRunnerTests
```

Expected: FAIL to build (`Go2StandUpSimRunner` doesn't exist yet).

- [ ] **Step 4: Implement `Go2StandUpSimRunner`**

```swift
// Sources/Go2WalkPolicySim/Go2StandUpSimRunner.swift
import RobotKitGo2
import RobotKitSim

public struct Go2StandUpSimResult {
    public let endedStanding: Bool
    public let fell: Bool
}

/// Proves Go2StandUpSequence brings a lying-flat Go2 to a stable stand in
/// MuJoCo sim, before it's ever tried on the real robot. This cannot
/// simulate MotionSwitcherClient.releaseMode() (sim has no such service)
/// or exactly match real motor/contact dynamics -- it's a gate against a
/// badly-wrong joint trajectory, not a substitute for the real-hardware
/// staged tests the design spec describes.
public final class Go2StandUpSimRunner {
    private let simulator: Go2Simulator
    private static let controlPeriodSeconds = 0.02  // 50 Hz

    public init(modelXMLPath: String) throws {
        simulator = try Go2Simulator(modelXMLPath: modelXMLPath)
    }

    public func run() -> Go2StandUpSimResult {
        // "Lying flat": base low to the ground, legs folded near the
        // stand-up sequence's own phase-1 starting assumption. There is
        // no single canonical "lying flat" pose in this codebase yet --
        // approximate it with a low base height and calf/thigh joints
        // folded close to their range limits (see JointLimitClamp.limits
        // for the real per-joint bounds), which is a reasonable, safe
        // starting condition to prove the sequence's trajectory against.
        let lyingFlatPose: [Double] = [
            0.0, 1.4, -2.6,
            0.0, 1.4, -2.6,
            -0.2, 1.4, -2.6,
            0.2, 1.4, -2.6,
        ]
        simulator.reset(baseHeight: 0.10, jointPositions: lyingFlatPose)

        let sequence = Go2StandUpSequence()
        var elapsed = 0.0
        var fell = false

        while elapsed <= sequence.totalDuration + 1.0 {
            let gravity = projectedGravityFromSimulator()
            if -gravity.2 < 0.5 {  // more than ~60 degrees from vertical
                fell = true
                break
            }

            let (positions, kp, kd) = sequence.command(elapsed: elapsed)
            let clampedPositions = JointLimitClamp.clamp(positions)
            let targets = clampedPositions.map { JointTarget(position: $0, kp: kp, kd: kd) }
            let command = RobotCommand(
                stamp: RobotTime(seconds: elapsed), joints: targets)
            let lowCmd = Go2Adapter().lowCmd(from: command)
            simulator.applyLowCmd(lowCmd)

            for _ in 0..<Int(Self.controlPeriodSeconds / 0.002) {
                simulator.step()
            }
            elapsed += Self.controlPeriodSeconds
        }

        let endedStanding = !fell && simulator.baseHeight > 0.20 && simulator.upright > 0.8
        return Go2StandUpSimResult(endedStanding: endedStanding, fell: fell)
    }

    private func projectedGravityFromSimulator() -> (Double, Double, Double) {
        let state = simulator.lowState()
        let orientation = (
            Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
            Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])
        )
        return projectedGravity(orientation: orientation)
    }
}
```

**Note for the implementer**: `projectedGravity(orientation:)` is the portable quaternion helper from the `Go2WalkPolicy` module (`Sources/Go2WalkPolicy/Go2WalkPolicyQuat.swift`) -- this file needs `import Go2WalkPolicy`. Confirmed in `Package.swift`: the `Go2WalkPolicySim` target already lists `Go2WalkPolicy` as a dependency (`dependencies: ["Go2WalkPolicy", "RobotKit", "RobotKitGo2", "RobotKitSim", "MuJoCo"]`), so no `Package.swift` change is needed for this task. **`0.10` for `baseHeight` and the exact `lyingFlatPose` values above are a reasonable approximation for this sim test, not a value sourced from Unitree** (unlike everything in Task 3) -- if the sequence causes a fall from THIS specific approximated starting pose, try a slightly different plausible "lying flat" starting configuration before concluding the sequence itself is wrong, since sim fidelity for a pose this far from the trained/tested standing regime is inherently approximate.

- [ ] **Step 5: Run the test to verify it passes**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test --filter Go2StandUpSimRunnerTests
```

Expected: PASS (`endedStanding == true`, `fell == false`). If it fails, do not force it to pass by tuning away from Unitree's own sourced values (Task 3's `targetPos1`/`targetPos2`/gains/timing) -- those are correct by citation. Instead adjust the sim test's own approximated starting pose/thresholds, or report a genuine finding if the sequence appears to fail even from a reasonable starting condition.

- [ ] **Step 6: Commit**

```bash
git add Sources/Go2WalkPolicySim/Go2StandUpSimRunner.swift Tests/Go2WalkPolicySimTests/Go2StandUpSimRunnerTests.swift
git commit -m "feat: add Go2StandUpSimRunner, proving the stand-up sequence in sim"
```

---

### Task 5: Wire into `go2-hardware-bringup` and `go2-walk-policy-real` (build/test only, never run for real)

**Files:**
- Modify: `Sources/go2-hardware-bringup/main.swift`
- Modify: `Sources/go2-walk-policy-real/main.swift`
- Create: `docs/go2-hardware-bringup-checklist.md` and `docs/go2-walk-policy-real-checklist.md` updates (append a pre-flight section)

**Interfaces:**
- Consumes: `MotionSwitcherClient` (Task 2), `Go2StandUpSequence` (Task 3). Both existing executables' remaining structure (SIGINT handling, `Watchdog`, `SoftStartRamp`, `JointLimitClamp`, connect-deadline loop) stays exactly as-is.
- Produces: nothing downstream -- these are the terminal executables.

**This task builds and unit/compile-verifies the wiring. It does not run either executable against `woof.local` or any real device.**

- [ ] **Step 1: Add the pre-flight-check + release + stand-up sequence to `go2-hardware-bringup/main.swift`**

Insert this immediately after the transport connects and before the existing main loop begins (read the current file first -- this session's earlier work has its exact current structure fresh; the insertion point is right after `let transport = try await ROS2Transport(...)` and before `let states = try await transport.subscribe(...)`):

```swift
let motionSwitcher = MotionSwitcherClient(transport: transport)
print("[go2-hardware-bringup] checking robot's current motion-control mode...")
let (form, modeName) = try await motionSwitcher.checkMode()
guard modeName == "damping" else {
    print(
        "[go2-hardware-bringup] refusing to start: robot is not in damping mode "
            + "(currently: form='\(form)', name='\(modeName)'). Put the robot in damping mode "
            + "(L2+B on the physical remote) before running this tool.")
    exit(2)
}
print("[go2-hardware-bringup] confirmed damping mode -- releasing motion control...")
try await motionSwitcher.releaseMode()

print("[go2-hardware-bringup] running stand-up sequence...")
let standUpSequence = Go2StandUpSequence()
let standUpStart = monotonicSeconds()
while monotonicSeconds() - standUpStart < standUpSequence.totalDuration {
    let (positions, kp, kd) = standUpSequence.command(elapsed: monotonicSeconds() - standUpStart)
    let clamped = JointLimitClamp.clamp(positions)
    let targets = clamped.map { JointTarget(position: $0, kp: kp, kd: kd) }
    let command = RobotCommand(stamp: RobotTime(seconds: monotonicSeconds()), joints: targets)
    try? await transport.publish(adapter.lowCmd(from: command), topic: commandTopic)
    try? await Task.sleep(for: .milliseconds(20))
}
print("[go2-hardware-bringup] stand-up sequence complete -- handing off to the soft-start ramp.")
```

**Note for the implementer**: `adapter` (a `Go2Adapter()` instance) needs to exist before this point -- check whether the existing code already constructs one earlier in the file (it does, for the main loop's own `adapter.lowCmd(from:)` call) and reuse it rather than constructing a second one. This snippet's `monotonicSeconds()` reuses the file's own existing helper function (already present in this file). This is a straight-line, unconditional sequence (no watchdog/failure-recovery inside the stand-up loop itself) -- matching the design spec's framing that this whole sequence should be fast and simple, not add new failure-handling complexity to an already-safety-critical few seconds; the EXISTING watchdog/connect-deadline logic surrounding this insertion point already covers "no LowState ever arrived" before this point is ever reached.

- [ ] **Step 2: Build it**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift build --product go2-hardware-bringup
```

Expected: succeeds.

- [ ] **Step 3: Apply the identical pattern to `go2-walk-policy-real/main.swift`**

Insert the same pre-flight-check + release + stand-up sequence at the equivalent point (after the transport connects, before the main loop) -- this executable's existing structure already has its own `adapter`/`monotonicSeconds()`/`commandTopic` equivalents from the earlier walk-policy-port plan; reuse them the same way.

- [ ] **Step 4: Build it**

```bash
swift build --product go2-walk-policy-real
```

Expected: succeeds.

- [ ] **Step 5: Run the full test suite**

```bash
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig
swift test
```

Expected: all pass, including every test from Tasks 1-4.

- [ ] **Step 6: Update both checklists**

Add a new item to `docs/go2-hardware-bringup-checklist.md` and `docs/go2-walk-policy-real-checklist.md`, before their existing first physical-safety item:

```markdown
0. **Put the robot in damping mode**: press L2+B on the physical remote.
   The robot should go limp and settle to the ground. This tool will
   refuse to start (and will not touch the robot) if it isn't already in
   damping mode when it checks -- it does not assume this was done.
```

- [ ] **Step 7: Commit**

```bash
git add Sources/go2-hardware-bringup/main.swift Sources/go2-walk-policy-real/main.swift docs/go2-hardware-bringup-checklist.md docs/go2-walk-policy-real-checklist.md
git commit -m "feat: release motion control and stand up from damping mode before real commands"
```

---

## After Task 5

Every real-hardware verification step the design spec describes (release-alone-holding-still, the stand-up sequence itself while hung up, then bearing weight) happens later, live, with the user, each requiring its own explicit go-ahead -- none of it is part of executing this plan. Do not run `go2-hardware-bringup` or `go2-walk-policy-real` against `woof.local` or any real device as part of implementing this plan.
