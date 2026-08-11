// Sources/RobotKitGo2/MotionSwitcherClient.swift
import Dispatch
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
    private static let timeout: Duration = .seconds(10)

    /// How often an unanswered request is re-published within `timeout`.
    ///
    /// A single one-shot publish is not enough on a real robot: DDS delivers
    /// nothing at all until the writer has *matched* the far-end reader
    /// through SPDP/SEDP discovery, and a volatile sample written before that
    /// match is dropped on the floor with no error and no retransmission.
    /// `ROS2Transport.publish` creates its DDS writer lazily inside the first
    /// call and writes immediately, so the very first request of the process
    /// is published microseconds after the writer exists -- i.e. essentially
    /// guaranteed to predate discovery with the robot. Unitree's own SDK
    /// guards the same hazard explicitly (`DdsTopicChannel::SetWriter` sleeps
    /// `UT_DDS_WAIT_MATCHED_TIME_MICRO_SEC` = 100ms; the Python SDK spins on
    /// `publication_matched_count` before its first write). swift-ros2 does
    /// not expose a matched-count to this layer, so re-publishing on a short
    /// interval until an answer arrives is how this client gets the same
    /// property -- and it covers ordinary packet loss too.
    ///
    /// Retries re-send the *identical* request, same `identity.id`, so a late
    /// reply to any earlier attempt still correlates and is accepted.
    ///
    /// **On re-publishing ReleaseMode in particular.** CheckMode is a pure
    /// read, so repeating it is trivially safe. ReleaseMode is *not* known to
    /// be safely re-entrant, and this client does not assume it is. Unitree's
    /// own `go2_stand_example.cpp` retries it only sequentially and only after
    /// a reply -- `msc.SetTimeout(10.0f); while (queryMotionStatus()) {
    /// msc.ReleaseMode(); sleep(5); }` -- and `unitree_sdk2`'s
    /// `motion_switcher_error.hpp` declares a dedicated
    /// `UT_SWITCH_ERR_BUSY = 7002, "switcher is busy."`, i.e. the service
    /// explicitly *rejects* an overlapping request rather than coalescing it.
    /// A release can take several seconds -- Unitree's own example budgets a
    /// full 10s for it (`msc.SetTimeout(10.0f)` above), which this client's
    /// own `timeout` now matches -- so 250ms retries will genuinely overlap.
    ///
    /// What makes overlapping retries safe here is `deliver`'s handling of
    /// `switcherBusyStatusCode`: a BUSY reply means "the release you already
    /// asked for is still running", so it is dropped instead of resolving the
    /// call, and the caller keeps waiting for the real, non-BUSY answer to the
    /// in-flight operation. Without that, the second retry's instant BUSY
    /// reply (which carries the *same* `identity.id`) would be reported as a
    /// hard failure while the first request's release was still succeeding.
    private static let retryInterval: Duration = .milliseconds(250)

    /// `UT_SWITCH_ERR_BUSY` -- `UT_DECL_ERR(UT_SWITCH_ERR_BUSY, 7002,
    /// "switcher is busy.")` in `unitree_sdk2`'s
    /// `include/unitree/robot/<platform>/motion_switcher/motion_switcher_error.hpp`.
    ///
    /// Not a terminal failure: it is the switcher saying it is already
    /// working on something, which -- given `retryInterval` re-sends the same
    /// request while a slow ReleaseMode is in flight -- is overwhelmingly
    /// likely to be *this very call's* earlier attempt. See `deliver`.
    private static let switcherBusyStatusCode: Int32 = 7002

    /// QoS for the request writer.
    ///
    /// Mirrors `rclcpp::QoS(1)` -- keep-last 1, RELIABLE, VOLATILE -- which
    /// is what Unitree's own `unitree_ros2` example client
    /// (`example/src/include/common/base_client.hpp`) uses on this exact
    /// topic against shipping firmware. Reliability here is a *matching*
    /// concern, not just a delivery one: CycloneDDS rejects a pairing when
    /// `rd_qos->reliability.kind > wr_qos->reliability.kind`, so a
    /// best-effort writer (this codebase's `.sensorData` default) is
    /// invisible to a reliable reader, while a reliable writer matches a
    /// reader of *either* kind. Publishing reliably is therefore strictly
    /// more likely to be seen by the robot's motion_switcher service,
    /// whose reader QoS we cannot observe (`unitree_sdk2`'s
    /// `DdsReaderQos::InitPolicyDefault()` lives in a prebuilt static lib).
    private static let requestQoS = QoSProfile(
        reliability: .reliable, durability: .volatile, history: .keepLast(1))

    /// QoS for the response reader.
    ///
    /// Deliberately best-effort, the *most permissive* choice in the other
    /// direction: by the same RxO rule, a best-effort reader matches a
    /// writer of either kind, whereas a reliable reader would match only a
    /// reliable writer. Since the robot's response-writer QoS is likewise
    /// unobservable, widening here can only help, and a lost response is
    /// already covered by `retryInterval`.
    private static let responseQoS = QoSProfile.sensorData

    /// Request ids are correlated back to their `call()` purely by
    /// `identity.id` -- nothing in the envelope identifies the sending
    /// process -- so the counter must not restart at a fixed small value on
    /// every run. It used to start at `1`, which meant: run
    /// `go2-hardware-bringup`, let `checkMode()` (id 1) retry its way to a
    /// timeout, exit; the operator immediately re-runs; the new process's
    /// `checkMode()` is *also* id 1 and can be satisfied by the robot's late
    /// reply to the previous run's request. A stale `{"name":"damping"}`
    /// would then sail through callers' `guard modeName == "damping"` gate --
    /// the exact gate that exists to stop the vibration incident recurring.
    ///
    /// Seeding from the monotonic clock (nanoseconds since boot) makes a
    /// cross-run collision impossible within a boot, and a reply cannot
    /// outlive a reboot. This mirrors Unitree's own `unitree_ros2` client,
    /// which seeds its request ids from `GetSystemUptimeInNanoseconds()`.
    /// The counter then increments sequentially from that seed for the rest
    /// of the process, so ids stay distinct and ordered within a run.
    private var nextRequestId: Int64 = Int64(bitPattern: DispatchTime.now().uptimeNanoseconds)

    /// The single, lazily-started background task that continuously reads
    /// the response topic and dispatches matches via `pendingRequests`.
    /// `ROS2Transport.subscribe` creates a new DDS reader on every
    /// invocation and never tears it down until `transport.shutdown()`, so
    /// subscribing exactly once here (instead of once per call) is required
    /// to avoid leaking one live DDS subscription per checkMode()/
    /// releaseMode() call for the process's lifetime.
    ///
    /// This task is intentionally never cancelled once started (see
    /// `timeoutIfStillPending`, which resolves a timed-out call *without*
    /// touching this task): cancelling a `Task` that's suspended inside
    /// `AsyncStream.Iterator.next()` permanently "poisons" that iterator --
    /// every subsequent `next()` call on it returns `nil` forever, even
    /// though the underlying stream is healthy and still receiving values.
    /// Racing a per-call subscription's read against a timeout via
    /// `withTaskGroup` + `cancelAll()` (the naive fix for the subscription
    /// leak) falls into exactly this trap on the *shared* iterator: the
    /// first timeout would silently break every future call. Routing
    /// responses through one persistent reader loop that hands them off via
    /// actor-isolated continuations sidesteps it entirely.
    private var responseReaderTask: Task<Void, Never>?

    /// Requests currently awaiting a response, keyed by request id. Only
    /// ever one entry by this codebase's usage convention (at most one
    /// outstanding request at a time), but keyed by id rather than a single
    /// slot so a response for an already-timed-out request can never be
    /// misdelivered to a newer, unrelated call.
    private var pendingRequests: [Int64: CheckedContinuation<Response, Error>] = [:]

    /// How many BUSY replies `deliver` has dropped for each still-pending
    /// request. Purely diagnostic -- it does not affect retry or timeout
    /// behaviour -- but it is what lets `timeoutIfStillPending` tell "the
    /// robot never answered" apart from "the robot kept saying it was busy",
    /// two failures an operator would investigate very differently. Entries
    /// are cleared by `call()` when it finishes with the id.
    private var busyReplyCounts: [Int64: Int] = [:]

    public init(transport: ROS2Transport) {
        self.transport = transport
    }

    /// Queries the currently loaded motion-control service. Returns
    /// (form, name) -- e.g. ("0", "mcf") or ("sport", "normal").
    ///
    /// **This does not report whether the robot is limp.** The name is the
    /// motion *service* that is loaded, and it reads identically whether
    /// that service is actively standing the robot up or has been put into
    /// damping mode with `L2+B` (confirmed against a real Go2: `form='0',
    /// name='mcf'` in both states). Unitree's own `go2_stand_example.cpp`
    /// treats it the same way -- it never compares the name against a
    /// string, only `motionName.empty()` -- so callers must read any
    /// non-empty name as "a service is active and needs releasing", never
    /// as a posture. Posture comes from `LowState`; see
    /// `Go2WeightBearingCheck`.
    ///
    /// `("", "")` means *no motion-control service is active at all* --
    /// exactly the robot's state right after a successful `releaseMode()`,
    /// and so a realistic state to run these tools against ("run it, Ctrl-C
    /// after the release, run it again"). Unitree signals it with an empty
    /// `data` string rather than a `{"name":...,"form":...}` object.
    ///
    /// A reply that carries data but doesn't decode is a *different*
    /// condition and throws. Callers treat `("", "")` as "already released,
    /// safe to take over the motors", so silently collapsing an
    /// unintelligible reply into it would let a tool start publishing
    /// `LowCmd` believing a release had been established when nothing of
    /// the sort had.
    public func checkMode() async throws -> (form: String, name: String) {
        let response = try await call(apiId: MotionSwitcherApiId.checkMode, parameter: "")
        guard !response.data.isEmpty else { return (form: "", name: "") }

        struct ModeName: Decodable { let name: String; let form: String }
        guard let decoded = try? JSONDecoder().decode(ModeName.self, from: Data(response.data.utf8))
        else {
            throw MotionSwitcherClientError(
                description: "motion_switcher CheckMode replied with data that is neither empty "
                    + "(no active service) nor a {\"name\":...,\"form\":...} object, so the robot's "
                    + "motion-control state is unknown: '\(response.data)'")
        }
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

    /// Ensures the persistent response reader is running, starting it (and
    /// the one-time subscription it owns) lazily on first use.
    ///
    /// The `subscribe` call happens *inside* the spawned `Task`, not before
    /// it, and the guard-check plus `responseReaderTask` assignment happen
    /// back-to-back with no `await` between them. If `subscribe` were
    /// awaited here first, two `call()`s racing on first use could both
    /// observe `responseReaderTask == nil` before either finished
    /// subscribing, and the second assignment would silently orphan the
    /// first reader task and its DDS subscription -- reintroducing the
    /// leak this fix exists to close.
    ///
    /// `responseReaderTask` is reset to `nil` when the spawned task
    /// finishes (subscribe failure, or the stream ending) so a later
    /// `call()` can retry the subscription from scratch instead of being
    /// permanently wedged behind a dead reader.
    private func ensureReaderStarted() {
        guard responseReaderTask == nil else { return }
        responseReaderTask = Task {
            do {
                let stream = try await transport.subscribe(
                    Response.self, topic: Self.responseTopic, qos: Self.responseQoS)
                for await response in stream {
                    deliver(response)
                }
                // The stream ended (e.g. transport shut down); fail anyone
                // still waiting instead of leaving them hanging until the
                // timeout.
                failAllPending(
                    MotionSwitcherClientError(description: "motion_switcher response subscription ended"))
            } catch {
                failAllPending(error)
            }
            responseReaderTask = nil
        }
    }

    /// Hands a freshly-read response to whichever `call()` is waiting on its
    /// request id. A response with no matching entry is either stale (its
    /// request already timed out) or unsolicited, and is silently dropped --
    /// this is the shared-stream equivalent of the per-call `where` filter
    /// this method replaced.
    ///
    /// A `switcherBusyStatusCode` reply is *not* an answer and never resolves
    /// the call. Because `retryInterval` re-publishes the identical request
    /// (same `identity.id`) while an earlier attempt may still be executing,
    /// a BUSY reply is the switcher reporting that the operation this call
    /// asked for is genuinely in progress. Resolving on it would make
    /// `call()` throw "status code 7002" -- and `go2-hardware-bringup` print
    /// "release RPC failed -- robot's onboard motion control state is now
    /// unknown" and exit -- while the release was still on its way to
    /// succeeding, with the real `code == 0` reply arriving moments later and
    /// being dropped for want of a pending entry. Dropping BUSY instead keeps
    /// the continuation registered, so that real reply still lands; if none
    /// ever does, `timeoutIfStillPending` reports the honest outcome.
    private func deliver(_ response: Response) {
        let requestId = response.header.identity.id
        guard response.header.status.code != Self.switcherBusyStatusCode else {
            if pendingRequests[requestId] != nil { busyReplyCounts[requestId, default: 0] += 1 }
            return
        }
        guard let continuation = pendingRequests.removeValue(forKey: requestId) else {
            return
        }
        continuation.resume(returning: response)
    }

    private func isStillPending(_ requestId: Int64) -> Bool {
        pendingRequests[requestId] != nil
    }

    /// Times a request out, distinguishing genuine silence from a switcher
    /// that answered BUSY the whole way through.
    ///
    /// Since `deliver` drops BUSY replies rather than resolving on them, a
    /// call *can* now reach its deadline having been answered many times --
    /// e.g. the ~10s cooldown after a `ReleaseMode` during which the switcher
    /// rejects further work. Reporting that as a bare "no response" would
    /// send the operator hunting a network or discovery fault that isn't
    /// there, so the message says which of the two actually happened.
    private func timeoutIfStillPending(_ requestId: Int64, apiId: Int64) {
        guard let continuation = pendingRequests.removeValue(forKey: requestId) else { return }
        let busyReplies = busyReplyCounts[requestId] ?? 0
        let reason =
            busyReplies == 0
            ? "no response to"
            : "motion_switcher stayed busy (\(busyReplies) "
                + "\"switcher is busy\" replies, code \(Self.switcherBusyStatusCode)) for"
        continuation.resume(
            throwing: MotionSwitcherClientError(
                description: "\(reason) motion_switcher request \(requestId) (api_id \(apiId)) "
                    + "within \(Self.timeout)"))
    }

    private func failPending(_ requestId: Int64, error: Error) {
        guard let continuation = pendingRequests.removeValue(forKey: requestId) else { return }
        continuation.resume(throwing: error)
    }

    private func failAllPending(_ error: Error) {
        let continuations = pendingRequests.values
        pendingRequests.removeAll()
        for continuation in continuations {
            continuation.resume(throwing: error)
        }
    }

    private func call(apiId: Int64, parameter: String) async throws -> Response {
        let requestId = nextRequestId
        nextRequestId += 1
        // The id is finished with once this call returns either way, so its
        // BUSY tally must not accumulate for the process's lifetime.
        defer { busyReplyCounts[requestId] = nil }

        let request = Request(
            header: RequestHeader(
                identity: RequestIdentity(id: requestId, apiId: apiId),
                lease: RequestLease(id: 0),
                policy: RequestPolicy(priority: 0, noreply: false)),
            parameter: parameter)

        ensureReaderStarted()

        // withCheckedThrowingContinuation's body runs synchronously (on this
        // actor, since call() is actor-isolated) and must register the
        // continuation in `pendingRequests` *before* the request goes out,
        // so a fast reply can never arrive and be dropped by deliver()
        // before anyone is listening for it. But the body itself cannot
        // `await`, and both the publish and the timeout race need to run
        // asynchronously after that registration -- this is the standard,
        // sanctioned pattern for bridging a callback-style registration
        // into async/await (see `withCheckedContinuation`'s own
        // documentation): spawn a task from within the body purely to
        // drive the publish/timeout sequence. Restructuring this as
        // `group.addTask` inside a task group here would not remove the
        // race it avoids -- both children of a task group start
        // concurrently with no ordering guarantee between them, so
        // "publish" could run before "register" runs, exactly the bug this
        // ordering exists to prevent.
        let response = try await withCheckedThrowingContinuation {
            (continuation: CheckedContinuation<Response, Error>) in
            pendingRequests[requestId] = continuation
            Task {
                let clock = ContinuousClock()
                let deadline = clock.now + Self.timeout
                // Publish, then keep re-publishing the identical request on
                // `retryInterval` until it is answered or the deadline
                // passes. The first attempt almost always predates DDS
                // discovery with the robot (see `retryInterval`), so the
                // attempt that actually gets through is typically a later
                // one -- with a single one-shot publish this call could only
                // ever time out.
                //
                // The deadline is checked *before* each publish, not after.
                // Checking after meant the sleep that landed exactly on the
                // deadline still sent one more request -- one with zero time
                // left to be answered, so it could only ever be wasted. For
                // ReleaseMode that is actively harmful: the client would
                // declare "no response, state unknown" and the caller would
                // exit having just put a fresh release on the wire that the
                // robot may act on a moment later.
                while clock.now < deadline {
                    do {
                        try await transport.publish(
                            request, topic: Self.requestTopic, qos: Self.requestQoS)
                    } catch {
                        failPending(requestId, error: error)
                        return
                    }
                    let remaining = deadline - clock.now
                    guard remaining > .zero else { break }
                    try? await Task.sleep(for: min(Self.retryInterval, remaining))
                    // Answered (or already failed) while we slept -- stop
                    // re-publishing rather than sending a pointless extra
                    // request to the robot.
                    guard isStillPending(requestId) else { return }
                }
                timeoutIfStillPending(requestId, apiId: apiId)
            }
        }

        guard response.header.status.code == 0 else {
            throw MotionSwitcherClientError(
                description: "motion_switcher request \(requestId) (api_id \(apiId)) failed with "
                    + "status code \(response.header.status.code)")
        }
        return response
    }
}
