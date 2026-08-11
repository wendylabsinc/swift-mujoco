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

/// Unitree's CheckMode replies with an *empty* `data` string when no
/// motion-control service is active at all -- exactly the robot's state
/// right after a successful `releaseMode()`. That must surface as a clean
/// ("", "") result, not an opaque JSON `dataCorrupted` error.
///
/// Callers read this as "already released, no ReleaseMode needed", so it
/// carries real weight: see `checkModeThrowsRatherThanReportingNoModeForAMalformedReply`
/// for the reply shape that must NOT be collapsed into it.
@Test func checkModeReturnsEmptyModeWhenNoModeIsActive() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_empty_test", transport: .ddsMulticast(domainId: 93))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let response = Response(
                header: ResponseHeader(identity: request.header.identity, status: ResponseStatus(code: 0)),
                data: "")
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    let (form, name) = try await client.checkMode()
    responderTask.cancel()

    #expect(form == "")
    #expect(name == "")
    await transport.shutdown()
}

/// A reply that carries data but isn't the expected `{"name":...,"form":...}`
/// shape must be an error, not silently reported as ("", "").
///
/// The two states are read very differently by callers: ("", "") means "no
/// motion service is active, the robot is already released, it is safe to
/// start publishing LowCmd", while a garbled reply means the switcher's
/// state is simply unknown. Collapsing the second into the first would let
/// a tool take over the motors believing a release had happened when
/// nothing of the sort was established.
@Test func checkModeThrowsRatherThanReportingNoModeForAMalformedReply() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_malformed_test", transport: .ddsMulticast(domainId: 102))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    await withTaskGroup(of: Void.self) { group in
        defer { group.cancelAll() }
        group.addTask {
            for await request in requests {
                let response = Response(
                    header: ResponseHeader(
                        identity: request.header.identity, status: ResponseStatus(code: 0)),
                    data: "<html>not the JSON you were looking for</html>")
                try? await transport.publish(response, topic: "api/motion_switcher/response")
            }
        }

        await #expect(throws: MotionSwitcherClientError.self) {
            try await client.checkMode()
        }
    }
    await transport.shutdown()
}

/// The persistent-reader-task design exists so a second call on the same
/// client reuses one DDS subscription instead of leaking another. This is
/// also exactly how both real executables use it: `checkMode()` then
/// `releaseMode()`, on one instance.
@Test func twoSequentialCallsOnOneClientBothSucceed() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_sequential_test", transport: .ddsMulticast(domainId: 94))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            // Handles both request types: CheckMode wants a JSON body,
            // ReleaseMode ignores `data` entirely.
            let response = Response(
                header: ResponseHeader(identity: request.header.identity, status: ResponseStatus(code: 0)),
                data: "{\"name\":\"damping\",\"form\":\"sport\"}")
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    let (form, name) = try await client.checkMode()
    #expect(form == "sport")
    #expect(name == "damping")
    // The second call must not hang, throw, or need its own subscription.
    try await client.releaseMode()

    responderTask.cancel()
    await transport.shutdown()
}

/// Two sequential calls must carry distinct, incrementing request ids, so a
/// late response to an already-timed-out call can never be misdelivered to
/// a later, unrelated one. The responder echoes the id it received back in
/// CheckMode's `name` field.
@Test func sequentialCallsUseDistinctIncrementingRequestIds() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_reqid_test", transport: .ddsMulticast(domainId: 95))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let response = Response(
                header: ResponseHeader(identity: request.header.identity, status: ResponseStatus(code: 0)),
                data: "{\"name\":\"\(request.header.identity.id)\",\"form\":\"echo\"}")
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    let (_, firstId) = try await client.checkMode()
    let (_, secondId) = try await client.checkMode()
    responderTask.cancel()

    #expect(firstId != secondId)
    let first = try #require(Int64(firstId))
    let second = try #require(Int64(secondId))
    #expect(second == first + 1)
    await transport.shutdown()
}

/// With no responder at all, a call must fail with MotionSwitcherClientError
/// once the client's own 5s timeout elapses -- not hang forever, and not
/// wedge the shared response reader for later calls.
@Test func callTimesOutWithNoResponder() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_timeout_test", transport: .ddsMulticast(domainId: 96))
    let client = MotionSwitcherClient(transport: transport)

    let clock = ContinuousClock()
    let start = clock.now
    await #expect(throws: MotionSwitcherClientError.self) {
        _ = try await client.checkMode()
    }
    let elapsed = clock.now - start
    // Roughly the client's 5s timeout: it must actually have waited (not
    // failed instantly for some unrelated reason) and must not have waited
    // wildly longer.
    #expect(elapsed > .seconds(4))
    #expect(elapsed < .seconds(15))
    await transport.shutdown()
}

/// Regression test for the live-hardware failure where `checkMode()` got
/// zero response and timed out, while `go2-observe` on the same domain and
/// transport read LowState fine.
///
/// DDS reliability is a request/offered matching policy: CycloneDDS refuses
/// to pair a reader with a writer when
/// `rd_qos->reliability.kind > wr_qos->reliability.kind`
/// (BEST_EFFORT = 0 < RELIABLE = 1). A best-effort request writer -- which
/// is what `ROS2Transport`'s `.sensorData` default produces, and what this
/// client used to publish with -- is therefore *invisible* to any reliable
/// reader on the far end, which is exactly what Unitree's own working
/// `unitree_ros2` client creates (`rclcpp::QoS(1)` on both endpoints of
/// this topic pair). This test stands in for that robot: a responder whose
/// request subscription is RELIABLE. It only ever sees a request if the
/// client publishes reliably too.
@Test func requestReachesAReliableResponder() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_reliable_test", transport: .ddsMulticast(domainId: 97))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(
        Request.self, topic: "api/motion_switcher/request",
        qos: QoSProfile(reliability: .reliable, durability: .volatile, history: .keepLast(1)))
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

/// Regression test for the other half of the same live failure: the client
/// used to publish its request exactly once, immediately after
/// `ROS2Transport.publish` lazily created the DDS writer. DDS delivers
/// nothing until writer and reader have *matched* through discovery, and a
/// volatile sample written before that match is dropped silently -- so the
/// one and only request could never arrive and the call could only time out.
///
/// Here the responder deliberately does not exist when the call starts and
/// only appears a second later, standing in for discovery latency against a
/// real robot. Passing requires the client to keep re-publishing.
@Test func requestIsRetriedUntilAResponderExists() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_retry_test", transport: .ddsMulticast(domainId: 98))
    let client = MotionSwitcherClient(transport: transport)

    let responderTask = Task {
        try await Task.sleep(for: .seconds(1))
        let requests = try await transport.subscribe(
            Request.self, topic: "api/motion_switcher/request")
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

/// A publisher's QoS is fixed when its DDS writer is created and cannot be
/// changed afterwards, so `ROS2Transport`'s per-topic publisher cache must
/// refuse a second, differently-configured request for the same topic
/// rather than silently handing back the original writer. Without this the
/// reliable request writer above could be silently downgraded to
/// best-effort by any earlier `.sensorData` publish on the same topic --
/// re-introducing exactly the bug the previous test guards.
@Test func publishingOneTopicAtTwoDifferentQoSProfilesIsRejected() async throws {
    let transport = try await ROS2Transport(
        nodeName: "ros2_transport_qos_test", transport: .ddsMulticast(domainId: 99))

    try await transport.publish(Request(), topic: "api/motion_switcher/request", qos: .sensorData)
    await #expect(throws: ROS2TransportError.self) {
        try await transport.publish(
            Request(), topic: "api/motion_switcher/request",
            qos: QoSProfile(reliability: .reliable, durability: .volatile, history: .keepLast(1)))
    }
    await transport.shutdown()
}

/// A genuinely terminal error code must still fail the call. 7008 is
/// `UT_SWITCH_ERR_EXEC_RELEASE` ("release cmd execute error.") from
/// `unitree_sdk2`'s `motion_switcher_error.hpp` -- the switcher tried and
/// failed, which is final. This deliberately does *not* use 7002
/// (`UT_SWITCH_ERR_BUSY`), which is not terminal and is handled by
/// `releaseModeWaitsThroughBusyRepliesForTheRealAnswer` below.
@Test func releaseModeThrowsOnNonZeroStatusCode() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_error_test", transport: .ddsMulticast(domainId: 92))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let response = Response(
                header: ResponseHeader(identity: request.header.identity, status: ResponseStatus(code: 7008)))
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    await #expect(throws: MotionSwitcherClientError.self) {
        try await client.releaseMode()
    }
    responderTask.cancel()
    await transport.shutdown()
}

/// Tallies the requests a fake switcher has seen, keyed by request id, so a
/// responder closure can vary its reply by attempt number and a test can
/// assert how many attempts (and how many *distinct* ids) actually arrived.
private actor RequestTally {
    private var countsById: [Int64: Int] = [:]

    /// Records one more sighting of `id` and returns its new attempt number
    /// (1 for the first request carrying that id).
    func record(_ id: Int64) -> Int {
        let attempt = (countsById[id] ?? 0) + 1
        countsById[id] = attempt
        return attempt
    }

    var distinctIdCount: Int { countsById.count }
    var totalRequestCount: Int { countsById.values.reduce(0, +) }
}

/// A BUSY reply must not be mistaken for the call's answer.
///
/// Because retries re-publish the *identical* request (same `identity.id`)
/// every 250ms, and a real ReleaseMode can take seconds -- Unitree's own
/// `go2_stand_example.cpp` allows it 10s and spaces its own retries 5s apart
/// -- attempt #2 can easily land while attempt #1 is still executing. The
/// switcher answers that with `UT_SWITCH_ERR_BUSY` (7002, "switcher is
/// busy.", per `unitree_sdk2`'s `motion_switcher_error.hpp`), carrying the
/// same id. Resolving the call on it would make `releaseMode()` throw while
/// the release was still succeeding, and `go2-hardware-bringup` would print
/// "robot's onboard motion control state is now unknown" and exit -- the real
/// `code == 0` reply then arriving with no pending entry left to match.
///
/// This responder replies BUSY to the first two attempts and success to the
/// third, exactly that sequence. `releaseMode()` must ride through the BUSY
/// replies and return normally.
@Test func releaseModeWaitsThroughBusyRepliesForTheRealAnswer() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_busy_test", transport: .ddsMulticast(domainId: 100))
    let client = MotionSwitcherClient(transport: transport)

    let tally = RequestTally()
    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let attempt = await tally.record(request.header.identity.id)
            let code: Int32 = attempt <= 2 ? 7002 : 0
            let response = Response(
                header: ResponseHeader(
                    identity: request.header.identity, status: ResponseStatus(code: code)))
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    // Must not throw: the two BUSY replies are "still working on it", not an
    // answer, so the call stays pending until the third attempt's code 0.
    try await client.releaseMode()
    responderTask.cancel()

    // The retries were retries of one logical call, not new ones -- which is
    // precisely why a BUSY reply cannot be attributed to a different request.
    #expect(await tally.distinctIdCount == 1)
    #expect(await tally.totalRequestCount >= 3)
    await transport.shutdown()
}

/// The flip side: a switcher that is *always* busy must never resolve the
/// call -- BUSY is not an answer, so the call has to run to its timeout --
/// and the resulting error must say the switcher stayed busy rather than
/// claiming silence. An operator told "no response" would go hunting a
/// network or DDS-discovery fault that isn't there; "stayed busy" points at
/// the real cause (e.g. the documented ~10s post-ReleaseMode cooldown, which
/// also answers 7002).
@Test func releaseModeTimesOutWithABusyDiagnosticWhenTheSwitcherNeverFrees() async throws {
    let transport = try await ROS2Transport(
        nodeName: "motion_switcher_always_busy_test", transport: .ddsMulticast(domainId: 101))
    let client = MotionSwitcherClient(transport: transport)

    let requests = try await transport.subscribe(Request.self, topic: "api/motion_switcher/request")
    let responderTask = Task {
        for await request in requests {
            let response = Response(
                header: ResponseHeader(
                    identity: request.header.identity, status: ResponseStatus(code: 7002)))
            try? await transport.publish(response, topic: "api/motion_switcher/response")
        }
    }

    let clock = ContinuousClock()
    let start = clock.now
    let error = await #expect(throws: MotionSwitcherClientError.self) {
        try await client.releaseMode()
    }
    let elapsed = clock.now - start
    responderTask.cancel()

    // It must have waited out the full timeout, not resolved on a BUSY --
    // and, symmetrically with callTimesOutWithNoResponder above, must not
    // have waited wildly longer: a regression that broke the timeout logic
    // should fail this test with a clear message instead of wedging CI.
    #expect(elapsed > .seconds(4))
    #expect(elapsed < .seconds(15))
    #expect(error?.description.contains("stayed busy") == true)
    await transport.shutdown()
}
