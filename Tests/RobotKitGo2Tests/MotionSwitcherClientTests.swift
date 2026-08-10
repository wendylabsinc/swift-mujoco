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
/// ("", "") result, not an opaque JSON `dataCorrupted` error, so callers'
/// existing `guard name == "damping"` refusal is what the operator sees.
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
