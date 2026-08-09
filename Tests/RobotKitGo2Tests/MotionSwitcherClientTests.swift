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
