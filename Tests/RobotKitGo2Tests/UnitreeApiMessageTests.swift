import SwiftROS2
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
