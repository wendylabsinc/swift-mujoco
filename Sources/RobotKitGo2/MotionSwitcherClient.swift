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
