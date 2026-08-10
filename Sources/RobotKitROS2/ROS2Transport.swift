import RobotKit
import SwiftROS2

public struct ROS2TransportError: Error, CustomStringConvertible {
    public let description: String
}

/// `MessageTransport` over real ROS 2 middleware.
///
/// Publishers are created lazily per topic and cached, so a control loop that
/// publishes every tick pays the setup cost once. Subscriptions are NOT
/// cached — each `subscribe` call creates a new underlying subscription, so
/// callers should subscribe once per topic and reuse the returned stream.
///
/// Every endpoint defaults to `.sensorData` (best-effort, volatile,
/// keep-last 10), which is right for the high-rate `lowstate`/`lowcmd`
/// streams but *not* for a request/response RPC channel. DDS reliability is
/// a "request/offered" matching policy: a reader whose reliability kind is
/// greater than the writer's never matches at all
/// (`rd_qos->reliability.kind > wr_qos->reliability.kind` in CycloneDDS's
/// `ddsi_qos_match_mask_p`, with BEST_EFFORT = 0 < RELIABLE = 1). A
/// best-effort writer is therefore invisible to any reliable reader on the
/// far end, so callers that need to be seen by an endpoint whose QoS they do
/// not control should publish with `.reliable*` and pay for it with the
/// `qos:` overloads below.
public actor ROS2Transport: MessageTransport {
    private let context: ROS2Context
    private let node: ROS2Node
    private var publishers: [String: Any] = [:]
    /// The QoS each cached publisher was created with. A DDS writer's QoS is
    /// immutable after creation and `ROS2Node` refuses a second writer on the
    /// same topic, so a later `publish` asking for *different* QoS on an
    /// already-created topic cannot be honoured — surface that as an error
    /// rather than silently publishing at the first caller's QoS.
    private var publisherQoS: [String: QoSProfile] = [:]

    public init(
        nodeName: String, transport: TransportConfig, distro: ROS2Distro = .humble
    ) async throws {
        self.context = try await ROS2Context(transport: transport, distro: distro)
        self.node = try await context.createNode(name: nodeName)
    }

    public func publish<M: ROS2Message>(_ message: M, topic: String) async throws {
        try await publish(message, topic: topic, qos: .sensorData)
    }

    /// Publish with an explicit QoS profile.
    ///
    /// The profile is fixed at the moment the topic's publisher is first
    /// created; a later call for the same topic with a different profile
    /// throws rather than silently reusing the original writer.
    public func publish<M: ROS2Message>(_ message: M, topic: String, qos: QoSProfile) async throws {
        let publisher: ROS2Publisher<M>
        if let cached = publishers[topic] as? ROS2Publisher<M> {
            guard publisherQoS[topic] == qos else {
                throw ROS2TransportError(
                    description: "publisher for topic '\(topic)' already exists with a different QoS "
                        + "(\(publisherQoS[topic].map(String.init(describing:)) ?? "unknown")); "
                        + "a DDS writer's QoS cannot be changed after creation")
            }
            publisher = cached
        } else {
            publisher = try await node.createPublisher(M.self, topic: topic, qos: qos)
            publishers[topic] = publisher
            publisherQoS[topic] = qos
        }
        try publisher.publish(message)
    }

    public func subscribe<M: ROS2Message>(
        _ type: M.Type, topic: String
    ) async throws -> AsyncStream<M> {
        try await subscribe(type, topic: topic, qos: .sensorData)
    }

    /// Subscribe with an explicit QoS profile.
    public func subscribe<M: ROS2Message>(
        _ type: M.Type, topic: String, qos: QoSProfile
    ) async throws -> AsyncStream<M> {
        let subscription = try await node.createSubscription(M.self, topic: topic, qos: qos)
        return subscription.messages
    }

    public func shutdown() async {
        await context.shutdown()
    }
}
