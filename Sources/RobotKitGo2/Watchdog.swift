// Sources/RobotKitGo2/Watchdog.swift
import Foundation

/// Detects when incoming robot state has gone stale — no new update within
/// `timeout` seconds — so a control loop can stop commanding rather than
/// continuing to act on old information. A second, independent layer
/// alongside whatever command-timeout behavior the real robot's own
/// firmware has; this codebase's own protection should not depend on
/// firmware behavior it did not itself verify.
public final class Watchdog {
    public let timeout: Double
    private var lastHeartbeat: Double
    private let now: () -> Double

    /// `now` is injectable so tests can control elapsed time directly
    /// rather than sleeping in real wall-clock time.
    public init(timeout: Double, now: @escaping () -> Double = { Date().timeIntervalSinceReferenceDate }) {
        precondition(timeout > 0, "Watchdog: timeout must be positive, got \(timeout)")
        self.timeout = timeout
        self.now = now
        self.lastHeartbeat = now()
    }

    /// Call every time a new state update arrives.
    public func heartbeat() {
        lastHeartbeat = now()
    }

    /// `true` once more than `timeout` seconds have passed since the last
    /// `heartbeat()` call (or since construction, if none has happened yet).
    public var isStale: Bool {
        !(now() - lastHeartbeat <= timeout)
    }
}
