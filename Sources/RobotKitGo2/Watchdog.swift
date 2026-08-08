// Sources/RobotKitGo2/Watchdog.swift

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

    /// A monotonic time source shared by every `Watchdog` that doesn't
    /// inject its own `now`. Anchored once, at first use, to an arbitrary
    /// reference instant — `ContinuousClock` is non-decreasing regardless of
    /// wall-clock adjustments (NTP corrections, timezone/DST changes),
    /// unlike `Date().timeIntervalSinceReferenceDate`, which a caller could
    /// otherwise silently reinherit by omitting `now:`.
    private static let clock = ContinuousClock()
    private static let referenceInstant = clock.now

    // `public`, not `private`: a default-argument expression on a `public`
    // initializer is type-checked in the caller's context, which (even for
    // callers outside this module) requires every symbol it references to
    // be at least as visible as the initializer itself. This doesn't
    // enlarge `Watchdog`'s API shape — `init(timeout:now:)` is unchanged —
    // it just exposes the default clock implementation alongside it.
    public static func monotonicSeconds() -> Double {
        let elapsed = clock.now - referenceInstant
        return Double(elapsed.components.seconds) + Double(elapsed.components.attoseconds) / 1e18
    }

    /// `now` is injectable so tests can control elapsed time directly
    /// rather than sleeping in real wall-clock time. Defaults to a
    /// monotonic clock, not wall-clock time — a wall-clock step (e.g. an
    /// NTP correction) must never be able to corrupt elapsed-time math here.
    public init(timeout: Double, now: @escaping () -> Double = { Watchdog.monotonicSeconds() }) {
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
