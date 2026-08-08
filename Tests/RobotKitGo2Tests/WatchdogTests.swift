// Tests/RobotKitGo2Tests/WatchdogTests.swift
import Testing

@testable import RobotKitGo2

@Test func isNotStaleImmediatelyAfterConstruction() {
    let clock = 0.0
    let watchdog = Watchdog(timeout: 0.25, now: { clock })
    #expect(watchdog.isStale == false)
}

@Test func becomesStaleAfterTimeoutElapsesWithNoHeartbeat() {
    final class Clock { var value = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    clock.value = 0.3
    #expect(watchdog.isStale == true)
}

@Test func staysFreshExactlyAtTheTimeoutBoundary() {
    final class Clock { var value = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    clock.value = 0.25
    #expect(watchdog.isStale == false)  // "> timeout", not ">="
}

@Test func heartbeatResetsTheStaleClock() {
    final class Clock { var value = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    clock.value = 0.2
    watchdog.heartbeat()
    clock.value = 0.4
    #expect(watchdog.isStale == false)  // only 0.2s since the heartbeat at t=0.2
    clock.value = 0.46
    #expect(watchdog.isStale == true)  // 0.26s since heartbeat, past the 0.25s timeout
}

@Test func failsClosedWhenNowReturnsNaN() {
    final class Clock { var value: Double = 0.0 }
    let clock = Clock()
    let watchdog = Watchdog(timeout: 0.25, now: { clock.value })
    // Inject NaN: now() - lastHeartbeat will be NaN
    clock.value = Double.nan
    // NaN should be treated as stale (fail closed), not fresh (fail open)
    #expect(watchdog.isStale == true)
}
