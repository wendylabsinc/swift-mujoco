// Tests/RobotKitGo2Tests/MotionControlWatchTests.swift
import Testing

@testable import RobotKitGo2

private struct WatchError: Error {}

/// The state the tool works in for the whole run: released, nothing else
/// holding the motors.
@Test func anEmptyModeMeansNothingHasReclaimedTheMotors() {
    #expect(MotionControlWatch.decide(.success((form: "", name: ""))) == .continueRunning)
}

/// The condition this watch exists for. Observed on a real Go2: something
/// took the motors back mid-run and the tool kept publishing LowCmd into
/// the contest, silently, because it only ever checked at startup.
@Test func anyNonEmptyModeMeansTheMotorsWereReclaimed() {
    #expect(
        MotionControlWatch.decide(.success((form: "0", name: "mcf")))
            == .reclaimed(serviceName: "mcf"))
    #expect(
        MotionControlWatch.decide(.success((form: "sport", name: "normal")))
            == .reclaimed(serviceName: "normal"))
}

/// A failed query is not evidence of reclamation. Aborting a walking robot
/// on a transient RPC timeout would be worse than the problem this solves,
/// and loss of comms is already covered by the LowState watchdog.
@Test func aFailedQueryDoesNotAbortTheRun() {
    #expect(MotionControlWatch.decide(.failure(WatchError())) == .continueRunning)
}

/// The service name has to survive into the decision, because the operator
/// message names what came back -- "mcf" and "normal" mean different
/// things to whoever is standing next to the robot.
@Test func theReclaimingServiceNameIsCarriedIntoTheDecision() {
    guard case .reclaimed(let name) = MotionControlWatch.decide(.success((form: "0", name: "ai")))
    else {
        Issue.record("expected .reclaimed")
        return
    }
    #expect(name == "ai")
}

/// Whitespace-only is treated as empty: the switcher reporting " " is not
/// a service holding the motors, and aborting on it would be a false stop.
@Test func aWhitespaceOnlyModeIsTreatedAsEmpty() {
    #expect(MotionControlWatch.decide(.success((form: "", name: "   "))) == .continueRunning)
}
