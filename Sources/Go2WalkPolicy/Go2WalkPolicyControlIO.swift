// Sources/Go2WalkPolicy/Go2WalkPolicyControlIO.swift
import RobotKit

/// A reason the *environment* — not the control sequence — ended the run.
///
/// Everything here is reported by a `Go2WalkPolicyControlIO`, because
/// everything here is a property of where observations come from and where
/// commands go. `Go2WalkPolicyControlLoop` never learns which of these can
/// even occur.
///
/// As with `Go2WalkPolicyControlStop`, every one of these means *stop
/// publishing*. Nothing further is sent: not a zero-torque command, not a
/// safe pose.
public enum Go2WalkPolicyControlAbort: Sendable, Equatable {
    /// A human asked for the run to stop (Ctrl-C).
    case operatorInterrupt
    /// A motion-control service took the motors back mid-run. Stopping beats
    /// contesting them.
    case motionControlReclaimed(serviceName: String)
    /// Robot state stopped arriving (the `LowState` watchdog).
    case stateStale
    /// Robot state never arrived at all.
    case stateUnavailable(String)
    /// Commands stopped reaching the robot.
    case publishFailures(count: Int)
    /// A simulated episode reached its step budget. Not a failure.
    case episodeBudgetExhausted
}

public enum Go2WalkPolicyIOEvent: Sendable {
    /// A fresh observation, plus the monotonic seconds it was taken at. The
    /// time is passed alongside rather than read back off
    /// `RobotObservation.stamp` so a driver's clock reaches the loop with no
    /// nanosecond round-trip: a simulated `step * 0.02` must arrive as
    /// exactly that value.
    case observation(RobotObservation, now: Double)
    case abort(Go2WalkPolicyControlAbort)
}

public enum Go2WalkPolicySendOutcome: Sendable, Equatable {
    /// The command reached the robot. Phase clocks advance on this.
    case delivered
    /// This one command did not get through, but the run continues.
    case dropped
    case abort(Go2WalkPolicyControlAbort)
}

/// Where observations come from and where commands go — the *only* thing
/// that differs between running the walk policy in simulation and running it
/// on hardware.
///
/// The sim conformer owns a `Go2Simulator` and the trace recorder; the
/// hardware conformer owns a DDS transport, the `LowState` watchdog, the
/// Ctrl-C flag and the motion-control reclaim watch. Neither owns any part
/// of the control sequence.
///
/// Deliberately class-bound: every conformer is a stateful pump, and the
/// driver mutates it across `await` points.
public protocol Go2WalkPolicyControlIO: AnyObject {
    /// Blocks until robot state is available, or until something makes
    /// continuing unsafe.
    func nextObservation() async -> Go2WalkPolicyIOEvent

    /// Applies one command to the robot (or the simulator).
    func send(_ command: Go2WalkPolicyControlCommand) async -> Go2WalkPolicySendOutcome

    /// Paces the control rate. Hardware sleeps; a simulator returns
    /// immediately, having already advanced its own physics in `send`.
    func waitForNextTick() async
}

/// Why a run ended, and how far it got.
public struct Go2WalkPolicyControlResult: Sendable, Equatable {
    public enum Reason: Sendable, Equatable {
        /// The control sequence itself decided to stop.
        case stopped(Go2WalkPolicyControlStop)
        /// The environment ended the run.
        case aborted(Go2WalkPolicyControlAbort)
    }

    public let reason: Reason
    /// Number of control ticks whose command was handed to the I/O source.
    public let ticksExecuted: Int
    public let finalPhase: Go2WalkPolicyPhase

    public init(reason: Reason, ticksExecuted: Int, finalPhase: Go2WalkPolicyPhase) {
        self.reason = reason
        self.ticksExecuted = ticksExecuted
        self.finalPhase = finalPhase
    }

    /// `Go2WalkPolicyFallDetector` ended this run.
    public var fell: Bool { reason == .stopped(.fell) }
}

/// Pumps a `Go2WalkPolicyControlLoop` against a `Go2WalkPolicyControlIO`
/// until one of them says stop.
///
/// This is the whole control loop, and it is deliberately the only one: a
/// driver executable's job is to build the I/O source, call this, and report
/// the result. Nothing here decides what the robot should do.
public enum Go2WalkPolicyControlDriver {
    public static func run<IO: Go2WalkPolicyControlIO>(
        io: IO, loop: Go2WalkPolicyControlLoop
    ) async -> Go2WalkPolicyControlResult {
        var ticksExecuted = 0
        while true {
            switch await io.nextObservation() {
            case .abort(let abort):
                return Go2WalkPolicyControlResult(
                    reason: .aborted(abort), ticksExecuted: ticksExecuted, finalPhase: loop.phase)

            case .observation(let observation, let now):
                switch loop.tick(observation: observation, now: now) {
                case .stop(let stop):
                    // No final command. The robot holds its last commanded
                    // targets until its own firmware timeout, which is the
                    // documented operator-facing behaviour.
                    return Go2WalkPolicyControlResult(
                        reason: .stopped(stop), ticksExecuted: ticksExecuted,
                        finalPhase: loop.phase)

                case .command(let command):
                    switch await io.send(command) {
                    case .delivered:
                        loop.noteCommandDelivered(command, at: now)
                    case .dropped:
                        break
                    case .abort(let abort):
                        return Go2WalkPolicyControlResult(
                            reason: .aborted(abort), ticksExecuted: ticksExecuted,
                            finalPhase: loop.phase)
                    }
                    ticksExecuted += 1
                }
            }
            await io.waitForNextTick()
        }
    }
}
