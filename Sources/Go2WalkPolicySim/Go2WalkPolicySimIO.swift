// Sources/Go2WalkPolicySim/Go2WalkPolicySimIO.swift
import Go2WalkPolicy
import RobotKit
import RobotKitGo2
import RobotKitSim
import SimHarness

/// Plumbs a `Go2Simulator` into `Go2WalkPolicyControlLoop` as its
/// observation source and command sink, and records the episode as a
/// `Trace` on the way past.
///
/// This is the sim half of "one control loop, two I/O sources". It contains
/// no control logic whatsoever -- no phases, no gains, no transitions. Its
/// entire job is: read a `LowState`, hand a `LowCmd` to MuJoCo, advance
/// physics, and write down what happened.
///
/// Commands go through `Go2Adapter.lowCmd(from:)` -- the same single place
/// vendor semantics live for `go2-walk-policy-real` -- rather than
/// hand-building a `LowCmd`, so this sim proof is exercised against the same
/// command stream real hardware would see.
final class Go2WalkPolicySimIO: Go2WalkPolicyControlIO {
    private static let controlPeriodSeconds = Go2WalkPolicyAction.controlPeriodSeconds

    private let simulator: Go2Simulator
    private let adapter = Go2Adapter()
    private let maxSteps: Int

    /// N executed control steps produce N+1 recorded state boundaries:
    /// state_0 straight out of reset, state_1 after the first physics step,
    /// ..., state_N after the last. `send` appends one tick per executed
    /// step using the PRE-step boundary; `finish` appends the missing final
    /// boundary, wherever the episode actually ended. With N+1 ticks total,
    /// `trace.startBasePosition`/`endBasePosition` land on exactly the same
    /// instants the runner's scalar fields are measured at -- by
    /// construction, not by coincidence.
    private(set) var ticks: [Trace.Tick] = []
    private(set) var step = 0

    /// The state `nextObservation` last read, reused by `send` so every field
    /// of a tick is a coherent snapshot of the whole robot at the same
    /// instant -- taken before that step's command has had any physical
    /// effect.
    private var currentState: LowState?
    private var currentGravity: (Double, Double, Double)?

    /// The PD target most recently applied, so the terminal tick can report
    /// the command still in effect when the episode ended -- a PD target
    /// holds until superseded, so repeating it is physically true, not a
    /// guess.
    private var lastCommandedPositions: [Double]?
    private var lastCommandedKp: Double = 0
    private var lastCommandedKd: Double = 0

    init(simulator: Go2Simulator, maxSteps: Int) {
        self.simulator = simulator
        self.maxSteps = maxSteps
    }

    private var time: Double { Double(step) * Self.controlPeriodSeconds }

    func nextObservation() async -> Go2WalkPolicyIOEvent {
        guard step < maxSteps else { return .abort(.episodeBudgetExhausted) }
        let state = simulator.lowState()
        currentState = state
        currentGravity = projectedGravity(orientation: orientationTuple(of: state))
        return .observation(
            adapter.observation(from: state, stamp: RobotTime(seconds: time)), now: time)
    }

    func send(_ command: Go2WalkPolicyControlCommand) async -> Go2WalkPolicySendOutcome {
        guard let state = currentState, let gravity = currentGravity else {
            preconditionFailure("Go2WalkPolicySimIO.send called before nextObservation")
        }
        // Captured before this step's physics runs, matching every other
        // field in this tick. For step 0 this is exactly the reset pose the
        // runner measured `startX` from, so `trace.startBasePosition` agrees
        // with it with no special case.
        // Explicit type: a bare array literal would infer `[Double]`
        // (a heap Array), not the fixed-size inline storage.
        let basePositionBeforeStep: [3 of Double] = [
            simulator.baseHorizontalPosition.x, simulator.baseHorizontalPosition.y,
            simulator.baseHeight]

        simulator.applyLowCmd(adapter.lowCmd(from: command.robotCommand))
        lastCommandedPositions = command.positions
        lastCommandedKp = command.kp
        lastCommandedKd = command.kd

        ticks.append(
            tick(
                time: time, state: state, gravity: gravity, basePosition: basePositionBeforeStep,
                commandedPositions: command.positions, commandedKp: command.kp,
                commandedKd: command.kd))

        for _ in 0..<Go2Simulator.controlDecimation {
            simulator.step()
        }
        step += 1
        return .delivered
    }

    /// Simulated time advances inside `send`; there is nothing to wait for.
    func waitForNextTick() async {}

    /// Appends the final state boundary. Called once, after the driver
    /// returns, whichever way the episode ended.
    func finish() {
        let state = simulator.lowState()
        ticks.append(
            tick(
                time: time, state: state,
                gravity: projectedGravity(orientation: orientationTuple(of: state)),
                basePosition: [
                    simulator.baseHorizontalPosition.x, simulator.baseHorizontalPosition.y,
                    simulator.baseHeight],
                // Repeats the last PD target actually applied. The
                // `commandedKp == 0 && commandedKd == 0` sentinel this falls
                // back to when no command was EVER applied is documented on
                // `Trace.Tick` itself.
                commandedPositions: lastCommandedPositions
                    ?? (0..<12).map { Double(state.motorState[$0].q) },
                commandedKp: lastCommandedPositions == nil ? 0 : lastCommandedKp,
                commandedKd: lastCommandedPositions == nil ? 0 : lastCommandedKd))
    }

    private func orientationTuple(of state: LowState) -> (Double, Double, Double, Double) {
        (
            Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
            Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])
        )
    }

    private func tick(
        time: Double, state: LowState, gravity: (Double, Double, Double),
        basePosition: [3 of Double], commandedPositions: [Double], commandedKp: Double,
        commandedKd: Double
    ) -> Trace.Tick {
        Trace.Tick(
            time: time,
            jointPositions: (0..<12).map { Double(state.motorState[$0].q) },
            jointVelocities: (0..<12).map { Double(state.motorState[$0].dq) },
            commandedPositions: commandedPositions,
            commandedKp: commandedKp, commandedKd: commandedKd,
            basePosition: basePosition,
            projectedGravity: [gravity.0, gravity.1, gravity.2],
            orientation: [
                Double(state.imuState.quaternion[0]), Double(state.imuState.quaternion[1]),
                Double(state.imuState.quaternion[2]), Double(state.imuState.quaternion[3])],
            angularVelocity: [
                Double(state.imuState.gyroscope[0]), Double(state.imuState.gyroscope[1]),
                Double(state.imuState.gyroscope[2])],
            footContacts: (0..<4).map { state.footForce[$0] > 1 },
            footForces: state.footForce.map { Double($0) })
    }
}
