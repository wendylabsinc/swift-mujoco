// Tests/Go2WalkPolicyTests/Go2WalkPolicyControlLoopTests.swift
import RobotKit
import RobotKitGo2
import Testing

@testable import Go2WalkPolicy

// The control sequence these tests cover used to live inside
// `go2-walk-policy-real/main.swift` and, separately, inside
// `Go2WalkPolicySimRunner` -- an executable with no test target, and a
// MuJoCo-dependent runner that could only be exercised end-to-end against a
// physics model. Neither could answer "what does the loop do at the
// stand-up/ramp handover?" without a robot or a simulator. It is now one
// type with no I/O, so it can be asked directly.

// MARK: - Fixtures

/// A network with the smallest layer shapes `Go2WalkPolicyNetwork.act` will
/// accept, so a few hundred control ticks cost microseconds instead of
/// gigaflops. Every weight is zero; `actionBias` is the constant raw action
/// each of the 12 outputs then produces, which makes the joint targets an
/// exact, hand-computable function of `Go2WalkPolicyAction`.
private func constantActionNetwork(actionBias: Float) -> Go2WalkPolicyNetwork {
    func layer(inputDim: Int, outputDim: Int, bias: Float = 0) -> Go2WalkPolicyLinear {
        Go2WalkPolicyLinear(
            weight: Array(
                repeating: [Float](repeating: 0, count: inputDim), count: outputDim),
            bias: [Float](repeating: bias, count: outputDim))
    }
    return Go2WalkPolicyNetwork(
        adaptationLayer1: layer(inputDim: 2100, outputDim: 1),
        adaptationLayer2: layer(inputDim: 1, outputDim: 1),
        adaptationLayer3: layer(inputDim: 1, outputDim: 2),
        actorLayer1: layer(inputDim: 2102, outputDim: 1),
        actorLayer2: layer(inputDim: 1, outputDim: 1),
        actorLayer3: layer(inputDim: 1, outputDim: 1),
        actorLayer4: layer(inputDim: 1, outputDim: 12, bias: actionBias))
}

/// The policy's own default stance, in `Go2JointMap.unitreeOrder` — a
/// believable measured pose.
private let defaultUnitreePose: [Double] = Go2WalkPolicyJointOrder
    .toUnitreeOrder(Go2WalkPolicyAction.defaultJointPositions).map { Double($0) }

private func observation(
    positions: [Double] = defaultUnitreePose,
    velocities: [Double] = [Double](repeating: 0, count: 12),
    orientation: (Double, Double, Double, Double) = (1, 0, 0, 0),
    at seconds: Double = 0
) -> RobotObservation {
    RobotObservation(
        stamp: RobotTime(seconds: seconds),
        joints: zip(positions, velocities).map {
            JointReading(position: $0, velocity: $1, effort: 0)
        },
        imu: IMUReading(
            orientation: orientation, angularVelocity: (0, 0, 0), linearAcceleration: (0, 0, 0)),
        contacts: (0..<4).map { _ in ContactReading(normalForce: 40, inContact: true) })
}

/// A 90-degree roll: projected gravity lands in the body's y axis, so its z
/// component is ~0 — well past `Go2WalkPolicyFallDetector`'s 45-degree
/// threshold.
private let fallenOrientation: (Double, Double, Double, Double) = (
    0.7071067811865476, 0.7071067811865476, 0, 0
)

/// Drives a loop at the policy's own control period, confirming delivery of
/// every command — i.e. exactly what a healthy I/O source does.
private struct Ticker {
    let loop: Go2WalkPolicyControlLoop
    var index = 0
    var orientation: (Double, Double, Double, Double) = (1, 0, 0, 0)
    var measuredPositions: [Double] = defaultUnitreePose

    var now: Double { Double(index) * Go2WalkPolicyAction.controlPeriodSeconds }

    mutating func next() -> Go2WalkPolicyControlDecision {
        let decision = loop.tick(
            observation: observation(
                positions: measuredPositions, orientation: orientation, at: now),
            now: now)
        if case .command(let command) = decision {
            loop.noteCommandDelivered(command, at: now)
        }
        index += 1
        return decision
    }

    /// Runs `count` ticks, trapping if any of them stops the loop.
    @discardableResult
    mutating func run(_ count: Int) -> [Go2WalkPolicyControlCommand] {
        (0..<count).map { _ in
            guard case .command(let command) = next() else {
                Issue.record("loop stopped early at tick \(index)")
                return Go2WalkPolicyControlCommand(
                    phase: .policy, positions: [], kp: 0, kd: 0, stamp: RobotTime(seconds: 0))
            }
            return command
        }
    }
}

private func hardwareLoop(
    walkDuration: Double? = nil, commandedSpeed: Float = Go2WalkPolicyGaitCommand.cruiseXVelocity,
    actionBias: Float = 0
) -> Go2WalkPolicyControlLoop {
    Go2WalkPolicyControlLoop(
        network: constantActionNetwork(actionBias: actionBias),
        configuration: Go2WalkPolicyControlConfiguration(
            preamble: .standUpThenSoftStart(rampDuration: 3.0),
            commandedSpeed: commandedSpeed, walkDuration: walkDuration))
}

private func simLoop(
    walkDuration: Double? = nil, commandedSpeed: Float = Go2WalkPolicyGaitCommand.cruiseXVelocity,
    actionBias: Float = 0
) -> Go2WalkPolicyControlLoop {
    Go2WalkPolicyControlLoop(
        network: constantActionNetwork(actionBias: actionBias),
        configuration: Go2WalkPolicyControlConfiguration(
            preamble: .none, commandedSpeed: commandedSpeed, walkDuration: walkDuration))
}

private let controlPeriod = Go2WalkPolicyAction.controlPeriodSeconds

// MARK: - Phase sequencing

/// The whole point of the extraction: stand-up -> soft-start -> policy is one
/// sequence, in one place, with the durations both drivers used.
@Test func hardwarePreambleRunsStandUpThenRampThenPolicy() {
    var ticker = Ticker(loop: hardwareLoop())
    #expect(ticker.loop.phase == .standingUp)

    // Go2StandUpSequence is 1.0 + 1.0 + 2.0 = 4.0s at 50Hz.
    let standUp = ticker.run(200)
    #expect(standUp.allSatisfy { $0.phase == .standingUp })
    #expect(standUp.allSatisfy { $0.kp == Go2StandUpSequence.kp && $0.kd == Go2StandUpSequence.kd })

    // 3.0s of soft-start ramp.
    let ramp = ticker.run(150)
    #expect(ramp.allSatisfy { $0.phase == .softStart })
    // kd stays paired with the stand-up's gains for the whole ramp: dropping
    // it while kp is still near 60 is a stiffness/damping pairing that has
    // never existed on this robot.
    #expect(ramp.allSatisfy { $0.kd == Go2StandUpSequence.kd })
    #expect(ramp[0].kp == Go2StandUpSequence.kp)
    #expect(ramp[ramp.count - 1].kp < Go2StandUpSequence.kp)
    #expect(ramp[ramp.count - 1].kp > Go2WalkPolicyAction.pdGainKp)

    let policy = ticker.run(3)
    #expect(policy.allSatisfy { $0.phase == .policy })
    #expect(policy.allSatisfy { $0.kp == Go2WalkPolicyAction.pdGainKp })
    #expect(policy.allSatisfy { $0.kd == Go2WalkPolicyAction.pdGainKd })
}

/// The soft-start ramp's target is the policy's own default pose, so the
/// handover into the policy is not a position step.
@Test func softStartRampEndsAtThePolicysDefaultPose() {
    var ticker = Ticker(loop: hardwareLoop())
    ticker.run(200)
    let ramp = ticker.run(150)

    let last = ramp[ramp.count - 1]
    for (actual, expected) in zip(last.positions, defaultUnitreePose) {
        #expect(abs(actual - expected) < 0.02)
    }
}

/// A sim episode has nothing to stand up from — this is the ONE configured
/// difference between the two drivers.
@Test func noPreambleStartsUnderPolicyControlImmediately() {
    var ticker = Ticker(loop: simLoop())
    #expect(ticker.loop.phase == .policy)

    let commands = ticker.run(2)
    #expect(commands.allSatisfy { $0.phase == .policy })
    #expect(commands.allSatisfy { $0.kp == Go2WalkPolicyAction.pdGainKp })
}

// MARK: - Phase clocks

/// `ROS2Transport.publish` creates its DDS writer lazily, and best-effort QoS
/// silently drops anything written before a subscriber matches. A motion must
/// therefore be delayed by an undelivered command, never truncated by one.
@Test func aPhaseClockDoesNotAdvanceUntilACommandIsActuallyDelivered() {
    let loop = hardwareLoop()

    // 300 ticks (6s -- past the 4s stand-up) with nothing delivered.
    for index in 0..<300 {
        let now = Double(index) * controlPeriod
        guard case .command(let command) = loop.tick(observation: observation(at: now), now: now)
        else {
            Issue.record("loop stopped while no command was being delivered")
            return
        }
        #expect(command.phase == .standingUp)
        // Still commanding the very first pose of the sequence: the measured
        // starting pose it interpolates away from.
        #expect(command.positions == JointLimitClamp.clamp(defaultUnitreePose))
    }
    #expect(loop.phase == .standingUp)
}

// MARK: - Fall detection

@Test func fallDetectionStopsTheLoopUnderPolicyControl() {
    var ticker = Ticker(loop: simLoop())
    ticker.run(1)
    ticker.orientation = fallenOrientation

    #expect(ticker.next() == .stop(.fell))
}

/// The fall detector is deliberately NOT armed during the stand-up: a robot
/// that starts folded on an incline can legitimately read past 45 degrees,
/// and refusing to stand it up is a failure mode neither driver had.
@Test func fallDetectionIsNotArmedDuringTheStandUp() {
    var ticker = Ticker(loop: hardwareLoop())
    ticker.orientation = fallenOrientation

    guard case .command(let command) = ticker.next() else {
        Issue.record("stand-up refused to start on a tilted robot")
        return
    }
    #expect(command.phase == .standingUp)
}

// MARK: - Measured-pose plausibility

/// The check has to run on the RAW reading. Clamping first — which is what
/// the hardware driver used to do — makes it vacuous, because a clamped pose
/// is inside the limits by construction: an all-zero `LowState` would be
/// silently pulled into range and accepted as a starting pose.
@Test func anAllZeroMeasuredPoseIsRefusedAsAStandUpOrigin() {
    var ticker = Ticker(loop: hardwareLoop())
    ticker.measuredPositions = [Double](repeating: 0, count: 12)

    guard case .stop(.implausibleMeasuredPose(let phase, let joints)) = ticker.next() else {
        Issue.record("an all-zero measured pose was accepted as a stand-up origin")
        return
    }
    #expect(phase == .standingUp)
    // Every calf: 0 rad is 0.83 rad above the calf upper limit, far past the
    // 0.15 rad measured-pose tolerance.
    #expect(joints.map(\.index) == [2, 5, 8, 11])
}

/// The ramp's own origin is read from the robot a second time, at the
/// stand-up/ramp handover, and gets the same treatment.
@Test func anImplausibleMeasuredPoseIsRefusedAsASoftStartOrigin() {
    var ticker = Ticker(loop: hardwareLoop())
    ticker.run(200)
    ticker.measuredPositions = [Double](repeating: .nan, count: 12)

    guard case .stop(.implausibleMeasuredPose(let phase, _)) = ticker.next() else {
        Issue.record("a NaN measured pose was accepted as a ramp origin")
        return
    }
    #expect(phase == .softStart)
}

// MARK: - Joint limits

@Test func everyCommandedPositionIsClamped() {
    // A saturating action: +10 clipped, scaled to +2.5 rad (hips +1.25),
    // which drives calves and hips well past their limits.
    var ticker = Ticker(loop: simLoop(actionBias: 50))
    let commands = ticker.run(3)

    for command in commands {
        for (index, position) in command.positions.enumerated() {
            let limit = JointLimitClamp.limits[index]
            #expect(position >= limit.min && position <= limit.max)
        }
        // Actually saturated, so this test would notice clamping being
        // removed rather than passing vacuously.
        #expect(command.positions[2] == JointLimitClamp.limits[2].max)
    }
}

// MARK: - Walk budget, deceleration and lie-down

/// Deceleration runs THROUGH the policy -- it keeps producing joint targets
/// under a shrinking velocity command -- and only a stationary robot is
/// handed to the fold. Folding straight out of a trot toppled the robot in
/// 35% of sim runs.
@Test func theWalkBudgetDeceleratesFirstAndOnlyThenFolds() {
    var ticker = Ticker(loop: simLoop(walkDuration: 0.2))
    // 11 policy ticks: the budget is reached at elapsed 0.20 (tick 10).
    let policy = ticker.run(11)
    #expect(policy.allSatisfy { $0.phase == .policy })
    #expect(ticker.loop.phase == .decelerating)

    // Go2WalkPolicyStopRamp is 1.0s of deceleration + 0.5s settling.
    #expect(ticker.loop.decelerationDuration == 1.5)
    // 76 ticks: elapsed reaches 1.5s on the 76th (index 75), which is the
    // one that hands over to the fold.
    let decelerating = ticker.run(76)
    #expect(decelerating.allSatisfy { $0.phase == .decelerating })
    // Still the policy's own gains: it is being asked to slow down, not
    // overridden.
    #expect(decelerating.allSatisfy { $0.kp == Go2WalkPolicyAction.pdGainKp })
    #expect(ticker.loop.phase == .lyingDown)

    // Go2LieDownSequence is 1.0 + 0.5 + 1.5 + 0.5 = 3.5s.
    #expect(ticker.loop.lieDownDuration == 3.5)
    let folding = ticker.run(175)
    #expect(folding.allSatisfy { $0.phase == .lyingDown })
    #expect(ticker.next() == .stop(.lieDownComplete))
}

/// The fold's first tick must reproduce exactly the pose and gains the
/// policy last commanded, or takeover is a step input on a standing robot.
@Test func theLieDownHandoverIsNotAStepInput() {
    var ticker = Ticker(loop: simLoop(walkDuration: 0, actionBias: 1))
    let throughDeceleration = ticker.run(1 + 76)
    let lastPolicyCommand = throughDeceleration[throughDeceleration.count - 1]
    #expect(ticker.loop.phase == .lyingDown)

    let firstFoldCommand = ticker.run(1)[0]
    #expect(firstFoldCommand.phase == .lyingDown)
    #expect(firstFoldCommand.positions == lastPolicyCommand.positions)
    #expect(firstFoldCommand.kp == lastPolicyCommand.kp)
    #expect(firstFoldCommand.kd == lastPolicyCommand.kd)
}

/// An unbounded run never decelerates -- what the forward-walking proof needs.
@Test func noWalkBudgetMeansThePolicyKeepsControl() {
    var ticker = Ticker(loop: simLoop())
    let commands = ticker.run(120)
    #expect(commands.allSatisfy { $0.phase == .policy })
    #expect(ticker.loop.phase == .policy)
}

// MARK: - Driver

private final class ScriptedIO: Go2WalkPolicyControlIO {
    private var events: [Go2WalkPolicyIOEvent]
    private var sendOutcomes: [Go2WalkPolicySendOutcome]
    private(set) var sent: [Go2WalkPolicyControlCommand] = []

    init(events: [Go2WalkPolicyIOEvent], sendOutcomes: [Go2WalkPolicySendOutcome] = []) {
        self.events = events
        self.sendOutcomes = sendOutcomes
    }

    func nextObservation() async -> Go2WalkPolicyIOEvent {
        events.isEmpty ? .abort(.episodeBudgetExhausted) : events.removeFirst()
    }

    func send(_ command: Go2WalkPolicyControlCommand) async -> Go2WalkPolicySendOutcome {
        sent.append(command)
        return sendOutcomes.isEmpty ? .delivered : sendOutcomes.removeFirst()
    }

    func waitForNextTick() async {}
}

private func scriptedObservations(_ count: Int) -> [Go2WalkPolicyIOEvent] {
    (0..<count).map { index in
        let now = Double(index) * controlPeriod
        return .observation(observation(at: now), now: now)
    }
}

@Test func theDriverStopsSendingTheInstantTheLoopSaysStop() async {
    let fallen: [Go2WalkPolicyIOEvent] = (0..<5).map { index in
        let now = Double(index) * controlPeriod
        return .observation(observation(orientation: fallenOrientation, at: now), now: now)
    }
    let io = ScriptedIO(events: fallen)

    let result = await Go2WalkPolicyControlDriver.run(io: io, loop: simLoop())

    #expect(result.reason == .stopped(.fell))
    #expect(result.ticksExecuted == 0)
    // The e-stop contract: nothing at all is published after a stop. Not a
    // zero-torque command, not a safe pose.
    #expect(io.sent.isEmpty)
}

@Test func theDriverReportsAnIOAbortWithoutSendingAnythingFurther() async {
    let io = ScriptedIO(
        events: scriptedObservations(2) + [.abort(.motionControlReclaimed(serviceName: "mcf"))])

    let result = await Go2WalkPolicyControlDriver.run(io: io, loop: simLoop())

    #expect(result.reason == .aborted(.motionControlReclaimed(serviceName: "mcf")))
    #expect(result.ticksExecuted == 2)
    #expect(io.sent.count == 2)
}

/// A dropped command is not a delivered one: the phase clock must not
/// advance, so the sequence resumes rather than skipping ahead.
@Test func aDroppedCommandDoesNotAdvanceThePhaseClock() async {
    let io = ScriptedIO(
        events: scriptedObservations(4),
        sendOutcomes: [.dropped, .dropped, .delivered, .delivered])
    let loop = hardwareLoop()

    let result = await Go2WalkPolicyControlDriver.run(io: io, loop: loop)

    #expect(result.reason == .aborted(.episodeBudgetExhausted))
    #expect(io.sent.count == 4)
    // Ticks 0-2 all command the sequence's origin (clock still unstarted);
    // only tick 3 moves, because tick 2 was the first delivery.
    #expect(io.sent[0].positions == io.sent[1].positions)
    #expect(io.sent[1].positions == io.sent[2].positions)
    #expect(io.sent[3].positions != io.sent[2].positions)
}

@Test func aPublishFailureAbortIsReportedWithTheFailureCount() async {
    let io = ScriptedIO(
        events: scriptedObservations(3),
        sendOutcomes: [.delivered, .abort(.publishFailures(count: 25))])
    let loop = simLoop()

    let result = await Go2WalkPolicyControlDriver.run(io: io, loop: loop)

    #expect(result.reason == .aborted(.publishFailures(count: 25)))
    #expect(result.ticksExecuted == 1)
}
