// Sources/Go2WalkPolicy/Go2WalkPolicyControlLoop.swift
import RobotKit
import RobotKitGo2

/// Where the walk policy's control sequence currently is.
///
/// `standingUp` and `softStart` only ever occur when the loop was
/// configured with `Go2WalkPolicyPreamble.standUpThenSoftStart`; a loop
/// configured with `.none` starts in `policy`.
public enum Go2WalkPolicyPhase: String, Sendable, Equatable, CaseIterable {
    /// `Go2StandUpSequence`, from the robot's measured pose to a bent-knee stand.
    case standingUp
    /// `SoftStartRamp`, from the stand-up's final pose to the policy's own default pose.
    case softStart
    /// The trained network is producing joint targets at its cruising command.
    case policy
    /// Still the trained network, but under a shrinking forward-velocity
    /// command (`Go2WalkPolicyStopRamp`). Deliberately not a separate
    /// controller: the policy is being *asked* to slow down, not overridden.
    case decelerating
    /// `Go2LieDownSequence`. The policy is no longer in control.
    case lyingDown
}

/// One joint of a measured pose that failed `JointLimitClamp`'s plausibility
/// check, carried out of the loop so a driver can report it to an operator.
public struct Go2WalkPolicyImplausibleJoint: Sendable, Equatable {
    public let index: Int
    public let position: Double
    public let reason: String

    public init(index: Int, position: Double, reason: String) {
        self.index = index
        self.position = position
        self.reason = reason
    }
}

/// A reason the control sequence itself decided to stop.
///
/// Every one of these means *stop publishing entirely*. There is deliberately
/// no "final safe command": see `docs/go2-walk-policy-real-checklist.md`.
public enum Go2WalkPolicyControlStop: Sendable, Equatable {
    /// `Go2WalkPolicyFallDetector` triggered.
    case fell
    /// `Go2LieDownSequence` ran to completion — the robot is folded on the ground.
    case lieDownComplete
    /// A pose read back from the robot was not believable, so it was refused
    /// as an interpolation origin. No command is issued in this case.
    case implausibleMeasuredPose(phase: Go2WalkPolicyPhase, joints: [Go2WalkPolicyImplausibleJoint])
}

/// One tick's output: joint positions already clamped by `JointLimitClamp`,
/// with the gains they must be published at.
public struct Go2WalkPolicyControlCommand: Sendable, Equatable {
    /// The phase that produced this command. Note this is the phase as of
    /// *emission*: a tick that also triggers a phase transition reports the
    /// phase whose controller actually computed these targets.
    public let phase: Go2WalkPolicyPhase
    /// 12 positions in `Go2JointMap.unitreeOrder`, already clamped.
    public let positions: [Double]
    public let kp: Double
    public let kd: Double
    public let stamp: RobotTime

    public init(
        phase: Go2WalkPolicyPhase, positions: [Double], kp: Double, kd: Double, stamp: RobotTime
    ) {
        self.phase = phase
        self.positions = positions
        self.kp = kp
        self.kd = kd
        self.stamp = stamp
    }

    /// The canonical `RobotKit` command, ready for `Go2Adapter.lowCmd(from:)`.
    public var robotCommand: RobotCommand {
        RobotCommand(
            stamp: stamp, joints: positions.map { JointTarget(position: $0, kp: kp, kd: kd) })
    }
}

public enum Go2WalkPolicyControlDecision: Sendable, Equatable {
    case command(Go2WalkPolicyControlCommand)
    case stop(Go2WalkPolicyControlStop)
}

/// What, if anything, runs before the policy takes over.
///
/// This is the *only* structural difference between the simulated and the
/// real control sequence. A simulator can be reset directly into the
/// policy's own default pose, so it has nothing to stand up from and nothing
/// to ramp into; a real robot starts folded on the ground with motion
/// control just released.
public enum Go2WalkPolicyPreamble: Sendable, Equatable {
    /// Start under policy control immediately, from whatever pose the robot
    /// is already in.
    case none
    /// `Go2StandUpSequence`, then a `SoftStartRamp` into the policy's default
    /// pose over `rampDuration` seconds. Both interpolation origins are read
    /// from the robot itself and validated before use.
    case standUpThenSoftStart(rampDuration: Double)
}

public struct Go2WalkPolicyControlConfiguration: Sendable, Equatable {
    public var preamble: Go2WalkPolicyPreamble
    /// Forward velocity commanded to the policy while cruising. Zero holds a
    /// stationary stand.
    public var commandedSpeed: Float
    /// Policy-elapsed time at which the deceleration begins, or `nil` for an
    /// unbounded walk.
    ///
    /// Measured from the moment the policy takes over (after any preamble),
    /// so start-up never eats the budget. The transition is evaluated *after*
    /// the tick's command is computed, so the last policy tick is the first
    /// one at or past this value.
    public var walkDuration: Double?

    public init(
        preamble: Go2WalkPolicyPreamble = .none,
        commandedSpeed: Float = Go2WalkPolicyGaitCommand.cruiseXVelocity,
        walkDuration: Double? = nil
    ) {
        self.preamble = preamble
        self.commandedSpeed = commandedSpeed
        self.walkDuration = walkDuration
    }
}

/// Things a driver may want to report to an operator. Purely informational —
/// nothing the loop does depends on whether anyone is listening.
public enum Go2WalkPolicyControlEvent: Sendable, Equatable {
    /// The measured pose `Go2StandUpSequence` will interpolate away from.
    case standUpOriginCaptured([Double])
    /// The measured pose `SoftStartRamp` will interpolate away from.
    case softStartOriginCaptured([Double])
    case phaseEntered(Go2WalkPolicyPhase, at: Double)
    /// This phase's first command was actually delivered, so its clock started.
    case phaseClockStarted(Go2WalkPolicyPhase, at: Double)
    case walkBudgetReached(policyElapsed: Double)
}

/// **The** walk-policy control state machine: stand-up, soft-start ramp,
/// policy inference, deceleration, lie-down, fall detection, joint clamping,
/// and every transition between them — written once, for both the simulator
/// and the real robot.
///
/// It owns no I/O. A driver feeds it observations and reports whether the
/// commands it produced were actually delivered; where those observations
/// come from (a `Go2Simulator` or a DDS `LowState` subscription) and where
/// the commands go is `Go2WalkPolicyControlIO`'s business, never this type's.
///
/// **Phase clocks start on delivery, not on entry.** A phase's `elapsed` is
/// measured from the first command of that phase the driver confirmed as
/// delivered (`noteCommandDelivered`). In simulation every command is
/// delivered, so this is simply the tick the phase began on. On hardware it
/// generalises the two publish-gated clocks the real driver already had:
/// `ROS2Transport.publish` creates its DDS writer lazily and best-effort QoS
/// silently drops anything written before a subscriber matches, so a
/// slow-to-match `lowcmd` subscriber must delay a motion rather than truncate
/// it.
///
/// A class rather than a struct because it is a long-lived mutable state
/// machine driven across `await` points; `inout` would not survive that.
public final class Go2WalkPolicyControlLoop {
    public let configuration: Go2WalkPolicyControlConfiguration
    public var onEvent: ((Go2WalkPolicyControlEvent) -> Void)?

    private let network: Go2WalkPolicyNetwork
    private let stopRamp: Go2WalkPolicyStopRamp

    public private(set) var phase: Go2WalkPolicyPhase
    private var standUpSequence: Go2StandUpSequence?
    private var ramp: SoftStartRamp?
    private var lieDownSequence: Go2LieDownSequence?

    /// Start of the CURRENT phase's clock; `nil` until its first command is delivered.
    private var phaseClockStart: Double?
    /// Start of the policy's own clock. Kept separately from `phaseClockStart`
    /// because it must survive the `policy` -> `decelerating` transition: the
    /// gait clock and the walk budget are both measured from when the policy
    /// took over, while the stop ramp is measured from when deceleration began.
    private var policyClockStart: Double?

    private var history = Go2WalkPolicyObservationHistory()
    private var lastClipped = [Float](repeating: 0, count: 12)
    private var secondToLastClipped = [Float](repeating: 0, count: 12)

    public init(
        network: Go2WalkPolicyNetwork, configuration: Go2WalkPolicyControlConfiguration
    ) {
        self.network = network
        self.configuration = configuration
        self.stopRamp = Go2WalkPolicyStopRamp(cruiseXVelocity: configuration.commandedSpeed)
        switch configuration.preamble {
        case .none: self.phase = .policy
        case .standUpThenSoftStart: self.phase = .standingUp
        }
    }

    /// How long the deceleration takes once the walk budget expires.
    public var decelerationDuration: Double { stopRamp.totalDuration }
    /// How long the fold takes, once one has been constructed.
    public var lieDownDuration: Double? { lieDownSequence?.totalDuration }

    /// One control tick.
    ///
    /// - Parameter now: monotonic seconds, from whichever clock the driver
    ///   runs on (simulated step time or a `ContinuousClock`). Only
    ///   differences between successive values are ever used.
    public func tick(observation: RobotObservation, now: Double) -> Go2WalkPolicyControlDecision {
        let gravity = projectedGravity(orientation: observation.imu.orientation)

        // Not applied during the stand-up: a robot that starts folded on an
        // incline can legitimately read past 45 degrees, and refusing to
        // stand it up would be a new failure mode neither driver had. Every
        // phase in which the robot is actually carrying itself is covered.
        if phase != .standingUp, Go2WalkPolicyFallDetector.isFallen(projectedGravity: gravity) {
            return .stop(.fell)
        }

        // Loops only to let a phase that has just completed hand over within
        // the same tick; every iteration moves strictly forward through the
        // phase order, and `policy`/`decelerating`/`lyingDown` always return.
        while true {
            switch phase {
            case .standingUp:
                let sequence: Go2StandUpSequence
                if let existing = standUpSequence {
                    sequence = existing
                } else {
                    switch interpolationOrigin(from: observation, refusedIn: .standingUp) {
                    case .rejected(let stop): return .stop(stop)
                    case .origin(let origin):
                        sequence = Go2StandUpSequence(startPose: origin)
                        standUpSequence = sequence
                        onEvent?(.standUpOriginCaptured(origin))
                    }
                }
                let elapsed = phaseClockStart.map { now - $0 } ?? 0
                if elapsed < sequence.totalDuration {
                    let (positions, kp, kd) = sequence.command(elapsed: elapsed)
                    return command(positions: positions, kp: kp, kd: kd, now: now)
                }
                guard case .standUpThenSoftStart(let rampDuration) = configuration.preamble else {
                    preconditionFailure(
                        "Go2WalkPolicyControlLoop: reached the stand-up phase without a "
                            + "stand-up preamble configured")
                }
                switch interpolationOrigin(from: observation, refusedIn: .softStart) {
                case .rejected(let stop): return .stop(stop)
                case .origin(let origin):
                    // `startKp: Go2StandUpSequence.kp` (60), not a low
                    // "limp robot" gain: the stand-up above leaves the robot
                    // holding its final pose at that gain, weight-bearing.
                    // Starting the ramp lower would drop the gain on a
                    // standing robot in a single tick. Only *position* still
                    // needs ramping, from the stand-up's final pose to the
                    // policy's own default pose.
                    ramp = SoftStartRamp(
                        startPose: origin,
                        targetPose: Go2WalkPolicyJointOrder
                            .toUnitreeOrder(Go2WalkPolicyAction.defaultJointPositions)
                            .map { Double($0) },
                        rampDuration: rampDuration,
                        startKp: Go2StandUpSequence.kp,
                        targetKp: Go2WalkPolicyAction.pdGainKp,
                        kd: Go2StandUpSequence.kd)
                    onEvent?(.softStartOriginCaptured(origin))
                }
                enter(.softStart, at: now)
                continue

            case .softStart:
                guard let ramp = self.ramp else {
                    preconditionFailure(
                        "Go2WalkPolicyControlLoop: entered the soft-start phase with no ramp")
                }
                let elapsed = phaseClockStart.map { now - $0 } ?? 0
                if elapsed < ramp.rampDuration {
                    let (positions, kp) = ramp.command(elapsed: elapsed)
                    // `SoftStartRamp` does not ramp kd at all, so the kd
                    // published alongside a still-elevated kp has to be
                    // chosen here: it stays paired with the stand-up's kd
                    // until kp has finished dropping, and only then falls to
                    // the policy's own trained damping (the `policy` branch).
                    return command(positions: positions, kp: kp, kd: Go2StandUpSequence.kd, now: now)
                }
                enter(.policy, at: now)
                continue

            case .policy, .decelerating:
                return policyCommand(observation: observation, gravity: gravity, now: now)

            case .lyingDown:
                guard let sequence = lieDownSequence else {
                    preconditionFailure(
                        "Go2WalkPolicyControlLoop: entered the lie-down phase with no sequence")
                }
                let elapsed = phaseClockStart.map { now - $0 } ?? 0
                if elapsed >= sequence.totalDuration { return .stop(.lieDownComplete) }
                let (positions, kp, kd) = sequence.command(elapsed: elapsed)
                return command(positions: positions, kp: kp, kd: kd, now: now)
            }
        }
    }

    /// Tells the loop a command it produced actually reached the robot.
    ///
    /// Drivers must call this only on genuine delivery. Everything a phase's
    /// timing depends on hangs off it.
    public func noteCommandDelivered(_ command: Go2WalkPolicyControlCommand, at now: Double) {
        // Keyed off the phase that EMITTED the command, not the current one:
        // a tick that hands over sets the outgoing phase's clock, never the
        // incoming phase's, so every phase's `elapsed` starts at 0 on its own
        // first delivered command.
        if command.phase == .policy, policyClockStart == nil {
            policyClockStart = now
        }
        guard command.phase == phase, phaseClockStart == nil else { return }
        phaseClockStart = now
        onEvent?(.phaseClockStarted(phase, at: now))
    }

    private func policyCommand(
        observation: RobotObservation, gravity: (Double, Double, Double), now: Double
    ) -> Go2WalkPolicyControlDecision {
        let emittedPhase = phase
        let policyElapsed = policyClockStart.map { now - $0 } ?? 0
        let stopRampElapsed: Double? =
            phase == .decelerating ? (phaseClockStart.map { now - $0 } ?? 0) : nil

        let unitreeQ = observation.joints.map { Float($0.position) }
        let unitreeDq = observation.joints.map { Float($0.velocity) }
        let step = Go2WalkPolicyObservationBuilder.buildStep(
            projectedGravity: gravity,
            jointPositions: Go2WalkPolicyJointOrder.toMujocoOrder(unitreeQ),
            jointVelocities: Go2WalkPolicyJointOrder.toMujocoOrder(unitreeDq),
            lastClippedAction: lastClipped, secondToLastClippedAction: secondToLastClipped,
            elapsedSeconds: policyElapsed,
            commandedXVelocity: stopRampElapsed.map { stopRamp.commandedXVelocity(elapsed: $0) }
                ?? configuration.commandedSpeed)
        history.append(step)

        let clipped = Go2WalkPolicyAction.clipped(network.act(observationHistory: history.flattened))
        let unitreeTargets = Go2WalkPolicyJointOrder
            .toUnitreeOrder(Go2WalkPolicyAction.jointTargets(clippedActions: clipped))
            .map { Double($0) }
        secondToLastClipped = lastClipped
        lastClipped = clipped

        let clamped = JointLimitClamp.clamp(unitreeTargets)
        let kp = Go2WalkPolicyAction.pdGainKp
        let kd = Go2WalkPolicyAction.pdGainKd

        // Transitions are evaluated AFTER this tick's command, so whichever
        // phase starts next begins from exactly the pose and gains just
        // commanded -- which is what makes the lie-down handover free of a
        // step input.
        if let elapsed = stopRampElapsed {
            if stopRamp.isComplete(elapsed: elapsed) {
                // The CLAMPED targets, i.e. what is actually published: the
                // fold has to interpolate away from the command the robot
                // really received, not from a pre-clamp value it never saw.
                lieDownSequence = Go2LieDownSequence(startPose: clamped, startKp: kp, startKd: kd)
                enter(.lyingDown, at: now)
            }
        } else if let budget = configuration.walkDuration, policyElapsed >= budget {
            onEvent?(.walkBudgetReached(policyElapsed: policyElapsed))
            enter(.decelerating, at: now)
        }

        return .command(
            Go2WalkPolicyControlCommand(
                phase: emittedPhase, positions: clamped, kp: kp, kd: kd,
                stamp: RobotTime(seconds: now)))
    }

    private func enter(_ next: Go2WalkPolicyPhase, at now: Double) {
        phase = next
        phaseClockStart = nil
        onEvent?(.phaseEntered(next, at: now))
    }

    private func command(
        positions: [Double], kp: Double, kd: Double, now: Double
    ) -> Go2WalkPolicyControlDecision {
        .command(
            Go2WalkPolicyControlCommand(
                phase: phase, positions: JointLimitClamp.clamp(positions), kp: kp, kd: kd,
                stamp: RobotTime(seconds: now)))
    }

    private enum OriginOutcome {
        case origin([Double])
        case rejected(Go2WalkPolicyControlStop)
    }

    /// Validates a MEASURED pose, then clamps it for use as an interpolation
    /// origin.
    ///
    /// Order matters and is the point of the whole check: plausibility is
    /// judged on the raw reading (a measured pose may legitimately sit
    /// slightly outside the command limits -- a real Go2 rests with its
    /// calves ~0.05 rad beyond the Menagerie model's lower limit), and only
    /// then is it pulled into the command range, because every position on
    /// the way to a motor must be commandable. Clamping first would make the
    /// check vacuous: a clamped pose is inside the limits by construction, so
    /// an all-zero `LowState` would be silently pulled into range and
    /// accepted as a starting pose.
    private func interpolationOrigin(
        from observation: RobotObservation, refusedIn phase: Go2WalkPolicyPhase
    ) -> OriginOutcome {
        let measured = observation.joints.map(\.position)
        let implausible = JointLimitClamp.implausibleMeasuredJoints(measured).map {
            Go2WalkPolicyImplausibleJoint(index: $0.index, position: $0.position, reason: $0.reason)
        }
        guard implausible.isEmpty else {
            return .rejected(.implausibleMeasuredPose(phase: phase, joints: implausible))
        }
        return .origin(JointLimitClamp.clamp(measured))
    }
}
