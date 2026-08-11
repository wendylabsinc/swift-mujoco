// Sources/RobotKitSim/Go2Simulator.swift
import CMuJoCo
import MuJoCo
import RobotKit
import RobotKitGo2

/// A MuJoCo Go2 that speaks the robot's own wire messages.
///
/// It consumes `unitree_go/LowCmd` and produces `unitree_go/LowState`, so the
/// adapter and decode path that will face hardware are exercised here too. The
/// PD law lives in this class because the Menagerie model's actuators are pure
/// torque motors with no built-in gains, exactly matching the real robot where
/// kp/kd arrive per command.
///
/// Not `Sendable`: it owns `MjModel`/`MjData`, neither of which is. Construct
/// one per simulation and keep it on a single task.
public final class Go2Simulator {
    /// Physics runs at the model timestep (2 ms for the Go2 model); control
    /// runs every 10th step, i.e. 50 Hz, matching a realistic policy rate.
    public static let controlDecimation = 10

    private let model: MjModel
    private let data: MjData
    /// `actuatorForJoint[c]` is the MuJoCo actuator index for canonical joint `c`.
    private let actuatorForJoint: [Int]
    /// `qposAddressForJoint[c]` / `dofAddressForJoint[c]`, canonical order.
    private let qposAddressForJoint: [Int]
    private let dofAddressForJoint: [Int]
    private let footGeomIds: [Int]
    private let gyroSensor: MjModel.SensorInfo?
    private let accelSensor: MjModel.SensorInfo?
    private let quatSensor: MjModel.SensorInfo?
    private var lastTorques: [Double]
    /// qpos/dof address of the base body's free joint (7 qpos: xyz + wxyz
    /// quat; 6 dof: linear vel + local-frame angular vel). Resolved once at
    /// init, the same way `qposAddressForJoint` is.
    private let baseQposAdr: Int
    private let baseDofAdr: Int

    public convenience init(modelXMLPath: String) throws {
        try self.init(model: MjModel.load(xmlPath: modelXMLPath))
    }

    public convenience init(modelXML: String) throws {
        try self.init(model: MjModel.load(xml: modelXML))
    }

    private init(model: MjModel) {
        self.model = model
        self.data = MjData(model)

        let joints = model.joints
        let actuators = model.actuators
        // Canonical order is the firmware's; look each joint up by name so the
        // model's own declaration order never leaks into the mapping.
        var actuatorIndices: [Int] = []
        var qposAddresses: [Int] = []
        var dofAddresses: [Int] = []
        for name in Go2JointMap.unitreeOrder.names {
            guard let joint = joints.first(where: { $0.name == name }) else {
                preconditionFailure("model is missing joint '\(name)'")
            }
            qposAddresses.append(joint.qposadr)
            dofAddresses.append(joint.dofadr)
            // Actuator names drop the "_joint" suffix in both the Menagerie
            // model and the test fixture (FR_hip_joint -> FR_hip).
            let actuatorName = String(name.dropLast("_joint".count))
            guard let actuator = actuators.first(where: { $0.name == actuatorName }) else {
                preconditionFailure("model is missing actuator '\(actuatorName)'")
            }
            actuatorIndices.append(actuator.id)
        }
        self.actuatorForJoint = actuatorIndices
        self.qposAddressForJoint = qposAddresses
        self.dofAddressForJoint = dofAddresses
        var footGeomIds: [Int] = []
        for name in Go2JointMap.footGeomNames {
            guard let id = model.id(of: objGeom, name: name) else {
                preconditionFailure("model is missing foot geom '\(name)'")
            }
            footGeomIds.append(id)
        }
        self.footGeomIds = footGeomIds
        self.gyroSensor = model.sensor(named: "rk_gyro")
        self.accelSensor = model.sensor(named: "rk_accel")
        self.quatSensor = model.sensor(named: "rk_quat")
        self.lastTorques = [Double](repeating: 0, count: Go2Adapter.jointCount)

        guard let freeJoint = model.joints.first(where: { Int32($0.type) == Int32(mjJNT_FREE.rawValue) })
        else {
            preconditionFailure("model has no free joint for its base body")
        }
        self.baseQposAdr = freeJoint.qposadr
        self.baseDofAdr = freeJoint.dofadr
    }

    public var time: Double { data.time }

    /// Read-only access to the underlying simulation, for callers that need
    /// to feed a running rollout into `WendyMuJoCo.WorldSimRecorder` (e.g. a
    /// locomotion demo's inference loop) — mirrors the earlier `Go2Kit`
    /// stack's identical `Go2Environment.mjModel`/`.mjData` exposure.
    public var mjModel: MjModel { model }
    public var mjData: MjData { data }

    /// Height of the base body above the ground plane — the free joint's
    /// qpos z. Training-only concern (fall detection): `RobotObservation`
    /// deliberately excludes it, so callers that need it read it here
    /// directly rather than through `lowState()`/`Go2Adapter`.
    public var baseHeight: Double { data.qpos(at: baseQposAdr + 2) }

    /// The base's X/Y position in world coordinates — the free joint's
    /// qpos x/y. Training-only concern (forward-displacement measurement),
    /// same category as `baseHeight`/`upright` immediately above.
    public var baseHorizontalPosition: (x: Double, y: Double) {
        (data.qpos(at: baseQposAdr + 0), data.qpos(at: baseQposAdr + 1))
    }

    /// 1.0 when perfectly upright, falling toward 0 (and below) as the base
    /// tips over — the local +z axis rotated into world by the base's
    /// orientation, dotted with world +z. Training-only concern (fall
    /// detection), ported from the earlier `Go2Kit` stack's identical
    /// `Go2Environment.observation()` computation.
    public var upright: Double {
        let localUp = rotVecQuat(Vec3(0, 0, 1), baseOrientation)
        return localUp.dot(Vec3(0, 0, 1))
    }

    /// The base's linear velocity, expressed in the base's own local (body)
    /// frame. MuJoCo's free-joint qvel linear part is world-frame, so this
    /// rotates it into the body frame by the base orientation's transpose
    /// (`Rᵀ·v` — the inverse of the world-from-body rotation matrix).
    /// Training-only concern (velocity-tracking reward), ported from the
    /// earlier `Go2Kit` stack's identical `Go2Environment.observation()`
    /// computation.
    public var baseLinearVelocity: (Double, Double, Double) {
        let worldVelocity = Vec3(
            data.qvel(at: baseDofAdr + 0), data.qvel(at: baseDofAdr + 1), data.qvel(at: baseDofAdr + 2))
        let local = quat2Mat(baseOrientation).transposeTimes(worldVelocity)
        return (local.x, local.y, local.z)
    }

    private var baseOrientation: Quat {
        Quat(
            w: data.qpos(at: baseQposAdr + 3), x: data.qpos(at: baseQposAdr + 4),
            y: data.qpos(at: baseQposAdr + 5), z: data.qpos(at: baseQposAdr + 6))
    }

    /// Resets to a specified standing pose — base at `(0, 0, baseHeight)`,
    /// level, zero velocity, with each canonical joint at
    /// `jointPositions[c]` — rather than the model's compiled `qpos0`
    /// defaults, which for the raw Menagerie Go2 place every leg joint at
    /// angle zero (outside the calf joint's declared range, an immediately
    /// unstable pose unsuitable as a training reset point). Ported from the
    /// earlier `Go2Kit` stack's identical `Go2Environment.reset()`
    /// computation, routed through this simulator's own canonical-order
    /// `qposAddressForJoint` rather than a second, separately-resolved
    /// joint-address table.
    /// - Parameter yaw: base heading, radians, about the world +z axis.
    ///   `0` (the default) keeps every existing caller's behavior
    ///   unchanged -- an identity base orientation, level and facing the
    ///   model's own forward axis.
    public func reset(baseHeight: Double, jointPositions: [Double], yaw: Double = 0) {
        precondition(
            jointPositions.count == Go2Adapter.jointCount,
            "jointPositions must have \(Go2Adapter.jointCount) entries, got \(jointPositions.count)")
        mjResetData(model, data)
        data.setQpos(at: baseQposAdr + 0, 0)
        data.setQpos(at: baseQposAdr + 1, 0)
        data.setQpos(at: baseQposAdr + 2, baseHeight)
        // A pure yaw rotation about +z, via the same `euler2Quat` this
        // module already uses elsewhere for Euler<->quaternion conversion
        // (roll = pitch = 0 reduces it to (cos(yaw/2), 0, 0, sin(yaw/2)),
        // in (w, x, y, z) order matching every other quaternion in this
        // codebase). At yaw == 0 this is the identity quaternion every
        // caller previously got.
        let baseQuat = euler2Quat(roll: 0, pitch: 0, yaw: yaw)
        data.setQpos(at: baseQposAdr + 3, baseQuat.w)
        data.setQpos(at: baseQposAdr + 4, baseQuat.x)
        data.setQpos(at: baseQposAdr + 5, baseQuat.y)
        data.setQpos(at: baseQposAdr + 6, baseQuat.z)
        for (c, position) in jointPositions.enumerated() {
            data.setQpos(at: qposAddressForJoint[c], position)
        }
        lastTorques = [Double](repeating: 0, count: Go2Adapter.jointCount)
        mjForward(model, data)
    }

    public func reset() {
        mjResetData(model, data)
        lastTorques = [Double](repeating: 0, count: Go2Adapter.jointCount)
        mjForward(model, data)
    }

    /// True when `cmd.crc` matches the checksum firmware would compute for it.
    ///
    /// Exposed as a boolean predicate — rather than inlined straight into
    /// `applyLowCmd`'s `preconditionFailure` — so a deliberately corrupted CRC
    /// can be exercised directly in a test without needing to trap a
    /// `preconditionFailure`, which the `Testing` framework cannot catch.
    static func hasValidCRC(_ cmd: LowCmd) -> Bool {
        cmd.crc == UnitreeCRC.crc(for: cmd)
    }

    /// Evaluates the PD law for every commanded joint and stores the resulting
    /// torques in `ctrl`. Called once per control tick; the torque then holds
    /// across the intervening physics steps, as it does on real hardware.
    ///
    /// A real Go2 silently drops a `LowCmd` whose CRC doesn't match. This
    /// simulator stands in for firmware, so it fails loudly instead: a CRC
    /// mismatch here means `packedLowCmdBytes`' offsets have drifted from the
    /// firmware's memory layout, exactly the class of bug this parity
    /// framework exists to catch, and a silent drop would let a loopback run
    /// print success over a broken wire format.
    public func applyLowCmd(_ cmd: LowCmd) {
        guard Self.hasValidCRC(cmd) else {
            preconditionFailure(
                "LowCmd CRC mismatch: got \(cmd.crc), expected \(UnitreeCRC.crc(for: cmd)) — "
                    + "command corrupted in transit or packedLowCmdBytes offsets drifted")
        }
        for c in 0..<Go2Adapter.jointCount {
            let motor = cmd.motorCmd[c]
            let q = data.qpos(at: qposAddressForJoint[c])
            let dq = data.qvel(at: dofAddressForJoint[c])
            let tau =
                Double(motor.kp) * (Double(motor.q) - q)
                + Double(motor.kd) * (Double(motor.dq) - dq)
                + Double(motor.tau)
            lastTorques[c] = tau
            data.setCtrl(actuatorForJoint[c], tau)
        }
    }

    public func step() {
        mjStep(model, data)
    }

    /// Synthesizes the robot's own state message from `mjData`.
    ///
    /// `state.crc` is left at its default (0): `UnitreeCRC` only defines the
    /// `LowCmd` checksum this plan's scope covers (the direction real
    /// firmware validates), and no `LowState`-flavored CRC function exists
    /// anywhere in this codebase to call — inventing one here would be an
    /// unreviewed checksum scheme, not a documented Unitree contract.
    public func lowState() -> LowState {
        var state = LowState()
        for c in 0..<Go2Adapter.jointCount {
            state.motorState[c].q = Float(data.qpos(at: qposAddressForJoint[c]))
            state.motorState[c].dq = Float(data.qvel(at: dofAddressForJoint[c]))
            state.motorState[c].tauEst = Float(lastTorques[c])
        }

        if let quatSensor {
            let v = data.sensorValues(quatSensor)
            state.imuState.quaternion = [Float(v[0]), Float(v[1]), Float(v[2]), Float(v[3])]
        }
        if let gyroSensor {
            let v = data.sensorValues(gyroSensor)
            state.imuState.gyroscope = [Float(v[0]), Float(v[1]), Float(v[2])]
        }
        if let accelSensor {
            let v = data.sensorValues(accelSensor)
            state.imuState.accelerometer = [Float(v[0]), Float(v[1]), Float(v[2])]
        }

        state.footForce = footContactForces().map { Int16(clamping: Int($0)) }
        return state
    }

    /// Summed contact normal force per foot geom, in canonical leg order.
    private func footContactForces() -> [Double] {
        var forces = [Double](repeating: 0, count: footGeomIds.count)
        for contact in data.contacts(max: 128) {
            for (leg, geomId) in footGeomIds.enumerated()
            where contact.geom1 == geomId || contact.geom2 == geomId {
                forces[leg] += contact.forceNormal
            }
        }
        return forces
    }

    // MARK: - Test hooks

    func setJointPositionForTesting(mujocoIndex: Int, value: Double) {
        let joints = model.joints
        data.setQpos(at: joints[mujocoIndex + 1].qposadr, value)  // +1 skips the free joint
        mjForward(model, data)
    }

    /// Reads a joint's qpos by MuJoCo's own declaration-order index, bypassing
    /// `qposAddressForJoint` entirely. Unlike `lowState()`, which reads back
    /// through the very canonical-order array a permutation bug would live
    /// in, this gives a test an independent ground truth: MuJoCo's tree order
    /// is fixed by the model XML, not by anything `Go2JointMap` computes.
    func jointPositionForTesting(mujocoIndex: Int) -> Double {
        let joints = model.joints
        return data.qpos(at: joints[mujocoIndex + 1].qposadr)  // +1 skips the free joint
    }

    func appliedTorquesForTesting() -> [Double] { lastTorques }
}
