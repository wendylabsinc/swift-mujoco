// Sources/RobotKitGo2/MotionControlWatch.swift

/// Decides, from one `MotionSwitcherClient.checkMode()` result, whether
/// something has taken the motors back mid-run.
///
/// **Why this exists.** Both real-hardware tools query the motion switcher
/// exactly once, at startup: they release whatever service is active,
/// verify the release took, and then never look again. That was observed
/// to be insufficient on a real Go2 — a run that had started cleanly ended
/// up contesting the motors with something else, and the tool published
/// `LowCmd` into that contest for its whole duration without saying a
/// word. Two controllers driving the same motors is the hazard the release
/// sequence exists to prevent, and checking once only prevents it at t=0.
///
/// A release is not permanent. Nothing holds it once the releasing process
/// exits, so the robot's own motion service can return between runs — or,
/// the case this guards, during one.
///
/// The decision is deliberately separate from the polling so it can be
/// tested without a robot or a DDS transport.
public enum MotionControlWatch {
    public enum Decision: Equatable {
        case continueRunning
        /// A motion-control service is active again. The caller should
        /// stop publishing and exit rather than compete for the motors.
        case reclaimed(serviceName: String)
    }

    /// - Parameter checkModeResult: the outcome of one `checkMode()` call.
    /// - Returns: `.reclaimed` only on a positive observation that a
    ///   service is active. A *failed* query returns `.continueRunning`:
    ///   an RPC timeout is not evidence of reclamation, aborting a walking
    ///   robot on a transient DDS hiccup would be worse than the problem
    ///   this solves, and genuine loss of comms is already covered by the
    ///   `LowState` watchdog.
    public static func decide(
        _ checkModeResult: Result<(form: String, name: String), any Error>
    ) -> Decision {
        guard case .success(let mode) = checkModeResult else { return .continueRunning }
        let name = mode.name.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !name.isEmpty else { return .continueRunning }
        return .reclaimed(serviceName: name)
    }
}
