/// Detects loss of balance from the same `projectedGravity` vector the
/// observation already computes: when upright, `-projectedGravity.z ~= 1`;
/// it falls toward 0 (and below) as the base tips over. Triggers at 45
/// degrees from vertical (`cos(45 deg) ~= 0.707`) -- a conservative default
/// well short of an actual fall, used identically in sim (Task 4) and real
/// hardware (Task 5) so both share one tested definition of "fallen."
public enum Go2WalkPolicyFallDetector {
    public static let uprightThreshold: Double = 0.70710678  // cos(45 degrees)

    public static func isFallen(projectedGravity: (Double, Double, Double)) -> Bool {
        -projectedGravity.2 < uprightThreshold
    }
}
