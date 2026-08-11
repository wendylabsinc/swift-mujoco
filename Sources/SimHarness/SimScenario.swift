// Sources/SimHarness/SimScenario.swift

/// Runs exactly one episode under the given conditions and reports what
/// happened.
///
/// Deliberately has no associated metric type: metrics are reductions over
/// `Trace`, so a scenario cannot restrict which questions may be asked of
/// its episodes.
public protocol SimScenario: Sendable {
    /// Stable across runs -- it keys baselines in sub-project 2.
    var name: String { get }
    func run(conditions: Conditions) throws -> Trace
}
