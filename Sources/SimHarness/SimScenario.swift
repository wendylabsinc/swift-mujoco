// Sources/SimHarness/SimScenario.swift

/// Runs exactly one episode under the given conditions and reports what
/// happened.
///
/// Deliberately has no associated metric type: metrics are reductions over
/// `Trace`, so a scenario cannot restrict which questions may be asked of
/// its episodes.
///
/// `async` because a conformer drives `Go2WalkPolicyControlDriver`, the one
/// shared control loop this repo runs in both simulation and on hardware,
/// and that loop's I/O boundary is asynchronous — it has to be, since the
/// hardware side of it publishes over DDS. A synchronous requirement here
/// would force the sim side to reimplement the loop instead of reusing it.
public protocol SimScenario: Sendable {
    func run(conditions: Conditions) async throws -> Trace
}
