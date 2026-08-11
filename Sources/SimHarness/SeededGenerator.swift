/// Deterministic RNG so a seed always reproduces the same episode.
///
/// SplitMix64 -- chosen because it is a handful of lines, has no state
/// beyond a single UInt64, and passes the statistical bar this needs
/// (jittering initial conditions, not cryptography). Swift's
/// `SystemRandomNumberGenerator` is explicitly unsuitable: reproducing a
/// failing episode from its seed is the property that makes a red sweep
/// actionable rather than a mystery.
public struct SeededGenerator: RandomNumberGenerator, Sendable {
    private var state: UInt64

    public init(seed: UInt64) {
        self.state = seed
    }

    public mutating func next() -> UInt64 {
        // The odd increment (golden-ratio derived) is what keeps seed 0
        // from producing a constant stream.
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
}

extension SeededGenerator {
    /// A value uniformly in `-magnitude...magnitude`.
    public mutating func symmetricJitter(magnitude: Double) -> Double {
        guard magnitude != 0 else { return 0 }
        return Double.random(in: -magnitude...magnitude, using: &self)
    }
}
