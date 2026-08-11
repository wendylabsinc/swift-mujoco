// Sources/SimHarness/InlineArrayEquality.swift

/// Element-wise `==` / `!=` for `InlineArray`.
///
/// `InlineArray` does not conform to `Equatable` in this toolchain, which
/// makes the fixed-size vectors on `Trace.Tick` (`basePosition`,
/// `projectedGravity`, `orientation`, `angularVelocity`) awkward to compare
/// — every comparison would otherwise be a hand-rolled loop at the call
/// site, which is both noisy and easy to get subtly wrong.
///
/// **Deliberately an operator, not a conformance.** Writing
/// `extension InlineArray: Equatable where Element: Equatable` would be a
/// retroactive conformance on a standard-library type we do not own: if a
/// future toolchain adds that conformance — and it very likely will — the
/// declarations collide and the build breaks. A plain operator overload
/// gives `a == b` at every call site with none of that exposure; the only
/// thing it cannot do is satisfy a generic `Equatable` constraint, which
/// nothing here needs.
///
/// Length is part of the type, so comparing a `[3 of Double]` against a
/// `[4 of Double]` is a compile error rather than a runtime `false` — a
/// property the equivalent `[Double]` comparison does not have.
public func == <let N: Int, Element: Equatable>(
    lhs: InlineArray<N, Element>, rhs: InlineArray<N, Element>
) -> Bool {
    for index in lhs.indices where lhs[index] != rhs[index] { return false }
    return true
}

public func != <let N: Int, Element: Equatable>(
    lhs: InlineArray<N, Element>, rhs: InlineArray<N, Element>
) -> Bool {
    !(lhs == rhs)
}
