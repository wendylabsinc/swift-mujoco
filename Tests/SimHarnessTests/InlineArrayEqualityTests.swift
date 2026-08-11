// Tests/SimHarnessTests/InlineArrayEqualityTests.swift
import Testing

@testable import SimHarness

@Test func equalInlineArraysCompareEqual() {
    let a: [3 of Double] = [1, 2, 3]
    let b: [3 of Double] = [1, 2, 3]
    #expect(a == b)
    #expect(!(a != b))
}

/// Every element must be checked, not just the first or the last -- a loop
/// that returns early on the wrong index would still pass a test that only
/// differs in position 0.
@Test func aDifferenceInAnyPositionIsDetected() {
    let base: [4 of Double] = [1, 2, 3, 4]
    for index in 0..<4 {
        var other = base
        other[index] = 99
        #expect(base != other, "difference at index \(index) was not detected")
    }
}

@Test func emptyInlineArraysAreEqual() {
    let a: [0 of Double] = []
    let b: [0 of Double] = []
    #expect(a == b)
}

/// Works for any Equatable element, not just the Doubles this was added
/// for.
@Test func equalityWorksForNonNumericElements() {
    let a: [2 of String] = ["mcf", "damping"]
    let b: [2 of String] = ["mcf", "damping"]
    let c: [2 of String] = ["mcf", "normal"]
    #expect(a == b)
    #expect(a != c)
}

/// The case that motivated this: `Trace.Tick`'s vectors compare directly
/// rather than needing a hand-rolled loop at each call site.
@Test func traceTickVectorsCompareDirectly() {
    let quaternion: [4 of Double] = [0.7071, 0, 0.7071, 0]
    let angularVelocity: [3 of Double] = [0.1, 0.2, 0.3]
    let tick = Trace.Tick(
        time: 1.0,
        jointPositions: [Double](repeating: 0, count: 12),
        jointVelocities: [Double](repeating: 0, count: 12),
        commandedPositions: [Double](repeating: 0, count: 12),
        commandedKp: 20, commandedKd: 0.5,
        basePosition: [0, 0, 0.32],
        projectedGravity: [0, 0, -1],
        orientation: quaternion,
        angularVelocity: angularVelocity,
        footContacts: [true, true, true, true],
        footForces: [Double](repeating: 0, count: 4))

    #expect(tick.orientation == quaternion)
    #expect(tick.angularVelocity == angularVelocity)
    #expect(tick.basePosition == [0, 0, 0.32])
}
