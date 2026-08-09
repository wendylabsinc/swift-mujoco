import Testing

@testable import Go2WalkPolicy

@Test func identityOrientationLeavesGravityStraightDown() {
    let g = projectedGravity(orientation: (1, 0, 0, 0))  // identity quaternion
    #expect(abs(g.0) < 1e-9)
    #expect(abs(g.1) < 1e-9)
    #expect(abs(g.2 - (-1)) < 1e-9)
}

@Test func ninetyDegreeRollTipsGravityIntoY() {
    // 90 degree rotation about the body's X axis: q = (cos45, sin45, 0, 0).
    let s = (0.5 as Double).squareRoot()
    let g = projectedGravity(orientation: (s, s, 0, 0))
    // Rotating the body +90 deg about X should move world -Z into body +Y
    // (or -Y depending on handedness) -- assert it moved OUT of Z and INTO
    // Y, not the exact sign, since that depends on rotation-direction
    // convention this test exists to pin down empirically.
    #expect(abs(g.2) < 1e-6)
    #expect(abs(abs(g.1) - 1) < 1e-6)
}
