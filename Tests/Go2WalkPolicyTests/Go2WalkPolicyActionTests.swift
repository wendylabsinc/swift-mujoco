import Testing

@testable import Go2WalkPolicy

@Test func clippingBoundsToTenInEachDirection() {
    let raw: [Float] = [15, -15] + [Float](repeating: 0, count: 10)
    let clipped = Go2WalkPolicyAction.clipped(raw)
    #expect(clipped[0] == 10)
    #expect(clipped[1] == -10)
}

@Test func jointTargetsApplyHipReductionOnlyToHipIndices() {
    let clipped = [Float](repeating: 4, count: 12)  // 4 * 0.25 = 1.0 before hip reduction
    let targets = Go2WalkPolicyAction.jointTargets(clippedActions: clipped)
    for hip in Go2WalkPolicyAction.hipIndices {
        // 4 * 0.25 * 0.5 + default = 0.5 + default
        #expect(abs(targets[hip] - (0.5 + Go2WalkPolicyAction.defaultJointPositions[hip])) < 1e-5)
    }
    for nonHip in (0..<12).filter({ !Go2WalkPolicyAction.hipIndices.contains($0) }) {
        // 4 * 0.25 + default = 1.0 + default, no reduction
        #expect(abs(targets[nonHip] - (1.0 + Go2WalkPolicyAction.defaultJointPositions[nonHip])) < 1e-5)
    }
}
