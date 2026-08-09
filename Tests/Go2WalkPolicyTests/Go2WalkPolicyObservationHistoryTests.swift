import Testing

@testable import Go2WalkPolicy

@Test func startsZeroFilledAtTheDocumentedDimension() {
    let history = Go2WalkPolicyObservationHistory()
    #expect(history.flattened.count == 2100)
    #expect(history.flattened.allSatisfy { $0 == 0 })
}

@Test func appendDropsTheOldestStepAndKeepsTheRest() {
    var history = Go2WalkPolicyObservationHistory()
    let stepA = [Float](repeating: 1, count: 70)
    let stepB = [Float](repeating: 2, count: 70)
    history.append(stepA)
    history.append(stepB)

    // 28 zero-filled steps still at the front, then stepA, then stepB.
    let flattened = history.flattened
    #expect(flattened[0..<(28 * 70)].allSatisfy { $0 == 0 })
    #expect(Array(flattened[(28 * 70)..<(29 * 70)]) == stepA)
    #expect(Array(flattened[(29 * 70)..<(30 * 70)]) == stepB)
}
