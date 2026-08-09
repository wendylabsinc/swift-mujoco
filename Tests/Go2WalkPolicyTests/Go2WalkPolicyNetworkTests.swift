// Tests/Go2WalkPolicyTests/Go2WalkPolicyNetworkTests.swift
import Foundation
import Testing

@testable import Go2WalkPolicy

@Test func go2WalkPolicyNetworkMatchesThePyTorchReference() throws {
    let fixturesDir = URL(fileURLWithPath: #filePath)
        .deletingLastPathComponent()
        .appendingPathComponent("Fixtures/go2-walk-policy")

    let network = try Go2WalkPolicyNetwork.load(fixturesDirectory: fixturesDir)

    struct Reference: Decodable {
        let observationHistory: [Float]
        let expectedRawActions: [Float]
    }
    let referenceData = try Data(contentsOf: fixturesDir.appendingPathComponent("reference.json"))
    let reference = try JSONDecoder().decode(Reference.self, from: referenceData)

    #expect(reference.observationHistory.count == 2100)

    let rawActions = network.act(observationHistory: reference.observationHistory)

    #expect(rawActions.count == 12)
    for (index, (actual, expected)) in zip(rawActions, reference.expectedRawActions).enumerated() {
        #expect(abs(actual - expected) < 1e-3, "action \(index): got \(actual), expected \(expected)")
    }
}
