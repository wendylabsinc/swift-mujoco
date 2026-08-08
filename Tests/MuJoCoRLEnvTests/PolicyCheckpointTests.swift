// Tests/MuJoCoRLEnvTests/PolicyCheckpointTests.swift
import Foundation
import Testing

@testable import MuJoCoRLEnv

@Test func checkpointRoundTripsAllFields() throws {
    let weights = PolicyWeights(
        w1: [1, 2, 3, 4], b1: [5, 6], w2: [7, 8], b2: [9],
        logStd: [-0.5, -0.5], inputDimensions: 2, hiddenDimensions: 2, actionDimensions: 1
    )
    let url = FileManager.default.temporaryDirectory
        .appendingPathComponent("policy-checkpoint-test-\(UUID().uuidString).json")
    defer { try? FileManager.default.removeItem(at: url) }

    try saveCheckpoint(weights, to: url)
    let loaded = try loadCheckpoint(from: url)

    #expect(loaded.w1 == weights.w1)
    #expect(loaded.b1 == weights.b1)
    #expect(loaded.w2 == weights.w2)
    #expect(loaded.b2 == weights.b2)
    #expect(loaded.logStd == weights.logStd)
    #expect(loaded.inputDimensions == weights.inputDimensions)
    #expect(loaded.hiddenDimensions == weights.hiddenDimensions)
    #expect(loaded.actionDimensions == weights.actionDimensions)
}

@Test func loadingAMissingFileThrows() {
    let url = FileManager.default.temporaryDirectory
        .appendingPathComponent("policy-checkpoint-does-not-exist-\(UUID().uuidString).json")
    #expect(throws: (any Error).self) {
        try loadCheckpoint(from: url)
    }
}
