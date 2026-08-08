// Sources/MuJoCoRLEnv/PolicyCheckpoint.swift
import Foundation

/// JSON-serializable snapshot of `PolicyWeights`, for saving/loading trained
/// policies to disk. Shared by every demo that trains or loads a policy
/// (`go2-locomotion-demo`, `go2-policy-demo`), so the format has only one
/// definition to keep in sync.
public struct PolicyCheckpoint: Codable {
    public let w1: [Float]
    public let b1: [Float]
    public let w2: [Float]
    public let b2: [Float]
    public let logStd: [Float]
    public let inputDimensions: Int
    public let hiddenDimensions: Int
    public let actionDimensions: Int

    public init(
        w1: [Float], b1: [Float], w2: [Float], b2: [Float], logStd: [Float],
        inputDimensions: Int, hiddenDimensions: Int, actionDimensions: Int
    ) {
        self.w1 = w1
        self.b1 = b1
        self.w2 = w2
        self.b2 = b2
        self.logStd = logStd
        self.inputDimensions = inputDimensions
        self.hiddenDimensions = hiddenDimensions
        self.actionDimensions = actionDimensions
    }
}

public func saveCheckpoint(_ weights: PolicyWeights, to url: URL) throws {
    let checkpoint = PolicyCheckpoint(
        w1: weights.w1, b1: weights.b1, w2: weights.w2, b2: weights.b2, logStd: weights.logStd,
        inputDimensions: weights.inputDimensions, hiddenDimensions: weights.hiddenDimensions,
        actionDimensions: weights.actionDimensions
    )
    try JSONEncoder().encode(checkpoint).write(to: url, options: .atomic)
}

public func loadCheckpoint(from url: URL) throws -> PolicyWeights {
    let checkpoint = try JSONDecoder().decode(PolicyCheckpoint.self, from: Data(contentsOf: url))
    return PolicyWeights(
        w1: checkpoint.w1, b1: checkpoint.b1, w2: checkpoint.w2, b2: checkpoint.b2,
        logStd: checkpoint.logStd, inputDimensions: checkpoint.inputDimensions,
        hiddenDimensions: checkpoint.hiddenDimensions, actionDimensions: checkpoint.actionDimensions
    )
}
