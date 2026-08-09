// Sources/Go2WalkPolicy/Go2WalkPolicyLinear.swift
import Foundation

/// A single fully-connected layer: `y = W*x + b`. `weight[o]` is row `o`
/// (length `inputDim`); `weight.count` is `outputDim`.
public struct Go2WalkPolicyLinear: Sendable {
    public let weight: [[Float]]
    public let bias: [Float]

    public init(weight: [[Float]], bias: [Float]) {
        precondition(weight.count == bias.count, "Go2WalkPolicyLinear: weight/bias row-count mismatch")
        self.weight = weight
        self.bias = bias
    }

    public func callAsFunction(_ input: [Float]) -> [Float] {
        precondition(
            !weight.isEmpty && input.count == weight[0].count,
            "Go2WalkPolicyLinear: expected \(weight.first?.count ?? -1)-dim input, got \(input.count)")
        var output = [Float](repeating: 0, count: weight.count)
        for o in 0..<weight.count {
            var sum: Float = 0
            let row = weight[o]
            for i in 0..<input.count {
                sum += row[i] * input[i]
            }
            output[o] = sum + bias[o]
        }
        return output
    }
}

/// ELU: `x` where positive, `exp(x) - 1` where not. Matches the checkpoint's
/// own activation (`nn.ELU()`'s default `alpha=1.0`).
func go2WalkPolicyELU(_ x: [Float]) -> [Float] {
    x.map { $0 > 0 ? $0 : Foundation.expf($0) - 1 }
}
