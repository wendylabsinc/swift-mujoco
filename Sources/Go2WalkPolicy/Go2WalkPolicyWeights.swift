// Sources/Go2WalkPolicy/Go2WalkPolicyWeights.swift
import Foundation

struct Go2WalkPolicyWeightsError: Error, CustomStringConvertible {
    let description: String
}

enum Go2WalkPolicyWeightsLoader {
    private struct TensorEntry: Decodable {
        let layer: Int
        let kind: String
        let shape: [Int]
        let offset: Int
    }
    private struct Manifest: Decodable {
        let tensors: [TensorEntry]
    }

    /// Loads a set of `Go2WalkPolicyLinear` layers from a manifest+blob
    /// fixture pair (see Task 1's format), in ascending `layer` order.
    static func loadLinearLayers(
        manifestURL: URL, blobURL: URL, expectedLayerCount: Int
    ) throws -> [Go2WalkPolicyLinear] {
        let manifest = try JSONDecoder().decode(Manifest.self, from: Data(contentsOf: manifestURL))
        let blob = try Data(contentsOf: blobURL)

        func readFloats(offset: Int, count: Int) -> [Float] {
            blob.withUnsafeBytes { raw -> [Float] in
                let base = raw.baseAddress!.advanced(by: offset).assumingMemoryBound(to: Float.self)
                return Array(UnsafeBufferPointer(start: base, count: count))
            }
        }

        var weightsByLayer: [Int: [Float]] = [:]
        var biasesByLayer: [Int: [Float]] = [:]
        var shapesByLayer: [Int: [Int]] = [:]

        for entry in manifest.tensors {
            let count = entry.shape.reduce(1, *)
            let values = readFloats(offset: entry.offset, count: count)
            switch entry.kind {
            case "weight":
                weightsByLayer[entry.layer] = values
                shapesByLayer[entry.layer] = entry.shape
            case "bias":
                biasesByLayer[entry.layer] = values
            default:
                throw Go2WalkPolicyWeightsError(description: "unknown tensor kind '\(entry.kind)'")
            }
        }

        guard weightsByLayer.count == expectedLayerCount, biasesByLayer.count == expectedLayerCount else {
            throw Go2WalkPolicyWeightsError(
                description:
                    "expected \(expectedLayerCount) layers, found \(weightsByLayer.count) weight "
                    + "tensors and \(biasesByLayer.count) bias tensors")
        }

        return try (0..<expectedLayerCount).map { layer in
            guard let flatWeight = weightsByLayer[layer], let bias = biasesByLayer[layer],
                let shape = shapesByLayer[layer], shape.count == 2
            else {
                throw Go2WalkPolicyWeightsError(description: "missing or malformed layer \(layer)")
            }
            let outputDim = shape[0]
            let inputDim = shape[1]
            var rows: [[Float]] = []
            rows.reserveCapacity(outputDim)
            for o in 0..<outputDim {
                let start = o * inputDim
                rows.append(Array(flatWeight[start..<(start + inputDim)]))
            }
            return Go2WalkPolicyLinear(weight: rows, bias: bias)
        }
    }
}
