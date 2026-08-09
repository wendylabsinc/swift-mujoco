// Sources/Go2WalkPolicy/Go2WalkPolicyNetwork.swift
import Foundation

/// The ported walk-these-ways-go2 policy: an adaptation MLP that encodes a
/// 2100-dim (30-step x 70-dim) observation history into a 2-dim latent
/// (friction + restitution estimates), and an actor MLP that takes
/// `[history, latent]` (2102-dim) and outputs 12 raw joint actions.
///
/// This is frozen-weight inference only, deliberately implemented without
/// MLX (this repo's own `Go2PolicyController` precedent already does the
/// same) so it can build for the robot's Linux companion computer, which
/// has no MLX/Metal.
public struct Go2WalkPolicyNetwork: Sendable {
    let adaptationLayer1: Go2WalkPolicyLinear  // 2100 -> 256
    let adaptationLayer2: Go2WalkPolicyLinear  // 256 -> 128
    let adaptationLayer3: Go2WalkPolicyLinear  // 128 -> 2
    let actorLayer1: Go2WalkPolicyLinear  // 2102 -> 512
    let actorLayer2: Go2WalkPolicyLinear  // 512 -> 256
    let actorLayer3: Go2WalkPolicyLinear  // 256 -> 128
    let actorLayer4: Go2WalkPolicyLinear  // 128 -> 12

    public init(
        adaptationLayer1: Go2WalkPolicyLinear, adaptationLayer2: Go2WalkPolicyLinear,
        adaptationLayer3: Go2WalkPolicyLinear, actorLayer1: Go2WalkPolicyLinear,
        actorLayer2: Go2WalkPolicyLinear, actorLayer3: Go2WalkPolicyLinear,
        actorLayer4: Go2WalkPolicyLinear
    ) {
        self.adaptationLayer1 = adaptationLayer1
        self.adaptationLayer2 = adaptationLayer2
        self.adaptationLayer3 = adaptationLayer3
        self.actorLayer1 = actorLayer1
        self.actorLayer2 = actorLayer2
        self.actorLayer3 = actorLayer3
        self.actorLayer4 = actorLayer4
    }

    public static func load(fixturesDirectory: URL) throws -> Go2WalkPolicyNetwork {
        let adaptationLayers = try Go2WalkPolicyWeightsLoader.loadLinearLayers(
            manifestURL: fixturesDirectory.appendingPathComponent("adaptation.manifest.json"),
            blobURL: fixturesDirectory.appendingPathComponent("adaptation.weights.bin"),
            expectedLayerCount: 3)
        let actorLayers = try Go2WalkPolicyWeightsLoader.loadLinearLayers(
            manifestURL: fixturesDirectory.appendingPathComponent("actor.manifest.json"),
            blobURL: fixturesDirectory.appendingPathComponent("actor.weights.bin"),
            expectedLayerCount: 4)
        return Go2WalkPolicyNetwork(
            adaptationLayer1: adaptationLayers[0], adaptationLayer2: adaptationLayers[1],
            adaptationLayer3: adaptationLayers[2], actorLayer1: actorLayers[0],
            actorLayer2: actorLayers[1], actorLayer3: actorLayers[2], actorLayer4: actorLayers[3])
    }

    /// - Parameter observationHistory: exactly 2100 values (30 steps x
    ///   70-dim, oldest first — see `Go2WalkPolicyObservationHistory`).
    /// - Returns: 12 raw action values, BEFORE clip/scale/offset (see
    ///   `Go2WalkPolicyAction` in Task 3).
    public func act(observationHistory: [Float]) -> [Float] {
        precondition(
            observationHistory.count == 2100,
            "Go2WalkPolicyNetwork.act: expected a 2100-dim history, got \(observationHistory.count)")

        var h = go2WalkPolicyELU(adaptationLayer1(observationHistory))
        h = go2WalkPolicyELU(adaptationLayer2(h))
        let latent = adaptationLayer3(h)  // 2 values, no activation on the last layer

        var actorInput = observationHistory
        actorInput.append(contentsOf: latent)  // 2102

        var a = go2WalkPolicyELU(actorLayer1(actorInput))
        a = go2WalkPolicyELU(actorLayer2(a))
        a = go2WalkPolicyELU(actorLayer3(a))
        return actorLayer4(a)  // 12 values, linear (no activation)
    }
}
