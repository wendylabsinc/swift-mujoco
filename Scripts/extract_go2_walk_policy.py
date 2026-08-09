#!/usr/bin/env python3
"""
One-time extraction of the walk-these-ways-go2 pretrained policy's weights
into a portable fixture (JSON manifest + raw float32 binary blob) that the
Swift port loads directly, with no PyTorch dependency at runtime.

Usage:
    python3 Scripts/extract_go2_walk_policy.py \
        --actor /tmp/go2-walk-policy-checkpoint/body_latest.jit \
        --adaptation /tmp/go2-walk-policy-checkpoint/adaptation_module_latest.jit \
        --out-dir Tests/Go2WalkPolicyTests/Fixtures/go2-walk-policy
"""
import argparse
import json
from pathlib import Path

import torch


def extract_linear_layers(module, expected_count):
    """Return [(weight: Tensor[out,in], bias: Tensor[out])] in declaration order."""
    state = module.state_dict()
    weights = []
    biases = []
    for name, tensor in state.items():
        if name.endswith(".weight") and tensor.dim() == 2:
            weights.append(tensor)
        elif name.endswith(".bias") and tensor.dim() == 1:
            biases.append(tensor)
    if len(weights) != expected_count or len(biases) != expected_count:
        raise ValueError(
            f"expected {expected_count} Linear layers, found "
            f"{len(weights)} weight tensors and {len(biases)} bias tensors "
            f"in state_dict keys: {list(state.keys())}"
        )
    return list(zip(weights, biases))


def write_fixture(layers, out_dir: Path, prefix: str):
    manifest = []
    blob = bytearray()
    for i, (weight, bias) in enumerate(layers):
        w = weight.detach().cpu().numpy().astype("<f4")
        b = bias.detach().cpu().numpy().astype("<f4")
        manifest.append({"layer": i, "kind": "weight", "shape": list(w.shape), "offset": len(blob)})
        blob += w.tobytes()
        manifest.append({"layer": i, "kind": "bias", "shape": list(b.shape), "offset": len(blob)})
        blob += b.tobytes()

    manifest_path = out_dir / f"{prefix}.manifest.json"
    blob_path = out_dir / f"{prefix}.weights.bin"
    manifest_path.write_text(json.dumps({"tensors": manifest}, indent=2))
    blob_path.write_bytes(bytes(blob))
    print(f"wrote {manifest_path} ({len(manifest)} tensors)")
    print(f"wrote {blob_path} ({len(blob)} bytes)")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--actor", required=True)
    parser.add_argument("--adaptation", required=True)
    parser.add_argument("--out-dir", required=True)
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    actor = torch.jit.load(args.actor, map_location="cpu")
    adaptation = torch.jit.load(args.adaptation, map_location="cpu")

    actor_layers = extract_linear_layers(actor, expected_count=4)
    adaptation_layers = extract_linear_layers(adaptation, expected_count=3)

    write_fixture(actor_layers, out_dir, "actor")
    write_fixture(adaptation_layers, out_dir, "adaptation")

    # Reference input/output fixture for the Swift-side parity test. Mirrors
    # act_student's composition exactly: latent = adaptation(history);
    # raw_actions = actor(cat([history, latent], dim=-1)).
    torch.manual_seed(0)
    history = torch.randn(1, 2100)
    with torch.no_grad():
        latent = adaptation(history)
        actor_input = torch.cat((history, latent), dim=-1)
        raw_actions = actor(actor_input)

    reference = {
        "observationHistory": history.squeeze(0).tolist(),
        "expectedRawActions": raw_actions.squeeze(0).tolist(),
    }
    reference_path = out_dir / "reference.json"
    reference_path.write_text(json.dumps(reference, indent=2))
    print(f"wrote {reference_path}")


if __name__ == "__main__":
    main()
