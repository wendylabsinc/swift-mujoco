# Provenance

This fixture (`actor.manifest.json`/`actor.weights.bin`,
`adaptation.manifest.json`/`adaptation.weights.bin`, `reference.json`) was
extracted by `Scripts/extract_go2_walk_policy.py` from the pretrained
`walk-these-ways-go2` checkpoint:

- **Source repo**: [`Teddy-Liao/walk-these-ways-go2`](https://github.com/Teddy-Liao/walk-these-ways-go2)
- **Branch**: `test_branch`
- **Checkpoint path**: `runs/gait-conditioned-agility/pretrain-go2/train/142238.667503/checkpoints/`
  (`body_latest.jit`, `adaptation_module_latest.jit`)
- **License**: MIT (see `docs/superpowers/specs/2026-08-09-go2-walk-policy-port-design.md`
  for the fuller licensing note on upstream `legged_gym`/`rsl_rl`-derived files)

SHA-256 of the two source `.jit` files as downloaded for this extraction:

```
0e091f829dcfbedd4ccca6752863e1e2feca105f79da07d04e3545b8815dcc13  adaptation_module_latest.jit
7b6e604e2147742a89ef50d91e7ee501023331b2589d1c3143a9d2ba858db7b5  body_latest.jit
```
