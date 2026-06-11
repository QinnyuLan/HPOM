# GEAR-SONIC Release Assets

This directory is the local drop location for SONIC deployment weights.
Weights are intentionally not tracked in git.

Expected files:

- `model_decoder.onnx`: SONIC policy decoder, used as `hpom-live --model`.
- `model_encoder.onnx`: SONIC reference encoder, used as `hpom-live --sonic-encoder`.
- `planner_sonic.onnx`: optional upstream locomotion planner asset, not required by HPOM sim2sim yet.

Download helper:

```bash
./scripts/download_sonic_assets.sh
```

Manual source: https://huggingface.co/nvidia/GEAR-SONIC
