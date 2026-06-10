#!/usr/bin/env python3
"""Compare a TorchScript policy against an ONNX policy on the same flat input."""

from __future__ import annotations

import argparse
import math
from typing import Sequence

import numpy as np


def parse_shape(value: str) -> tuple[int, ...]:
    dims = tuple(int(part) for part in value.replace("x", ",").split(",") if part)
    if not dims or any(dim <= 0 for dim in dims):
        raise argparse.ArgumentTypeError("shape must contain positive dimensions")
    return dims


def infer_onnx_shape(session) -> tuple[int, ...]:
    shape = []
    for dim in session.get_inputs()[0].shape:
        shape.append(1 if not isinstance(dim, int) or dim <= 0 else dim)
    return tuple(shape)


def flatten_first(output: Sequence[object]) -> np.ndarray:
    return np.asarray(output[0], dtype=np.float32).reshape(-1)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--onnx", required=True)
    parser.add_argument("--torchscript", required=True)
    parser.add_argument("--shape", type=parse_shape, help="Input shape, for example 1,128 or 1x128")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--cpu", action="store_true", help="Run TorchScript on CPU instead of MPS")
    args = parser.parse_args()

    import onnxruntime as ort
    import torch

    ort_session = ort.InferenceSession(args.onnx, providers=["CPUExecutionProvider"])
    shape = args.shape or infer_onnx_shape(ort_session)
    rng = np.random.default_rng(args.seed)
    x_np = rng.standard_normal(math.prod(shape), dtype=np.float32).reshape(shape)

    input_name = ort_session.get_inputs()[0].name
    ort_out = flatten_first(ort_session.run(None, {input_name: x_np}))

    use_mps = not args.cpu and torch.backends.mps.is_available()
    device = torch.device("mps" if use_mps else "cpu")
    module = torch.jit.load(args.torchscript, map_location=device)
    module.eval()
    with torch.no_grad():
      torch_out_tensor = module(torch.from_numpy(x_np).to(device))
    if isinstance(torch_out_tensor, (tuple, list)):
        torch_out_tensor = torch_out_tensor[0]
    torch_out = torch_out_tensor.detach().cpu().numpy().astype(np.float32).reshape(-1)

    n = min(ort_out.size, torch_out.size)
    diff = np.abs(ort_out[:n] - torch_out[:n])
    print(f"shape={shape}")
    print(f"torch_device={device}")
    print(f"onnx_output={ort_out.size} torch_output={torch_out.size} compared={n}")
    print(f"max_abs={float(diff.max()) if n else 0.0}")
    print(f"mean_abs={float(diff.mean()) if n else 0.0}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
