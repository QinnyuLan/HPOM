#!/usr/bin/env python3
"""Probe optional HPOM acceleration runtimes on macOS."""

from __future__ import annotations

import importlib.util
import platform


def has_module(name: str) -> bool:
    try:
        return importlib.util.find_spec(name) is not None
    except ModuleNotFoundError:
        return False


def main() -> int:
    print(f"platform={platform.platform()}")
    print(f"machine={platform.machine()}")

    if has_module("torch"):
        import torch

        print(f"torch={torch.__version__}")
        print(f"torch_mps_built={torch.backends.mps.is_built()}")
        print(f"torch_mps_available={torch.backends.mps.is_available()}")
    else:
        print("torch=missing")

    if has_module("mlx.core"):
        import mlx.core as mx

        value = mx.sum(mx.array([1.0, 2.0, 3.0])).item()
        print(f"mlx=available test_sum={value}")
    else:
        print("mlx=missing")

    if has_module("onnxruntime"):
        import onnxruntime as ort

        print(f"onnxruntime={ort.__version__}")
        print("onnxruntime_providers=" + ",".join(ort.get_available_providers()))
    else:
        print("onnxruntime=missing")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
