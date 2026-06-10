# HPOM: Humanoid Policy On Mac

![HPOM Framework](docs/img/framework.png)

HPOM runs a Unitree G1 humanoid policy on macOS while speaking the same UDP state/command protocol to either MuJoCo simulation or a Unitree SDK2 bridge.

Current status:

- Mac native C++ `hpom-live` with ONNX Runtime + CoreML EP.
- Python MuJoCo G1 sim2sim managed by `uv`.
- G1 MuJoCo XML/STL assets and ONNX policy under `assets/`.
- `3rdparty/` is reference-only and ignored by git.

## Quick Start

Install the Mac build dependencies:

```bash
brew install cmake onnxruntime uv
```

Create the Python environment with `uv`:

```bash
cd HPOM
./scripts/setup_python.sh
source .venv/bin/activate
```

`scripts/setup_python.sh` runs `uv sync` against `pyproject.toml` and `uv.lock`, creating `.venv` with the default MuJoCo simulation dependencies. Optional Python tooling can be added with extras:

```bash
HPOM_UV_EXTRAS="onnx torch mlx dev" ./scripts/setup_python.sh
```

Configure the Mac runtime environment and build the C++ tools:

```bash
source ./scripts/source_macos_env.sh
./scripts/build_mac.sh
```

`scripts/source_macos_env.sh` sets `HPOM_ROOT`, `HPOM_BUILD_DIR`, and auto-detects Homebrew ONNX Runtime at `/opt/homebrew/opt/onnxruntime` or `/usr/local/opt/onnxruntime`. Set `ONNXRUNTIME_ROOT` before sourcing it if ONNX Runtime is installed elsewhere.

Run G1 sim2sim with viewer:

```bash
./scripts/run_g1_sim2sim.sh --viewer
```

Run with a forward velocity command:

```bash
./scripts/run_g1_sim2sim.sh --viewer --cmd-vx 0.2
```

macOS requires MuJoCo viewer processes to run through `mjpython`; `scripts/run_mujoco_sim.sh` switches automatically when `--viewer` is present.

## Headless Validation

Use this before trusting a viewer run:

```bash
./scripts/validate_g1_sim2sim.sh
```

Velocity-command validation:

```bash
HPOM_CMD_VX=0.2 \
HPOM_MIN_BASE_X_DISPLACEMENT=0.05 \
./scripts/validate_g1_sim2sim.sh
```

The validator checks ONNX Runtime backend selection, command flow, invalid frames, watchdog blocks, finite MuJoCo state, base height, base attitude, and optional x displacement.

## Build Notes

The Mac build script auto-detects Homebrew ONNX Runtime:

```bash
source ./scripts/source_macos_env.sh
./scripts/build_mac.sh
```

If using a custom ONNX Runtime install:

```bash
export ONNXRUNTIME_ROOT=/path/to/onnxruntime
source ./scripts/source_macos_env.sh
./scripts/build_mac.sh
```

Useful checks:

```bash
./build/hpom-bench-model \
  --model assets/policies/unitree/g1/mjlab_velocity_v0/policy.onnx \
  --robot g1

./build/hpom-bench-loop --robot g1 --rate-hz 500 --seconds 10
```

## Main Paths

- `src/`, `include/`: C++ runtime, policy loop, UDP protocol, SDK2 bridge.
- `python/hpom/`: Python wire helpers, profiles, MuJoCo sim backend.
- `scripts/`: build, environment, sim2sim, validation, and bridge launchers.
- `docker/sdk2-bridge/`: Dockerized Unitree SDK2 bridge setup.
- `assets/models/`: tracked MuJoCo model assets used by sim2sim.
- `assets/policies/`: tracked ONNX policies and deploy YAML used by the runtime.
- `3rdparty/`: ignored reference source only.

## Sim2Real Skeleton

Create local bridge config:

```bash
cp config/hpom.env.example config/hpom.env
```

Start the SDK2 bridge:

```bash
./scripts/run_sdk2_bridge.sh
```

Run policy:

```bash
./scripts/run_policy_rt.sh \
  --model assets/policies/unitree/g1/mjlab_velocity_v0/policy.onnx \
  --robot g1 \
  --profile unitree_mjlab_g1_velocity_v0 \
  --rate-hz 500
```

Motor writes require both `HPOM_ENABLE_MOTORS=1` for the bridge and `--enable-motors` for `hpom-live`.

More detail lives in [docs/simulation.md](docs/simulation.md).
