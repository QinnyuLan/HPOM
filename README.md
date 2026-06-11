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

## SONIC G1 Sim2sim

SONIC uses the same HPOM UDP interface as the regular G1 policy: C++ `hpom-live` runs the ONNX decoder/encoder, and Python MuJoCo receives `PolicyCommandFrame` while sending `RobotStateFrame`.

Download the SONIC ONNX assets:

```bash
./scripts/download_sonic_assets.sh
```

Manual drop location:

```text
assets/policies/nvidia/gear_sonic/release/model_decoder.onnx
assets/policies/nvidia/gear_sonic/release/model_encoder.onnx
```

Run SONIC G1 tracking in MuJoCo:

```bash
./scripts/run_sonic_g1_sim2sim.sh --viewer --reference-mode g1
```

To track an exported G1 motion directory, pass a folder containing `joint_pos.csv` and optionally `joint_vel.csv`:

```bash
./scripts/run_sonic_g1_sim2sim.sh --viewer --reference-mode g1 --reference /path/to/motion_dir
```

Other reference interfaces are wired through the same runtime:

```bash
./scripts/run_sonic_g1_sim2sim.sh --viewer --reference-mode teleop
./scripts/run_sonic_g1_sim2sim.sh --viewer --reference-mode smpl
```

Headless SONIC validation:

```bash
./scripts/validate_sonic_g1_sim2sim.sh
```

Latency checks and CoreML tuning:

```bash
./build/hpom-bench-model \
  --model assets/policies/nvidia/gear_sonic/release/model_decoder.onnx \
  --robot g1

./build/hpom-bench-model \
  --model assets/policies/nvidia/gear_sonic/release/model_encoder.onnx \
  --robot g1
```

The default SONIC path uses ONNX Runtime + CoreML EP with static-shape CoreML subgraphs and fixed C++ tensor buffers. CoreML cache is intentionally off by default because stale or concurrently-written cache directories can make startup fail; enable it explicitly only for startup-time experiments:

```bash
./scripts/run_sonic_g1_sim2sim.sh \
  --viewer \
  --reference-mode g1 \
  --coreml-cache-dir .cache/hpom/coreml
```

Useful tuning switches: `--coreml-compute-units ane`, `--coreml-no-static-shapes`, `--coreml-mlprogram`, and `--sonic-encoder-cpu`.

## SONIC Reference Tracking

G1 reference mode runs directly from CSV motion folders. A few sample motions are vendored under:

```text
assets/references/sonic/g1/
```

Run the bundled G1 examples:

```bash
./scripts/run_sonic_g1_reference.sh --viewer
./scripts/run_sonic_g1_reference.sh --viewer --reference-dir assets/references/sonic/g1/squat_001__A359
./scripts/run_sonic_g1_reference.sh --viewer --reference-dir assets/references/sonic/g1/macarena_001__A545
```

Download and convert NVIDIA GEAR-SONIC Hugging Face `sample_data`:

```bash
./scripts/download_sonic_sample_data.sh
```

This creates:

```text
assets/references/sonic/g1/walk_forward_amateur_001__A001/
assets/references/sonic/smpl/walk_forward_amateur_001__A001/
```

Run those samples:

```bash
./scripts/run_sonic_g1_reference.sh --viewer --reference-dir assets/references/sonic/g1/walk_forward_amateur_001__A001
./scripts/run_sonic_smpl_reference.sh --viewer --reference-dir assets/references/sonic/smpl/walk_forward_amateur_001__A001
```

For custom G1 motion folders, pass a directory containing at least `joint_pos.csv`; `joint_vel.csv`, `body_pos.csv`, and `body_quat.csv` are optional but improve tracking.

SMPL mode is wired through the same runtime and currently reads a local motion directory with `smpl_joints.csv` or `smpl_joint.csv`, plus optional `smpl_anchor.csv`, `joint_pos.csv`, `joint_vel.csv`, and `body_quat.csv`:

```bash
./scripts/run_sonic_smpl_reference.sh --viewer --reference-dir assets/references/sonic/smpl/walk_forward_amateur_001__A001
```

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
