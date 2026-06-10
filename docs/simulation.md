# HPOM MuJoCo Simulation

HPOM 的仿真后端是一个 Python MuJoCo 进程，它使用和 `hpom-sdk2-bridge` 相同的 UDP wire protocol。这样 `hpom-live` 不需要区分自己连接的是真机还是仿真。

现在 HPOM 的 G1 仿真路径主要使用一套工程化整理后的 deploy 语义：

- `unitree_mjlab_g1_velocity_v0`：对齐 `3rdparty/unitree_rl_mjlab`

共同点是：

- 对 policy 暴露 deploy-order state / command
- 默认 policy 节拍取 deploy `step_dt=0.02`
- MuJoCo 只负责动力学和 native/model order，profile 负责 model/native 和 policy order 之间的映射

为了避免运行时依赖 `3rdparty/...`，HPOM 已经把 G1 运行所需文件整理到本地 `assets/` 路径：

- [assets/models/unitree/g1/29dof_mjlab](../assets/models/unitree/g1/29dof_mjlab)
- [assets/policies/unitree/g1/mjlab_velocity_v0](../assets/policies/unitree/g1/mjlab_velocity_v0)

当前 sim2sim 默认路径直接使用 `assets/models/` 下的 G1 MuJoCo XML 和 `assets/policies/` 下的 velocity policy。

```text
hpom-live / policy-rt
  receives RobotStateFrame   <--- UDP 46000 ---  hpom-mujoco-sim
  sends    PolicyCommandFrame ---> UDP 46001 ---> hpom-mujoco-sim
```

## Python Environment

Python 环境由 `uv` 管理：

```bash
./scripts/setup_python.sh
```

这会创建 `.venv` 并安装默认依赖：`mujoco` 和 `numpy`。如果本机没有 `uv`，脚本会优先用 Homebrew 安装。

可选额外依赖：

```bash
HPOM_UV_EXTRAS="onnx" ./scripts/setup_python.sh
HPOM_UV_EXTRAS="onnx torch mlx" ./scripts/setup_python.sh
```

## Quick Smoke

Terminal 1, 启动 Mac policy loop：

```bash
./build/hpom-live --robot g1 --profile unitree_mjlab_g1_velocity_v0 --rate-hz 500
```

Terminal 2, 启动 MuJoCo 仿真：

```bash
./scripts/run_mujoco_sim.sh \
  --xml assets/models/unitree/g1/29dof_mjlab/scene.xml \
  --robot g1 \
  --profile unitree_mjlab_g1_velocity_v0 \
  --duration-s 10
```

不传 `--xml` 时，仿真进程会生成一个 29 DOF 的嵌套 hinge-chain smoke 模型。它只用于验证 UDP 协议、时序和控制律，不是 Unitree 官方模型。

## Real MJCF

换成真实 G1/H1 MJCF：

```bash
./scripts/run_mujoco_sim.sh \
  --xml /path/to/g1.xml \
  --robot g1 \
  --profile auto \
  --free-base \
  --rate-hz 500
```

对于 G1，推荐直接用本地一键脚本：

```bash
./scripts/run_g1_sim2sim.sh --viewer
```

它会：

- 使用当前工程内 `assets/models/unitree/g1/29dof_mjlab/scene.xml`
- 使用当前工程内 `assets/policies/unitree/g1/mjlab_velocity_v0/policy.onnx`
- 启动 `hpom-live`
- 启动 `hpom-mujoco-sim`

Headless 验收建议使用：

```bash
./scripts/validate_g1_sim2sim.sh
```

这个脚本会先确认 C++ ONNX Runtime backend 可用，然后运行 vendored G1 MJCF + ONNX policy 的 sim2sim，并要求：

- command frame 数量达到阈值
- invalid command 为 0
- watchdog block 为 0
- MuJoCo 状态没有非有限值
- free-base 高度和 roll/pitch 没有明显异常

如果要验证速度命令确实让机器人前进，可以加：

```bash
HPOM_CMD_VX=0.2 HPOM_MIN_BASE_X_DISPLACEMENT=0.05 ./scripts/validate_g1_sim2sim.sh
```

`--free-base` 等价于：

```text
--qpos-offset 7 --qvel-offset 6
```

这适合常见 floating-base humanoid MJCF，其中 base pose 占 `qpos[0:7]`，base velocity 占 `qvel[0:6]`，关节从后面开始。

如果模型 actuator 排列不是从第一个 actuator 开始，使用：

```bash
--actuator-offset N
```

如果 MJCF 的 joint / actuator 顺序已经是 policy order，使用：

```bash
--model-order policy
```

默认 `--model-order native`，这会让仿真用 deploy profile 的 `joint_ids_map` 在 model/native order 和 policy order 之间做重排。这更接近 `unitree_mujoco + g1_ctrl` 的实际部署形态。

## Control Law

仿真进程收到 `PolicyCommandFrame` 后，会先把 policy-order command 映射回 model/native order，再对每个受控关节计算：

```text
tau = kp * (q_des - q) + kd * (dq_des - dq) + tau_ff
```

然后写入 MuJoCo `data.ctrl`。状态上报时则反过来，把 model/native order 的 `q / dq / tau` 重排成 policy order 再发给 `hpom-live`。默认最大 torque 被 `--max-tau 150` 限幅。

如果 policy command 超过 `--watchdog-ms` 没有更新，或者 command 没有 enable，仿真进入阻尼模式：

```text
tau = -safe_kd * dq
```

这和真机 bridge 的 watchdog 思路一致。

## Viewer

开启 MuJoCo viewer：

```bash
./scripts/run_mujoco_sim.sh --robot g1 --viewer
```

macOS 上 MuJoCo 要求 viewer 进程由 `mjpython` 启动；`run_mujoco_sim.sh` 已经会在检测到 `--viewer` 时自动切换，所以不要直接运行 `uv run hpom-mujoco-sim --viewer`。

viewer 会降低实时性测量可信度；benchmark 时建议不开。

## Optional Tools

探测 Python 加速栈：

```bash
uv run hpom-accel-probe
```

比较 TorchScript 和 ONNX 的单输入单输出数值：

```bash
uv run hpom-torch-onnx-compare \
  --onnx policy.onnx \
  --torchscript policy.ts \
  --shape 1,128
```

这些工具只用于离线校验，不参与实时 C++ 控制链路。
