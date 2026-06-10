# HPOM MuJoCo Models

Default smoke models are generated in `hpom.sim.mujoco_sim` as simple nested hinge chains. They are not Unitree official assets.

Use the generated models to validate UDP timing and `hpom-live` integration. For real simulation, pass a proper G1/H1 MJCF:

```bash
uv run hpom-mujoco-sim --xml /path/to/g1.xml --robot g1 --free-base
```

For floating-base humanoid MJCFs, `--free-base` maps joint state from `qpos[7:]` and `qvel[6:]`.

For local G1 `sim2sim`, HPOM now defaults to the curated G1 model under [assets/models/unitree/g1/29dof_mjlab](unitree/g1/29dof_mjlab). Put custom files under [assets/models/unitree/g1](unitree/g1) when you want to override that default.
