# Local G1 MuJoCo Assets

This directory is the local home for custom G1 MuJoCo models used by HPOM `sim2sim`.

Expected usage:

- place your real G1 MJCF/XML here
- place any referenced mesh / texture assets under this directory as well
- keep asset references relative to this directory so HPOM does not depend on `3rdparty/...`

Recommended filenames:

- `scene_29dof.xml`
- `scene.xml`
- `g1.xml`

The helper script [run_g1_sim2sim.sh](../../../scripts/run_g1_sim2sim.sh) looks for those filenames automatically, but it now prefers the curated `29dof_mjlab/scene.xml` first.

HPOM has already copied the ready-to-use MuJoCo G1 assets into:

- [29dof_mjlab](29dof_mjlab)
- [assets/policies/unitree/g1/mjlab_velocity_v0](../../../../policies/unitree/g1/mjlab_velocity_v0)

For most cases you do not need to place a separate XML here unless you want to override the default.

Raw USD assets that are not used by the MuJoCo sim2sim path are intentionally not kept here.
