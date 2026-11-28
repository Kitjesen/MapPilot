# Simulation adapters

Adapters translate at runtime seams but do not advance physics or own session
lifecycle.

## Contents

| Path | Responsibility |
| --- | --- |
| `shm/` | Carry RobotSimUE RGB/depth frames through camera shared memory. |
| `gazebo/` | Keep the explicit ROS/Gazebo compatibility bridge and TF smoke surface. |

Native typed Zenoh/DDS MuJoCo simulation adapters now live in the pure-Rust
workspace crate `src/kernels/sim/sim_adapters/` (`lingtu_sim_adapters`), built
via `scripts/build/build_mujoco_native_dds.sh` (Linux) and
`scripts/build/build_mujoco_native_dds_windows.ps1` (Windows).

## Boundary

Adapters translate protocols. They do not own simulation time, physics,
SessionRuntime lifecycle, Product selection, or motion policy. Add a sibling
only for a distinct transport seam.
