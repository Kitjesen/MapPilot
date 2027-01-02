# Navigation file index

This is a short index of the current navigation implementation.

| Need | Start here |
| --- | --- |
| Product navigation flow | `README.md`, `../kernels/nav/nav_rt/src/bin/navd.rs` |
| Host goal/cancel/stop entry | `services/goals.py`, `commands/module.py` |
| Agent/MCP navigation surface | `skills/skills_module.py` |
| Native client boundary | `adapters/native/`, `../kernels/nav/nav_client/` |
| Inspection | `inspection/service.py`, `../kernels/nav/inspection_core/` |
| Global planning (MLS / TopoNav3D) | `../kernels/nav/toponav/` |
| Sensors, geometry & local map / SCAN | `../kernels/nav/nav_sensors/`, `../kernels/nav/nav_geom/`, `../kernels/nav/nav_local/` |
| Local control (ESDF-MPPI / FSM / tracking / recovery) | `../kernels/nav/nav_ctrl/`, `../kernels/nav/nav_core/` |
| Waypoint missions | `../kernels/nav/nav_mission/` |
| Traversability daemon & keyboard teleop | `../kernels/nav/traversability_rt/`, `../kernels/nav/operator_keyboard/` |
| Exploration core & daemon | `../kernels/explore/explore_core/`, `../kernels/explore/explore_rt/` |
| Navigation daemon & Zenoh/DDS boundary | `../kernels/nav/nav_rt/src/bin/navd.rs`, `../kernels/nav/nav_rt/src/bin/navd/` |
| Tests | `../../tests/nav/`, `../../tests/runtime/`, `../../tests/contracts/` (plus Cargo tests under `../kernels/nav/` and `../kernels/explore/`) |

## Runtime split

The Host accepts commands and presents capabilities. Native `navd` performs
global planning, local planning, tracking, recovery, safety, and final command
publication. This ownership is the same in `real` and `sim`; there is no Python
planner or motion-control fallback.

## Dependency direction

```text
Host skills/services -> native adapters -> navd

navd endpoint -> navigation -> planning + tracking
navd endpoint -> safety + control authority -> DDS command output
```

Planning and tracking code do not depend on DDS or Product lifecycle. Endpoint
code owns transport and orchestration, while the driver remains the hardware
command sink.
