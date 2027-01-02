# System Configuration (`config/system/`)

Declares startup hardware profiles (`profiles/`: `standard`, `camera`,
`semantic`), online runtime modes (`modes/`: `teleop`, `teleop_avoid`, `map`,
`nav`, `explore`), Product specs (`products/`), shared component tuning
(`settings/`), `real`/`sim` bindings (`envs/`), and Host model endpoints
(`models.yaml`).

## Where to change a setting

| Setting | Source of truth |
| --- | --- |
| Startup hardware / perception assembly (`standard`, `camera`, `semantic`) | `profiles/<profile>.yaml` |
| Online runtime mode contract (`teleop`, `teleop_avoid`, `map`, `nav`, `explore`) | `modes/<mode>.yaml` |
| Host LLM/VLM model names, endpoints, env-var secret names, timeouts | [`models.yaml`](models.yaml) |
| Linear/angular speed, acceleration, braking budgets | `settings/limits.yaml` |
| SCAN local planning, dynamic obstacles, collision inputs | `settings/local.yaml` |
| TopoNav3D global planning, support, goal snap | `settings/global.yaml` |
| Path tracking, arrival tolerances, gains | `settings/follower.yaml` |
| Teleop speed, sample age (`cmd_max_age_s`), assisted avoidance | `settings/teleop.yaml` |
| Recovery escape speeds | `settings/recovery.yaml` |
| Control loop cadence, stop confirmation, smoother | `settings/control.yaml` |
| LiDAR / IMU rates and Livox SDK options | `settings/lidar.yaml` |
| SLAM tick/snapshot cadence and estimator defaults | `settings/slam.yaml` |
| Map publication, rolling occupancy, save/cleanup options | `settings/maps.yaml` |
| Autonomous exploration segments and thresholds | `settings/explore.yaml` |
| Camera acquisition, SHM ring, video defaults | `settings/camera.yaml` |
| Simulation SLAM overrides | `settings/sim_mid360*.yaml` |
| `real` or `sim` process roles, transports, and backends | `envs/<env>.yaml` |
| Robot dimensions, calibration, sensor extrinsics, driver limits | `config/robots/<vendor>/<model>/robot.yaml` & `sensors/*.yaml` |
| Device video encoder / WHEP overrides | `config/video.env.example` |
| Canonical DDS topics, IDL types, QoS | `src/message/topics/*.yaml` |

## Merge & override rules

1. A Product's `includes` loads files from `settings/` in order; later files
   override earlier keys within `native_nav` / `parameters`, and inline Product
   fields override shared defaults.
2. Source groups `follower`, `teleop`, and `global` (and `parameters.scan_planner`
   / `parameters.scan_follower`) expand to flat runtime fields before merging;
   other nested mappings (such as `recovery`) replace as a whole.
3. Variants inherit top-level Product fields; `topics_add`, `capabilities_add`,
   `processes_add`, and `optional_processes_add` append incrementally without
   duplicates (`video` is optional so preview failure never blocks core boot).
4. Explicit RobotConfig capture/hardware overrides take precedence over shared
   `settings/` defaults; `real.yaml` and `sim.yaml` map logical roles (`lidar`,
   `slam`, `maps`, `nav`, `driver`, `host`) to concrete targets.
5. `models.yaml` stores API-key environment variable names only (never secrets);
   `nav/semantic` and the `semantic` profile select `kimi` by default.

Two teleop control-mode keys live under `native_nav.teleop` (mapped in
`src/lingtu/assembly/graph/settings.py` and `config/native_navigation.py`):

| YAML key | Meaning | Native env var |
| --- | --- | --- |
| `teleop.takeover` | Allow operator takeover during autonomy (does not itself grant control) | `LINGTU_NAV_ALLOW_TELEOP_TAKEOVER` |
| `teleop.planner` | Use local planning for assisted teleop translation | `LINGTU_TELEOP_LOCAL_PLANNER` |

## Runtime control model

Canonical vocabulary (`env`, `Profile`, `Mode`, `Product`, `RunPlan`,
`Endpoint`, `ProductControl`) is owned by
[`docs/architecture.md#fixed-vocabulary`](../../docs/architecture.md#fixed-vocabulary).

```text
profiles/<profile>.yaml + modes/<mode>.yaml (and products/<product>.yaml) + envs/<real|sim>.yaml
  -> ProductControl compiles private immutable RunPlan (v11) + /run/lingtu/session.env
  -> lingtu up -> SystemdRunner (real) or direct-child runner (sim)
  -> lingtu mode <mode> -> RuntimeModeController online mode transition
```

Editing YAML does not mutate a running stack; restart (`lingtu up`) or re-apply
through `lingtu.control` (and rebuild retained C++ camera capture targets via
`scripts/build/settings.py` when updating compiled defaults; pure-Rust services
in `src/kernels/` consume resolved `RunPlan` env vars directly via Cargo).

## Naming & SCAN parameters

- Logical roles stay short (`nav` -> `navd` -> `lt-nav.service`).
- `local_planners` declares qualified local planners (`scan` on `real` and `sim`).
- SCAN parameters live under `parameters` (`scan_planner.*`, `scan_follower.*`,
  `local_collision.max_age_s`) with precedence `settings -> Env -> Product -> session parameter_overrides`.
  Planner speed/acceleration defaults derive from `native_nav` motion budgets
  and never raise final hardware driver limits.
- Canonical wire topics are defined once in `src/message/topics/*.yaml`;
  `src/message/topics.py` and `src/kernels/transport/zenoh_bus/src/generated/`
  are generated views (`python tools/generate_topic_contracts.py`).

## Real-equivalent contract topics

`real` and `sim` (`mujoco`) share the same typed Zenoh/XCDR1 (`lingtu_zenoh_bus`)
process-boundary contract:

```text
/tf  /tf_static  /lidar/raw_frame  /imu/raw
/slam/odometry  /slam/state_at_scan  /slam/registered_cloud  /slam/map_cloud
/slam/saved_map_cloud  /slam/localization_health  /slam/localization_quality
/nav/command/request  /nav/command/ack  /nav/traversability
/nav/global_path  /nav/local_path  /nav/way_point  /nav/cmd_vel
/nav/operator_motion/{control,sample,ack}
/nav/inspection/task/{request,ack,event}  /nav/inspection/status
/nav/inspection/evidence/{request,result}
```

`/nav/semantic/instruction` remains an in-process Gateway -> SemanticPlanner
channel whose resolved goal enters `/nav/command/request`.

## Validation

```bash
python -m pytest tests/runtime/test_runtime_graph_contract.py tests/runtime/test_route_contract.py -q
python tools/validate/validate_topics.py
```
