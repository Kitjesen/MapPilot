# Native Simulation Adapters (`src/kernels/sim/`)

Pure-Rust Zenoh/SHM bridges connecting MuJoCo simulation runtimes to the same typed native bus used in `env=real`.

| Crate | Path | Binaries (8) | Role |
| --- | --- | --- | --- |
| `lingtu_sim_adapters` | [`sim_adapters/`](sim_adapters/Cargo.toml) | `lingtu_mujoco_driver_bridge`, `lingtu_mujoco_sensor_publisher`, `lingtu_truth_odom_publisher`, `lingtu_imu_publisher`, `lingtu_gnss_publisher`, `lingtu_mujoco_cmd_vel_tap`, `sensor_topic_rate_probe`, `lingtu_motion_mock_dds` | MuJoCo driver/sensor publishers, cmd_vel tap, topic rate probe, and mock motion endpoint. |

Simulation orchestration, worlds, and acceptance runners live under [`sim/`](../../../sim/README.md).
