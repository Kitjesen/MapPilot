# lidar

`lidar` is the short role for Livox MID-360 / MID-360S data.

## Product path

- Product LiDAR/IMU capture and Zenoh publication are owned by the pure-Rust
  `lingtu_livox_lidar` crate at `src/kernels/drivers/livox_lidar/`, built via
  `bash scripts/build/build_livox_sdk2_stream.sh` into the `livox_sdk2_stream`
  executable.
- Both legacy C++ `sdk2_stream/` + vendored `Livox-SDK2` and the Python
  `LidarModule` shell have been retired; `lt-lidar.service` runs the native
  `livox_sdk2_stream` binary directly.

Acquisition rates and SDK options are owned by
`config/system/settings/lidar.yaml`. Product compilation combines them with
the selected RobotConfig network addresses and records the SDK JSON in RunPlan.
The launcher writes that snapshot and passes its scan/IMU rates to the native
binary. Simulation sampling belongs to SensorPlan; SDK extrinsics stay zero
because SLAM applies calibration.

## Capture And Replay

The native stream format is `LTU1`: bounded binary cloud, IMU, and odometry
prior records. Hardware capture does not require ROS:

```bash
livox_sdk2_stream MID360_config.json > mid360.ltu
```

Validate a recording without DDS or hardware:

```bash
livox_sdk2_stream --validate-records < mid360.ltu
```

Replay to the product Zenoh topics at original speed or accelerated:

```bash
livox_sdk2_stream --stdin-records --dds --replay-rate 1.0 < mid360.ltu
livox_sdk2_stream --stdin-records --dds --replay-rate 5.0 < mid360.ltu
```

When the record producer and runtime use different operating-system clocks
(for example Windows-hosted MuJoCo feeding a WSL runtime), rebase the first
record to the publisher clock while preserving all relative sensor timing:

```bash
livox_sdk2_stream --stdin-records --restamp-stdin-records --dds < sim.ltu
```

Do not use restamping for live MID-360 input; hardware timestamps pass through
the SDK path unchanged.

The parser rejects bad magic, unknown record types, truncated records, payload
shape mismatches, and payloads over 256 MiB before allocation. A replay rate of
`0` disables pacing for throughput tests.
