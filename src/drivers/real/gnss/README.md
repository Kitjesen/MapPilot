# GNSS

`gnss` is the short runtime role for positioning receivers.

The native GNSS service (`lingtu_gnss_dds`) is implemented as a pure-Rust Cargo
binary crate at `src/kernels/drivers/gnss/` depending directly on
`lingtu_zenoh_bus`:

- `src/nmea.rs`: NMEA-0183 GGA/RMC parser and fix sample types.
- `src/serial.rs`: Linux POSIX termios serial reader and WTRTK-980 device discovery.
- `src/state.rs`: runtime status, covariance/ENU transforms, and atomic JSON snapshot writer.
- `src/config.rs`: CLI flags and environment configuration.
- `src/bus.rs`: typed Zenoh publishers for `GnssFix`, `GnssStatus`, and optional `Odometry`.
- `src/main.rs`: process entrypoint and signal-safe read/publish loop.

The native path publishes directly over Zenoh XCDR1:

- `/gnss/fix` -> `rt/gnss/fix`
- `/gnss/status` -> `rt/gnss/status`
- `/gnss/odom` -> `rt/gnss/odom` when a map origin is configured

The same serial owner writes `/dev/shm/lingtu/gnss_status.json` (override with
`LINGTU_GNSS_STATUS_FILE` or `--status-file`). Each snapshot is written completely
to a temporary file in the same directory, then atomically renamed into place.
Its optional position is represented by `"location":null` until a valid fix, or:

```json
{"lat":48.1173,"lon":11.516666666666667,"fix_type":4,"ts":1794110400.125,"accuracy_m":null}
```

Build and test:

```sh
bash scripts/build/build_gnss_dds.sh
cargo test --release --manifest-path src/kernels/drivers/gnss/Cargo.toml
```
