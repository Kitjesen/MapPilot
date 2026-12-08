# Native build entrypoints

Run these commands from the repository root. Compilation outputs go under
`build/`. Native release packaging installs them into the ignored standard
prefix `install/linux-<arch>/<config>/{bin,lib,etc,share}` before assembling
`dist/`; Product startup never resolves a `build/` path.

On Windows x64, use the same CMake install rules with
`--prefix install/windows-x64/Release`. The Linux OTA packager does not package
Windows binaries.

Component defaults come from `config/system/settings/*.yaml`. Native builds
generate `lingtu/settings.hpp` with `scripts/build/settings.py` using the project's
existing Python/PyYAML dependency. CMake tracks both the YAML and generator:
an ordinary rebuild updates the header after either changes. Generated headers
stay in the build directory and are installed with public headers; never edit
them or copy their values into C++ initializers. The direct Orbbec build script
runs the same generator. No YAML parser is added to the native hot path.

## Field runtime

| Target | Command |
| --- | --- |
| Robot driver | `bash scripts/build/build_driver.sh` |
| SLAM | `bash scripts/build/build_slam_core.sh` |
| Map daemon | `bash scripts/build/build_mapd.sh` |
| Navigation endpoint | `bash scripts/build/build_nav_endpoint.sh` |
| Native DDS/MCAP recording | `bash scripts/build/build_native_recording.sh` |
| Native map cleaner | `bash scripts/build/build_prune.sh` |

Select a driver for a target image with
`LINGTU_DRIVER_BACKEND=go2` or `LINGTU_DRIVER_BACKEND=doso`.
`make build` builds the robot runtime only. Set `LINGTU_CAMERA_DRIVER` to the
selected RobotConfig's `camera.capture_driver` for both build and native
packaging: `orbbec_native` (default) or `realsense_native`. The matching SDK
must be available. `make build-web` and `make package-web` build/package the
operator UI independently; see [Deployment](../deploy/README.md).

## Sensors and Gateway

| Target | Command |
| --- | --- |
| Livox SDK2 stream | `bash scripts/build/build_livox_sdk2_stream.sh` |
| Orbbec native stream | `bash scripts/build/build_orbbec_native.sh` |
| RealSense native stream | `bash scripts/build/build_realsense_native.sh` |
| Camera DDS endpoint | `bash scripts/build/build_camera_dds.sh` |
| Camera SHM → H.264 / native WebRTC | `bash scripts/build/build_camera_video.sh` (`video` Product role) |
| GNSS DDS endpoint | `bash scripts/build/build_gnss_dds.sh` |
| Gateway point-cloud codec | `cmake -S src/kernels/gateway/pointcloud_codec -B src/kernels/gateway/pointcloud_codec/build && cmake --build src/kernels/gateway/pointcloud_codec/build` |

On Windows, configure the same point-cloud codec source with a Visual Studio
generator, then run `cmake --build src/kernels/gateway/pointcloud_codec/build --config Release`.

### Video runtime

Verify native video toolchain prerequisites before building video or running `make build`:

```bash
bash scripts/build/prepare_camera_video.sh
bash scripts/build/build_camera_video.sh
```

Video encoding and WebRTC (`lingtu_camera_rt`, `lingtu_whep`) build via Cargo with zero GStreamer runtime dependencies. Configure the exact encoder with `config/video.env.example`; software encoding is explicit, and target hardware/BSP qualification remains separate. A runtime built in x86/WSL must not be used in an ARM release.

## Windows native development and simulation

WSL is not required. Use PowerShell 7, Visual Studio 2022 C++ Build Tools
with the Windows SDK, CMake 3.27+, Rust/Cargo (`cargo` on `PATH`), and Git.
Native SLAM (`slamd`, `slamctl`), map optimization (`lt_pgo`, `lt_loop_verify`),
maps (`mapd`, `prune`), navigation (`navd`), and transport (`lingtu_zenoh_bus`)
build directly via Cargo with zero GTSAM, PCL, Eigen, or CycloneDDS SDK
dependencies.

`build_slam_core_windows.ps1` builds `slamd` and `slamctl` via Cargo, runs
tests, and stages the executables.

`build_mujoco_native_dds_windows.ps1` (Windows) and `build_mujoco_native_dds.sh`
(Linux) build all 7 pure-Rust MuJoCo simulation adapter binaries from
`src/kernels/sim/sim_adapters/` (`lingtu_sim_adapters`, `lingtu_zenoh_bus`)
via Cargo with no CMake or C++ compiler required, staging them into
`build/windows-native-dds-adapter/Release/` and `build/mujoco_native_dds/`
respectively. Preparing or building SLAM alone does not stage every native role
required by a Product.

The files under `cmake/` and `provenance/` are inputs to native builds and
release packaging. They are not Product runtime state.

## Optional research builds

- Optional map-cleaning experiments and their build/fetch entrypoints live in
  [`research/maps/`](../../research/maps/README.md). `build_prune.sh` builds only
  the production cleaner and does not configure ERASOR2, Patchwork++ or UFOMap.

`fetch_orbbec_sdk.sh` fetches the field-tested standalone Orbbec SDK v2.8.7
into ignored `build/deps/orbbec-sdk/`; the native camera does not use a ROS2
wrapper.

Product startup never runs build scripts. ProductControl consumes installed
artifacts through the resolved RunPlan.
