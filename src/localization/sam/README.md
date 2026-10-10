# Native mapping backend

`sam` owns loop verification and the incremental Pose3 graph. It links the real
GTSAM/iSAM2 and PCL libraries; neither library is reimplemented here.
The pinned LIO-SAM source and deliberate adaptations are documented in
[upstream/UPSTREAM.md](upstream/UPSTREAM.md).

## Integration

`slam/cpp/fastlio.cpp` selects keyframes from continuous, uncorrected body
odometry and deskewed body-local clouds. `opt/online_mapping.cpp` schedules one
background worker that calls `Backend::append`:

- Adjacent factors use `raw_previous.between(raw_current)`. Optimized poses
  initialize new states but never replace those raw measurements.
- PCL ICP aligns the current cloud to a historical submap. Its correction
  left-multiplies the current global pose; the loop factor runs from current
  to previous with `corrected_current.between(previous)`.
- GTSAM Pose3 noise orders rotation before translation. Loop angular and
  translation variances have separate units. These are tuning values, not
  calibrated Fast-LIO covariances.
- `OnlineMapping` expresses corrected history relative to the latest continuous
  odometry anchor, so a loop does not jump the current body pose.
- Saving uses full recorded patches and corrected keyframe poses, not the
  reduced preview or the voxel-filtered ICP clouds. Raw poses, timestamps,
  trajectory and loop decisions are retained for replay.

Before choosing a save snapshot, mapping must finish its queued graph work,
including a possible first loop. The asynchronous entry returns the existing
`online_mapping_busy_retry_save` result while busy; the synchronous entry waits.
This does not change loop acceptance or navigation admission.

## Dependencies and tests

`CMakeLists.txt` requires GTSAM >= 4.0 and PCL common/filters/registration.
The Windows dependency manifest is
`scripts/build/vcpkg/slam-windows/vcpkg.json`. Linux can use installed development
packages or a configured prefix. `GTSAM_DIR` must point to the directory holding
`GTSAMConfig.cmake`; PCL uses `PCL_DIR` in the same way.

With those development libraries available, run from the repository root:

```sh
cmake -S src/localization/opt/online -B build/sam-check -DBUILD_TESTING=ON
cmake --build build/sam-check --target lio_sam_test online_mapping_test -j2
ctest --test-dir build/sam-check --output-on-failure -R 'lio_sam_backend|online_mapping'
```

The full Fast-LIO integration test `test_fastlio2_mock_flow` additionally checks
save completion, original scan retention and graph evidence. Standalone backend
tests do not substitute for that integration test or recorded/field validation.

Audit on 2026-09-29: factor direction and native save wiring were reviewed against
the pinned upstream. The save-before-first-loop-completion gap and missing GTSAM
build preflight were corrected. 42 Python save/SLAM contract tests passed; these
include source-contract checks, not numerical solver execution. The new native
post-loop continuation and save-evidence assertions have NOT run: local WSL
configuration stopped at missing GTSAM. Windows also had no GTSAM CMake package.
No ARM deployment or field validation was performed in this audit.

Subsequent deployment on the same date completed those native tests on NX with
GTSAM 4.0.2, including the new assertions, and installed `.88`. See
[the deployment record](../../../docs/operations/go2-deploy-20260929.md) for the
separate ARM and field no-motion evidence. No supervised motion was performed.
