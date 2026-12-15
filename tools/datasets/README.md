# Dataset tools

Choose a tool by the input and evidence you need. Run commands from the
repository root in the existing project environment. Tool output belongs under
`build/` or an explicitly selected output directory.

| Task | Entry points |
| --- | --- |
| Discover public SLAM recordings and prepare replay manifests | [`public_slam_dataset.py`](public_slam_dataset.py) |
| Capture SLAM status and evaluate inspection readiness | [`capture_slam_status_jsonl.py`](capture_slam_status_jsonl.py), [`inspection_localization_readiness.py`](inspection_localization_readiness.py) |
| Convert normalized LiDAR/IMU streams or official Elevator-LIO bags to LTU1 | [`normalized_lidar_imu_to_ltu1.py`](normalized_lidar_imu_to_ltu1.py), [`elevator_bag_to_ltu1.py`](elevator_bag_to_ltu1.py) |
| Inventory local semantic-map evidence | [`semantic_dataset_inventory.py`](semantic_dataset_inventory.py) |
| Inspect Habitat scenes, episodes, objects, and visual evidence | [`habitat_probe.py`](habitat_probe.py), [`habitat_scene.py`](habitat_scene.py), [`habitat_episode.py`](habitat_episode.py), [`habitat_objects.py`](habitat_objects.py), [`habitat_vision.py`](habitat_vision.py) |
| Inspect ReplicaCAD and 3DSSG data | [`replicacad_probe.py`](replicacad_probe.py), [`replicacad_persistence_check.py`](replicacad_persistence_check.py), [`3dssg_probe.py`](3dssg_probe.py), [`3dssg_goal_query.py`](3dssg_goal_query.py) |
| Inspect TUM RGB-D or evaluate person tracking | [`tum_rgbd_probe.py`](tum_rgbd_probe.py), [`tum_visibility_probe.py`](tum_visibility_probe.py), [`person_follow.py`](person_follow.py), [`dino_follow.py`](dino_follow.py), [`person_eval.py`](person_eval.py) |
| Review a real box removal with the same surface test | [`bonn_visibility_probe.py`](bonn_visibility_probe.py) |
| Score or replay target-person tracking in the TPT-Bench layout; run synthetic identity scenarios | [`tpt_bench.py`](tpt_bench.py), [`person_scenarios.py`](person_scenarios.py) |

```bash
python tools/datasets/public_slam_dataset.py list
python tools/datasets/semantic_dataset_inventory.py --write build/dataset-inventory.json
python tools/datasets/elevator_bag_to_ltu1.py --help
python tools/datasets/person_eval.py --help
python tools/datasets/person_scenarios.py
python -m tools.datasets.tum_visibility_probe --help
python -m tools.datasets.bonn_visibility_probe --help
python tools/datasets/tpt_bench.py --help
```

### Reviewing an old RGB-D surface

The TUM probe uses Freiburg 1 calibration and the recording's trajectory.
Select a patch by its inclusive corners in the reference frame. A second
patch on a stable nearby surface adds a relative depth check. The stop
index is exclusive. The Bonn command uses the original
[Bonn RGB-D Dynamic Dataset](https://www.ipb.uni-bonn.de/data/rgbd-dynamic-dataset/)
ZIP named below and fixed regions in frame 98. It estimates relative camera
poses from the room background. Both commands run offline.

```bash
python -m tools.datasets.tum_visibility_probe /data/rgbd_dataset_freiburg1_desk --reference 214 --patch 68 182 180 229 --anchor-patch 48 281 150 320 --start 215 --stop 514 --step 2 --margin-m 0.02 --range-m 2.5 --output build/desk-review.json
python -m tools.datasets.bonn_visibility_probe /data/rgbd_bonn_removing_nonobstructing_box.zip --output build/box-review.json
```

`through` means all sampled rays now reach a farther surface.
`clear_patch` additionally requires that the depth change exceeds the
nearby reference error plus the experimental margin. A closer surface can
occlude the target. A missing measurement cannot establish clearance.
Neither command identifies an individual object, modifies a map or sends
motion requests. See the [memory study](../../docs/research/visual-memory-design.md)
for the protocol and its limitations.

Dataset availability, calibration, timestamps, and ground-truth coverage belong
to each recording's manifest. A conversion or replay process finishing does not
establish localization accuracy. Replay usage and evidence limits are described
in the [tools index](../README.md#specialized-development-tools) and
[SLAM evaluation guide](../../sim/evaluation/slam/README.md).

Habitat helper modules and [`qwen_chat.py`](qwen_chat.py) also support other
tools. Preserve their import paths when changing dataset entrypoints.
