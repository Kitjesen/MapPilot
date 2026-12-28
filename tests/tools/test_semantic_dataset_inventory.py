from __future__ import annotations

from pathlib import Path

from tools.datasets.semantic_dataset_inventory import build_inventory


def test_current_repository_inventory_exposes_the_semantic_dataset_gap(tmp_path: Path) -> None:
    report = build_inventory(Path(__file__).resolve().parents[2])

    pcd_files = report["pcd_geometry"]["files"]
    assert report["pcd_geometry"]["status"] == ("ready" if pcd_files else "missing")
    if pcd_files:
        assert pcd_files[0]["fields"] == ["x", "y", "z", "_"]
    assert report["lidar_imu_replay"]["camera_frames"] == 0
    assert report["rgbd_frames_in_evaluation_data"]["status"] == "missing"
    assert report["simulation_semantic_ground_truth"]["schema"] == "lingtu.sim.semantic-entities.v1"

    # Deterministic check of PCD header parsing independent of ignored local datasets.
    sample_pcd = tmp_path / "sim" / "evaluation" / "data" / "octoplanner3d" / "sample.pcd"
    sample_pcd.parent.mkdir(parents=True)
    sample_pcd.write_bytes(b"VERSION 0.7\nFIELDS x y z _\nPOINTS 3\nDATA binary\n")
    synth = build_inventory(tmp_path)
    assert synth["pcd_geometry"]["status"] == "ready"
    assert len(synth["pcd_geometry"]["files"]) == 1
    assert synth["pcd_geometry"]["files"][0]["fields"] == ["x", "y", "z", "_"]
    assert synth["pcd_geometry"]["files"][0]["points"] == 3
