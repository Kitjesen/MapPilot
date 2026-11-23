"""Unit tests for ColorProjector voxel indexing, centers, and box removal."""

from __future__ import annotations

import numpy as np

from perception.reconstruction.color_projector import ColorProjector


def _project_point(
    projector: ColorProjector,
    world_xyz: tuple[float, float, float],
    bgr: tuple[int, int, int],
) -> None:
    """Project a single 1 m depth pixel at (0, 0) shifted to world_xyz."""
    color_bgr = np.zeros((4, 4, 3), dtype=np.uint8)
    color_bgr[0, 0] = bgr
    depth_mm = np.zeros((4, 4), dtype=np.uint16)
    depth_mm[0, 0] = 1000  # 1.0 m -> cam point (0, 0, 1)

    c2w = np.eye(4, dtype=np.float64)
    c2w[:3, 3] = [world_xyz[0], world_xyz[1], world_xyz[2] - 1.0]
    count = projector.update_from_frame(
        color_bgr=color_bgr,
        depth_mm=depth_mm,
        fx=100.0,
        fy=100.0,
        cx=0.0,
        cy=0.0,
        camera_to_world=c2w,
    )
    assert count == 1


# Points at -0.049 and +0.049 must floor into distinct voxels (-1 and 0) instead of colliding at 0.
def test_origin_voxel_symmetry():
    proj = ColorProjector(voxel_size=0.05)
    _project_point(proj, (-0.049, -0.049, -0.049), (10, 20, 30))
    _project_point(proj, (0.049, 0.049, 0.049), (40, 50, 60))

    assert proj.voxel_count == 2
    assert (-1, -1, -1) in proj._voxels
    assert (0, 0, 0) in proj._voxels

    cloud = proj.get_colored_cloud()
    by_x = sorted(cloud, key=lambda row: row[0])
    np.testing.assert_allclose(by_x[0][:3], [-0.025, -0.025, -0.025], atol=1e-6)
    np.testing.assert_allclose(by_x[0][3:], [30.0, 20.0, 10.0], atol=1e-6)
    np.testing.assert_allclose(by_x[1][:3], [0.025, 0.025, 0.025], atol=1e-6)
    np.testing.assert_allclose(by_x[1][3:], [60.0, 50.0, 40.0], atol=1e-6)


# Negative coordinates must floor to exact cell centers (k + 0.5) * voxel_size.
def test_negative_voxel_centers():
    proj = ColorProjector(voxel_size=0.1)
    _project_point(proj, (-0.23, -0.01, 0.17), (1, 2, 3))

    assert (-3, -1, 1) in proj._voxels
    cloud = proj.get_colored_cloud()
    assert cloud.shape == (1, 6)
    np.testing.assert_allclose(cloud[0, :3], [-0.25, -0.05, 0.15], atol=1e-6)


# Box removal checks voxel centers, removing negative-side voxels inside the box only.
def test_remove_boxes_negative_coords():
    proj = ColorProjector(voxel_size=0.05)
    _project_point(proj, (-0.03, -0.03, -0.03), (0, 0, 255))  # voxel (-1,-1,-1), center -0.025
    _project_point(proj, (-0.08, -0.03, -0.03), (0, 255, 0))  # voxel (-2,-1,-1), center -0.075

    # Box covers center -0.025 but excludes the lower corner -0.05 and adjacent center -0.075.
    box = np.array([[-0.04, -0.04, -0.04, -0.01, -0.01, -0.01]], dtype=np.float64)
    removed = proj.remove_voxels_in_boxes_world(box)

    assert removed == 1
    assert proj.voxel_count == 1
    assert (-2, -1, -1) in proj._voxels


# SLAM cloud lookup must floor negative coordinates so (-0.02) and (+0.02) do not share voxel 0.
def test_colorize_slam_negative_coords():
    proj = ColorProjector(voxel_size=0.05)
    _project_point(proj, (-0.01, -0.01, -0.01), (10, 20, 30))  # RGB (30, 20, 10)
    _project_point(proj, (0.01, 0.01, 0.01), (70, 80, 90))     # RGB (90, 80, 70)

    pts = np.array(
        [
            [-0.04, -0.04, -0.04],
            [0.04, 0.04, 0.04],
            [-0.06, -0.04, -0.04],
        ],
        dtype=np.float64,
    )
    xyzrgb, has_color = proj.colorize_slam_cloud(pts)

    assert has_color.tolist() == [True, True, False]
    np.testing.assert_allclose(xyzrgb[0, 3:], [30.0, 20.0, 10.0], atol=1e-6)
    np.testing.assert_allclose(xyzrgb[1, 3:], [90.0, 80.0, 70.0], atol=1e-6)
    np.testing.assert_allclose(xyzrgb[2, 3:], [0.0, 0.0, 0.0], atol=1e-6)


# Same-voxel pixels within one frame must follow last-write-wins, and TTL must prune stale entries.
def test_frame_overwrite_and_ttl(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr("perception.reconstruction.color_projector.time.time", lambda: clock[0])

    proj = ColorProjector(voxel_size=0.5, voxel_ttl=5.0)
    color_bgr = np.zeros((8, 8, 3), dtype=np.uint8)
    color_bgr[0, 0] = (10, 20, 30)   # first pixel -> RGB (30, 20, 10)
    color_bgr[0, 4] = (40, 50, 60)   # second pixel -> same large 0.5m voxel, RGB (60, 50, 40)
    depth_mm = np.zeros((8, 8), dtype=np.uint16)
    depth_mm[0, 0] = 1000
    depth_mm[0, 4] = 1000

    c2w = np.eye(4, dtype=np.float64)
    count = proj.update_from_frame(
        color_bgr=color_bgr, depth_mm=depth_mm, fx=1000.0, fy=1000.0, cx=0.0, cy=0.0, camera_to_world=c2w,
    )
    assert count == 2
    assert proj.voxel_count == 1
    cloud = proj.get_colored_cloud()
    np.testing.assert_allclose(cloud[0, :3], [0.25, 0.25, 1.25], atol=1e-6)
    np.testing.assert_allclose(cloud[0, 3:], [60.0, 50.0, 40.0], atol=1e-6)

    # Advance past TTL -> lazy eviction empties the cloud.
    clock[0] += 6.0
    assert proj.get_colored_cloud().shape == (0, 6)
    assert proj.voxel_count == 0


# Out-of-range coordinates beyond +/- 2^20 voxels must be skipped instead of corrupting valid voxels.
def test_out_of_range_coords_guarded():
    proj = ColorProjector(voxel_size=0.05)
    _project_point(proj, (0.02, 0.02, 0.02), (10, 20, 30))

    # Project far-away pose beyond 2^20 * 0.05 = 52.4 km.
    color_bgr = np.full((4, 4, 3), 200, dtype=np.uint8)
    depth_mm = np.zeros((4, 4), dtype=np.uint16)
    depth_mm[0, 0] = 1000
    far_c2w = np.eye(4, dtype=np.float64)
    far_c2w[:3, 3] = [1e8, 0.0, 0.0]
    assert proj.update_from_frame(color_bgr, depth_mm, 100.0, 100.0, 0.0, 0.0, far_c2w) == 0
    assert proj.voxel_count == 1

    # colorize_slam_cloud handles out-of-range and NaN rows cleanly alongside valid rows.
    pts = np.array([[0.02, 0.02, 0.02], [1e8, 0.0, 0.0], [np.nan, 0.0, 0.0]], dtype=np.float64)
    xyzrgb, has_color = proj.colorize_slam_cloud(pts)
    assert has_color.tolist() == [True, False, False]
    np.testing.assert_allclose(xyzrgb[0, 3:], [30.0, 20.0, 10.0], atol=1e-6)
    np.testing.assert_allclose(xyzrgb[1, 3:], [0.0, 0.0, 0.0], atol=1e-6)


# Concurrent in-place color updates and cloud reads must not produce torn RGB triples.
def test_concurrent_color_snapshot_consistency():
    import threading

    proj = ColorProjector(voxel_size=0.05)
    depth_mm = np.full((32, 32), 1500, dtype=np.uint16)
    c2w = np.eye(4, dtype=np.float64)
    color_a = np.full((32, 32, 3), 10, dtype=np.uint8)
    color_b = np.full((32, 32, 3), 240, dtype=np.uint8)
    proj.update_from_frame(color_a, depth_mm, 200.0, 200.0, 16.0, 16.0, c2w)

    stop = threading.Event()
    errors: list[str] = []

    def writer() -> None:
        toggle = False
        while not stop.is_set():
            proj.update_from_frame(color_b if toggle else color_a, depth_mm, 200.0, 200.0, 16.0, 16.0, c2w)
            toggle = not toggle

    t = threading.Thread(target=writer)
    t.start()
    try:
        for _ in range(100):
            cloud = proj.get_colored_cloud()
            rgb = cloud[:, 3:]
            uniform_a = np.all(rgb == 10.0)
            uniform_b = np.all(rgb == 240.0)
            if not (uniform_a or uniform_b):
                errors.append(f"torn rgb snapshot: unique={np.unique(rgb)}")
                break
    finally:
        stop.set()
        t.join(timeout=5.0)
    assert not errors
