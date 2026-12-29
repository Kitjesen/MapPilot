from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from perception.backends import RgbdObservationSource
from perception.glass_observation import build_glass_payload
from perception.glass_recon import (
    GlassReconExtractor,
    OnnxDepthPrior,
    align_depth_local_ransac,
    apply_depth_align,
    extract_glass_recon_instances,
    extract_rgbd_depth_hole_instances,
)
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


def _cam_intr(width: int = 160, height: int = 120) -> CameraIntrinsics:
    return CameraIntrinsics(
        fx=120.0 * (width / 160.0),
        fy=120.0 * (height / 120.0),
        cx=width * 0.5,
        cy=height * 0.5,
        width=width,
        height=height,
        depth_scale=0.001,
        ts=1.0,
        frame_id="camera_color_optical_frame",
    )


def _map_from_cam(cam_z: float = 0.8) -> np.ndarray:
    # Optical frame (X right, Y down, Z forward) -> map frame (X forward, Y left, Z up).
    tf = np.eye(4, dtype=np.float64)
    tf[:3, :3] = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
    tf[:3, 3] = [0.0, 0.0, cam_z]
    return tf


def _room_depth(
    intr: CameraIntrinsics,
    *,
    wall_x: float = 4.5,
    cam_z: float = 0.8,
    ceil_z: float = 2.4,
) -> np.ndarray:
    h, w = intr.height, intr.width
    vs, us = np.mgrid[0:h, 0:w].astype(np.float64)
    d = np.full((h, w), wall_x, dtype=np.float64)
    dz = -(vs - intr.cy) / intr.fy
    floor_mask = dz < -1e-6
    d[floor_mask] = np.minimum(d[floor_mask], -cam_z / dz[floor_mask])
    ceil_mask = dz > 1e-6
    d[ceil_mask] = np.minimum(d[ceil_mask], (ceil_z - cam_z) / dz[ceil_mask])
    return d.astype(np.float32)


def _decode_rle(width: int, height: int, runs: tuple[int, ...]) -> np.ndarray:
    flat = np.zeros(width * height, dtype=bool)
    cursor = 0
    val = False
    for run in runs:
        if val and run > 0:
            flat[cursor : cursor + run] = True
        cursor += run
        val = not val
    return flat.reshape((height, width))


def _naive_ols(x: np.ndarray, y: np.ndarray) -> tuple[float, float]:
    design = np.column_stack((x.ravel(), np.ones(x.size)))
    s, t = np.linalg.lstsq(design, y.ravel(), rcond=None)[0]
    return float(s), float(t)


def _make_frame(depth_u16: np.ndarray, intr: CameraIntrinsics, tf: np.ndarray) -> SimpleNamespace:
    h, w = depth_u16.shape
    color = np.full((h, w, 3), 120, dtype=np.uint8)
    return SimpleNamespace(
        color=Image(data=color, format=ImageFormat.BGR, ts=5.0, frame_id="camera_color_optical_frame"),
        depth=Image(data=depth_u16, format=ImageFormat.DEPTH_U16, ts=5.0, frame_id="camera_depth_optical_frame"),
        intrinsics=intr,
        timestamp=5.0,
        frame_id="map",
        source_generation=1,
        map_id="office",
        content_epoch=1,
        map_from_body=np.eye(4),
        map_from_camera=tf,
    )


class _EmptyDetector:
    def load_model(self) -> None:
        pass

    def detect(self, _image: np.ndarray, _prompt: str) -> list:
        return []

    def shutdown(self) -> None:
        pass


@pytest.mark.parametrize("prior_is_inverse", [True, False])
@pytest.mark.parametrize("mode", ["hole", "passthrough"])
def test_local_ransac_alignment(prior_is_inverse: bool, mode: str) -> None:
    intr = _cam_intr()
    d_true = _room_depth(intr, wall_x=5.0)
    glass_mask = np.zeros_like(d_true, dtype=bool)
    glass_mask[18:98, 32:128] = True  # 40% of pixels.
    assert np.count_nonzero(glass_mask) / glass_mask.size == pytest.approx(0.40)

    d_scene = d_true.copy()
    d_scene[glass_mask] = 1.6
    d_raw = d_true.copy()
    d_raw[glass_mask] = 0.0 if mode == "hole" else 5.8

    if prior_is_inverse:
        # Depth Anything V2 style: p = a / z + b => 1 / z = (1 / a) * p - b / a.
        a_val, b_val = 2.4, 0.35
        d_prior = (a_val / d_scene + b_val).astype(np.float32)
        s_true, t_true = 1.0 / a_val, -b_val / a_val
    else:
        s_true, t_true = 0.8, 0.45
        d_prior = ((d_scene - t_true) / s_true).astype(np.float32)

    fit = align_depth_local_ransac(d_prior, d_raw, prior_is_inverse=prior_is_inverse)
    assert fit is not None
    s_hat, t_hat, inlier_ratio = fit
    assert s_hat == pytest.approx(s_true, abs=1e-3)
    assert t_hat == pytest.approx(t_true, abs=1e-3)
    expected_ratio = 1.0 if mode == "hole" else 0.60
    assert inlier_ratio == pytest.approx(expected_ratio, abs=0.03)

    d_aligned = apply_depth_align(d_prior, s_hat, t_hat, prior_is_inverse=prior_is_inverse)
    assert np.max(np.abs(d_aligned - d_scene)) < 0.02

    # Confirm naive global least squares fails by > 0.5 m on the same corrupted data.
    naive_mask = np.isfinite(d_prior) & (d_raw > 0.0 if mode == "passthrough" else np.isfinite(d_raw))
    y_naive = (1.0 / np.maximum(d_raw[naive_mask], 0.25)) if (prior_is_inverse and mode == "passthrough") else d_raw[naive_mask]
    s_bad, t_bad = _naive_ols(d_prior[naive_mask], y_naive)
    d_bad = apply_depth_align(d_prior, s_bad, t_bad, prior_is_inverse=prior_is_inverse)
    valid_bad = np.isfinite(d_bad)
    mean_err_bad = float(np.mean(np.abs(d_bad[valid_bad] - d_scene[valid_bad]))) if np.any(valid_bad) else float("inf")
    assert mean_err_bad > 0.5


def test_frameless_glass_plane_fit() -> None:
    intr = _cam_intr(320, 240)
    tf = _map_from_cam(cam_z=0.8)
    d_true = _room_depth(intr, wall_x=4.5, cam_z=0.8)

    glass_x = 2.0
    vs, us = np.mgrid[0 : intr.height, 0 : intr.width]
    y_at_glass = -(us - intr.cx) * glass_x / intr.fx
    z_at_glass = 0.8 - (vs - intr.cy) * glass_x / intr.fy
    glass_mask = (np.abs(y_at_glass) <= 0.9) & (z_at_glass >= 0.05) & (z_at_glass <= 1.95)

    d_scene = d_true.copy()
    d_scene[glass_mask] = glass_x
    d_raw = d_true.copy()
    left_half = glass_mask & (us < intr.cx)
    right_half = glass_mask & (us >= intr.cx)
    d_raw[left_half] = 0.0  # Depth dropout hole.
    d_raw[right_half] = 4.5  # Pass-through to rear wall.

    d_prior = (1.8 / d_scene + 0.25).astype(np.float32)
    color = np.full((intr.height, intr.width, 3), 100, dtype=np.uint8)
    instances = extract_glass_recon_instances(
        color,
        d_raw,
        intr,
        tf,
        depth_prior_fn=lambda _img: d_prior,
    )
    assert len(instances) == 1
    inst = instances[0]
    assert inst.label == "glass_wall"
    assert inst.mask_w == 160 and inst.mask_h == 120 and inst.mask_rle
    decoded = _decode_rle(inst.mask_w, inst.mask_h, inst.mask_rle)
    assert np.count_nonzero(decoded) > 500

    plane = inst.plane_3d
    assert plane is not None
    assert plane["source"] == "glass_recon"
    assert plane["hole_ratio"] == pytest.approx(0.5, abs=0.05)
    assert plane["pass_through_ratio"] == pytest.approx(0.5, abs=0.05)

    p0 = np.array(plane["p0"])
    p1 = np.array(plane["p1"])
    endpoints = sorted([p0, p1], key=lambda p: p[1])
    assert np.linalg.norm(endpoints[0] - np.array([2.0, -0.9])) < 0.08
    assert np.linalg.norm(endpoints[1] - np.array([2.0, 0.9])) < 0.08
    assert plane["normal"][0] < -0.95  # Points toward camera at x = 0.


def test_solid_wall_and_doorway_clean() -> None:
    intr = _cam_intr()
    tf = _map_from_cam()
    color = np.full((intr.height, intr.width, 3), 128, dtype=np.uint8)

    # Solid opaque wall with subtle sloped floor for valid depth variation.
    d_solid = _room_depth(intr, wall_x=2.2)
    p_solid = (1.5 / d_solid + 0.1).astype(np.float32)
    assert extract_glass_recon_instances(color, d_solid, intr, tf, depth_prior_fn=lambda _: p_solid) == ()
    assert extract_rgbd_depth_hole_instances(d_solid, intr, tf) == ()

    # Open doorway: wall at 2.0 m framing a valid distant room at 5.2 m (no zero holes).
    d_door = _room_depth(intr, wall_x=2.0)
    d_door[20:105, 55:105] = 5.2
    p_door = (1.5 / d_door + 0.1).astype(np.float32)
    assert extract_glass_recon_instances(color, d_door, intr, tf, depth_prior_fn=lambda _: p_door) == ()
    assert extract_rgbd_depth_hole_instances(d_door, intr, tf) == ()


def test_floor_hole_rejected_by_stage1() -> None:
    intr = _cam_intr()
    tf = _map_from_cam(cam_z=0.8)
    d_true = _room_depth(intr, wall_x=4.5, cam_z=0.8)
    d_raw = d_true.copy()
    # Glossy floor patch at bottom center (horizontal plane, |nz| ~ 1).
    d_raw[95:118, 35:125] = 0.0
    d_prior = (1.6 / d_true + 0.2).astype(np.float32)
    color = np.full((intr.height, intr.width, 3), 90, dtype=np.uint8)
    assert extract_glass_recon_instances(color, d_raw, intr, tf, depth_prior_fn=lambda _: d_prior) == ()


def test_hole_fallback_and_empty_det() -> None:
    intr = _cam_intr()
    tf = _map_from_cam(cam_z=0.8)
    d_m = np.full((intr.height, intr.width), 2.0, dtype=np.float32)
    d_m[18:102, 48:112] = 0.0  # Framed vertical glass door hole.
    depth_u16 = (d_m * 1000.0).astype(np.uint16)
    frame = _make_frame(depth_u16, intr, tf)

    # Confirm missing ONNX model degrades cleanly to None.
    prior = OnnxDepthPrior("/nonexistent/depth_anything_v2_vits.onnx")
    assert prior(frame.color.data) is None

    source = RgbdObservationSource(
        _EmptyDetector(),
        min_depth=0.3,
        max_depth=6.0,
        u16_depth_scale=0.001,
        glass_recon=GlassReconExtractor(depth_prior=prior),
    )
    source.load()
    batch = source.observe(frame, "person")
    assert batch.observed_count == 0
    assert len(batch.detections) == 0
    assert len(batch.glass_observations) == 1
    inst = batch.glass_observations[0]
    assert inst.label == "glass_wall"
    assert inst.confidence == pytest.approx(0.65)
    assert inst.plane_3d is not None
    assert inst.plane_3d["source"] == "rgbd_hole"
    assert inst.plane_3d["hole_ratio"] == pytest.approx(1.0)

    payload = build_glass_payload(frame, batch.glass_observations)
    wire_inst = payload["instances"][0]
    assert wire_inst["plane_3d"]["source"] == "rgbd_hole"
    source.close()


def test_deep_open_hallway_with_floor_vetoed() -> None:
    intr = _cam_intr()
    tf = _map_from_cam(cam_z=0.8)
    # Wall at 2.0 m framing a deep open doorway whose interior drops to 0 beyond stereo range,
    # while the floor continues visibly past 2.35 m (3.6 m valid floor below the hole).
    d_hall = np.full((intr.height, intr.width), 2.0, dtype=np.float32)
    d_hall[18:92, 48:112] = 0.0
    d_hall[92:118, 48:112] = 3.6
    assert extract_rgbd_depth_hole_instances(d_hall, intr, tf) == ()

    # Framed glass door with solid sill at plane depth (2.0 m) confirms with has_solid_sill=True.
    d_sill = np.full((intr.height, intr.width), 2.0, dtype=np.float32)
    d_sill[18:92, 48:112] = 0.0
    instances = extract_rgbd_depth_hole_instances(d_sill, intr, tf)
    assert len(instances) == 1
    assert instances[0].plane_3d is not None
    assert instances[0].plane_3d["has_solid_sill"] is True


def test_clean_passthrough_hijack_resisted() -> None:
    intr = _cam_intr(320, 240)
    tf = _map_from_cam(cam_z=0.8)
    d_true = _room_depth(intr, wall_x=5.0, cam_z=0.8)
    # >55% clean D435i pass-through glass reading far background wall (zero depth holes).
    glass_mask = np.zeros_like(d_true, dtype=bool)
    glass_mask[18:198, 22:298] = True
    assert np.count_nonzero(glass_mask) / glass_mask.size > 0.55

    d_scene = d_true.copy()
    d_scene[glass_mask] = 1.6
    d_raw = d_true.copy()
    d_raw[glass_mask] = 5.0
    d_prior = (2.2 / d_scene + 0.30).astype(np.float32)
    fit = align_depth_local_ransac(d_prior, d_raw, prior_is_inverse=True)
    assert fit is not None
    s_hat, t_hat, _ = fit
    assert s_hat == pytest.approx(1.0 / 2.2, abs=0.02)
    assert t_hat == pytest.approx(-0.30 / 2.2, abs=0.02)


def test_flat_wall_and_alignment_fallback() -> None:
    intr = _cam_intr()
    tf = _map_from_cam(cam_z=0.8)
    d_wall = np.full((intr.height, intr.width), 2.0, dtype=np.float32)
    d_wall[18:102, 48:112] = 0.0
    color = np.full((intr.height, intr.width, 3), 110, dtype=np.uint8)
    # Constant prior cannot align -> falls back to rgbd_hole instead of returning empty.
    const_prior = np.full_like(d_wall, 1.0, dtype=np.float32)
    instances = extract_glass_recon_instances(color, d_wall, intr, tf, depth_prior_fn=lambda _: const_prior)
    assert len(instances) == 1
    assert instances[0].plane_3d is not None
    assert instances[0].plane_3d["source"] == "rgbd_hole"

    # Two fronto-parallel depths (wall + far room) with zero gradient inside patches -> 2-pt global proposal works.
    d_two = np.full((intr.height, intr.width), 1.8, dtype=np.float32)
    d_two[:, 80:] = 4.2
    p_two = (2.0 / d_two + 0.4).astype(np.float32)
    fit = align_depth_local_ransac(p_two, d_two, prior_is_inverse=True)
    assert fit is not None
    assert fit[0] == pytest.approx(0.5, abs=0.01)


def test_glossy_floor_ribbon_rejected() -> None:
    from perception.glass_recon import _fit_vert_plane

    rng = np.random.default_rng(1)
    # 4 cm tall horizontal floor ribbon pretending to be a narrow x~2.05 m strip.
    xs = 2.05 + rng.uniform(-0.02, 0.02, size=120)
    ys = rng.uniform(-0.8, 0.8, size=120)
    zs = rng.uniform(-0.02, 0.02, size=120)
    pts = np.column_stack((xs, ys, zs))
    assert _fit_vert_plane(pts, np.array([0.0, 0.0])) is None


def test_glass_recon_open_hallway_vetoed() -> None:
    intr = _cam_intr(320, 240)
    tf = _map_from_cam(cam_z=0.8)
    d_true = _room_depth(intr, wall_x=4.5, cam_z=0.8)
    d_raw = d_true.copy()
    # Open hallway wall framing 4.5 m room; monocular prior underestimates doorway depth to 2.0 m.
    d_raw[:, :80] = 2.0
    d_raw[:, 240:] = 2.0
    d_raw[:50, 80:240] = 2.0
    d_pred = d_raw.copy()
    d_pred[50:165, 80:240] = 2.0  # False pass-through discrepancy above open floor.
    d_prior = (1.8 / d_pred + 0.25).astype(np.float32)
    color = np.full((intr.height, intr.width, 3), 100, dtype=np.uint8)
    assert extract_glass_recon_instances(color, d_raw, intr, tf, depth_prior_fn=lambda _: d_prior) == ()


def test_throttle_skips_stale_restamp() -> None:
    intr = _cam_intr()
    tf = _map_from_cam(cam_z=0.8)
    d_m = np.full((intr.height, intr.width), 2.0, dtype=np.float32)
    d_m[18:102, 48:112] = 0.0
    color = np.full((intr.height, intr.width, 3), 100, dtype=np.uint8)
    extractor = GlassReconExtractor(
        depth_prior=lambda _img: None,
        min_prior_interval_s=10.0,
    )
    first = extractor.extract(color, d_m, intr, tf)
    assert len(first) == 1
    assert extractor.last_was_throttled is False
    # Force active prior flag to verify throttle returns () instead of stale cache.
    extractor._depth_prior = SimpleNamespace(available=True, __call__=lambda _img: None)
    extractor._last_prior_s = 1e18
    second = extractor.extract(color, d_m, intr, tf)
    assert second == ()
    assert extractor.last_was_throttled is True


def test_iou_merge_combines_mask_and_plane3d() -> None:
    from perception.backends import _merge_glass_obs
    from perception.glass_observation import GlassInstance2D

    det = (
        GlassInstance2D(
            instance_id=1,
            label="glass_door",
            confidence=0.70,
            bbox=(40.0, 20.0, 120.0, 100.0),
            mask_w=160,
            mask_h=120,
            mask_rle=(10, 5, 19185),
            plane_3d=None,
        ),
    )
    rec = (
        GlassInstance2D(
            instance_id=1,
            label="glass_wall",
            confidence=0.82,
            bbox=(42.0, 22.0, 118.0, 98.0),
            mask_w=160,
            mask_h=120,
            mask_rle=(20, 4, 19176),
            plane_3d={"p0": [2.0, -0.5], "p1": [2.0, 0.5], "source": "glass_recon"},
        ),
    )
    merged = _merge_glass_obs(det, rec)
    assert len(merged) == 1
    assert merged[0].mask_rle == det[0].mask_rle
    assert merged[0].plane_3d == rec[0].plane_3d
    assert merged[0].confidence == pytest.approx(0.82)


def test_blur_gate_keeps_glass_obs() -> None:
    from perception.pipeline import PerceptionPipeline, PerceptionSettings

    intr = _cam_intr()
    tf = _map_from_cam(cam_z=0.8)
    d_m = np.full((intr.height, intr.width), 2.0, dtype=np.float32)
    d_m[18:102, 48:112] = 0.0
    frame = _make_frame((d_m * 1000.0).astype(np.uint16), intr, tf)
    source = RgbdObservationSource(
        _EmptyDetector(),
        min_depth=0.3,
        max_depth=6.0,
        u16_depth_scale=0.001,
        glass_recon=GlassReconExtractor(depth_prior=lambda _img: None),
    )
    pipeline = PerceptionPipeline(PerceptionSettings(laplacian_threshold=100.0), source)
    pipeline.setup()
    stage = pipeline.observe_frame(frame)
    assert stage.reason == "blurry_image"
    assert len(stage.glass_observations) == 1
    assert stage.glass_observations[0].plane_3d["source"] == "rgbd_hole"
    pipeline.close()


def test_border_deadzone_hole_rejected() -> None:
    intr = _cam_intr(320, 240)
    tf = _map_from_cam(cam_z=0.8)
    d_true = _room_depth(intr, wall_x=4.5, cam_z=0.8)
    d_raw = d_true.copy()
    # Narrow stereo dead-zone strip hugging left image border (no pass-through behind it).
    d_raw[20:200, 0:18] = 0.0
    d_prior = (1.8 / d_true + 0.25).astype(np.float32)
    color = np.full((intr.height, intr.width, 3), 100, dtype=np.uint8)
    assert extract_glass_recon_instances(color, d_raw, intr, tf, depth_prior_fn=lambda _: d_prior) == ()


def test_mask_frame_ring_fits_clear_glass() -> None:
    from perception.glass_observation import GlassInstance2D, encode_mask_rle
    from perception.glass_recon import fit_masked_glass_planes_3d

    intr = _cam_intr(320, 240)
    tf = _map_from_cam(cam_z=0.8)
    d_wall = _room_depth(intr, wall_x=2.0, cam_z=0.8)
    vs, us = np.mgrid[0 : intr.height, 0 : intr.width]
    glass_mask = (us >= 80) & (us < 240) & (vs >= 30) & (vs < 190)
    mw, mh, rle = encode_mask_rle(glass_mask)
    inst = (
        GlassInstance2D(
            instance_id=1,
            label="glass_wall",
            confidence=0.85,
            bbox=(80.0, 30.0, 240.0, 190.0),
            mask_w=mw,
            mask_h=mh,
            mask_rle=rle,
            plane_3d=None,
        ),
    )

    # Clear pass-through glass reading 5.2 m behind a 2.0 m wall frame -> fits exact 2.0 m plane.
    d_glass = d_wall.copy()
    d_glass[glass_mask] = 5.2
    fitted = fit_masked_glass_planes_3d(inst, d_glass, intr, tf)
    assert len(fitted) == 1 and fitted[0].plane_3d is not None
    p = fitted[0].plane_3d
    assert p["source"] == "mask_frame_ring"
    assert p["pass_through_ratio"] > 0.90
    assert abs(0.5 * (p["p0"][0] + p["p1"][0]) - 2.0) < 0.10

    # Solid matte wall behind a false mask -> rejected because raw depth matches the frame plane.
    solid = fit_masked_glass_planes_3d(inst, d_wall, intr, tf)
    assert solid[0].plane_3d is None

    # Open doorway with visible far floor below opening -> vetoed by open-floor check.
    d_door = d_glass.copy()
    d_door[190:235, 80:240] = 4.5
    door = fit_masked_glass_planes_3d(inst, d_door, intr, tf)
    assert door[0].plane_3d is None


def test_segmenter_multiclass_softmax_sum() -> None:
    from perception.glass_recon import OnnxGlassMaskSegmenter

    class _FakeOut:
        shape = (1, 150, 32, 32)

    class _FakeIn:
        name = "pixel_values"
        shape = (1, 3, 32, 32)

    class _FakeSess:
        def get_inputs(self):
            return [_FakeIn()]

        def get_outputs(self):
            return [_FakeOut()]

        def run(self, _out, _feed):
            logits = np.full((1, 150, 32, 32), -8.0, dtype=np.float32)
            logits[0, 0, :, :] = 4.0  # background wall
            logits[0, 8, 6:26, 8:24] = 4.5  # ADE20K windowpane
            logits[0, 147, 6:26, 8:24] = 4.5  # ADE20K glass
            return [logits]

    seg = OnnxGlassMaskSegmenter("segformer_b0_ade20k.onnx")
    seg._session = _FakeSess()
    seg._input_name = "pixel_values"
    seg._input_hw = (32, 32)
    seg._multiclass = True
    img = np.zeros((120, 160, 3), dtype=np.uint8)
    insts, full_mask = seg.segment(img)
    assert len(insts) == 1
    assert full_mask is not None and 0.20 < float(np.mean(full_mask)) < 0.45


def test_segmenter_trans10k_12class_default_ids(monkeypatch) -> None:
    from perception.glass_recon import OnnxGlassMaskSegmenter

    monkeypatch.delenv("LINGTU_GLASS_MASK_CLASS_IDS", raising=False)

    class _FakeSess12:
        def run(self, _out, _feed):
            logits = np.full((1, 12, 32, 32), -8.0, dtype=np.float32)
            logits[0, 0, :, :] = 4.0  # background
            logits[0, 8, 2:10, 2:10] = 6.0  # cup (must NOT trigger)
            logits[0, 9, 8:28, 6:26] = 6.0  # wall (architectural glass)
            return [logits]

    seg = OnnxGlassMaskSegmenter("segformer_b0_trans10kv2.onnx")
    seg._session = _FakeSess12()
    seg._input_name = "pixel_values"
    seg._input_hw = (32, 32)
    seg._multiclass = True
    img = np.zeros((120, 160, 3), dtype=np.uint8)
    insts, full_mask = seg.segment(img)
    assert len(insts) == 1
    assert full_mask is not None
    assert not bool(full_mask[15, 15])  # cup region excluded
    assert bool(full_mask[60, 80])  # glass wall region kept


def test_merge_prefers_wider_mask_frame_ring_plane() -> None:
    from perception.glass_observation import GlassInstance2D
    from perception.glass_recon import _merge_mask_and_recon

    recon = GlassInstance2D(
        instance_id=1,
        label="glass_wall",
        confidence=0.8,
        bbox=(100.0, 50.0, 300.0, 350.0),
        plane_3d={"source": "glass_recon", "p0": [2.0, -0.5], "p1": [2.0, 0.5]},
    )
    mask = GlassInstance2D(
        instance_id=1,
        label="glass_wall",
        confidence=0.9,
        bbox=(80.0, 40.0, 360.0, 380.0),
        plane_3d={"source": "mask_frame_ring", "p0": [2.0, -0.8], "p1": [2.0, 0.8]},
    )
    merged = _merge_mask_and_recon((mask,), (recon,), 8)
    assert len(merged) == 1
    assert merged[0].plane_3d is not None
    assert merged[0].plane_3d["source"] == "mask_frame_ring"


def test_segmenter_labels_trans10k_door_and_gates_depth_prior(monkeypatch) -> None:
    from types import SimpleNamespace
    from perception.glass_recon import GlassReconExtractor, OnnxGlassMaskSegmenter

    monkeypatch.delenv("LINGTU_GLASS_MASK_CLASS_IDS", raising=False)
    monkeypatch.delenv("LINGTU_GLASS_USE_DEPTH_PRIOR", raising=False)

    class _FakeDoorSess:
        def run(self, _out, _feed):
            logits = np.full((1, 12, 32, 32), -8.0, dtype=np.float32)
            logits[0, 0, :, :] = 4.0
            logits[0, 7, 6:26, 8:24] = 6.0  # Trans10K door
            return [logits]

    seg = OnnxGlassMaskSegmenter("segformer_b0_trans10kv2.onnx")
    seg._session = _FakeDoorSess()
    seg._input_name = "pixel_values"
    seg._input_hw = (32, 32)
    seg._multiclass = True
    img = np.zeros((120, 160, 3), dtype=np.uint8)
    insts, _ = seg.segment(img)
    assert len(insts) == 1 and insts[0].label == "glass_door"

    dp_calls = 0

    class _CountingDepth:
        available = True

        def __call__(self, _bgr):
            nonlocal dp_calls
            dp_calls += 1
            return np.ones((120, 160), dtype=np.float32)

    # When mask model is active without LINGTU_GLASS_USE_DEPTH_PRIOR, default DA2 is gated off.
    ext = GlassReconExtractor(mask_segmenter=seg, min_prior_interval_s=0.0)
    ext._depth_prior = _CountingDepth()
    intr = SimpleNamespace(fx=120.0, fy=120.0, cx=80.0, cy=60.0, width=160, height=120)
    ext.extract(img, np.ones((120, 160), dtype=np.float32) * 2.0, intr, np.eye(4))
    assert dp_calls == 0


def test_trt_engine_session_dispatch(tmp_path, monkeypatch) -> None:
    import perception.glass_recon as gr

    eng = tmp_path / "segformer_b0_trans10kv2_fp16.engine"
    lib = tmp_path / "liblingtu_glass_trt.so"
    eng.write_bytes(b"fake-engine")
    lib.write_bytes(b"fake-so")

    called: dict[str, object] = {}

    class _FakeSession:
        def __init__(self, path: str, lib_path) -> None:
            called["path"] = path
            called["lib_path"] = lib_path
            self.closed = False

        def close(self) -> None:
            self.closed = True

    monkeypatch.setattr(gr, "_TrtEngineSession", _FakeSession)
    sess = gr._create_ort_session(str(eng))
    assert isinstance(sess, _FakeSession)
    assert called["path"] == str(eng)
    assert called["lib_path"] == lib

    seg = gr.OnnxGlassMaskSegmenter(str(eng))
    seg._session = sess
    seg.close()
    assert sess.closed is True





