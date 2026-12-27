"""Tests for Orbbec Gemini 335/355 depth calibration and glass IR depth degradation."""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np
import pytest
import sim.scripts.mujoco.rgbd_depth_noise as rgbd_noise_mod
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.core.sensor import CameraConfig
from sim.compat.engine.mujoco.camera import MuJoCoCamera, classify_glass_geoms
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.scripts.mujoco.rgbd_depth_noise import (
    DEPTH_NOISE_PROFILES,
    apply_depth_degradation,
    apply_rgb_sensor_realism,
    colorize_depth_with_holes,
    normalize_depth_noise_profile,
)

pytestmark = [pytest.mark.sim]


def test_depth_noise_profile_registry_and_aliases() -> None:
    assert DEPTH_NOISE_PROFILES == ("none", "orbbec_355", "d435i", "harsh")
    for alias in (
        "orbbec_355",
        "orbbec355",
        "orbbec",
        "gemini_335",
        "gemini-335",
        "gemini_355",
        "355",
        "335",
        "Orbbec Gemini 355",
        "奥比中光 355",
    ):
        assert normalize_depth_noise_profile(alias) == "orbbec_355"
    assert normalize_depth_noise_profile("NONE") == "none"
    assert normalize_depth_noise_profile("D435i") == "d435i"
    assert normalize_depth_noise_profile("harsh") == "harsh"

    with pytest.raises(ValueError):
        normalize_depth_noise_profile("unknown_sensor")
    with pytest.raises(ValueError):
        apply_depth_degradation(np.ones((16, 16), dtype=np.float32), None, "bad_profile", seed=0)


def test_camera_config_orbbec_355_preset_and_backward_compatibility() -> None:
    default_cfg = CameraConfig()
    assert set(vars(default_cfg)) == {
        "name",
        "width",
        "height",
        "fovy",
        "render_depth",
        "depth_near",
        "depth_far",
        "fps",
    }
    assert default_cfg.fovy == 60.0
    assert default_cfg.depth_far == 10.0

    orb = CameraConfig.orbbec_355()
    assert (orb.width, orb.height) == (640, 480)
    assert orb.fovy == 65.0
    assert orb.fovx == pytest.approx(80.694, abs=0.05)
    assert orb.depth_near == 0.1
    assert orb.depth_far == 10.0
    assert orb.fps == 30.0
    fx, fy, cx, cy = orb.intrinsics
    assert fx == pytest.approx(fy, rel=1e-6)
    assert (cx, cy) == (320.0, 240.0)


def test_orbbec_355_accuracy_range_dark_tolerance_and_determinism() -> None:
    h, w = 480, 640
    rgb_bright = np.full((h, w, 3), 180, dtype=np.uint8)
    clean_2m = np.full((h, w), 2.0, dtype=np.float32)

    d1, st1 = apply_depth_degradation(clean_2m, rgb_bright, "orbbec_355", seed=11)
    d2, st2 = apply_depth_degradation(clean_2m, rgb_bright, "gemini_335", seed=11)
    np.testing.assert_array_equal(d1, d2)
    assert st1 == st2

    # <= 1.5% RMSE @ 2m on valid readings and 1 mm uint16 quantization parity.
    valid_2m = d1[d1 > 0.0]
    assert st1["valid_fraction"] > 0.94
    rmse_2m = float(np.sqrt(np.mean((valid_2m - 2.0) ** 2)))
    assert rmse_2m / 2.0 <= 0.015
    np.testing.assert_allclose(valid_2m * 1000.0, np.round(valid_2m * 1000.0), atol=1e-3)

    # Near blind zone (< 0.25m) drops cleanly while 0.27m and 8.5m remain observable out to 10m.
    blind = np.full((h, w), 0.20, dtype=np.float32)
    _, st_blind = apply_depth_degradation(blind, rgb_bright, "orbbec_355", seed=5)
    assert st_blind["valid_fraction"] == 0.0

    near_opt = np.full((h, w), 0.27, dtype=np.float32)
    _, st_orb_near = apply_depth_degradation(near_opt, rgb_bright, "orbbec_355", seed=5)
    _, st_d435_near = apply_depth_degradation(near_opt, rgb_bright, "d435i", seed=5)
    assert st_orb_near["valid_fraction"] > 0.90
    assert st_d435_near["valid_fraction"] < 0.05

    far_valid = np.full((h, w), 8.5, dtype=np.float32)
    _, st_orb_far = apply_depth_degradation(far_valid, rgb_bright, "orbbec_355", seed=5)
    _, st_d435_far = apply_depth_degradation(far_valid, rgb_bright, "d435i", seed=5)
    assert st_orb_far["valid_fraction"] > 0.80
    assert st_d435_far["valid_fraction"] < 0.05

    beyond_max = np.full((h, w), 10.6, dtype=np.float32)
    _, st_over = apply_depth_degradation(beyond_max, rgb_bright, "orbbec_355", seed=5)
    assert st_over["valid_fraction"] == 0.0

    # Global-shutter IR tolerates dark surfaces much better than D435i / harsh.
    rgb_dark = np.full((h, w, 3), 30, dtype=np.uint8)
    _, st_orb_dark = apply_depth_degradation(clean_2m, rgb_dark, "orbbec_355", seed=7)
    _, st_d435_dark = apply_depth_degradation(clean_2m, rgb_dark, "d435i", seed=7)
    _, st_harsh_dark = apply_depth_degradation(clean_2m, rgb_dark, "harsh", seed=7)
    assert st_orb_dark["valid_fraction"] > st_d435_dark["valid_fraction"] + 0.10
    assert st_d435_dark["valid_fraction"] > st_harsh_dark["valid_fraction"] + 0.10


def test_orbbec_355_flying_edge_pixels_and_hole_colorization() -> None:
    h, w = 240, 320
    clean = np.full((h, w), 5.5, dtype=np.float32)
    clean[50:190, 90:230] = 2.0
    rgb = np.full((h, w, 3), 160, dtype=np.uint8)

    degraded, st = apply_depth_degradation(clean, rgb, "orbbec_355", seed=13)
    assert st["edge_fraction"] > 0.0

    edge_band = degraded[48:53, 92:228]
    assert np.mean(edge_band == 0.0) > 0.15
    flying = edge_band[(edge_band > 2.2) & (edge_band < 5.3)]
    assert flying.size > 0

    vis = colorize_depth_with_holes(degraded)
    assert vis.shape == (h, w, 3)
    np.testing.assert_array_equal(vis[degraded <= 0.0][0], np.array([18, 18, 22], dtype=np.uint8))


def test_mujoco_extract_glass_mask_and_ir_pass_through_degradation() -> None:
    model = mujoco.MjModel.from_xml_string(
        """
        <mujoco>
          <asset>
            <material name="glass_wall" rgba="0.56 0.74 0.82 0.22"/>
            <material name="glass_frosted" rgba="0.88 0.91 0.94 0.48"/>
            <material name="roller_blind_mat" rgba="0.88 0.87 0.84 0.64"/>
            <material name="solid_wall" rgba="0.75 0.72 0.68 1.0"/>
          </asset>
          <worldbody>
            <camera name="front_camera" pos="0 0 1" xyaxes="1 0 0 0 0 1"/>
            <geom name="pane_clear" type="box" pos="-0.45 2.0 1.0" size="0.35 0.03 0.55" material="glass_wall"/>
            <geom name="pane_frost" type="box" pos="0.35 2.2 1.0" size="0.25 0.03 0.40" material="glass_frosted"/>
            <geom name="low_alpha_pane" type="box" pos="-1.05 2.4 1.0" size="0.18 0.03 0.40" rgba="0.8 0.9 1.0 0.30"/>
            <geom name="blind_panel" type="box" pos="0.95 2.4 1.0" size="0.20 0.03 0.40" material="roller_blind_mat"/>
            <geom name="collision_proxy" type="box" pos="0 1.5 1.0" size="0.1 0.1 0.1" group="3" rgba="1 1 1 0"/>
            <geom name="back_wall" type="box" pos="0 5.5 1.0" size="3.0 0.1 2.0" material="solid_wall"/>
          </worldbody>
        </mujoco>
        """
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    geom_mask = classify_glass_geoms(model, mujoco)
    assert geom_mask[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pane_clear")]
    assert geom_mask[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "pane_frost")]
    assert geom_mask[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "low_alpha_pane")]
    assert not geom_mask[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "blind_panel")]
    assert not geom_mask[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "collision_proxy")]
    assert not geom_mask[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "back_wall")]

    cam = MuJoCoCamera(model, CameraConfig.orbbec_355(width=160, height=120))
    try:
        assert cam.has_glass_geoms is True
        frame, gmask = cam.render_with_glass_mask(data)
        gmask_direct = cam.extract_glass_mask(data)
        np.testing.assert_array_equal(gmask, gmask_direct)

        snapshot = np.empty(
            mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_INTEGRATION),
            dtype=np.float64,
        )
        mujoco.mj_getState(model, data, snapshot, mujoco.mjtState.mjSTATE_INTEGRATION)
        np.testing.assert_array_equal(gmask, cam.extract_glass_mask_snapshot(snapshot))

        assert int(np.sum(gmask)) > 1000
        # MuJoCo Z-buffer renders clear glass as a solid wall ~1.97 m away.
        assert float(np.mean(frame.depth[gmask] <= 0.0)) == 0.0
        assert float(np.median(frame.depth[gmask])) < 2.3

        # With glass_mask, Orbbec 355 injects IR dropout, pass-through (> z_glass), and reflection spikes.
        degraded, st = apply_depth_degradation(frame.depth, frame.rgb, "orbbec_355", seed=21, glass_mask=gmask)
        assert st["glass_fraction"] == pytest.approx(float(np.mean(gmask)), abs=0.02)
        deg_glass = degraded[gmask]
        assert float(np.mean(deg_glass <= 0.0)) >= 0.55
        surviving_glass = deg_glass[deg_glass > 0.0]
        assert surviving_glass.size > 0
        assert float(np.std(surviving_glass)) > 0.25
        assert np.any(surviving_glass > float(np.median(frame.depth[gmask])) + 0.4)

        # Profile "none" keeps clean ground-truth depth even if glass_mask is provided.
        clean_out, st_none = apply_depth_degradation(frame.depth, frame.rgb, "none", seed=21, glass_mask=gmask)
        np.testing.assert_array_equal(clean_out, frame.depth)
        assert st_none["hole_fraction"] == 0.0
        assert "glass_fraction" in st_none

        # Shape mismatch must raise explicitly at boundary.
        with pytest.raises(ValueError, match="glass_mask shape"):
            apply_depth_degradation(frame.depth, frame.rgb, "orbbec_355", glass_mask=np.zeros((8, 8), dtype=bool))
    finally:
        cam.close()


def test_camera_extract_glass_mask_fast_path_without_glass() -> None:
    model = mujoco.MjModel.from_xml_string(
        """
        <mujoco>
          <worldbody>
            <camera name="front_camera" pos="0 0 1" xyaxes="1 0 0 0 0 1"/>
            <geom name="opaque_box" type="box" pos="0 3 1" size="1 0.1 1" rgba="0.8 0.2 0.2 1.0"/>
          </worldbody>
        </mujoco>
        """
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cam = MuJoCoCamera(model, CameraConfig.orbbec_355(width=64, height=48))
    try:
        assert cam.has_glass_geoms is False
        mask = cam.extract_glass_mask(data)
        assert mask.shape == (48, 64)
        assert mask.dtype == bool
        assert not np.any(mask)
    finally:
        cam.close()


def test_office_floor_3000m2_glass_wall_segmentation() -> None:
    office_xml = Path(__file__).resolve().parents[2] / "sim/packages/worlds/office_floor_3000m2/physics/office_floor_3000m2.xml"
    if not office_xml.is_file():
        pytest.skip("office_floor_3000m2.xml not present")

    rcfg = RobotConfig.default_thunder_v4()
    rcfg.init_position = [13.0, 12.0, 0.55]
    eng = MuJoCoEngine(
        robot_config=rcfg,
        camera_configs=[CameraConfig.orbbec_355()],
        drive_mode="kinematic",
    )
    try:
        eng.load(str(office_xml))
        eng.reset()
        cam = eng._cameras["front_camera"]
        frame, gmask = cam.render_with_glass_mask(eng._data)
        assert cam.has_glass_geoms is True
        assert int(np.sum(gmask)) > 10_000
        degraded, _ = apply_depth_degradation(frame.depth, frame.rgb, "orbbec_355", seed=3, glass_mask=gmask)
        assert float(np.mean(degraded[gmask] <= 0.0)) >= 0.55
        np.testing.assert_array_equal(gmask, cam.extract_glass_mask(eng._data))
    finally:
        eng.close()


def test_apply_rgb_sensor_realism_preserves_detectors_and_adds_glass_glare() -> None:
    rgb = np.full((120, 160, 3), 110, dtype=np.uint8)
    rgb[20:60, 20:60] = [210, 45, 35]
    rgb_orig = rgb.copy()

    out_a = apply_rgb_sensor_realism(rgb, seed=9)
    out_b = apply_rgb_sensor_realism(rgb, seed=9)
    out_c = apply_rgb_sensor_realism(rgb, seed=10)
    np.testing.assert_array_equal(rgb, rgb_orig)
    np.testing.assert_array_equal(out_a, out_b)
    assert not np.array_equal(out_a, out_c)
    assert out_a.dtype == np.uint8 and out_a.shape == rgb.shape

    mae = float(np.mean(np.abs(out_a.astype(np.float32) - rgb.astype(np.float32))))
    assert 0.4 < mae < 3.0

    glass = np.zeros((120, 160), dtype=bool)
    glass[:, 90:] = True
    out_glass = apply_rgb_sensor_realism(rgb, glass_mask=glass, seed=9)
    assert float(np.mean(out_glass[glass])) > float(np.mean(out_a[glass])) + 5.0
    np.testing.assert_array_equal(out_glass[~glass], out_a[~glass])

    with pytest.raises(ValueError, match="glass_mask shape"):
        apply_rgb_sensor_realism(rgb, glass_mask=np.zeros((8, 8), dtype=bool))


def test_camera_frustum_cull_skips_segmentation_pass_when_facing_away() -> None:
    model = mujoco.MjModel.from_xml_string(
        """
        <mujoco>
          <asset><material name="glass_wall" rgba="0.8 0.9 1.0 0.25"/></asset>
          <worldbody>
            <camera name="front_camera" pos="0 0 1" xyaxes="-1 0 0 0 0 1"/>
            <geom name="glass_behind" type="box" pos="0 4 1" size="0.8 0.05 0.8" material="glass_wall"/>
          </worldbody>
        </mujoco>
        """
    )
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    cam = MuJoCoCamera(model, CameraConfig.orbbec_355(width=64, height=48))
    calls = {"seg": 0}

    class _CountingRenderer:
        def update_scene(self, _d, camera="") -> None:
            pass

        def render(self):
            return np.zeros((48, 64, 3), dtype=np.uint8)

        def enable_depth_rendering(self) -> None:
            pass

        def disable_depth_rendering(self) -> None:
            pass

        def enable_segmentation_rendering(self) -> None:
            calls["seg"] += 1

        def disable_segmentation_rendering(self) -> None:
            pass

        def close(self) -> None:
            pass

    cam._renderer = _CountingRenderer()
    cam._renderer_thread_id = __import__("threading").get_ident()
    try:
        assert cam.has_glass_geoms is True
        assert cam._any_glass_in_frustum(data) is False
        _, gmask = cam.render_with_glass_mask(data)
        assert not np.any(gmask)
        assert calls["seg"] == 0
        assert not np.any(cam.extract_glass_mask(data))
        assert calls["seg"] == 0
    finally:
        cam.close()


def test_apply_depth_degradation_rust_dispatch_and_fallback(monkeypatch: pytest.MonkeyPatch) -> None:
    depth = np.full((32, 32), 2.0, dtype=np.float32)
    glass = np.zeros((32, 32), dtype=bool)
    glass[8:24, 8:24] = True
    seen: list[tuple[object, ...]] = []

    def _legacy_4arg(d, rgb, prof, seed):
        seen.append((prof, seed))
        return d.copy(), {"valid_fraction": 1.0, "hole_fraction": 0.0, "edge_fraction": 0.0}

    monkeypatch.setattr(rgbd_noise_mod, "_rust_apply_depth_degradation", _legacy_4arg)
    monkeypatch.setattr(rgbd_noise_mod, "is_vision_core_disabled", lambda: False)

    # 4-arg binary handles d435i directly without glass_mask.
    _, st_d = apply_depth_degradation(depth, None, "d435i", seed=5)
    assert seen == [("d435i", 5)]
    assert st_d["valid_fraction"] == 1.0

    # With glass_mask or orbbec_355, TypeError on 5th arg falls back cleanly to Python.
    out_g, st_g = apply_depth_degradation(depth, None, "gemini_355", seed=5, glass_mask=glass)
    assert "glass_fraction" in st_g
    assert float(np.mean(out_g[glass] <= 0.0)) >= 0.45

    # Modern 5-arg binary receives canonical orbbec_355 and glass_mask directly.
    seen.clear()

    def _modern_5arg(d, rgb, prof, seed, gm=None):
        seen.append((prof, seed, gm is not None))
        return d.copy(), {
            "valid_fraction": 1.0,
            "hole_fraction": 0.0,
            "edge_fraction": 0.0,
            "glass_fraction": 0.25,
        }

    monkeypatch.setattr(rgbd_noise_mod, "_rust_apply_depth_degradation", _modern_5arg)
    _, st_m = apply_depth_degradation(depth, None, "355", seed=11, glass_mask=glass)
    assert seen == [("orbbec_355", 11, True)]
    assert st_m["glass_fraction"] == 0.25
