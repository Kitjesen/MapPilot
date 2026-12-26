"""Tests for VLN camera projections, ISP degradation, and batch Filament rendering."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import pytest
from sim.tools.vln_sim.contracts import (
    ActorTrajectory,
    CameraModelSpec,
    CrowdSchedule,
    IspDegradationSpec,
    RenderEpisodeJob,
)
from sim.tools.vln_sim.renderer import (
    DEPTH_SCALE_M,
    IspDegrader,
    cubemap_to_equirectangular,
    degrade_episode_frames,
    pinhole_to_fisheye,
    pixel_to_norm1000,
    pose_to_camera_axes,
    render_world_batch,
    world_to_pixel,
)

_REPO_ROOT = Path(__file__).resolve().parents[3]
_OFFICE_XML = (
    _REPO_ROOT
    / "sim"
    / "packages"
    / "worlds"
    / "office_floor_3000m2"
    / "physics"
    / "office_floor_3000m2.xml"
)

_SYNTHETIC_MJCF = """\
<mujoco model="vln_synth_room">
  <asset>
    <texture name="sky" type="skybox" builtin="gradient"
             rgb1="0.72 0.78 0.86" rgb2="0.45 0.52 0.62" width="128" height="128"/>
    <texture name="floor_tex" type="2d" builtin="checker"
             rgb1="0.75 0.72 0.68" rgb2="0.35 0.38 0.42" width="256" height="256"/>
    <material name="floor_mat" texture="floor_tex" texrepeat="6 6"/>
    <texture name="wall_tex" type="2d" builtin="flat"
             rgb1="0.82 0.80 0.76" width="64" height="64"/>
    <material name="wall_mat" texture="wall_tex"/>
  </asset>
  <worldbody>
    <light pos="2 0 4" dir="0 0 -1" diffuse="0.85 0.85 0.85"/>
    <geom name="floor" type="plane" size="15 15 0.1" material="floor_mat"/>
    <geom name="back_wall" type="box" pos="6.0 0 1.5" size="0.1 6.0 1.5" material="wall_mat"/>
    <geom name="left_wall" type="box" pos="0 6.0 1.5" size="6.0 0.1 1.5" material="wall_mat"/>
    <geom name="right_wall" type="box" pos="0 -6.0 1.5" size="6.0 0.1 1.5" material="wall_mat"/>
    <geom name="target_green" type="box" pos="3.0 0.0 0.5" size="0.25 0.25 0.25"
          rgba="0.1 0.85 0.2 1"/>
    <geom name="target_red" type="box" pos="3.0 1.2 0.5" size="0.20 0.20 0.25"
          rgba="0.9 0.15 0.15 1"/>
    <body name="ped_0" mocap="true" pos="2.5 -0.8 0.6">
      <geom name="ped_0_geom" type="capsule" size="0.22 0.45" rgba="0.2 0.35 0.9 1"/>
    </body>
  </worldbody>
</mujoco>
"""


# Forward, left, right, up, and behind points under pinhole projection.
def test_pinhole_projection() -> None:
    cam = CameraModelSpec(model="pinhole", width=480, height=270, hfov_deg=90.0)
    pose = (0.0, 0.0, 0.5, 0.0, 0.0, 0.0)

    fwd = world_to_pixel((4.0, 0.0, 0.5), pose, cam)
    assert fwd is not None
    assert math.isclose(fwd[0], 240.0, abs_tol=1e-6)
    assert math.isclose(fwd[1], 135.0, abs_tol=1e-6)
    assert math.isclose(fwd[2], 4.0, abs_tol=1e-6)

    left = world_to_pixel((4.0, 1.0, 0.5), pose, cam)
    right = world_to_pixel((4.0, -1.0, 0.5), pose, cam)
    top = world_to_pixel((4.0, 0.0, 1.0), pose, cam)
    assert left is not None and left[0] < 240.0
    assert right is not None and right[0] > 240.0
    assert top is not None and top[1] < 135.0
    assert world_to_pixel((-2.0, 0.0, 0.5), pose, cam) is None


# Forward, left, and behind points under equidistant fisheye projection.
def test_fisheye_projection() -> None:
    cam = CameraModelSpec(model="fisheye", width=480, height=270, hfov_deg=140.0)
    pose = (0.0, 0.0, 0.5, 0.0, 0.0, 0.0)

    fwd = world_to_pixel((3.0, 0.0, 0.5), pose, cam)
    assert fwd is not None
    assert math.isclose(fwd[0], 240.0, abs_tol=1e-6)
    assert math.isclose(fwd[1], 135.0, abs_tol=1e-6)
    assert math.isclose(fwd[2], 3.0, abs_tol=1e-6)

    left = world_to_pixel((2.0, 2.0, 0.5), pose, cam)
    assert left is not None and left[0] < 240.0
    assert math.isclose(left[2], math.hypot(2.0, 2.0), abs_tol=1e-6)

    assert world_to_pixel((-3.0, 0.0, 0.5), pose, cam) is None


# Forward at center, left < W/2, right > W/2, and behind at edges for panorama.
def test_panorama_projection() -> None:
    cam = CameraModelSpec(model="panorama", width=512, height=256, hfov_deg=360.0)
    pose = (0.0, 0.0, 0.5, 0.0, 0.0, 0.0)

    fwd = world_to_pixel((5.0, 0.0, 0.5), pose, cam)
    left = world_to_pixel((0.0, 5.0, 0.5), pose, cam)
    right = world_to_pixel((0.0, -5.0, 0.5), pose, cam)
    behind = world_to_pixel((-5.0, 0.0, 0.5), pose, cam)
    behind_left = world_to_pixel((-5.0, 0.01, 0.5), pose, cam)
    behind_right = world_to_pixel((-5.0, -0.01, 0.5), pose, cam)

    assert fwd is not None and math.isclose(fwd[0], 256.0, abs_tol=1e-6)
    assert math.isclose(fwd[1], 128.0, abs_tol=1e-6)
    assert left is not None and math.isclose(left[0], 128.0, abs_tol=1e-6)
    assert right is not None and math.isclose(right[0], 384.0, abs_tol=1e-6)
    assert behind is not None and (behind[0] < 1.0 or behind[0] > 511.0)
    assert behind_left is not None and behind_left[0] < 5.0
    assert behind_right is not None and behind_right[0] > 507.0


# SE(3) yaw/pitch/roll camera rotation aligns world points into the rotated optical axis.
def test_pose_rotation() -> None:
    cam = CameraModelSpec(model="pinhole", width=400, height=300, hfov_deg=90.0)
    yaw_pose = (1.0, 2.0, 0.5, 0.0, 0.0, math.pi / 2.0)
    pos, fwd, left, up = pose_to_camera_axes(yaw_pose)
    assert np.allclose(pos, [1.0, 2.0, 0.5])
    assert np.allclose(fwd, [0.0, 1.0, 0.0], atol=1e-7)
    assert np.allclose(left, [-1.0, 0.0, 0.0], atol=1e-7)
    assert np.allclose(up, [0.0, 0.0, 1.0], atol=1e-7)

    pt = world_to_pixel((1.0, 6.0, 0.5), yaw_pose, cam)
    assert pt is not None
    assert math.isclose(pt[0], 200.0, abs_tol=1e-5)
    assert math.isclose(pt[1], 150.0, abs_tol=1e-5)
    assert math.isclose(pt[2], 4.0, abs_tol=1e-5)


# LightNav-0.5 0..999 axis quantization and edge clamping.
def test_norm1000_binning() -> None:
    assert pixel_to_norm1000(0.0, 0.0, 480, 270) == (0, 0)
    assert pixel_to_norm1000(240.0, 135.0, 480, 270) == (500, 500)
    assert pixel_to_norm1000(480.0, 270.0, 480, 270) == (999, 999)
    assert pixel_to_norm1000(-10.0, 999.0, 480, 270) == (0, 999)


# Cubemap face stitching places each cardinal face in its exact equirectangular sector.
def test_cubemap_stitch() -> None:
    s = 64
    colors = {
        "front": (220, 20, 20),
        "left": (20, 220, 20),
        "right": (20, 20, 220),
        "back": (220, 220, 20),
        "up": (20, 220, 220),
        "down": (220, 20, 220),
    }
    faces = {k: np.full((s, s, 3), c, dtype=np.uint8) for k, c in colors.items()}
    pano = cubemap_to_equirectangular(faces, 256, 128)
    assert pano.shape == (128, 256, 3) and pano.dtype == np.uint8
    assert tuple(int(v) for v in pano[64, 128]) == colors["front"]
    assert tuple(int(v) for v in pano[64, 64]) == colors["left"]
    assert tuple(int(v) for v in pano[64, 192]) == colors["right"]
    assert tuple(int(v) for v in pano[64, 0]) == colors["back"]
    assert tuple(int(v) for v in pano[4, 128]) == colors["up"]
    assert tuple(int(v) for v in pano[124, 128]) == colors["down"]

    # Four horizontal faces also stitch cleanly without raising.
    four = {k: faces[k] for k in ("front", "left", "right", "back")}
    pano4 = cubemap_to_equirectangular(four, 128, 64)
    assert tuple(int(v) for v in pano4[32, 64]) == colors["front"]


# Pinhole-to-fisheye preserves optical center and compresses off-axis points radially.
def test_fisheye_warp() -> None:
    img = np.zeros((160, 240, 3), dtype=np.uint8)
    img[76:84, 116:124] = (200, 100, 50)
    img[:, 200:204] = (50, 220, 50)

    out0 = pinhole_to_fisheye(img, 120.0, k1=0.0)
    out_barrel = pinhole_to_fisheye(img, 120.0, k1=-0.15)
    assert out0.shape == img.shape and out0.dtype == np.uint8
    assert out0[80, 120, 0] > 150
    # Barrel k1 < 0 pulls the off-axis vertical stripe closer to image center u=120.
    u_zero = float(np.where(out0[80, :, 1] > 120)[0].mean())
    u_barrel = float(np.where(out_barrel[80, :, 1] > 120)[0].mean())
    assert u_barrel < u_zero


# Same ISP seed yields bit-exact outputs; disabled mode is identity; no shape/NaN drift.
def test_isp_determinism() -> None:
    rng = np.random.default_rng(7)
    frames = [rng.integers(20, 230, size=(96, 160, 3), dtype=np.uint8) for _ in range(8)]
    wz = [0.0, 0.4, 1.2, -0.9, 0.2, 0.0, -1.5, 0.3]
    spec = IspDegradationSpec(seed=12345, enabled=True, drop_prob=0.15)

    run_a = degrade_episode_frames(frames, wz, spec)
    run_b = degrade_episode_frames(frames, wz, spec)
    run_diff = degrade_episode_frames(frames, wz, IspDegradationSpec(seed=999, drop_prob=0.15))

    assert len(run_a) == len(frames)
    for fa, fb, f0 in zip(run_a, run_b, frames):
        assert fa.shape == f0.shape and fa.dtype == np.uint8
        assert np.array_equal(fa, fb)
    assert not np.array_equal(run_a[0], run_diff[0])

    off = degrade_episode_frames(frames, wz, IspDegradationSpec(seed=12345, enabled=False))
    for f_out, f_in in zip(off, frames):
        assert np.array_equal(f_out, f_in)


# Horizontal motion blur energy decreases monotonically as |wz_radps| increases.
def test_isp_motion_blur() -> None:
    w, h = 240, 120
    stripes = np.zeros((h, w, 3), dtype=np.uint8)
    for x in range(0, w, 6):
        stripes[:, x : x + 3] = 220

    spec = IspDegradationSpec(
        seed=1,
        motion_blur_scale=1.2,
        ae_lag_frames=0,
        exposure_ev_range=(0.0, 0.0),
        fov_jitter_deg=0.0,
        radial_k1=0.0,
        noise_sigma=0.0,
        jpeg_quality=100,
        drop_prob=0.0,
    )
    grad_energies: list[float] = []
    for wz in (0.0, 0.6, 1.4, 2.5):
        out = IspDegrader(spec).apply(stripes, wz_radps=wz)
        gx = np.diff(out.astype(np.float32), axis=1)
        grad_energies.append(float(np.mean(gx * gx)))

    assert grad_energies[0] > grad_energies[1] > grad_energies[2] > grad_energies[3]


# Sudden dark->bright luminance step causes transient AE over-exposure that settles down.
def test_isp_ae_lag() -> None:
    dark = np.full((64, 96, 3), 35, dtype=np.uint8)
    bright = np.full((64, 96, 3), 140, dtype=np.uint8)
    frames = [dark.copy() for _ in range(4)] + [bright.copy() for _ in range(12)]
    spec = IspDegradationSpec(
        seed=0,
        motion_blur_scale=0.0,
        ae_lag_frames=3,
        exposure_ev_range=(0.0, 0.0),
        fov_jitter_deg=0.0,
        radial_k1=0.0,
        noise_sigma=0.0,
        jpeg_quality=100,
        drop_prob=0.0,
    )
    out = degrade_episode_frames(frames, [0.0] * len(frames), spec)
    means = [float(f.mean()) for f in out]

    # Steady dark frames stay near 35.
    assert abs(means[3] - 35.0) < 1.5
    # First frame after dark->bright step overshoots above 140, then settles downward.
    assert means[4] > 180.0
    assert means[4] > means[7] > means[-1]
    assert abs(means[-1] - 140.0) < 12.0


# High drop_prob repeats the previous degraded frame without shifting sequence length.
def test_isp_frame_drop() -> None:
    f0 = np.full((64, 96, 3), 40, dtype=np.uint8)
    f1 = np.full((64, 96, 3), 200, dtype=np.uint8)
    f2 = np.full((64, 96, 3), 120, dtype=np.uint8)
    spec = IspDegradationSpec(
        seed=5,
        motion_blur_scale=0.0,
        ae_lag_frames=0,
        exposure_ev_range=(0.0, 0.0),
        fov_jitter_deg=0.0,
        radial_k1=0.0,
        noise_sigma=0.0,
        jpeg_quality=100,
        drop_prob=0.999,
    )
    out = degrade_episode_frames([f0, f1, f2], [0.0, 0.0, 0.0], spec)
    assert len(out) == 3
    assert np.array_equal(out[1], out[0]) and np.array_equal(out[2], out[0])


def _red_centroid_uv(bgr: np.ndarray) -> tuple[float, float]:
    # Relative red chroma works under both Filament IBL and classic diffuse-only lighting.
    r = bgr[:, :, 2].astype(np.int32)
    g = bgr[:, :, 1].astype(np.int32)
    b = bgr[:, :, 0].astype(np.int32)
    mask = (r > 30) & (r > 2 * g + 15) & (r > 2 * b + 15)
    ys, xs = np.where(mask)
    assert len(xs) > 15, "red landmark not visible in rendered frame"
    return float(xs.mean()) + 0.5, float(ys.mean()) + 0.5


# Real GPU Filament batch: 20 frames across pinhole, fisheye, panorama, and mocap actor.
def test_filament_synthetic_batch(tmp_path: Path) -> None:
    xml_path = tmp_path / "synth.xml"
    xml_path.write_text(_SYNTHETIC_MJCF, encoding="utf-8")

    pinhole_poses = tuple((0.0 + 0.08 * i, 0.0, 0.5, 0.0, 0.0, 0.04 * i) for i in range(12))
    fisheye_poses = tuple((0.0 + 0.10 * i, 0.0, 0.5, 0.0, 0.0, 0.0) for i in range(4))
    pano_poses = tuple((0.0 + 0.10 * i, 0.0, 0.5, 0.0, 0.0, 0.2 * i) for i in range(4))

    jobs = [
        RenderEpisodeJob(
            episode_id="ep_pinhole",
            camera_poses_6dof=pinhole_poses,
            wz_radps=tuple(0.4 for _ in pinhole_poses),
            camera=CameraModelSpec(model="pinhole", width=320, height=180, hfov_deg=90.0),
            isp=IspDegradationSpec(seed=11, enabled=True, drop_prob=0.0),
            render_depth=True,
        ),
        RenderEpisodeJob(
            episode_id="ep_fisheye",
            camera_poses_6dof=fisheye_poses,
            wz_radps=tuple(0.0 for _ in fisheye_poses),
            camera=CameraModelSpec(model="fisheye", width=320, height=180, hfov_deg=135.0),
            isp=IspDegradationSpec(seed=12, enabled=False),
            render_depth=True,
        ),
        RenderEpisodeJob(
            episode_id="ep_pano",
            camera_poses_6dof=pano_poses,
            wz_radps=tuple(0.0 for _ in pano_poses),
            camera=CameraModelSpec(model="panorama", width=320, height=160, hfov_deg=360.0),
            isp=IspDegradationSpec(seed=13, enabled=False),
            render_depth=True,
        ),
    ]
    schedule = CrowdSchedule(
        seed=42,
        dt_s=0.1,
        num_steps=12,
        actors=(
            ActorTrajectory(
                actor_id="ped_0",
                mocap_body="ped_0",
                dt_s=0.1,
                poses_xyzyaw=tuple((2.5, -0.8 + 0.15 * i, 0.6, 0.0) for i in range(12)),
            ),
        ),
    )

    out_dir = tmp_path / "out_synth"
    summary = render_world_batch(
        xml_path, jobs, out_dir, mocap_schedule=schedule, backend="filament"
    )
    print(
        f"\n[synthetic 20f filament] render_fps={summary['fps']:.1f} "
        f"wall_fps={summary['wall_fps']:.1f} elapsed={summary['elapsed_s']:.2f}s"
    )

    assert summary["backend"] == "filament"
    assert summary["total_frames"] == 20
    assert summary["fps"] > 0.0

    for ep_id, exp_n, exp_hw in (
        ("ep_pinhole", 12, (180, 320)),
        ("ep_fisheye", 4, (180, 320)),
        ("ep_pano", 4, (160, 320)),
    ):
        ep = summary["episodes"][ep_id]
        assert ep["num_frames"] == exp_n
        assert len(ep["rgb_paths"]) == exp_n
        assert len(ep["depth_paths"]) == exp_n
        for rp, dp in zip(ep["rgb_paths"], ep["depth_paths"]):
            assert "\\" not in rp and "\\" not in dp
            rgb = cv2.imread(rp, cv2.IMREAD_COLOR)
            dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED)
            assert rgb is not None and rgb.shape == (*exp_hw, 3)
            assert float(rgb.mean()) > 10.0 and float(rgb.std()) > 5.0
            assert dep is not None and dep.shape == exp_hw and dep.dtype == np.uint16
            dep_m = dep.astype(np.float32) * DEPTH_SCALE_M
            valid = dep_m > 0.0
            assert float(valid.mean()) > 0.3
            assert 0.2 < float(np.median(dep_m[valid])) < 20.0

    # Verify center depth at frame 0 of ep_pinhole hits target_green front face at x = 2.75 m.
    dep0 = cv2.imread(summary["episodes"]["ep_pinhole"]["depth_paths"][0], cv2.IMREAD_UNCHANGED)
    center_m = float(dep0[90, 160]) * DEPTH_SCALE_M
    assert abs(center_m - 2.75) < 0.05

    # Verify rendered red landmark aligns with world_to_pixel for both fisheye and panorama.
    red_front = (2.8, 1.2, 0.5)
    pose0 = (0.0, 0.0, 0.5, 0.0, 0.0, 0.0)
    for ep_id, cam in (
        ("ep_fisheye", jobs[1].camera),
        ("ep_pano", jobs[2].camera),
    ):
        bgr = cv2.imread(summary["episodes"][ep_id]["rgb_paths"][0], cv2.IMREAD_COLOR)
        assert bgr is not None
        u_obs, v_obs = _red_centroid_uv(bgr)
        proj = world_to_pixel(red_front, pose0, cam)
        assert proj is not None
        assert abs(u_obs - proj[0]) < 6.0 and abs(v_obs - proj[1]) < 6.0

    # Verify mocap actor (blue capsule) shifts leftward across ep_fisheye (fixed yaw=0).
    def _blue_u(path: str) -> float:
        img = cv2.imread(path, cv2.IMREAD_COLOR)
        assert img is not None
        b = img[:, :, 0].astype(np.int32)
        r = img[:, :, 2].astype(np.int32)
        mask = (b > 90) & (b > r + 40)
        xs = np.where(mask)[1]
        assert len(xs) > 10
        return float(xs.mean())

    u_start = _blue_u(summary["episodes"]["ep_fisheye"]["rgb_paths"][0])
    u_end = _blue_u(summary["episodes"]["ep_fisheye"]["rgb_paths"][3])
    assert u_end < u_start - 15.0


# Classic fallback renders valid RGB + metric depth in the same isolated worker interface.
def test_classic_fallback(tmp_path: Path) -> None:
    xml_path = tmp_path / "synth_classic.xml"
    xml_path.write_text(_SYNTHETIC_MJCF, encoding="utf-8")
    job = RenderEpisodeJob(
        episode_id="ep_classic",
        camera_poses_6dof=((0.0, 0.0, 0.5, 0.0, 0.0, 0.0), (0.2, 0.0, 0.5, 0.0, 0.0, 0.05)),
        wz_radps=(0.0, 0.5),
        camera=CameraModelSpec(model="pinhole", width=240, height=135, hfov_deg=90.0),
        isp=IspDegradationSpec(seed=3, enabled=False),
        render_depth=True,
    )
    summary = render_world_batch(xml_path, [job], tmp_path / "out_classic", backend="classic")
    assert summary["backend"] == "classic"
    assert summary["total_frames"] == 2
    rgb0 = cv2.imread(summary["episodes"]["ep_classic"]["rgb_paths"][0], cv2.IMREAD_COLOR)
    assert rgb0 is not None
    u_obs, v_obs = _red_centroid_uv(rgb0)
    proj = world_to_pixel((2.8, 1.2, 0.5), (0.0, 0.0, 0.5, 0.0, 0.0, 0.0), job.camera)
    assert proj is not None
    assert abs(u_obs - proj[0]) < 5.0 and abs(v_obs - proj[1]) < 5.0
    dep0 = cv2.imread(summary["episodes"]["ep_classic"]["depth_paths"][0], cv2.IMREAD_UNCHANGED)
    assert dep0 is not None and dep0.dtype == np.uint16
    assert abs(float(dep0[67, 120]) * DEPTH_SCALE_M - 2.75) < 0.05


# Real GPU Filament batch: 10 frames in office_floor_3000m2 with depth and ISP enabled.
def test_filament_office_batch(tmp_path: Path) -> None:
    if not _OFFICE_XML.is_file():
        pytest.skip(f"office world asset not present: {_OFFICE_XML}")

    poses = tuple(
        (4.0 + 0.25 * i, 4.5 + 0.05 * i, 0.52, 0.0, 0.05, 0.03 * i) for i in range(10)
    )
    job = RenderEpisodeJob(
        episode_id="office_lobby_00",
        camera_poses_6dof=poses,
        wz_radps=tuple(0.3 for _ in poses),
        camera=CameraModelSpec(model="pinhole", width=480, height=270, hfov_deg=110.0),
        isp=IspDegradationSpec(seed=2026, enabled=True, drop_prob=0.0),
        render_depth=True,
    )

    out_dir = tmp_path / "out_office"
    summary = render_world_batch(_OFFICE_XML, [job], out_dir, backend="filament")
    print(
        f"\n[office_floor_3000m2 10f filament] render_fps={summary['fps']:.1f} "
        f"wall_fps={summary['wall_fps']:.1f} render_s={summary['render_elapsed_s']:.2f}s "
        f"wall_s={summary['elapsed_s']:.2f}s"
    )

    assert summary["backend"] == "filament"
    assert summary["total_frames"] == 10
    assert summary["fps"] > 1.0

    ep = summary["episodes"]["office_lobby_00"]
    assert ep["num_frames"] == 10
    for rp, dp in zip(ep["rgb_paths"], ep["depth_paths"]):
        assert "\\" not in rp and "\\" not in dp
        rgb = cv2.imread(rp, cv2.IMREAD_COLOR)
        dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED)
        assert rgb is not None and rgb.shape == (270, 480, 3)
        assert float(rgb.mean()) > 15.0 and float(rgb.std()) > 10.0
        assert dep is not None and dep.shape == (270, 480) and dep.dtype == np.uint16
        dep_m = dep.astype(np.float32) * DEPTH_SCALE_M
        valid = dep_m > 0.0
        assert float(valid.mean()) > 0.5
        assert 0.3 < float(np.median(dep_m[valid])) < 40.0
