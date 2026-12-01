#!/usr/bin/env python3
"""Real ROAM (VLM + RTX 5090 SAN) closed-loop MuJoCo verification."""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
from typing import Any
import xml.etree.ElementTree as ET

import matplotlib

matplotlib.use("Agg")
from matplotlib.colors import ListedColormap, Normalize
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

WT_ROOT = Path(__file__).resolve().parents[3]
SRC_ROOT = WT_ROOT / "src"
for p in (str(SRC_ROOT), str(WT_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

ZENOH_DLL = WT_ROOT / "build" / "cargo-target" / "release" / "lingtu_zenoh_bus.dll"
if ZENOH_DLL.is_file():
    os.environ.setdefault("LINGTU_ZENOH_BUS_LIB", str(ZENOH_DLL))

from message.generated.cdr_messages import (  # noqa: E402
    DriverControlState,
    FinalVelocityCommand,
    NavigationCommandRequest,
    NavigationGoalStatus,
    Odometry,
    Path as CdrPath,
    Point,
    Pose,
    PoseWithCovariance,
    Quaternion,
    TFMessage,
    Transform,
    TransformStamped,
    Twist,
    TwistWithCovariance,
    Vector3,
)
from message.generated.enums import (  # noqa: E402
    NavigationCommandKind,
    NavigationControlMode,
    NavigationGoalState,
)
from perception.roam_terrain import (  # noqa: E402
    RoamSanClient,
    RoamSanResult,
    RoamTerrainPipeline,
    RoamVlmConfig,
    RoamVlmLabeler,
)
from perception.terrain_semantics import (  # noqa: E402
    TERRAIN_SEMANTICS_FILENAME,
    TerrainSample,
    TerrainSemanticsPublisher,
    read_terrain_semantics_bin,
    write_terrain_semantics_bin,
)
from sim.compat.engine.core.engine import VelocityCommand  # noqa: E402
from sim.compat.engine.core.robot import RobotConfig  # noqa: E402
from sim.compat.engine.core.sensor import CameraConfig, LidarConfig  # noqa: E402
from sim.compat.engine.core.world import WorldConfig  # noqa: E402
from sim.compat.engine.mujoco.engine import MuJoCoEngine  # noqa: E402
from sim.scripts.mujoco.rgbd_goal_acceptance import camera_optical_transform  # noqa: E402
from sim.scripts.mujoco.terrain_semantics_acceptance import (  # noqa: E402
    BASE_SCENE_XML,
    GOAL_XY,
    MAPD_EXE,
    NAVD_EXE,
    ROBOT_RADIUS_M,
    START_XY,
    _encode_pointcloud2,
    _header,
    _prepare_temp_map,
    _quat_from_yaw_xyzw,
    _read_json,
    _rotate_world_to_body_xy,
    _signed_rect_clearance,
    _stop_process,
    _wait_json,
    _yaw_from_quat_xyzw,
)
from transport.zenoh_client import QosProfile, ZenohSession  # noqa: E402

PUDDLE_POS = (27.0, 6.5, 0.004)
PUDDLE_HALF = (1.20, 0.88, 0.003)
PUDDLE_CORE_BOUNDS = (26.10, 27.90, 5.82, 7.18)


def _puddle_lobe(ang: Any) -> Any:
    return 0.80 + 0.07 * np.sin(3.0 * ang + 0.5) + 0.04 * np.cos(5.0 * ang - 0.8)


def _puddle_contour_xy(n: int = 160) -> np.ndarray:
    """Exact world-frame XY boundary of the painted water puddle (`dist == 1.0`)."""
    ang = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    r = _puddle_lobe(ang)
    nx = r * 1.04 * np.cos(ang)
    ny = r * 1.00 * np.sin(ang)
    # Image top (+v = -ny) maps to +Y on MuJoCo's box top surface.
    wx = PUDDLE_POS[0] + nx * PUDDLE_HALF[0]
    wy = PUDDLE_POS[1] - ny * PUDDLE_HALF[1]
    return np.column_stack([wx, wy])


_PUDDLE_POLY = _puddle_contour_xy(160)


def _signed_puddle_clearance(x: float, y: float) -> float:
    """Signed Euclidean distance from `(x, y)` to the real water contour (>0 outside, <0 inside)."""
    poly = _PUDDLE_POLY
    p_next = np.roll(poly, -1, axis=0)
    vx = p_next[:, 0] - poly[:, 0]
    vy = p_next[:, 1] - poly[:, 1]
    seg_len_sq = vx * vx + vy * vy
    t = np.clip(((x - poly[:, 0]) * vx + (y - poly[:, 1]) * vy) / np.maximum(seg_len_sq, 1e-12), 0.0, 1.0)
    dx = x - (poly[:, 0] + t * vx)
    dy = y - (poly[:, 1] + t * vy)
    min_dist = float(np.sqrt(np.min(dx * dx + dy * dy)))

    # Ray-casting point-in-polygon check.
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = float(poly[i, 0]), float(poly[i, 1])
        x2, y2 = float(poly[(i + 1) % n, 0]), float(poly[(i + 1) % n, 1])
        if (y1 > y) != (y2 > y):
            x_int = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < x_int:
                inside = not inside
    return -min_dist if inside else min_dist


def _generate_textures(asset_dir: Path) -> tuple[Path, Path]:
    """Generate realistic asphalt road and smooth sky-reflective water puddle textures."""
    asset_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(42)

    # 1. Clean speckled concrete/asphalt road texture (512x512).
    h, w = 512, 512
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    grain = rng.normal(0.0, 12.0, (h, w))
    coarse = np.sin(xx * 0.035) * 3.0 + np.cos(yy * 0.045) * 3.0
    base = 104.0 + grain + coarse
    road = np.stack([base - 1.0, base, base + 2.0], axis=-1)
    road_u8 = np.clip(np.rint(road), 0, 255).astype(np.uint8)
    asphalt_path = asset_dir / "asphalt_road.png"
    Image.fromarray(road_u8, mode="RGB").save(asphalt_path)

    # 2. Smooth deep sky-reflective water puddle on wet dark perimeter (no harsh stripes).
    nx = (xx / (w - 1) - 0.5) * 2.0
    ny = (yy / (h - 1) - 0.5) * 2.0
    ang = np.arctan2(ny, nx)
    lobe = _puddle_lobe(ang)
    dist = np.hypot(nx / 1.04, ny / 1.00) / lobe
    puddle_mask = np.clip((1.0 - dist) * 14.0, 0.0, 1.0)
    wet_ring = np.clip((1.08 - dist) * 10.0, 0.0, 1.0) * (1.0 - puddle_mask)

    # Smooth sky-gradient water interior with soft low-amplitude surface shimmer.
    sky_ref = np.clip(0.55 - 0.45 * ny, 0.0, 1.0)
    shimmer = np.sin(xx * 0.04) * 5.0 + np.cos(yy * 0.09) * 4.0 + rng.normal(0.0, 2.0, (h, w))
    water_r = 20.0 + 55.0 * sky_ref + shimmer
    water_g = 58.0 + 76.0 * sky_ref + shimmer
    water_b = 102.0 + 114.0 * sky_ref + shimmer * 1.1
    water = np.stack([water_r, water_g, water_b], axis=-1)

    wet_asphalt = road * 0.50
    img = (
        road * (1.0 - np.maximum(puddle_mask, wet_ring))[:, :, None]
        + wet_asphalt * wet_ring[:, :, None]
        + water * puddle_mask[:, :, None]
    )
    puddle_u8 = np.clip(np.rint(img), 0, 255).astype(np.uint8)
    puddle_path = asset_dir / "water_puddle.png"
    Image.fromarray(puddle_u8, mode="RGB").save(puddle_path)
    return asphalt_path, puddle_path


def _build_textured_scene(case_dir: Path, *, with_puddle: bool = True) -> Path:
    tree = ET.parse(BASE_SCENE_XML)
    root = tree.getroot()
    asset = root.find("asset")
    worldbody = root.find("worldbody")
    assert asset is not None and worldbody is not None

    _generate_textures(case_dir / "assets")
    ET.SubElement(
        asset,
        "texture",
        {"name": "tex_asphalt", "type": "2d", "file": "assets/asphalt_road.png"},
    )
    ET.SubElement(
        asset,
        "material",
        {
            "name": "mat_asphalt_road",
            "texture": "tex_asphalt",
            "texrepeat": "14 1",
            "shininess": "0.05",
            "specular": "0.08",
        },
    )
    ET.SubElement(
        asset,
        "texture",
        {"name": "tex_puddle", "type": "2d", "file": "assets/water_puddle.png"},
    )
    ET.SubElement(
        asset,
        "material",
        {
            "name": "mat_water_puddle",
            "texture": "tex_puddle",
            "texrepeat": "1 1",
            "shininess": "0.35",
            "specular": "0.25",
            "reflectance": "0.04",
        },
    )

    for geom in worldbody.findall("geom"):
        if geom.attrib.get("name") == "road_spine":
            # Lift road overlay 1 mm above concrete floor so asphalt texture is visible.
            geom.attrib["pos"] = "30 6.5 0.001"
            geom.attrib["size"] = "28 1.90 0.002"
            geom.attrib["material"] = "mat_asphalt_road"
            geom.attrib["contype"] = "0"
            geom.attrib["conaffinity"] = "0"
        elif geom.attrib.get("name") == "start_disk":
            geom.attrib["pos"] = f"{START_XY[0]:.2f} {START_XY[1]:.2f} 0.005"
        elif geom.attrib.get("name") == "goal_disk":
            geom.attrib["pos"] = f"{GOAL_XY[0]:.2f} {GOAL_XY[1]:.2f} 0.005"

    if with_puddle:
        ET.SubElement(
            worldbody,
            "geom",
            {
                "name": "visual_water_puddle",
                "type": "box",
                "pos": f"{PUDDLE_POS[0]:.2f} {PUDDLE_POS[1]:.2f} {PUDDLE_POS[2]:.3f}",
                "size": f"{PUDDLE_HALF[0]:.2f} {PUDDLE_HALF[1]:.2f} {PUDDLE_HALF[2]:.3f}",
                "material": "mat_water_puddle",
                "contype": "0",
                "conaffinity": "0",
            },
        )

    out_xml = case_dir / "scene_roam_textured.xml"
    tree.write(out_xml, encoding="utf-8", xml_declaration=True)
    return out_xml


def _render_smoke_preview(
    rgb: np.ndarray,
    san_res: RoamSanResult,
    vlm_desc: str,
    labels: dict[str, dict[str, float]],
    out_png: Path,
) -> None:
    fig, axs = plt.subplots(1, 5, figsize=(22, 4.6), dpi=160, constrained_layout=True)
    axs[0].imshow(rgb)
    axs[0].set_title(f"MuJoCo RGB ({rgb.shape[1]}x{rgb.shape[0]})", fontsize=11, fontweight="bold")
    axs[0].axis("off")

    palette = [
        (0.95, 0.78, 0.15),
        (0.12, 0.45, 0.95),
        (0.30, 0.78, 0.30),
        (0.85, 0.25, 0.20),
        (0.55, 0.40, 0.25),
        (0.75, 0.35, 0.85),
        (0.15, 0.75, 0.80),
        (0.60, 0.60, 0.60),
        (0.40, 0.45, 0.55),
    ]
    n_cls = max(1, len(san_res.vocab))
    cols = [palette[i % len(palette)] for i in range(n_cls)]
    cmap_arg = ListedColormap(cols)
    axs[1].imshow(rgb)
    axs[1].imshow(san_res.argmax, cmap=cmap_arg, vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
    handles = [
        patches.Patch(
            facecolor=cols[i],
            edgecolor="black",
            lw=0.5,
            label=f"{name} ({san_res.argmax_pct.get(name, 0.0):.1f}%)",
        )
        for i, name in enumerate(san_res.vocab)
    ]
    axs[1].legend(handles=handles, loc="upper left", fontsize=7.0, framealpha=0.88, ncol=2)
    axs[1].set_title(f"SAN Argmax ({san_res.infer_ms:.1f} ms)", fontsize=11, fontweight="bold")
    axs[1].axis("off")

    for ax, title, arr in (
        (axs[2], "SAN risk (0~1)", san_res.risk / 255.0),
        (axs[3], "SAN steppable (0~1)", san_res.steppable / 255.0),
        (axs[4], "SAN preferred_area (0~1)", san_res.preferred / 255.0),
    ):
        ax.imshow(rgb)
        im = ax.imshow(arr, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.axis("off")
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.02)

    lbl_summary = ", ".join(f"{k}(r={v['risk']:.1f},p={v['preferred_area']:.1f})" for k, v in labels.items())
    fig.suptitle(f"ROAM Smoke: {vlm_desc[:90]}\nVLM labels: {lbl_summary}", fontsize=10.5, fontweight="bold")
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def _run_smoke(out_root: Path, san_url: str, vlm_model: str, softmax_temp: float) -> int:
    smoke_dir = out_root / "smoke"
    if smoke_dir.exists():
        shutil.rmtree(smoke_dir, ignore_errors=True)
    smoke_dir.mkdir(parents=True, exist_ok=True)
    scene_xml = _build_textured_scene(smoke_dir, with_puddle=True)

    robot_cfg = RobotConfig.default_thunder_v4()
    robot_cfg.init_position = [24.20, 6.50, 0.50]
    robot_cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]
    engine = MuJoCoEngine(
        robot_config=robot_cfg,
        world_config=WorldConfig(scene_xml=str(scene_xml)),
        lidar_config=LidarConfig(),
        camera_configs=[CameraConfig(name="front_camera", width=640, height=480, fovy=60.0, render_depth=True)],
        drive_mode="kinematic",
        headless=True,
    )
    try:
        engine.load(str(scene_xml))
        engine.reset()
        for _ in range(5):
            engine.step(VelocityCommand(0.0, 0.0, 0.0))
        frame = engine.get_camera_data("front_camera")
        assert frame is not None
        rgb = frame.rgb.copy()
        depth = frame.depth.copy()
        cam_id = engine._cameras["front_camera"].cam_id
        cam_to_world = camera_optical_transform(engine._data, cam_id)
        K = frame.K.copy()
    finally:
        engine.close()

    rgb_path = smoke_dir / "smoke_rgb.png"
    Image.fromarray(rgb, mode="RGB").save(rgb_path)

    vlm = RoamVlmLabeler(RoamVlmConfig(model=vlm_model))
    san = RoamSanClient(base_url=san_url, softmax_temperature=softmax_temp)
    health = san.health()
    print(f"[smoke] SAN health: {health}", flush=True)

    desc, labels, vlm_ms = vlm.analyze(rgb)
    print(f"[smoke] VLM ({vlm_model}, {vlm_ms:.1f} ms) desc: {desc}", flush=True)
    print(f"[smoke] VLM labels: {json.dumps(labels, indent=2)}", flush=True)

    san_res = san.segment(rgb, labels, softmax_temperature=softmax_temp)
    print(
        f"[smoke] SAN ({san_res.infer_ms:.1f} ms) argmax_pct={san_res.argmax_pct} "
        f"max_probs={san_res.max_probs}",
        flush=True,
    )

    pipe = RoamTerrainPipeline(vlm=vlm, san=san)
    pipe.labels = labels
    _, samples = pipe.process_rgbd_frame(
        rgb, depth, K, cam_to_world, stride=6, min_depth=0.30, max_depth=5.2, publish=False
    )
    xmin, xmax, ymin, ymax = PUDDLE_CORE_BOUNDS
    in_puddle = [s for s in samples if xmin <= s.x <= xmax and ymin <= s.y <= ymax]
    outside = [s for s in samples if not (xmin - 0.3 <= s.x <= xmax + 0.3 and ymin - 0.3 <= s.y <= ymax + 0.3)]
    mean_risk_in = float(np.mean([s.risk / 255.0 for s in in_puddle])) if in_puddle else -1.0
    mean_risk_out = float(np.mean([s.risk / 255.0 for s in outside])) if outside else -1.0
    print(
        f"[smoke] 3D projected samples={len(samples)} in_puddle={len(in_puddle)} "
        f"(mean_risk={mean_risk_in:.3f}) outside={len(outside)} (mean_risk={mean_risk_out:.3f})",
        flush=True,
    )

    preview_png = smoke_dir / "smoke_roam_preview.png"
    _render_smoke_preview(rgb, san_res, desc, labels, preview_png)
    print(f"[smoke] saved {preview_png}", flush=True)
    return 0


def _run_closed_loop_case(
    case_name: str,
    domain_id: int,
    out_root: Path,
    timeout_s: float,
    *,
    san_url: str,
    vlm_model: str,
    softmax_temp: float,
    persisted_samples: list[TerrainSample] | None = None,
) -> tuple[dict[str, Any], list[TerrainSample], dict[str, Any]]:
    print(f"[roam_e2e] === starting case '{case_name}' (domain={domain_id}) ===", flush=True)
    case_dir = out_root / case_name
    if case_dir.exists():
        shutil.rmtree(case_dir, ignore_errors=True)
    case_dir.mkdir(parents=True, exist_ok=True)

    map_root = _prepare_temp_map(case_dir)
    map_dir = map_root / "industrial_park_tracking"
    map_pcd = map_dir / "map.pcd"
    scene_xml = _build_textured_scene(case_dir, with_puddle=True)

    use_camera = case_name == "roam_live_detour"
    use_mapd = case_name == "roam_live_detour"
    if persisted_samples:
        write_terrain_semantics_bin(
            map_dir / TERRAIN_SEMANTICS_FILENAME,
            persisted_samples,
            resolution_m=0.15,
        )

    robot_cfg = RobotConfig.default_thunder_v4()
    robot_cfg.init_position = [START_XY[0], START_XY[1], 0.50]
    robot_cfg.init_orientation_wxyz = [1.0, 0.0, 0.0, 0.0]

    cam_cfgs = (
        [CameraConfig(name="front_camera", width=640, height=480, fovy=60.0, render_depth=True)]
        if use_camera
        else []
    )
    engine = MuJoCoEngine(
        robot_config=robot_cfg,
        world_config=WorldConfig(scene_xml=str(scene_xml)),
        lidar_config=LidarConfig(),
        camera_configs=cam_cfgs,
        drive_mode="kinematic",
        headless=True,
    )

    navd_proc: subprocess.Popen[bytes] | None = None
    mapd_proc: subprocess.Popen[bytes] | None = None
    session: ZenohSession | None = None
    terrain_pub: TerrainSemanticsPublisher | None = None
    navd_stop = case_dir / "navd.stop"
    mapd_stop = case_dir / "mapd.stop"
    navd_status = case_dir / "navd.status.json"
    mapd_status = case_dir / "mapd.status.json"

    collected_samples: list[TerrainSample] = []
    viz_capture: dict[str, Any] = {}
    pipe: RoamTerrainPipeline | None = None
    san_thread: threading.Thread | None = None

    try:
        engine.load(str(scene_xml))
        init_state = engine.reset()
        settled_z = float(init_state.position[2])
        goal_xyz = [GOAL_XY[0], GOAL_XY[1], settled_z]

        if use_camera:
            # Prime slow VLM scene vocabulary once from initial camera view before starting
            # realtime navd/odom timers; semantic grids remain empty until x >= 22.8m.
            for _ in range(5):
                init_state = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            init_frame = engine.get_camera_data("front_camera")
            assert init_frame is not None
            vlm = RoamVlmLabeler(RoamVlmConfig(model=vlm_model))
            san = RoamSanClient(base_url=san_url, softmax_temperature=softmax_temp)
            pipe = RoamTerrainPipeline(vlm=vlm, san=san, publisher=None, vlm_refresh_s=0.0)
            init_labels = pipe.refresh_labels(init_frame.rgb)
            print(
                f"[roam_e2e] Start VLM ({vlm_model}, {pipe.last_vlm_latency_ms:.0f}ms) "
                f"desc={pipe.last_description!r} labels={list(init_labels.keys())}",
                flush=True,
            )

        env = os.environ.copy()
        env["LINGTU_DDS_DOMAIN_ID"] = str(domain_id)
        env["LINGTU_TERRAIN_SEMANTICS_ENABLED"] = "true"
        env["LINGTU_TERRAIN_SEMANTICS_MIN_OBS"] = "32"
        env["LINGTU_TERRAIN_SEMANTICS_SUPPORT_HEIGHT_M"] = f"{settled_z:.4f}"

        if use_mapd:
            mapd_log = (case_dir / "mapd.log").open("wb")
            mapd_proc = subprocess.Popen(
                [
                    str(MAPD_EXE),
                    "--domain-id", str(domain_id),
                    "--map-root", str(map_root),
                    "--status-file", str(mapd_status),
                    "--stop-file", str(mapd_stop),
                    "--state-hz", "5.0",
                    "--map-hz", "10.0",
                    "--cloud-hz", "10.0",
                    "--scene-hz", "1.0",
                ],
                stdout=mapd_log,
                stderr=subprocess.STDOUT,
                env=env,
            )

        navd_log = (case_dir / "navd.log").open("wb")
        navd_proc = subprocess.Popen(
            [
                str(NAVD_EXE),
                "--domain-id", str(domain_id),
                "--control-mode", "autonomy",
                "--tick-hz", "30",
                "--status-s", "0.15",
                "--max-speed-mps", "1.0",
                "--max-accel-mps2", "2.0",
                "--goal-reached-m", "0.30",
                "--map", str(map_pcd),
                "--map-id", "industrial_park_tracking",
                "--map-frame", "map",
                "--require-localization-health", "false",
                "--octo-support-height-m", f"{settled_z:.4f}",
                "--status-file", str(navd_status),
                "--stop-file", str(navd_stop),
            ],
            stdout=navd_log,
            stderr=subprocess.STDOUT,
            env=env,
        )

        _wait_json(navd_status, lambda d: bool(d.get("boot_id")), timeout_s=10.0)
        if use_mapd:
            _wait_json(
                mapd_status,
                lambda d: bool(d.get("producer_boot_id") or d.get("boot_id")),
                timeout_s=10.0,
            )

        session = ZenohSession(domain_id=domain_id)
        odom_pub = session.declare_publisher("rt/slam/odometry", QosProfile.HIGH_FREQ_STATE)
        tf_pub = session.declare_publisher("rt/tf", QosProfile.TF_DYNAMIC)
        driver_pub = session.declare_publisher("rt/driver/control_state", QosProfile.SYSTEM_STATUS)
        cloud_pub = session.declare_publisher("rt/slam/registered_cloud", QosProfile.LIDAR_POINTCLOUD)
        cmd_req_pub = session.declare_publisher("rt/nav/command/request", QosProfile.COMMAND_REQUEST)

        cmd_vel_sub = session.declare_subscriber("rt/nav/cmd_vel", QosProfile.FINAL_VELOCITY_COMMAND)
        goal_status_sub = session.declare_subscriber("rt/nav/goal/status", QosProfile.COMMAND_ACK)
        global_path_sub = session.declare_subscriber("rt/nav/global_path", QosProfile.GLOBAL_PATH)

        if use_camera:
            terrain_pub = TerrainSemanticsPublisher(domain_id=domain_id, session=session)
            assert pipe is not None
            pipe.publisher = None

        def publish_sensors(st: Any, step_idx: int) -> None:
            yaw = _yaw_from_quat_xyzw(st.orientation)
            vx_b, vy_b = _rotate_world_to_body_xy(
                float(st.linear_velocity[0]), float(st.linear_velocity[1]), yaw
            )
            odom = Odometry(
                header=_header("map"),
                child_frame_id="body",
                pose=PoseWithCovariance(
                    pose=Pose(
                        position=Point(x=float(st.position[0]), y=float(st.position[1]), z=float(st.position[2])),
                        orientation=_quat_from_yaw_xyzw(yaw),
                    )
                ),
                twist=TwistWithCovariance(
                    twist=Twist(
                        linear=Vector3(x=vx_b, y=vy_b, z=0.0),
                        angular=Vector3(x=0.0, y=0.0, z=float(st.angular_velocity[2])),
                    )
                ),
            )
            odom_pub.publish_bytes(odom.encode_cdr())
            tf_msg = TFMessage(
                transforms=[
                    TransformStamped(
                        header=_header("map"),
                        child_frame_id="odom",
                        transform=Transform(
                            translation=Vector3(0.0, 0.0, 0.0),
                            rotation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                        ),
                    )
                ]
            )
            tf_pub.publish_bytes(tf_msg.encode_cdr())
            if step_idx % 5 == 0:
                driver_pub.publish_bytes(
                    DriverControlState(
                        header=_header("body"),
                        connected=True,
                        ready=True,
                        motors_enabled=True,
                        control_assured=True,
                        lease_valid=True,
                        lease_remaining_ms=5000,
                        zero_output=False,
                        fsm="walking",
                        owner="autonomous",
                        owner_id="navd",
                    ).encode_cdr()
                )
                pts = engine.get_lidar_points(sample_count=4000)
                if len(pts) > 0:
                    cloud_pub.publish_bytes(_encode_pointcloud2(pts))

        st = init_state
        for idx in range(25):
            publish_sensors(st, idx)
            st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
            time.sleep(0.02)

        _wait_json(navd_status, lambda d: bool(d.get("has_pose")), timeout_s=8.0)

        goal_req = NavigationCommandRequest(
            header=_header("map"),
            client_id="mujoco_roam_acceptance",
            task_id=f"task-{case_name}",
            request_id=f"goal-{case_name}-1",
            kind=int(NavigationCommandKind.GOAL),
            goal=Pose(
                position=Point(x=goal_xyz[0], y=goal_xyz[1], z=goal_xyz[2]),
                orientation=_quat_from_yaw_xyzw(0.0),
            ),
            max_speed_mps=1.0,
            acceptance_radius_m=0.30,
            control_mode=int(NavigationControlMode.AUTONOMY),
            map_path=str(map_pcd),
            map_id="industrial_park_tracking",
            map_frame="map",
        )
        goal_bytes = goal_req.encode_cdr()

        last_goal_send = 0.0
        goal_active = False
        goal_reached = False
        goal_state_name = "INIT"
        global_path_xy: list[list[float]] = []
        trajectory: list[list[float]] = [[float(st.position[0]), float(st.position[1]), float(st.position[2])]]
        cmd_vel = VelocityCommand(0.0, 0.0, 0.0)
        cmd_rx_count = 0

        cam_id = engine._cameras["front_camera"].cam_id if use_camera else -1
        san_infer_times: list[float] = []
        live_trigger_x: float | None = None
        last_sem_pub_s = 0.0
        best_haz_pct = -1.0
        pending_lock = threading.Lock()
        pending_result: tuple[float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, RoamSanResult, list[TerrainSample]] | None = None

        def _san_worker(
            trig_x: float,
            w_rgb: np.ndarray,
            w_depth: np.ndarray,
            w_K: np.ndarray,
            w_c2w: np.ndarray,
        ) -> None:
            nonlocal pending_result
            assert pipe is not None
            s_res, g_samples = pipe.process_rgbd_frame(
                w_rgb,
                w_depth,
                w_K,
                w_c2w,
                stride=6,
                min_depth=0.40,
                max_depth=5.2,
                z_min=-0.25,
                z_max=0.45,
                weight=220,
                publish=False,
            )
            with pending_lock:
                pending_result = (trig_x, w_rgb, w_depth, w_K, w_c2w, s_res, g_samples)

        def _drain_pending() -> None:
            nonlocal pending_result, live_trigger_x, best_haz_pct, viz_capture, last_sem_pub_s
            with pending_lock:
                item = pending_result
                pending_result = None
            if item is None:
                return
            trig_x, p_rgb, p_depth, p_K, p_c2w, san_res, ground_samples = item
            if terrain_pub is not None and ground_samples:
                terrain_pub.publish_samples(ground_samples, voxel_size_m=0.15)
            san_infer_times.append(san_res.infer_ms)
            collected_samples.extend(ground_samples)
            assert pipe is not None
            haz_pct = sum(
                san_res.argmax_pct.get(lbl, 0.0)
                for lbl, vals in pipe.labels.items()
                if vals["risk"] >= 0.7 and lbl not in ("wall", "building", "ceiling")
            )
            if live_trigger_x is None:
                live_trigger_x = trig_x
                print(
                    f"[roam_e2e] First live SAN ({san_res.infer_ms:.1f}ms) at x={trig_x:.2f}m: "
                    f"vocab={san_res.vocab}, pct={san_res.argmax_pct}, samples={len(ground_samples)}",
                    flush=True,
                )
            if not viz_capture or (trig_x < 25.6 and haz_pct > best_haz_pct):
                best_haz_pct = haz_pct
                viz_capture = {
                    "trigger_x": trig_x,
                    "first_trigger_x": live_trigger_x,
                    "rgb": p_rgb,
                    "depth": p_depth,
                    "K": p_K,
                    "cam_to_world": p_c2w,
                    "san_res": san_res,
                    "first_samples": ground_samples,
                    "vlm_desc": pipe.last_description,
                    "vlm_labels": pipe.labels,
                    "vlm_latency_ms": pipe.last_vlm_latency_ms,
                }
            last_sem_pub_s = time.monotonic()

        t0 = time.monotonic()
        next_tick = t0
        step_idx = 0
        reached_hold_steps = 0
        while time.monotonic() - t0 < timeout_s:
            now_m = time.monotonic()
            if use_camera:
                _drain_pending()

            if not goal_active and now_m - last_goal_send > 0.35:
                cmd_req_pub.publish_bytes(goal_bytes)
                last_goal_send = now_m

            while (s := goal_status_sub.take()) is not None:
                gs = NavigationGoalStatus.decode_cdr(s.payload)
                if gs.task_id == goal_req.task_id:
                    goal_active = True
                    goal_state_name = (
                        NavigationGoalState(gs.state).name
                        if gs.state in NavigationGoalState._value2member_map_
                        else str(gs.state)
                    )
                    if gs.state == int(NavigationGoalState.REACHED):
                        goal_reached = True

            while (s := global_path_sub.take()) is not None:
                path_msg = CdrPath.decode_cdr(s.payload)
                if path_msg.poses:
                    global_path_xy = [[p.pose.position.x, p.pose.position.y] for p in path_msg.poses]
                    goal_active = True

            while (s := cmd_vel_sub.take()) is not None:
                fvc = FinalVelocityCommand.decode_cdr(s.payload)
                cmd_vel = VelocityCommand(
                    linear_x=float(fvc.twist.linear.x),
                    linear_y=float(fvc.twist.linear.y),
                    angular_z=float(fvc.twist.angular.z),
                )
                cmd_rx_count += 1

            # Non-blocking real RTX 5090 SAN stream while keeping 50 Hz MuJoCo + odom loop uninterrupted.
            if (
                use_camera
                and pipe is not None
                and (san_thread is None or not san_thread.is_alive())
                and (now_m - last_sem_pub_s >= 0.20)
            ):
                cur_x = float(st.position[0])
                if 22.8 <= cur_x <= 26.8:
                    frame = engine.get_camera_data("front_camera")
                    if frame is not None:
                        cam_to_world = camera_optical_transform(engine._data, cam_id)
                        san_thread = threading.Thread(
                            target=_san_worker,
                            args=(cur_x, frame.rgb.copy(), frame.depth.copy(), frame.K.copy(), cam_to_world.copy()),
                            daemon=True,
                        )
                        san_thread.start()

            st = engine.step(cmd_vel)
            step_idx += 1
            publish_sensors(st, step_idx)

            px, py, pz = float(st.position[0]), float(st.position[1]), float(st.position[2])
            if (px - trajectory[-1][0]) ** 2 + (py - trajectory[-1][1]) ** 2 >= 0.04 ** 2:
                trajectory.append([px, py, pz])

            dist_goal = math.hypot(px - GOAL_XY[0], py - GOAL_XY[1])
            reached_hold_steps = reached_hold_steps + 1 if dist_goal <= 0.35 else 0
            if goal_reached or reached_hold_steps >= 15:
                goal_reached = True
                for _ in range(10):
                    st = engine.step(VelocityCommand(0.0, 0.0, 0.0))
                    publish_sensors(st, step_idx)
                    time.sleep(0.02)
                break

            next_tick += 0.02
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
            else:
                next_tick = time.monotonic()

        final_nav_status = _read_json(navd_status)
        final_map_status = _read_json(mapd_status) if use_mapd else {}

        clearances = [_signed_puddle_clearance(pt[0], pt[1]) for pt in trajectory]
        min_center_clearance = min(clearances)
        min_body_clearance = min_center_clearance - ROBOT_RADIUS_M
        crossed_hazard = min_center_clearance < 0.0
        rect_clearances = [_signed_rect_clearance(pt[0], pt[1], PUDDLE_CORE_BOUNDS) for pt in trajectory]
        max_lat_offset = max(abs(pt[1] - START_XY[1]) for pt in trajectory)
        end_xy = trajectory[-1][:2]
        goal_err_m = math.hypot(end_xy[0] - GOAL_XY[0], end_xy[1] - GOAL_XY[1])

        res: dict[str, Any] = {
            "case": case_name,
            "domain_id": domain_id,
            "settled_z": round(settled_z, 4),
            "goal_reached": bool(goal_reached),
            "goal_state": goal_state_name,
            "goal_err_m": round(goal_err_m, 3),
            "elapsed_s": round(time.monotonic() - t0, 2),
            "trajectory_points": len(trajectory),
            "trajectory_xy": [[round(p[0], 3), round(p[1], 3)] for p in trajectory],
            "global_path_xy": [[round(p[0], 3), round(p[1], 3)] for p in global_path_xy],
            "hazard_rect": list(PUDDLE_CORE_BOUNDS),
            "crossed_hazard": bool(crossed_hazard),
            "min_center_clearance_m": round(min_center_clearance, 3),
            "rect_min_clearance_m": round(min(rect_clearances), 3),
            "min_body_clearance_m": round(min_body_clearance, 3),
            "max_lateral_offset_m": round(max_lat_offset, 3),
            "cmd_rx_count": cmd_rx_count,
            "live_trigger_x_m": round(live_trigger_x, 3) if live_trigger_x is not None else None,
            "san_frames": len(san_infer_times),
            "san_mean_ms": round(float(np.mean(san_infer_times)), 2) if san_infer_times else None,
            "total_roam_samples": len(collected_samples),
            "navd_static_cells": int(final_nav_status.get("terrain_semantics_static_cells", 0)),
            "navd_live_cells": int(final_nav_status.get("terrain_semantics_live_cells", 0)),
            "mapd_live_cells": int(final_map_status.get("terrain_live_cells", 0)),
            "safety_brakes": int((final_nav_status.get("counters") or {}).get("safety_brakes", 0)),
            "vlm_model": vlm_model if use_camera else None,
            "vlm_latency_ms": viz_capture.get("vlm_latency_ms"),
            "vlm_description": viz_capture.get("vlm_desc"),
            "vlm_labels": viz_capture.get("vlm_labels"),
        }
        print(
            f"[roam_e2e] '{case_name}' done: reached={res['goal_reached']} err={res['goal_err_m']}m "
            f"crossed={res['crossed_hazard']} min_clr={res['min_center_clearance_m']}m "
            f"lat={res['max_lateral_offset_m']}m static={res['navd_static_cells']} "
            f"live={res['navd_live_cells']} san_frames={res['san_frames']}",
            flush=True,
        )
        return res, collected_samples, viz_capture
    finally:
        if san_thread is not None and san_thread.is_alive():
            san_thread.join(timeout=3.0)
        try:
            if terrain_pub is not None:
                terrain_pub.close()
        except Exception:
            pass
        try:
            if session is not None:
                session.close()
        except Exception:
            pass
        _stop_process(navd_proc, navd_stop)
        _stop_process(mapd_proc, mapd_stop)
        try:
            engine.close()
        except Exception:
            pass


def _render_e2e_figure(
    viz: dict[str, Any],
    persisted_bin: Path,
    results: list[dict[str, Any]],
    out_png: Path,
) -> None:
    res_m, voxels = read_terrain_semantics_bin(persisted_bin)
    by_case = {r["case"]: r for r in results}
    rgb = viz["rgb"]
    san_res: RoamSanResult = viz["san_res"]
    vlm_labels: dict[str, dict[str, float]] = viz["vlm_labels"]

    fig, axes = plt.subplots(2, 3, figsize=(18.0, 10.2), dpi=180, constrained_layout=True)

    # (a) Textured MuJoCo camera RGB + live Kimi VLM summary
    ax = axes[0, 0]
    ax.imshow(rgb)
    lbl_lines = "\n".join(
        f"  {k}: risk={v['risk']:.2f}, step={v['steppable']:.2f}, pref={v['preferred_area']:.2f}"
        for k, v in list(vlm_labels.items())[:7]
    )
    ax.text(
        0.02, 0.97,
        f"VLM ({by_case['roam_live_detour']['vlm_model']}, {viz['vlm_latency_ms']:.0f} ms):\n{lbl_lines}",
        transform=ax.transAxes, va="top", ha="left", fontsize=7.5,
        bbox=dict(boxstyle="round,pad=0.35", facecolor="white", alpha=0.90, edgecolor="#94A3B8"),
    )
    ax.set_title(
        f"(a) MuJoCo 实景相机 + Kimi VLM 词表 (最佳视角 x={viz['trigger_x']:.2f}m)",
        fontsize=11, fontweight="bold",
    )
    ax.axis("off")

    # (b) Real SAN ViT-B/16 Argmax
    ax = axes[0, 1]
    palette = [
        (0.95, 0.78, 0.15), (0.12, 0.45, 0.95), (0.30, 0.78, 0.30),
        (0.85, 0.25, 0.20), (0.55, 0.40, 0.25), (0.75, 0.35, 0.85),
        (0.15, 0.75, 0.80), (0.55, 0.55, 0.65),
    ]
    n_cls = max(1, len(san_res.vocab))
    cols = [palette[i % len(palette)] for i in range(n_cls)]
    ax.imshow(rgb)
    ax.imshow(san_res.argmax, cmap=ListedColormap(cols), vmin=0, vmax=n_cls - 1, alpha=0.58, interpolation="nearest")
    handles = [
        patches.Patch(
            facecolor=cols[i], edgecolor="black", lw=0.5,
            label=f"{name} ({san_res.argmax_pct.get(name, 0.0):.1f}%)",
        )
        for i, name in enumerate(san_res.vocab)
    ]
    ax.legend(handles=handles, loc="upper left", fontsize=7.0, framealpha=0.88, ncol=2)
    ax.set_title(f"(b) RTX 5090 SAN ViT-B/16 语义分割 ({san_res.infer_ms:.1f} ms)", fontsize=11, fontweight="bold")
    ax.axis("off")

    # (c) SAN risk map
    ax = axes[0, 2]
    ax.imshow(rgb)
    im_r = ax.imshow(san_res.risk / 255.0, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
    fig.colorbar(im_r, ax=ax, fraction=0.046, pad=0.02).set_label("risk (0~1)")
    ax.set_title("(c) SAN 风险图层 risk", fontsize=11, fontweight="bold")
    ax.axis("off")

    # (d) SAN preferred_area map
    ax = axes[1, 0]
    ax.imshow(rgb)
    im_p = ax.imshow(san_res.preferred / 255.0, cmap="jet", vmin=0.0, vmax=1.0, alpha=0.58, interpolation="nearest")
    fig.colorbar(im_p, ax=ax, fraction=0.046, pad=0.02).set_label("preferred_area (0~1)")
    ax.set_title("(d) SAN 偏好区域 preferred_area", fontsize=11, fontweight="bold")
    ax.axis("off")

    # (e) 3D unprojected & mapd fused 0.15m voxel cost_multiplier map
    ax = axes[1, 1]
    ax.set_facecolor("#F1F5F9")
    cmap_cost = plt.get_cmap("YlOrRd")
    norm_cost = Normalize(vmin=1.0, vmax=21.0)
    for c in voxels:
        cx, cy, cz = c.ix * res_m, c.iy * res_m, (c.iz + 0.5) * res_m
        if not (21.5 <= cx <= 31.5 and 4.5 <= cy <= 8.5) or abs(cz) > 0.30 or c.observed < 32:
            continue
        r, s, p = c.risk / 255.0, c.steppable / 255.0, c.preferred / 255.0
        mult = max(1.0, 1.0 + 6.0 * r + 2.0 * (1.0 - p) + (12.0 if s < 0.25 and r > 0.70 else 0.0))
        ax.add_patch(
            patches.Rectangle((cx, cy), res_m, res_m, facecolor=cmap_cost(norm_cost(mult)), edgecolor="none", alpha=0.92, zorder=2)
        )
    sm = plt.cm.ScalarMappable(cmap=cmap_cost, norm=norm_cost)
    sm.set_array([])
    fig.colorbar(sm, ax=ax, fraction=0.046, pad=0.02).set_label("体素代价倍率 cost_multiplier")
    ax.add_patch(
        patches.Polygon(_PUDDLE_POLY, closed=True, facecolor="none", edgecolor="#0284C7", ls="--", lw=1.8, zorder=4, label="水洼真实边界")
    )
    first_pts = np.array([[s.x, s.y] for s in viz["first_samples"] if s.risk >= 140], dtype=np.float64)
    if len(first_pts) > 0:
        ax.scatter(first_pts[:, 0], first_pts[:, 1], s=10, c="#7C2D12", alpha=0.85, zorder=5, label=f"该帧高风险 3D 点 ({len(first_pts)})")
    ax.set_xlim(22.0, 31.2)
    ax.set_ylim(4.7, 8.3)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title(f"(e) 3D RGB-D 反投影 + {res_m:.2f}m 体素融合 ({len(voxels)} 体素)", fontsize=11, fontweight="bold")
    ax.set_xlabel("世界 X (m)")
    ax.set_ylabel("世界 Y (m)")
    ax.legend(loc="lower left", fontsize=7.5, framealpha=0.92)

    # (f) Real closed-loop trajectories
    ax = axes[1, 2]
    ax.set_facecolor("#F8FAFC")
    r_live = by_case["roam_live_detour"]
    r_pers = by_case["roam_persisted_reload"]
    tr_live = np.asarray(r_live["trajectory_xy"], dtype=np.float64)
    tr_pers = np.asarray(r_pers["trajectory_xy"], dtype=np.float64)
    gp_pers = np.asarray(r_pers["global_path_xy"], dtype=np.float64)
    all_ys = [tr_live[:, 1], tr_pers[:, 1]]
    if len(gp_pers) > 1:
        all_ys.append(gp_pers[:, 1])
    y_cat = np.concatenate(all_ys)
    y_lo = min(4.3, float(y_cat.min()) - 0.8)
    y_hi = max(8.6, float(y_cat.max()) + 0.6)

    ax.add_patch(patches.Rectangle((21.0, y_lo), 12.0, y_hi - y_lo, facecolor="#E2E8F0", edgecolor="#CBD5E1", lw=0.8, zorder=1))
    ax.add_patch(
        patches.Polygon(_PUDDLE_POLY, closed=True, facecolor="#3B82F6", alpha=0.35, edgecolor="#1D4ED8", lw=1.6, zorder=2, label="纹理水洼真值区")
    )
    ax.plot([22.0, 32.0], [6.5, 6.5], ":", color="#64748B", lw=1.8, zorder=3, label="无语义基准线")

    if len(gp_pers) > 1:
        ax.plot(gp_pers[:, 0], gp_pers[:, 1], "--", color="#2563EB", lw=1.6, zorder=4, label="持久化 OctoPlanner3D 全局路")
    ax.plot(tr_pers[:, 0], tr_pers[:, 1], "-", color="#1D4ED8", lw=2.2, zorder=5, label=f"持久化复用实走 (clr={r_pers['min_center_clearance_m']:.2f}m)")
    ax.plot(tr_live[:, 0], tr_live[:, 1], "-", color="#059669", lw=2.6, zorder=6, label=f"实时 VLM+SAN 实走 (clr={r_live['min_center_clearance_m']:.2f}m)")
    if r_live.get("live_trigger_x_m") is not None:
        trig_x = float(r_live["live_trigger_x_m"])
        idx = int(np.argmin(np.abs(tr_live[:, 0] - trig_x)))
        ax.scatter([tr_live[idx, 0]], [tr_live[idx, 1]], s=70, marker="^", color="#F59E0B", edgecolor="#111827", zorder=7, label="VLM+SAN 触发点")
    ax.scatter([START_XY[0]], [START_XY[1]], s=75, color="#16A34A", edgecolor="#064E3B", zorder=7)
    ax.scatter([GOAL_XY[0]], [GOAL_XY[1]], s=90, marker="*", color="#DC2626", edgecolor="#7F1D1D", zorder=7)

    ax.set_xlim(21.5, 32.5)
    ax.set_ylim(y_lo, y_hi)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title("(f) 真实 ROAM (VLM + SAN) -> OctoPlanner3D + SCAN 轨迹", fontsize=11, fontweight="bold")
    ax.set_xlabel("世界 X (m)")
    ax.set_ylabel("世界 Y (m)")
    ax.legend(loc="lower right", fontsize=7.0, framealpha=0.92, ncol=2)

    fig.suptitle(
        "LingTu + 真实 ROAM (Kimi VLM + RTX 5090 SAN ViT-B/16) MuJoCo 闭环全流程验证",
        fontsize=13.5,
        fontweight="bold",
    )
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", type=Path, default=WT_ROOT / "build" / "roam_live_acceptance")
    parser.add_argument("--artifact-copy", type=Path, default=None)
    parser.add_argument("--san-url", type=str, default=os.environ.get("LINGTU_ROAM_SAN_URL", "http://127.0.0.1:18088"))
    parser.add_argument("--vlm-model", type=str, default=os.environ.get("LINGTU_ROAM_VLM_MODEL", "kimi-k2.6"))
    parser.add_argument("--softmax-temp", type=float, default=0.15)
    parser.add_argument("--timeout-s", type=float, default=75.0)
    parser.add_argument("--base-domain", type=int, default=231)
    parser.add_argument("--smoke-only", action="store_true")
    args = parser.parse_args(argv)

    if args.smoke_only:
        return _run_smoke(args.out_dir, args.san_url, args.vlm_model, args.softmax_temp)

    live_res, live_samples, viz = _run_closed_loop_case(
        "roam_live_detour",
        args.base_domain,
        args.out_dir,
        args.timeout_s,
        san_url=args.san_url,
        vlm_model=args.vlm_model,
        softmax_temp=args.softmax_temp,
    )
    persisted_bin = args.out_dir / "roam_persisted_from_live.bin"
    write_terrain_semantics_bin(persisted_bin, live_samples, resolution_m=0.15)

    pers_res, _, _ = _run_closed_loop_case(
        "roam_persisted_reload",
        args.base_domain + 1,
        args.out_dir,
        args.timeout_s,
        san_url=args.san_url,
        vlm_model=args.vlm_model,
        softmax_temp=args.softmax_temp,
        persisted_samples=live_samples,
    )

    results = [live_res, pers_res]
    failures: list[str] = []
    for r in results:
        if not r["goal_reached"]:
            failures.append(f"{r['case']}: goal_not_reached ({r['goal_err_m']})")
        if r["crossed_hazard"] or r["min_center_clearance_m"] <= 0.0:
            failures.append(f"{r['case']}: did_not_clear_puddle ({r['min_center_clearance_m']})")
    if live_res["san_frames"] <= 0 or live_res["navd_live_cells"] <= 0 or live_res["mapd_live_cells"] <= 0:
        failures.append("roam_live_detour: live SAN->mapd->navd pipeline did not populate cells")
    if pers_res["navd_static_cells"] <= 0:
        failures.append("roam_persisted_reload: navd_static_cells == 0")

    plot_path = args.out_dir / "mujoco_roam_real_e2e.png"
    _render_e2e_figure(viz, persisted_bin, results, plot_path)
    if args.artifact_copy is not None:
        args.artifact_copy.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(plot_path, args.artifact_copy)

    summary = {"ok": len(failures) == 0, "failures": failures, "cases": results, "plot": str(plot_path)}
    (args.out_dir / "report.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(f"[roam_e2e] ok={summary['ok']} failures={failures} plot={plot_path}", flush=True)
    return 0 if summary["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
