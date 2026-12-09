"""MuJoCo 4.1.0 Filament PBR offscreen renderer with strict subprocess isolation.

Each render call runs in a dedicated worker subprocess with at most one
``mjrf.Context`` and one ``ModelScene``. Flushing outputs and exiting via
``os._exit(0)`` prevents MuJoCo 4.1.0's C++ ``MaterialInstance "pbr_packed"``
destructor assertion on Windows OpenGL teardown while the OS reclaims all GPU
resources cleanly.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# Allow direct script execution as the isolated render worker without package imports.
if __package__:
    from .contracts import CameraSpec, RenderOptions, VideoFrameSpec
else:  # pragma: no cover - worker subprocess mode uses JSON payloads directly
    CameraSpec = Any  # type: ignore[misc,assignment]
    RenderOptions = Any  # type: ignore[misc,assignment]
    VideoFrameSpec = Any  # type: ignore[misc,assignment]

_FONT_CANDIDATES = (
    r"C:\Windows\Fonts\msyhbd.ttc",
    r"C:\Windows\Fonts\msyh.ttc",
    r"C:\Windows\Fonts\simhei.ttf",
    r"C:\Windows\Fonts\segoeuib.ttf",
    r"C:\Windows\Fonts\arialbd.ttf",
)


def _load_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for font_path in _FONT_CANDIDATES:
        if Path(font_path).is_file():
            return ImageFont.truetype(font_path, size)
    return ImageFont.load_default()


def add_badge(
    img: np.ndarray,
    title: str,
    subtitle: str = "",
    accent: tuple[int, int, int] = (56, 189, 248),
) -> np.ndarray:
    """Overlay a concise HUD title/subtitle badge in the top-left corner."""
    if not title and not subtitle:
        return img
    im = Image.fromarray(img)
    draw = ImageDraw.Draw(im, "RGBA")
    f_title = _load_font(20)
    f_sub = _load_font(14)

    t_box = draw.textbbox((0, 0), title, font=f_title) if title else (0, 0, 0, 0)
    s_box = draw.textbbox((0, 0), subtitle, font=f_sub) if subtitle else (0, 0, 0, 0)
    text_w = max(t_box[2] - t_box[0], s_box[2] - s_box[0])
    box_w = min(img.shape[1] - 28, max(240, int(text_w) + 38))
    box_h = 56 if subtitle else 38

    draw.rounded_rectangle(
        [14, 14, 14 + box_w, 14 + box_h],
        radius=10,
        fill=(13, 17, 23, 212),
        outline=(*accent, 230),
        width=2,
    )
    draw.rectangle([14, 22, 20, 14 + box_h - 8], fill=(*accent, 255))
    if title:
        draw.text((28, 19), title, font=f_title, fill=(244, 248, 252, 255))
    if subtitle:
        draw.text((28, 45), subtitle, font=f_sub, fill=(192, 206, 224, 255))
    return np.asarray(im)


def _options_to_dict(options: RenderOptions | None) -> dict[str, Any]:
    if options is None:
        return {
            "width": 640,
            "height": 360,
            "shadows": True,
            "reflections": True,
            "post_processing": True,
            "skybox": True,
            "haze": True,
            "render_depth": False,
            "far_clip_m": 450.0,
        }
    return {
        "width": int(options.width),
        "height": int(options.height),
        "shadows": bool(options.shadows),
        "reflections": bool(options.reflections),
        "post_processing": bool(options.post_processing),
        "skybox": bool(options.skybox),
        "haze": bool(options.haze),
        "render_depth": bool(options.render_depth),
        "far_clip_m": float(options.far_clip_m),
    }


def _run_worker(job: dict[str, Any], timeout_s: float = 600.0) -> None:
    tmp_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            suffix=".json",
            prefix="mj41_filament_job_",
            encoding="utf-8",
            delete=False,
        ) as handle:
            json.dump(job, handle, ensure_ascii=False)
            tmp_path = Path(handle.name)

        cmd = [sys.executable, str(Path(__file__).resolve()), "--worker-job", str(tmp_path)]
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        if proc.returncode != 0:
            err_msg = (proc.stderr or proc.stdout or "").strip()
            raise RuntimeError(
                f"Filament worker exited with code {proc.returncode} for {job['xml_path']}: {err_msg}"
            )
    finally:
        if tmp_path is not None and tmp_path.exists():
            tmp_path.unlink(missing_ok=True)


def render_scene_views(
    xml_path: Path,
    cameras: list[CameraSpec],
    out_dir: Path,
    *,
    options: RenderOptions | None = None,
    filename_prefix: str = "camera",
) -> tuple[list[Path], list[Path]]:
    """Render one or more RGB8 PBR views (and optional metric depth) via an isolated worker."""
    xml_path = Path(xml_path).expanduser().resolve()
    if not xml_path.is_file():
        raise FileNotFoundError(f"MJCF scene not found: {xml_path}")
    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    if not cameras:
        return [], []

    opt = _options_to_dict(options)
    rgb_paths = [out_dir / f"{filename_prefix}_{i}_rgb.png" for i in range(len(cameras))]
    depth_paths = (
        [out_dir / f"{filename_prefix}_{i}_depth.npy" for i in range(len(cameras))]
        if opt["render_depth"]
        else []
    )
    job = {
        "mode": "views",
        "xml_path": str(xml_path),
        "options": opt,
        "cameras": [c.to_dict() for c in cameras],
        "rgb_paths": [str(p) for p in rgb_paths],
        "depth_paths": [str(p) for p in depth_paths],
    }
    _run_worker(job)
    return rgb_paths, depth_paths


def render_video_segment(
    xml_path: Path,
    frames: list[VideoFrameSpec],
    out_dir: Path,
    *,
    options: RenderOptions | None = None,
) -> list[Path]:
    """Render a multi-frame Filament PBR video segment for a single MJCF scene."""
    xml_path = Path(xml_path).expanduser().resolve()
    if not xml_path.is_file():
        raise FileNotFoundError(f"MJCF scene not found: {xml_path}")
    out_dir = Path(out_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    if not frames:
        return []

    opt = _options_to_dict(options)
    frame_paths = [out_dir / f"frame_{int(f.frame_index):04d}.png" for f in frames]
    frame_specs = [
        {
            "frame_index": int(f.frame_index),
            "camera": f.camera.to_dict(),
            "body_poses": {
                name: ([float(v) for v in pos], [float(v) for v in quat])
                for name, (pos, quat) in f.body_poses.items()
            },
            "badge_title": str(f.badge_title),
            "badge_subtitle": str(f.badge_subtitle),
            "badge_accent": [int(c) for c in f.badge_accent],
            "reflections": bool(f.reflections),
            "output_path": str(path),
        }
        for f, path in zip(frames, frame_paths)
    ]
    job = {
        "mode": "video",
        "xml_path": str(xml_path),
        "options": opt,
        "frames": frame_specs,
    }
    _run_worker(job)
    return frame_paths


def _make_free_camera(mujoco: Any, cam_dict: dict[str, Any]) -> Any:
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = cam_dict["lookat"]
    cam.distance = float(cam_dict["distance"])
    cam.azimuth = float(cam_dict["azimuth"])
    cam.elevation = float(cam_dict["elevation"])
    return cam


def _apply_body_poses(
    mujoco: Any,
    model: Any,
    data: Any,
    body_poses: dict[str, list[list[float]]],
) -> None:
    for body_name, pose in body_poses.items():
        pos, quat = pose[0], pose[1]
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
        if bid < 0:
            continue
        if model.body_jntnum[bid] > 0:
            jid = int(model.body_jntadr[bid])
            if int(model.jnt_type[jid]) == int(mujoco.mjtJoint.mjJNT_FREE):
                qadr = int(model.jnt_qposadr[jid])
                data.qpos[qadr : qadr + 3] = pos
                data.qpos[qadr + 3 : qadr + 7] = quat
                continue
        mocap_id = int(model.body_mocapid[bid])
        if mocap_id >= 0:
            data.mocap_pos[mocap_id] = pos
            data.mocap_quat[mocap_id] = quat
        else:
            model.body_pos[bid] = pos
            model.body_quat[bid] = quat


def _clean_metric_depth(
    raw_depth: np.ndarray,
    far_clip_m: float,
    model_zfar_m: float,
) -> np.ndarray:
    """Filter far-plane sky pixels and invalid values to NaN as float32 meters."""
    limit = min(float(far_clip_m), 0.98 * float(model_zfar_m)) if model_zfar_m > 0 else float(far_clip_m)
    valid = np.isfinite(raw_depth) & (raw_depth > 0.0) & (raw_depth < limit)
    return np.where(valid, raw_depth, np.nan).astype(np.float32)


def renderer_backend() -> str:
    """Return active MuJoCo rendering backend ('filament' on 4.x, 'classic' on 3.x)."""
    import mujoco

    return "filament" if hasattr(mujoco, "mjrf") else "classic"


def _execute_classic_worker(mujoco: Any, job: dict[str, Any]) -> None:
    """Fallback offscreen renderer for MuJoCo 3.x environments without Filament (mjrf)."""
    opt = job["options"]
    width = int(opt["width"])
    height = int(opt["height"])

    model = mujoco.MjModel.from_xml_path(job["xml_path"])
    model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), width)
    model.vis.global_.offheight = max(int(model.vis.global_.offheight), height)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    rgb_renderer = mujoco.Renderer(model, height=height, width=width)
    depth_renderer = None
    model_zfar_m = float(model.vis.map.zfar * max(float(model.stat.extent), 1.0))
    if job["mode"] == "views" and opt["render_depth"]:
        depth_renderer = mujoco.Renderer(model, height=height, width=width)
        depth_renderer.enable_depth_rendering()

    try:
        if job["mode"] == "views":
            for i, cam_dict in enumerate(job["cameras"]):
                model.vis.global_.fovy = float(cam_dict.get("fovy", 46.0))
                cam = _make_free_camera(mujoco, cam_dict)
                rgb_renderer.update_scene(data, camera=cam)
                Image.fromarray(rgb_renderer.render()).save(job["rgb_paths"][i])
                if depth_renderer is not None:
                    depth_renderer.update_scene(data, camera=cam)
                    dep_clean = _clean_metric_depth(
                        depth_renderer.render(),
                        far_clip_m=float(opt["far_clip_m"]),
                        model_zfar_m=model_zfar_m,
                    )
                    np.save(job["depth_paths"][i], dep_clean)
        elif job["mode"] == "video":
            for frame in job["frames"]:
                if frame["body_poses"]:
                    _apply_body_poses(mujoco, model, data, frame["body_poses"])
                    mujoco.mj_forward(model, data)
                cam_dict = frame["camera"]
                model.vis.global_.fovy = float(cam_dict.get("fovy", 46.0))
                cam = _make_free_camera(mujoco, cam_dict)
                rgb_renderer.update_scene(data, camera=cam)
                img = rgb_renderer.render()
                if frame["badge_title"] or frame["badge_subtitle"]:
                    accent = tuple(int(c) for c in frame["badge_accent"][:3])
                    img = add_badge(img, frame["badge_title"], frame["badge_subtitle"], accent=accent)
                Image.fromarray(img).save(frame["output_path"])
        else:
            raise ValueError(f"Unsupported worker mode: {job['mode']}")
    finally:
        rgb_renderer.close()
        if depth_renderer is not None:
            depth_renderer.close()


def _execute_worker_job(job_path: Path) -> None:
    import mujoco

    job = json.loads(job_path.read_text(encoding="utf-8"))
    if not hasattr(mujoco, "mjrf"):
        _execute_classic_worker(mujoco, job)
        return

    from mujoco import mjrf
    from mujoco.rendering.filament.model_scene import ModelScene
    from mujoco.rendering.filament.renderer import Renderer as FilamentRenderer
    from mujoco.rendering.filament.renderer import View

    opt = job["options"]
    width = int(opt["width"])
    height = int(opt["height"])

    model = mujoco.MjModel.from_xml_path(job["xml_path"])
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # Strictly 1 mjrf.Context and 1 ModelScene per worker process.
    cfg = mjrf.ContextConfig()
    cfg.graphics_api = mjrf.GraphicsApi.GRAPHICS_API_OPENGL
    ctx = mjrf.Context(cfg)
    fr = FilamentRenderer(ctx)
    ms = ModelScene(ctx, model, fr.scene("main"))
    ms.update(data)

    buf = np.zeros((height, width, 3), dtype=np.uint8)
    fr.target("rgb", buf, mjrf.PixelFormat.PIXEL_FORMAT_RGB8)
    mv_opt = mujoco.MjvOption()
    maxgeom = max(16000, int(model.ngeom) * 2 + 1024)
    scn = mujoco.MjvScene(model, maxgeom=maxgeom)

    depth_renderer = None
    model_zfar_m = float(model.vis.map.zfar * max(float(model.stat.extent), 1.0))
    if job["mode"] == "views" and opt["render_depth"]:
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), width)
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), height)
        depth_renderer = mujoco.Renderer(model, height=height, width=width)
        depth_renderer.enable_depth_rendering()

    if job["mode"] == "views":
        for i, cam_dict in enumerate(job["cameras"]):
            model.vis.global_.fovy = float(cam_dict.get("fovy", 46.0))
            cam = _make_free_camera(mujoco, cam_dict)
            mujoco.mjv_updateScene(model, data, mv_opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scn)
            fr.render([
                View(
                    scene="main",
                    target="rgb",
                    camera=scn.camera[0],
                    shadows=bool(opt["shadows"]),
                    reflections=bool(opt["reflections"]),
                    post_processing=bool(opt["post_processing"]),
                    skybox=bool(opt["skybox"]),
                    haze=bool(opt["haze"]),
                )
            ])
            Image.fromarray(buf.copy()).save(job["rgb_paths"][i])
            if depth_renderer is not None:
                depth_renderer.update_scene(data, camera=cam)
                dep_clean = _clean_metric_depth(
                    depth_renderer.render(),
                    far_clip_m=float(opt["far_clip_m"]),
                    model_zfar_m=model_zfar_m,
                )
                np.save(job["depth_paths"][i], dep_clean)
    elif job["mode"] == "video":
        for frame in job["frames"]:
            if frame["body_poses"]:
                _apply_body_poses(mujoco, model, data, frame["body_poses"])
                mujoco.mj_forward(model, data)
                ms.update(data)
            cam_dict = frame["camera"]
            model.vis.global_.fovy = float(cam_dict.get("fovy", 46.0))
            cam = _make_free_camera(mujoco, cam_dict)
            mujoco.mjv_updateScene(model, data, mv_opt, None, cam, mujoco.mjtCatBit.mjCAT_ALL, scn)
            fr.render([
                View(
                    scene="main",
                    target="rgb",
                    camera=scn.camera[0],
                    shadows=bool(opt["shadows"]),
                    reflections=bool(opt["reflections"] and frame["reflections"]),
                    post_processing=bool(opt["post_processing"]),
                    skybox=bool(opt["skybox"]),
                    haze=bool(opt["haze"]),
                )
            ])
            img = buf.copy()
            if frame["badge_title"] or frame["badge_subtitle"]:
                accent = tuple(int(c) for c in frame["badge_accent"][:3])
                img = add_badge(img, frame["badge_title"], frame["badge_subtitle"], accent=accent)
            Image.fromarray(img).save(frame["output_path"])
    else:
        raise ValueError(f"Unsupported worker mode: {job['mode']}")

    if depth_renderer is not None:
        depth_renderer.close()

    sys.stdout.flush()
    sys.stderr.flush()
    # Skip Python GC teardown of mjrf.Context to avoid MuJoCo 4.1.0 MaterialInstance C++ assert.
    os._exit(0)


def _main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Isolated MuJoCo 4.1.0 Filament render worker")
    parser.add_argument("--worker-job", type=Path, required=True)
    args = parser.parse_args(argv)
    _execute_worker_job(args.worker_job)
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
