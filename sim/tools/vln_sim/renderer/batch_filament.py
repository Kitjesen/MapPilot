"""Subprocess-isolated batch Filament PBR renderer for VLN simulation episodes.

Spawns one worker subprocess per MJCF world that creates at most one
``mjrf.Context`` and one ``ModelScene``, renders all episodes and frames
(pinhole, fisheye, or equirectangular panorama) with optional metric depth and
ISP degradation, flushes outputs, and exits via ``os._exit(0)`` to bypass
MuJoCo 4.1.0's Windows OpenGL destructor assertion.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Sequence

# Support direct script execution via `python batch_filament.py --worker <job.json>`.
if __package__ in (None, ""):
    _repo_root = str(Path(__file__).resolve().parents[4])
    if _repo_root not in sys.path:
        sys.path.insert(0, _repo_root)

import cv2
import numpy as np
from sim.tools.vln_sim.contracts import (
    CameraModelSpec,
    CrowdSchedule,
    RenderEpisodeJob,
    write_json,
)
from sim.tools.vln_sim.renderer.camera_proj import (
    CUBEMAP_FACE_AXES,
    cubemap_to_equirectangular,
    pinhole_to_fisheye,
    pose_to_camera_axes,
)
from sim.tools.vln_sim.renderer.isp import IspDegrader

DEPTH_SCALE_M = 0.001
_FILAMENT_NEAR_M = 0.05
_FILAMENT_FAR_M = 80.0
_VALID_BACKENDS = frozenset({"auto", "filament", "classic"})


def _depth_to_uint16_mm(depth_m: np.ndarray) -> np.ndarray:
    """Quantize metric float32 depth (meters) to uint16 millimeters (0 = invalid)."""
    valid = np.isfinite(depth_m) & (depth_m > 0.0)
    mm = np.where(valid, np.rint(depth_m * (1.0 / DEPTH_SCALE_M)), 0.0)
    return np.clip(mm, 0.0, 65535.0).astype(np.uint16)


def _panorama_face_size(camera: CameraModelSpec) -> int:
    return max(128, min(512, max(int(camera.height), int(camera.width) // 2)))


class _FilamentSession:
    """Single-context MuJoCo 4.1 Filament renderer driving ``mjrf`` directly."""

    def __init__(self, model: Any, data: Any) -> None:
        from mujoco import mjrf
        from mujoco.rendering.filament.model_scene import ModelScene

        self._mjrf = mjrf
        cfg = mjrf.ContextConfig()
        cfg.graphics_api = mjrf.GraphicsApi.GRAPHICS_API_OPENGL
        self._ctx = mjrf.Context(cfg)
        self._scene = self._ctx.create_scene(mjrf.SceneParams())
        self._model_scene = ModelScene(self._ctx, model, self._scene)
        self._model_scene.update(data)

        self._rgb_tgt: Any = None
        self._rgb_read: Any = None
        self._rgb_buf: np.ndarray | None = None
        self._rgb_size: tuple[int, int] = (0, 0)

        self._dep_tgt: Any = None
        self._dep_read: Any = None
        self._dep_buf: np.ndarray | None = None
        self._dep_size: tuple[int, int] = (0, 0)

    def sync_scene(self, data: Any) -> None:
        self._model_scene.update(data)

    def _ensure_rgb_target(self, width: int, height: int) -> None:
        if self._rgb_size == (width, height):
            return
        mjrf = self._mjrf
        if self._rgb_tgt is None:
            self._rgb_tgt = self._ctx.create_render_target(
                mjrf.RenderTargetConfig(
                    color_format=mjrf.PixelFormat.PIXEL_FORMAT_RGB8,
                    width=width,
                    height=height,
                )
            )
            self._rgb_read = mjrf.ReadRequest(target=self._rgb_tgt)
        self._rgb_tgt.resize(width, height)
        self._rgb_buf = np.zeros((height, width, 3), dtype=np.uint8)
        self._rgb_read.set_buffer(self._rgb_buf)
        self._rgb_size = (width, height)

    def _ensure_depth_target(self, width: int, height: int) -> None:
        if self._dep_size == (width, height):
            return
        mjrf = self._mjrf
        if self._dep_tgt is None:
            self._dep_tgt = self._ctx.create_render_target(
                mjrf.RenderTargetConfig(
                    color_format=mjrf.PixelFormat.PIXEL_FORMAT_R32F,
                    width=width,
                    height=height,
                )
            )
            self._dep_read = mjrf.ReadRequest(target=self._dep_tgt)
        self._dep_tgt.resize(width, height)
        self._dep_buf = np.zeros((height, width), dtype=np.float32)
        self._dep_read.set_buffer(self._dep_buf)
        self._dep_size = (width, height)

    def _make_camera(
        self,
        pos: np.ndarray,
        fwd: np.ndarray,
        up: np.ndarray,
        width: int,
        height: int,
        hfov_deg: float,
    ) -> Any:
        near = _FILAMENT_NEAR_M
        far = _FILAMENT_FAR_M
        half_w = near * math.tan(0.5 * math.radians(hfov_deg))
        half_h = half_w * (float(height) / float(width))

        cam = self._mjrf.Camera()
        cam.pos = [float(pos[0]), float(pos[1]), float(pos[2])]
        cam.forward = [float(fwd[0]), float(fwd[1]), float(fwd[2])]
        cam.up = [float(up[0]), float(up[1]), float(up[2])]
        cam.frustum_near = near
        cam.frustum_far = far
        cam.frustum_bottom = -half_h
        cam.frustum_top = half_h
        cam.frustum_center = 0.0
        cam.frustum_width = half_w
        cam.orthographic = False
        return cam

    def render_pinhole(
        self,
        data: Any,
        pos: np.ndarray,
        fwd: np.ndarray,
        up: np.ndarray,
        width: int,
        height: int,
        hfov_deg: float,
        want_depth: bool,
    ) -> tuple[np.ndarray, np.ndarray | None]:
        del data
        mjrf = self._mjrf
        self._ensure_rgb_target(width, height)
        cam = self._make_camera(pos, fwd, up, width, height, hfov_deg)

        # Planar reflections trigger full extra scene passes (~25x slower); keep PBR shadows/skybox.
        rgb_req = mjrf.RenderRequest()
        rgb_req.scene = self._scene
        rgb_req.target = self._rgb_tgt
        rgb_req.camera = cam
        rgb_req.viewport.left = 0
        rgb_req.viewport.bottom = 0
        rgb_req.viewport.width = width
        rgb_req.viewport.height = height
        rgb_req.draw_mode = mjrf.DrawMode.DRAW_MODE_DEFAULT
        rgb_req.post_processing = True
        rgb_req.shadows = True
        rgb_req.reflections = False
        rgb_req.skybox = True
        rgb_req.haze = True
        self._ctx.wait_for_frame(self._ctx.render([rgb_req], [self._rgb_read]))
        assert self._rgb_buf is not None
        rgb = self._rgb_buf.copy()

        depth_m: np.ndarray | None = None
        if want_depth:
            self._ensure_depth_target(width, height)
            dep_req = mjrf.RenderRequest()
            dep_req.scene = self._scene
            dep_req.target = self._dep_tgt
            dep_req.camera = cam
            dep_req.viewport.left = 0
            dep_req.viewport.bottom = 0
            dep_req.viewport.width = width
            dep_req.viewport.height = height
            dep_req.draw_mode = mjrf.DrawMode.DRAW_MODE_DEPTH
            dep_req.post_processing = False
            dep_req.shadows = False
            dep_req.reflections = False
            dep_req.skybox = False
            dep_req.haze = False
            self._ctx.wait_for_frame(self._ctx.render([dep_req], [self._dep_read]))
            assert self._dep_buf is not None
            raw = self._dep_buf
            near, far = _FILAMENT_NEAR_M, _FILAMENT_FAR_M
            # Filament DRAW_MODE_DEPTH encodes reverse-Z NDC: d = near*(far - z) / (z*(far - near)).
            valid = np.isfinite(raw) & (raw > 1e-7)
            depth_m = np.where(valid, (far * near) / (near + raw * (far - near)), 0.0).astype(
                np.float32
            )

        return rgb, depth_m


class _ClassicSession:
    """Fallback MuJoCo classic OpenGL renderer supporting full 6-DoF cameras."""

    def __init__(self, mujoco: Any, model: Any, max_w: int, max_h: int) -> None:
        self._mujoco = mujoco
        self._model = model
        model.vis.global_.offwidth = max(int(model.vis.global_.offwidth), int(max_w))
        model.vis.global_.offheight = max(int(model.vis.global_.offheight), int(max_h))
        self._rgb_renderer: Any = None
        self._dep_renderer: Any = None
        self._size: tuple[int, int] = (0, 0)

    def sync_scene(self, data: Any) -> None:
        del data

    def _ensure_renderers(self, width: int, height: int, want_depth: bool) -> None:
        if self._size != (width, height):
            self.close()
            self._rgb_renderer = self._mujoco.Renderer(self._model, height=height, width=width)
            self._size = (width, height)
        if want_depth and self._dep_renderer is None:
            self._dep_renderer = self._mujoco.Renderer(self._model, height=height, width=width)
            self._dep_renderer.enable_depth_rendering()

    def _apply_camera(
        self,
        renderer: Any,
        data: Any,
        pos: np.ndarray,
        fwd: np.ndarray,
        up: np.ndarray,
        width: int,
        height: int,
        hfov_deg: float,
    ) -> float:
        renderer.update_scene(data)
        half_tan_w = math.tan(0.5 * math.radians(hfov_deg))
        aspect_h = float(height) / float(width)
        far_limit = 0.0
        for idx in range(2):
            cam = renderer._scene.camera[idx]
            near = float(cam.frustum_near)
            far = float(cam.frustum_far)
            half_w = near * half_tan_w
            half_h = half_w * aspect_h
            cam.pos[:] = pos
            cam.forward[:] = fwd
            cam.up[:] = up
            cam.frustum_bottom = -half_h
            cam.frustum_top = half_h
            cam.frustum_center = 0.0
            cam.frustum_width = half_w
            cam.orthographic = False
            far_limit = far
        return far_limit

    def render_pinhole(
        self,
        data: Any,
        pos: np.ndarray,
        fwd: np.ndarray,
        up: np.ndarray,
        width: int,
        height: int,
        hfov_deg: float,
        want_depth: bool,
    ) -> tuple[np.ndarray, np.ndarray | None]:
        self._ensure_renderers(width, height, want_depth)
        self._apply_camera(self._rgb_renderer, data, pos, fwd, up, width, height, hfov_deg)
        rgb = np.ascontiguousarray(self._rgb_renderer.render(), dtype=np.uint8)

        depth_m: np.ndarray | None = None
        if want_depth:
            far = self._apply_camera(
                self._dep_renderer, data, pos, fwd, up, width, height, hfov_deg
            )
            raw = self._dep_renderer.render()
            limit = 0.98 * far if far > 0.0 else _FILAMENT_FAR_M
            valid = np.isfinite(raw) & (raw > 0.0) & (raw < limit)
            depth_m = np.where(valid, raw, 0.0).astype(np.float32)

        return rgb, depth_m

    def close(self) -> None:
        if self._rgb_renderer is not None:
            self._rgb_renderer.close()
            self._rgb_renderer = None
        if self._dep_renderer is not None:
            self._dep_renderer.close()
            self._dep_renderer = None
        self._size = (0, 0)


def _render_frame(
    session: _FilamentSession | _ClassicSession,
    data: Any,
    pose_6dof: Sequence[float],
    camera: CameraModelSpec,
    want_depth: bool,
) -> tuple[np.ndarray, np.ndarray | None]:
    pos, fwd, left, up = pose_to_camera_axes(pose_6dof)

    if camera.model == "pinhole":
        return session.render_pinhole(
            data, pos, fwd, up, camera.width, camera.height, camera.hfov_deg, want_depth
        )

    if camera.model == "fisheye":
        render_hfov = min(165.0, float(camera.hfov_deg))
        rgb_pin, dep_pin = session.render_pinhole(
            data, pos, fwd, up, camera.width, camera.height, render_hfov, want_depth
        )
        rgb = pinhole_to_fisheye(rgb_pin, render_hfov, k1=0.0)
        dep = (
            pinhole_to_fisheye(dep_pin, render_hfov, k1=0.0, is_depth=True)
            if dep_pin is not None
            else None
        )
        return rgb, dep

    if camera.model == "panorama":
        face_size = _panorama_face_size(camera)
        rot_wc = np.column_stack((fwd, left, up))
        rgb_faces: dict[str, np.ndarray] = {}
        dep_faces: dict[str, np.ndarray] = {}
        for name, (f_local, u_local) in CUBEMAP_FACE_AXES.items():
            f_world = rot_wc @ np.asarray(f_local, dtype=np.float64)
            u_world = rot_wc @ np.asarray(u_local, dtype=np.float64)
            f_rgb, f_dep = session.render_pinhole(
                data, pos, f_world, u_world, face_size, face_size, 90.0, want_depth
            )
            rgb_faces[name] = f_rgb
            if f_dep is not None:
                dep_faces[name] = f_dep
        rgb = cubemap_to_equirectangular(rgb_faces, camera.width, camera.height)
        dep = (
            cubemap_to_equirectangular(dep_faces, camera.width, camera.height, is_depth=True)
            if want_depth
            else None
        )
        return rgb, dep

    raise ValueError(f"unsupported camera model: {camera.model!r}")


def _bind_mocap_actors(
    mujoco: Any, model: Any, schedule: CrowdSchedule | None
) -> list[tuple[int, tuple[tuple[float, float, float, float], ...]]]:
    if schedule is None or not schedule.actors:
        return []
    bound: list[tuple[int, tuple[tuple[float, float, float, float], ...]]] = []
    for actor in schedule.actors:
        if not actor.poses_xyzyaw:
            continue
        bid = int(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, actor.mocap_body))
        if bid < 0:
            continue
        mocap_id = int(model.body_mocapid[bid])
        if mocap_id < 0:
            continue
        bound.append((mocap_id, actor.poses_xyzyaw))
    return bound


def _step_mocap(
    mujoco: Any,
    model: Any,
    data: Any,
    bound_actors: list[tuple[int, tuple[tuple[float, float, float, float], ...]]],
    step_idx: int,
) -> None:
    for mocap_id, poses in bound_actors:
        x, y, z, yaw = poses[min(step_idx, len(poses) - 1)]
        data.mocap_pos[mocap_id] = (x, y, z)
        half = 0.5 * yaw
        data.mocap_quat[mocap_id] = (math.cos(half), 0.0, 0.0, math.sin(half))
    mujoco.mj_forward(model, data)


def _execute_worker(job_path: Path) -> None:
    import mujoco

    payload = json.loads(job_path.read_text(encoding="utf-8"))
    mjcf_path = Path(payload["mjcf_path"])
    out_dir = Path(payload["out_dir"])
    summary_path = Path(payload["summary_path"])
    backend_req = str(payload["backend"])
    jobs = [RenderEpisodeJob.from_dict(j) for j in payload["jobs"]]
    schedule = (
        CrowdSchedule.from_dict(payload["mocap_schedule"])
        if payload.get("mocap_schedule") is not None
        else None
    )

    model = mujoco.MjModel.from_xml_path(str(mjcf_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    max_w = max(
        (
            _panorama_face_size(j.camera) if j.camera.model == "panorama" else j.camera.width
            for j in jobs
        ),
        default=480,
    )
    max_h = max(
        (
            _panorama_face_size(j.camera) if j.camera.model == "panorama" else j.camera.height
            for j in jobs
        ),
        default=270,
    )

    session: _FilamentSession | _ClassicSession
    actual_backend: str
    if backend_req in ("auto", "filament"):
        try:
            session = _FilamentSession(model, data)
            actual_backend = "filament"
        except Exception:
            if backend_req == "filament":
                raise
            session = _ClassicSession(mujoco, model, max_w, max_h)
            actual_backend = "classic"
    else:
        session = _ClassicSession(mujoco, model, max_w, max_h)
        actual_backend = "classic"

    bound_actors = _bind_mocap_actors(mujoco, model, schedule)
    episodes_out: dict[str, dict[str, Any]] = {}
    total_frames = 0

    t_render0 = time.perf_counter()
    for job in jobs:
        ep_dir = out_dir / job.episode_id
        ep_dir.mkdir(parents=True, exist_ok=True)
        degrader = IspDegrader(job.isp)
        rgb_paths: list[str] = []
        depth_paths: list[str] = []

        for t, (pose, wz) in enumerate(zip(job.camera_poses_6dof, job.wz_radps)):
            if bound_actors:
                _step_mocap(mujoco, model, data, bound_actors, t)
                session.sync_scene(data)

            rgb_raw, depth_m = _render_frame(session, data, pose, job.camera, job.render_depth)
            rgb_out = degrader.apply(rgb_raw, float(wz))

            rgb_path = ep_dir / f"rgb_{t:06d}.jpg"
            cv2.imwrite(
                str(rgb_path),
                cv2.cvtColor(rgb_out, cv2.COLOR_RGB2BGR),
                [int(cv2.IMWRITE_JPEG_QUALITY), 95],
            )
            rgb_paths.append(rgb_path.as_posix())

            if depth_m is not None:
                depth_path = ep_dir / f"depth_{t:06d}.png"
                cv2.imwrite(str(depth_path), _depth_to_uint16_mm(depth_m))
                depth_paths.append(depth_path.as_posix())

            total_frames += 1

        episodes_out[job.episode_id] = {
            "rgb_paths": rgb_paths,
            "depth_paths": depth_paths,
            "num_frames": len(rgb_paths),
        }

    render_elapsed_s = max(time.perf_counter() - t_render0, 1e-9)
    summary = {
        "backend": actual_backend,
        "mjcf_path": mjcf_path.resolve().as_posix(),
        "out_dir": out_dir.resolve().as_posix(),
        "depth_scale": DEPTH_SCALE_M,
        "total_frames": total_frames,
        "render_elapsed_s": render_elapsed_s,
        "fps": float(total_frames) / render_elapsed_s if total_frames > 0 else 0.0,
        "episodes": episodes_out,
    }
    write_json(summary_path, summary)

    if isinstance(session, _ClassicSession):
        session.close()
        return

    sys.stdout.flush()
    sys.stderr.flush()
    # Skip Python GC teardown of mjrf.Context to avoid MuJoCo 4.1.0 MaterialInstance assert.
    os._exit(0)


def render_world_batch(
    mjcf_path: Path,
    jobs: Sequence[RenderEpisodeJob],
    out_dir: Path,
    *,
    mocap_schedule: CrowdSchedule | None = None,
    backend: str = "auto",
    timeout_s: float = 300.0,
) -> dict[str, Any]:
    """Render a batch of VLN episodes for one MJCF world in an isolated subprocess."""
    if backend not in _VALID_BACKENDS:
        raise ValueError(f"invalid backend {backend!r}; expected one of {sorted(_VALID_BACKENDS)}")
    xml_resolved = Path(mjcf_path).expanduser().resolve()
    if not xml_resolved.is_file():
        raise FileNotFoundError(f"MJCF file not found: {xml_resolved}")
    out_resolved = Path(out_dir).expanduser().resolve()
    out_resolved.mkdir(parents=True, exist_ok=True)

    if not jobs:
        return {
            "backend": backend,
            "mjcf_path": xml_resolved.as_posix(),
            "out_dir": out_resolved.as_posix(),
            "depth_scale": DEPTH_SCALE_M,
            "total_frames": 0,
            "elapsed_s": 0.0,
            "render_elapsed_s": 0.0,
            "fps": 0.0,
            "wall_fps": 0.0,
            "episodes": {},
        }

    t_wall0 = time.perf_counter()
    with tempfile.TemporaryDirectory(prefix="vln_batch_filament_") as tmp_dir:
        tmp = Path(tmp_dir)
        job_path = tmp / "job.json"
        summary_path = tmp / "summary.json"
        payload = {
            "mjcf_path": str(xml_resolved),
            "out_dir": str(out_resolved),
            "summary_path": str(summary_path),
            "backend": backend,
            "jobs": [j.to_dict() for j in jobs],
            "mocap_schedule": None if mocap_schedule is None else mocap_schedule.to_dict(),
        }
        write_json(job_path, payload)

        cmd = [sys.executable, str(Path(__file__).resolve()), "--worker", str(job_path)]
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout or "").strip()
            raise RuntimeError(
                f"Batch render worker exited with code {proc.returncode} for {xml_resolved}: {err}"
            )
        if not summary_path.is_file():
            raise RuntimeError(f"Batch render worker did not write summary: {summary_path}")
        summary = json.loads(summary_path.read_text(encoding="utf-8"))

    elapsed_s = max(time.perf_counter() - t_wall0, 1e-9)
    total_frames = int(summary["total_frames"])
    summary["elapsed_s"] = elapsed_s
    summary["wall_fps"] = float(total_frames) / elapsed_s if total_frames > 0 else 0.0
    return summary


def _main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Isolated MuJoCo 4.1 Filament batch worker")
    parser.add_argument("--worker", type=Path, required=True)
    args = parser.parse_args(argv)
    _execute_worker(args.worker)
    return 0


if __name__ == "__main__":
    raise SystemExit(_main())
