#!/usr/bin/env python3
"""Render studio-lit MuJoCo 4.1 V2 showcase MP4 + 2x3 keyframe sheet for zero-prior arm+base WBC."""

from __future__ import annotations

import argparse
import contextlib
import io
import math
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

REPO_ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = REPO_ROOT / "src"
for _p in (str(REPO_ROOT), str(SRC_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from decision.semantic_navigation.interactive_perception import (
    OnlineInteractiveMap,
    SpatialAffordanceIndex,
)
from decision.semantic_navigation.visual_door_handle import detect_door_handle_rgbd
from decision.semantic_navigation.whole_body_arm_wbc import (
    WholeBodyDoorController,
    step_wbc_tick,
)
from sim.catalog import resolve_robot_default_policy
from sim.compat.engine.core.engine import VelocityCommand
from sim.compat.engine.core.robot import RobotConfig
from sim.compat.engine.mujoco.engine import MuJoCoEngine
from sim.evaluation.legged_arm_world import (
    build_legged_arm_office_xml,
    step_door_latch_physics,
)
from sim.evaluation.office_nav_full_eval import _rpy_from_quat
from sim.evaluation.office_world_v3 import (
    SHELL_ORIGIN,
    SHELL_RES,
    build_empty_shell_grid,
)

OUT_DIR = Path("C:/Users/99563/.gemini/antigravity/brain/76ce399c-8d7b-4b05-b760-ab3000aa965d")
OUT_MP4 = OUT_DIR / "wbc_piper_door_demo.mp4"
OUT_SHEET = OUT_DIR / "wbc_piper_door_keyframes.png"

MAIN_W, MAIN_H = 960, 544
PIP_W, PIP_H = 224, 140
FPS = 25

MANIP_PHASES = {
    "APPROACH_STANCE",
    "REACH_HANDLE",
    "GRASP_AND_DEPRESS",
    "PROBE_SWING",
    "WHOLE_BODY_SWING",
    "HOLD_CHECK",
    "HOLD_OPEN_TRAVERSE",
    "ABORT_RELEASE",
    "RELEASE_AND_STOW",
}

PHASE_LABEL = {
    "CRUISE_NAV": "接近",
    "APPROACH_STANCE": "对位",
    "REACH_HANDLE": "伸臂",
    "GRASP_AND_DEPRESS": "压把手",
    "PROBE_SWING": "试探门向",
    "WHOLE_BODY_SWING": "全身拉门",
    "HOLD_CHECK": "回弹检测",
    "HOLD_OPEN_TRAVERSE": "撑门穿行",
    "ABORT_RELEASE": "阻抗止损",
    "RELEASE_AND_STOW": "收臂退避",
    "TRAVERSE_DOOR": "穿门抵达",
    "DETOUR_NAV": "收臂绕行",
}

PHASE_COLOR = {
    "PROBE_SWING": (166, 134, 240, 255),
    "HOLD_CHECK": (108, 198, 218, 255),
    "HOLD_OPEN_TRAVERSE": (78, 206, 148, 255),
    "ABORT_RELEASE": (235, 92, 72, 255),
    "DETOUR_NAV": (236, 172, 62, 255),
    "GRASP_AND_DEPRESS": (82, 196, 148, 255),
    "WHOLE_BODY_SWING": (72, 176, 236, 255),
    "TRAVERSE_DOOR": (82, 196, 148, 255),
}


def _load_font(size: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    for cand in (
        "C:/Windows/Fonts/msyh.ttc",
        "C:/Windows/Fonts/msyhbd.ttc",
        "C:/Windows/Fonts/simhei.ttf",
        "C:/Windows/Fonts/simsun.ttc",
    ):
        if Path(cand).is_file():
            return ImageFont.truetype(cand, size=size)
    return ImageFont.load_default()


def _vis_opt() -> mujoco.MjvOption:
    ov = mujoco.MjvOption()
    ov.geomgroup[2] = 1
    ov.geomgroup[3] = 0
    ov.geomgroup[4] = 0
    ov.geomgroup[5] = 1
    return ov


def _badge_text(phase: str, swing_mode: str, reached: bool) -> str:
    if reached:
        return "抵达目标"
    if phase == "WHOLE_BODY_SWING":
        return "全身推门" if swing_mode == "push" else "全身拉门"
    return PHASE_LABEL.get(phase, phase)


def _compose_frame(
    main_rgb: np.ndarray,
    pip_rgb: np.ndarray,
    *,
    title: str,
    badge: str,
    phase: str,
    h_deg: float,
    d_deg: float,
    ee_f: float,
    fonts: tuple[Any, Any, Any],
) -> np.ndarray:
    font_title, font_badge, font_meta = fonts
    img = Image.fromarray(main_rgb).convert("RGBA")

    # Top-right live wrist camera inset with shadow-lifting gamma curve.
    px0 = MAIN_W - PIP_W - 18
    py0 = 18
    pip_f = np.clip(pip_rgb.astype(np.float32) / 255.0, 0.0, 1.0)
    pip_lifted = np.clip((pip_f ** 0.42) * 255.0 * 1.22, 0.0, 255.0).astype(np.uint8)
    pip_img = Image.fromarray(pip_lifted).convert("RGBA")
    overlay = Image.new("RGBA", img.size, (0, 0, 0, 0))
    draw = ImageDraw.Draw(overlay)
    draw.rounded_rectangle(
        (px0 - 4, py0 - 4, px0 + PIP_W + 4, py0 + PIP_H + 4),
        radius=8,
        fill=(18, 22, 28, 225),
        outline=(210, 218, 228, 120),
        width=1,
    )
    img.paste(pip_img, (px0, py0))
    draw.rounded_rectangle((px0 + 6, py0 + 6, px0 + 76, py0 + 28), radius=4, fill=(14, 18, 24, 200))
    draw.text((px0 + 13, py0 + 8), "腕部视角", font=font_meta, fill=(238, 242, 246, 255))

    # Top-left compact dark translucent telemetry card + wrist force gauge.
    accent = PHASE_COLOR.get(phase, (130, 178, 224, 255))
    draw.rounded_rectangle((18, 18, 378, 108), radius=10, fill=(16, 20, 27, 206), outline=(255, 255, 255, 40), width=1)
    draw.text((32, 28), title, font=font_title, fill=(246, 248, 251, 255))
    bw = int(draw.textlength(badge, font=font_badge)) + 18
    bx0 = 362 - bw
    draw.rounded_rectangle((bx0, 28, 362, 54), radius=6, fill=(accent[0], accent[1], accent[2], 228))
    draw.text((bx0 + 9, 31), badge, font=font_badge, fill=(14, 18, 24, 255))

    meta = f"把手 {h_deg:4.1f}°   门角 {d_deg:4.1f}°   腕力 {ee_f:4.1f} N"
    draw.text((32, 62), meta, font=font_meta, fill=(214, 224, 235, 255))

    # Compact force bar against 21 N impedance reference tick.
    bar_x0, bar_x1, bar_y0, bar_y1 = 32, 362, 88, 96
    draw.rounded_rectangle((bar_x0, bar_y0, bar_x1, bar_y1), radius=4, fill=(52, 62, 74, 220))
    fill_frac = min(1.0, max(0.0, ee_f / 42.0))
    bar_col = (235, 92, 72, 255) if ee_f >= 21.0 else (82, 196, 148, 255)
    if fill_frac > 0.01:
        draw.rounded_rectangle((bar_x0, bar_y0, int(bar_x0 + fill_frac * (bar_x1 - bar_x0)), bar_y1), radius=4, fill=bar_col)
    tick_x = int(bar_x0 + (21.0 / 42.0) * (bar_x1 - bar_x0))
    draw.line((tick_x, bar_y0 - 2, tick_x, bar_y1 + 2), fill=(248, 250, 252, 220), width=2)

    out = Image.alpha_composite(img, overlay).convert("RGB")
    return np.asarray(out, dtype=np.uint8)


def _save_contact_sheet(panels: list[tuple[str, np.ndarray]], out_path: Path, font: Any) -> None:
    cols, rows = 3, 2
    pw, ph = 640, 360
    pad = 12
    sheet = Image.new("RGB", (cols * pw + (cols + 1) * pad, rows * ph + (rows + 1) * pad), (16, 20, 26))
    draw = ImageDraw.Draw(sheet)
    for idx, (cap, frame) in enumerate(panels[:6]):
        r, c = divmod(idx, cols)
        x0 = pad + c * (pw + pad)
        y0 = pad + r * (ph + pad)
        tile = Image.fromarray(frame).resize((pw, ph), Image.Resampling.LANCZOS)
        sheet.paste(tile, (x0, y0))
        cw = int(draw.textlength(cap, font=font)) + 18
        draw.rounded_rectangle((x0 + 10, y0 + ph - 34, x0 + 10 + cw, y0 + ph - 10), radius=5, fill=(16, 20, 26))
        draw.text((x0 + 19, y0 + ph - 31), cap, font=font, fill=(242, 246, 250))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path)


def _run_and_record(
    writer: Any,
    *,
    ep_idx: int,
    title: str,
    swing_mode: str,
    hinge_side: str,
    deadbolted: bool,
    door_stiffness: float,
    use_rgbd: bool,
    cmd_swing_mode: str,
    spawn_dx: float,
    spawn_yaw_err_deg: float,
    max_s: float,
    fonts: tuple[Any, Any, Any],
    keyframes: dict[str, tuple[str, np.ndarray]],
) -> dict[str, Any]:
    os.environ["LINGTU_MUJOCO_HEADLESS_PHYSICS_ONLY"] = "0"
    policy_path = str(resolve_robot_default_policy(REPO_ROOT, "thunderv4@1.0.3")["artifact"])
    goal_xy = (25.50, 17.20)
    with tempfile.TemporaryDirectory(prefix=f"wbc_v2_vid_{ep_idx}_") as td:
        xml_path, info = build_legged_arm_office_xml(
            Path(td) / f"ep_{ep_idx}.xml",
            portal_key="horizon_n",
            swing_mode=swing_mode,
            hinge_side=hinge_side,
            deadbolted=deadbolted,
            door_stiffness=door_stiffness,
            cutaway_visual=(False if use_rgbd else True),
        )
        cfg = RobotConfig.default_thunder_v4()
        cfg.policy_onnx = policy_path
        cfg.init_position = [float(info["handle_xy"][0]) + spawn_dx, float(info["handle_xy"][1]) - 1.55, 0.56]
        yaw0 = math.pi * 0.5 + math.radians(spawn_yaw_err_deg)
        cfg.init_orientation_wxyz = [math.cos(yaw0 * 0.5), 0.0, 0.0, math.sin(yaw0 * 0.5)]
        with contextlib.redirect_stdout(io.StringIO()):
            eng = MuJoCoEngine(robot_config=cfg, headless=True, initial_keyframe=None)
            eng.load(str(xml_path))
            eng.reset()

        model, data = eng._model, eng._data
        shell = build_empty_shell_grid(portal_keys=("horizon_n",))
        omap = OnlineInteractiveMap(shell, origin=SHELL_ORIGIN, res=SHELL_RES, inflate_m=0.50)
        aff = SpatialAffordanceIndex()
        det_err_m: float | None = None
        if use_rgbd:
            for _ in range(15):
                eng.step(VelocityCommand(linear_x=0.0, linear_y=0.0, angular_z=0.0))
            mujoco.mj_forward(model, data)
            perceived = detect_door_handle_rgbd(
                model, data, camera_name="front_camera", doorway_hint_xy=(25.50, 13.50)
            )
            assert perceived is not None, "RGB-D handle detector returned None"
            gt_h = (float(info["handle_xy"][0]), float(info["handle_xy"][1]), float(info["handle_z"]))
            det_err_m = math.sqrt(sum((a - b) ** 2 for a, b in zip(perceived.handle_xyz, gt_h)))
            wbc = WholeBodyDoorController(
                model, omap, aff, perceived_door=perceived, swing_mode=cmd_swing_mode, goal_xy=goal_xy
            )
        else:
            wbc = WholeBodyDoorController(
                model, omap, aff, door_meta=info, swing_mode=cmd_swing_mode, goal_xy=goal_xy
            )

        ren_main = mujoco.Renderer(model, width=MAIN_W, height=MAIN_H)
        ren_pip = mujoco.Renderer(model, width=PIP_W, height=PIP_H)
        try:
            opt_v = _vis_opt()
            door_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_hinge")
            handle_jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "door_handle_joint")
            latch_state: dict[str, object] = {"unlatched": False}

            def _latch(m: mujoco.MjModel, d: mujoco.MjData) -> None:
                step_door_latch_physics(
                    m, d, deadbolted=deadbolted, latch_state=latch_state, door_jid=door_jid, handle_jid=handle_jid
                )

            hx, hy = float(info["handle_xy"][0]), float(info["handle_xy"][1])
            manip_az = 132.0 if hinge_side == "east" else 48.0
            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            look_s = np.array([hx, hy - 0.8, 0.60], dtype=np.float64)
            cam_az, cam_el, cam_dist = manip_az, -24.0, 2.60

            dt = float(eng._control_dt)
            st = eng.get_robot_state()
            max_h = 0.0
            max_d = 0.0
            reached = False
            fallen = False
            detour_frames = 0
            last_frame: np.ndarray | None = None

            def _render_pair(rx: float, ry: float, phase: str, h_deg: float, d_deg: float, ee_f: float, done: bool) -> np.ndarray:
                nonlocal look_s, cam_az, cam_el, cam_dist
                if phase in MANIP_PHASES:
                    tgt_lk = np.array([0.45 * rx + 0.55 * hx, 0.45 * ry + 0.55 * hy, 0.62], dtype=np.float64)
                    tgt_az, tgt_el, tgt_dist = manip_az, -24.0, 2.65
                else:
                    tgt_lk = np.array([rx, ry, 0.55], dtype=np.float64)
                    if use_rgbd:
                        # Keep camera under the full ceiling slab during the zero-GT RGB-D clip.
                        tgt_az, tgt_el, tgt_dist = 52.0, -22.0, 2.95
                    else:
                        tgt_az, tgt_el, tgt_dist = (128.0 if hinge_side == "east" else 52.0), -38.0, 5.40
                look_s = 0.85 * look_s + 0.15 * tgt_lk
                cam_az = 0.88 * cam_az + 0.12 * tgt_az
                cam_el = 0.88 * cam_el + 0.12 * tgt_el
                cam_dist = 0.88 * cam_dist + 0.12 * tgt_dist
                cam.lookat[:] = look_s
                cam.azimuth = cam_az
                cam.elevation = cam_el
                cam.distance = cam_dist
                ren_main.update_scene(data, camera=cam, scene_option=opt_v)
                main_rgb = ren_main.render()
                ren_pip.update_scene(data, camera="wrist_camera", scene_option=opt_v)
                pip_rgb = ren_pip.render()
                return _compose_frame(
                    main_rgb,
                    pip_rgb,
                    title=title,
                    badge=_badge_text(phase, wbc.swing_mode, done),
                    phase=phase,
                    h_deg=h_deg,
                    d_deg=d_deg,
                    ee_f=ee_f,
                    fonts=fonts,
                )

            for t in range(int(max_s / dt)):
                rx, ry, rz = float(st.position[0]), float(st.position[1]), float(st.position[2])
                _, _, yaw = _rpy_from_quat(*[float(v) for v in st.orientation])
                if rz < 0.25:
                    fallen = True
                    break
                cmd = wbc.update_50hz(data, rx=rx, ry=ry, rz=rz, yaw=yaw, now_ts=t * dt)
                st = step_wbc_tick(eng, wbc, cmd, latch_cb=_latch)
                h_deg = math.degrees(float(data.qpos[int(model.jnt_qposadr[handle_jid])]))
                d_deg = abs(math.degrees(float(data.qpos[int(model.jnt_qposadr[door_jid])])))
                ee_f = wbc.arm.ee_force_norm(data)
                max_h = max(max_h, h_deg)
                max_d = max(max_d, d_deg)
                done = math.hypot(goal_xy[0] - float(st.position[0]), goal_xy[1] - float(st.position[1])) <= 0.70

                step_stride = 6 if wbc.phase == "DETOUR_NAV" else 2
                if t % step_stride == 0 or done:
                    frame = _render_pair(float(st.position[0]), float(st.position[1]), wbc.phase, h_deg, d_deg, ee_f, done)
                    writer.append_data(frame)
                    last_frame = frame
                    if wbc.phase == "DETOUR_NAV":
                        detour_frames += 1

                    if ep_idx == 1:
                        if "ep1_depress" not in keyframes and wbc.phase == "GRASP_AND_DEPRESS" and h_deg >= 18.0:
                            keyframes["ep1_depress"] = ("零先验 · 视觉对位压把手", frame.copy())
                        if "ep1_pull" not in keyframes and wbc.phase == "WHOLE_BODY_SWING" and d_deg >= 35.0:
                            keyframes["ep1_pull"] = ("零先验 · 无铰链弧线拉门", frame.copy())
                    elif ep_idx == 2:
                        if "ep2_east" not in keyframes and wbc.phase == "WHOLE_BODY_SWING" and d_deg >= 35.0:
                            keyframes["ep2_east"] = ("右铰链 · 对称拉门", frame.copy())
                    elif ep_idx == 3:
                        if "ep3_spring" not in keyframes and wbc.phase == "HOLD_OPEN_TRAVERSE":
                            keyframes["ep3_spring"] = ("自闭回弹 · 撑门穿行", frame.copy())
                    elif ep_idx == 4:
                        if "ep4_abort" not in keyframes and wbc.phase == "ABORT_RELEASE":
                            keyframes["ep4_abort"] = ("双探锁死 · 阻抗止损", frame.copy())
                        if "ep4_detour" not in keyframes and wbc.phase == "DETOUR_NAV" and detour_frames >= 22:
                            keyframes["ep4_detour"] = ("锁死 · 绕行走廊", frame.copy())

                if done:
                    reached = True
                    break

            if last_frame is not None:
                for _ in range(12):
                    writer.append_data(last_frame)

            return {
                "title": title,
                "reached": reached,
                "fallen": fallen,
                "max_handle_deg": round(max_h, 1),
                "max_door_deg": round(max_d, 1),
                "discovered": wbc.tel.discovered_swing_mode,
                "spring": wbc.tel.spring_detected,
                "aborted": wbc.tel.aborted,
                "abort_latency_s": wbc.tel.abort_latency_s,
                "det_err_m": None if det_err_m is None else round(det_err_m, 4),
            }
        finally:
            ren_pip.close()
            ren_main.close()
            with contextlib.redirect_stdout(io.StringIO()):
                eng.close()


class _FFmpegWriter:
    """Minimal raw-RGB24 pipe to local ffmpeg when imageio_ffmpeg is absent."""

    def __init__(self, out_path: Path, width: int, height: int, fps: int) -> None:
        exe = shutil.which("ffmpeg")
        if not exe:
            raise RuntimeError("Neither imageio_ffmpeg nor ffmpeg on PATH is available")
        self._proc = subprocess.Popen(
            [
                exe, "-y", "-loglevel", "error",
                "-f", "rawvideo", "-pix_fmt", "rgb24",
                "-s", f"{width}x{height}", "-r", str(fps), "-i", "-",
                "-c:v", "libx264", "-pix_fmt", "yuv420p",
                "-crf", "18", "-preset", "veryfast", "-threads", "2", "-movflags", "+faststart",
                str(out_path),
            ],
            stdin=subprocess.PIPE,
        )

    def append_data(self, frame: np.ndarray) -> None:
        assert self._proc.stdin is not None
        self._proc.stdin.write(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())

    def __enter__(self) -> _FFmpegWriter:
        return self

    def __exit__(self, *args: object) -> None:
        if self._proc.stdin is not None:
            self._proc.stdin.close()
        rc = self._proc.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg exited with code {rc}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Render AgileX PiPER door showcase")
    parser.add_argument("--episode", type=int, default=0, help="Render single episode 1..4")
    parser.add_argument("--work-dir", type=Path, default=None, help="Temp dir for isolated clips")
    args = parser.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    fonts = (_load_font(20), _load_font(15), _load_font(14))
    cap_font = _load_font(16)
    episodes = (
        (1, "松灵PiPER · 视觉拉门", "pull", "west", False, 0.0, True, "unknown", 0.22, -10.0, 38.0),
        (2, "松灵PiPER · 右铰链拉门", "pull", "east", False, 0.0, False, "unknown", 0.0, 0.0, 36.0),
        (3, "松灵PiPER · 回弹撑门", "push", "west", False, 2.5, False, "push", 0.0, 0.0, 34.0),
        (4, "松灵PiPER · 锁死绕行", "pull", "west", True, 0.0, False, "unknown", 0.0, 0.0, 72.0),
    )

    if args.episode:
        assert args.work_dir is not None, "--work-dir required with --episode"
        args.work_dir.mkdir(parents=True, exist_ok=True)
        ep = next(e for e in episodes if e[0] == args.episode)
        (
            ep_idx, title, swing_mode, hinge_side, deadbolted,
            door_stiffness, use_rgbd, cmd_swing_mode, spawn_dx, spawn_yaw_err_deg, max_s,
        ) = ep
        ep_mp4 = args.work_dir / f"ep_{ep_idx}.mp4"
        keyframes: dict[str, tuple[str, np.ndarray]] = {}
        try:
            writer_ctx = imageio.get_writer(
                str(ep_mp4), fps=FPS, codec="libx264", quality=8, macro_block_size=16
            )
        except ValueError:
            writer_ctx = _FFmpegWriter(ep_mp4, MAIN_W, MAIN_H, FPS)
        with writer_ctx as writer:
            res = _run_and_record(
                writer,
                ep_idx=ep_idx,
                title=title,
                swing_mode=swing_mode,
                hinge_side=hinge_side,
                deadbolted=deadbolted,
                door_stiffness=door_stiffness,
                use_rgbd=use_rgbd,
                cmd_swing_mode=cmd_swing_mode,
                spawn_dx=spawn_dx,
                spawn_yaw_err_deg=spawn_yaw_err_deg,
                max_s=max_s,
                fonts=fonts,
                keyframes=keyframes,
            )
        for key, (cap, frame) in keyframes.items():
            Image.fromarray(frame).save(args.work_dir / f"kf_{key}.png")
            (args.work_dir / f"kf_{key}.txt").write_text(cap, encoding="utf-8")
        print(res, flush=True)
        return

    with tempfile.TemporaryDirectory(prefix="wbc_piper_ep_") as td:
        work_dir = Path(td)
        for ep in episodes:
            subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), "--episode", str(ep[0]), "--work-dir", str(work_dir)],
                check=True,
            )
        concat_txt = work_dir / "concat.txt"
        concat_txt.write_text(
            "".join(f"file 'ep_{ep[0]}.mp4'\n" for ep in episodes), encoding="utf-8"
        )
        ffmpeg_exe = shutil.which("ffmpeg")
        if not ffmpeg_exe:
            raise RuntimeError("ffmpeg not found on PATH for lossless concat")
        subprocess.run(
            [
                ffmpeg_exe, "-y", "-loglevel", "error",
                "-f", "concat", "-safe", "0", "-i", str(concat_txt),
                "-c", "copy", "-movflags", "+faststart", str(OUT_MP4),
            ],
            check=True,
        )
        order = ("ep1_depress", "ep1_pull", "ep2_east", "ep3_spring", "ep4_abort", "ep4_detour")
        panels: list[tuple[str, np.ndarray]] = []
        for k in order:
            png_p = work_dir / f"kf_{k}.png"
            txt_p = work_dir / f"kf_{k}.txt"
            if png_p.is_file() and txt_p.is_file():
                panels.append((txt_p.read_text(encoding="utf-8"), np.asarray(Image.open(png_p).convert("RGB"))))
        if len(panels) < 6:
            raise RuntimeError(f"Only captured {len(panels)}/6 keyframes")
        _save_contact_sheet(panels, OUT_SHEET, cap_font)
    print(f"SAVED MP4={OUT_MP4} ({OUT_MP4.stat().st_size} bytes)")
    print(f"SAVED SHEET={OUT_SHEET} ({OUT_SHEET.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
