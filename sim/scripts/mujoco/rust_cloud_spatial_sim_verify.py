#!/usr/bin/env python3
"""Closed-loop MuJoCo 4.1 simulation verification for pure-Rust lingtu_gateway + lingtu_cloud_ai.

Wires:
  - Real ThunderV4 RL quadruped physics + Mid-360 raycast LiDAR (`native_dds_sensors.py`)
  - Real offscreen MuJoCo 4.1 RGB-D camera published over Zenoh (`lingtu_mujoco_sensor_publisher --stream camera`)
  - Native Rust `navd` (live-LiDAR 3D obstacle avoidance + navigation)
  - Native Rust `lingtu_gateway` (Release binary, zero Python semantic sidecar)
  - Deterministic vision-only local OpenAI-compatible mock cloud server (decodes actual
    base64 PNG frames from `lingtu_gateway`; zero ground-truth coordinate leakage)

Verifies end-to-end:
  1. Zenoh RGB + Depth + CameraInfo + LiDAR cloud ingestion into pure-Rust `lingtu_gateway`
  2. Multi-turn Web conversation API (`/api/v1/agent/conversations/*`)
  3. Vision pixel detection -> pure-Rust 3D DDA LiDAR/RGB-D projection -> `approach_target`
  4. Real ThunderV4 quadruped locomotion via `navd` -> `wait_for_navigation` arrival (`REACHED`)
  5. Zero-API-cost automatic `patrol_keyframe` recording + persistent 3D spatial memory + PNG snapshot
  6. Dynamic relocation: side-by-side 2-image `verify_target_closeup` -> deterministic auto-retirement
"""

from __future__ import annotations

import argparse
import base64
import http.server
import json
import math
import os
import secrets
import shutil
import socket
import socketserver
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

import cv2
import mujoco
import numpy as np

from sim.catalog import resolve_robot_default_policy
from sim.scripts.mujoco.native_sensor_records import (
    encode_camera_depth,
    encode_camera_intrinsics,
    encode_camera_rgb,
)

WORLD_DIR = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2"
BASE_XML = WORLD_DIR / "physics" / "office_floor_3000m2.xml"
SENSOR_RUNNER = ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py"

# Thunder V4 camera mount from config/robots/doso/thunder_v4/robot.yaml
# roll=-1.919862 rad (-110 deg) = -90 deg optical + (-20 deg pitch downward)
THUNDER_CAM_OFFSET = (0.4233588, -0.0004962, 0.1137071)
THUNDER_CAM_PITCH_DEG = -20.0

START_XYZ = (8.0, 15.5, 0.48)
START_YAW_DEG = 0.0
# Physical cobalt-blue cabinet placed 3.6 m ahead of robot in open 4 m wide south_boulevard.
TARGET_CENTER_XYZ = (11.60, 15.50, 0.48)
TARGET_HALF_SIZE = (0.30, 0.45, 0.48)
TARGET_FRONT_XY = (TARGET_CENTER_XYZ[0] - TARGET_HALF_SIZE[0], TARGET_CENTER_XYZ[1])


def _find_binary(name: str) -> Path:
    ext = ".exe" if os.name == "nt" else ""
    candidates = [
        ROOT / "build" / "cargo-target" / "release" / f"{name}{ext}",
        ROOT / "build" / "windows-native-dds-adapter" / "Release" / f"{name}{ext}",
        ROOT / "build" / "mujoco_native_dds" / "Release" / f"{name}{ext}",
        ROOT / "build" / "cargo-target" / "debug" / f"{name}{ext}",
    ]
    for p in candidates:
        if p.is_file():
            return p
    raise FileNotFoundError(f"Required binary '{name}{ext}' not found in {candidates}")


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _http_req(
    method: str,
    url: str,
    payload: dict[str, Any] | None = None,
    timeout_s: float = 10.0,
) -> tuple[int, bytes, dict[str, str]]:
    data = json.dumps(payload).encode("utf-8") if payload is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            return resp.status, resp.read(), dict(resp.headers.items())
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read(), dict(exc.headers.items())


def _http_json(
    method: str,
    url: str,
    payload: dict[str, Any] | None = None,
    timeout_s: float = 10.0,
) -> tuple[int, dict[str, Any]]:
    st, raw, _ = _http_req(method, url, payload, timeout_s=timeout_s)
    return st, (json.loads(raw.decode("utf-8")) if raw.strip() else {})


def _build_scene_xml(out_xml: Path, *, include_target: bool) -> Path:
    xml = BASE_XML.read_text(encoding="utf-8")
    pkg_abs = BASE_XML.parent.parent.resolve().as_posix()
    assets_abs = (BASE_XML.parent.parent / "assets").resolve().as_posix()
    xml = xml.replace('meshdir="../assets"', f'meshdir="{assets_abs}"')
    xml = xml.replace('texturedir=".."', f'texturedir="{pkg_abs}"')
    xml = xml.replace('texturedir="../textures"', f'texturedir="{pkg_abs}/textures"')
    if include_target:
        cx, cy, cz = TARGET_CENTER_XYZ
        hx, hy, hz = TARGET_HALF_SIZE
        cabinet = (
            f'    <geom name="sim_target_cabinet" type="box" pos="{cx:.3f} {cy:.3f} {cz:.3f}" '
            f'size="{hx:.3f} {hy:.3f} {hz:.3f}" rgba="0.04 0.25 0.94 1.0" '
            'contype="1" conaffinity="1" condim="3"/>\n'
            "  </worldbody>"
        )
        xml = xml.replace("  </worldbody>", cabinet, 1)
    out_xml.write_text(xml, encoding="utf-8")
    return out_xml


def _latest_pose(motion_log: Path, fallback: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    if not motion_log.is_file():
        return fallback
    try:
        lines = motion_log.read_text(encoding="utf-8", errors="replace").splitlines()
        for raw in reversed(lines):
            if not raw.strip():
                continue
            row = json.loads(raw)
            yaw = float(row.get("yaw", row.get("yaw_rad", fallback[3])))
            return (float(row["x"]), float(row["y"]), float(row["z"]), yaw)
    except Exception:
        pass
    return fallback


def _motion_metrics(motion_log: Path) -> dict[str, Any]:
    if not motion_log.is_file():
        return {"samples": 0, "acceptance_contacts": 999, "total_path_xy_m": 0.0}
    rows = [json.loads(ln) for ln in motion_log.read_text(encoding="utf-8").splitlines() if ln.strip()]
    if not rows:
        return {"samples": 0, "acceptance_contacts": 999, "total_path_xy_m": 0.0}
    dist = 0.0
    contacts = 0
    contact_geoms: list[str] = []
    prev_xy: tuple[float, float] | None = None
    for r in rows:
        x, y = float(r["x"]), float(r["y"])
        if prev_xy is not None:
            dist += math.hypot(x - prev_xy[0], y - prev_xy[1])
        prev_xy = (x, y)
        for c in r.get("acceptance_contacts") or []:
            contacts += 1
            g = str(c.get("geom") or c) if isinstance(c, dict) else str(c)
            if g not in contact_geoms:
                contact_geoms.append(g)
    last = rows[-1]
    return {
        "samples": len(rows),
        "sim_duration_s": round(float(last.get("sim_time_s") or 0.0), 2),
        "total_path_xy_m": round(dist, 3),
        "end_pose": [
            round(float(last["x"]), 3),
            round(float(last["y"]), 3),
            round(float(last["z"]), 3),
            round(float(last.get("yaw", last.get("yaw_rad", 0.0))), 3),
        ],
        "acceptance_contacts": contacts,
        "contact_geoms": contact_geoms[:10],
    }


def _detect_cobalt_cabinet_in_image(img_bytes: bytes) -> dict[str, Any]:
    """Pure pixel vision detector for the cobalt-blue cabinet (zero ground-truth leakage)."""
    arr = np.frombuffer(img_bytes, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None or bgr.size == 0:
        return {"ok": False, "pixel_count": 0, "u": None, "v": None}
    h, w = bgr.shape[:2]
    b = bgr[:, :, 0].astype(np.int16)
    g = bgr[:, :, 1].astype(np.int16)
    r = bgr[:, :, 2].astype(np.int16)
    mask = (b > 75) & (r < 55) & ((b - r) > 55) & ((b - g) > 35)
    # Ignore specular floor reflections in the bottom quarter of the pitched frame.
    mask[int(h * 0.72) :, :] = False
    ys, xs = np.nonzero(mask)
    cnt = int(ys.size)
    if cnt < 120:
        return {"ok": True, "present": False, "pixel_count": cnt, "u": None, "v": None, "shape": [w, h]}
    u = float(np.median(xs) / max(1, w - 1))
    v = float(np.median(ys) / max(1, h - 1))
    return {
        "ok": True,
        "present": True,
        "pixel_count": cnt,
        "u": round(u, 4),
        "v": round(v, 4),
        "shape": [w, h],
    }


def _decode_data_url_images(messages: list[dict[str, Any]]) -> list[tuple[str, bytes]]:
    out: list[tuple[str, bytes]] = []
    for m in messages:
        content = m.get("content")
        if not isinstance(content, list):
            continue
        for part in content:
            if isinstance(part, dict) and part.get("type") == "image_url":
                url = str((part.get("image_url") or {}).get("url") or "")
                if url.startswith("data:") and ";base64," in url:
                    mime, b64 = url[5:].split(";base64,", 1)
                    out.append((mime, base64.b64decode(b64)))
    return out


class VisionMockGeminiState:
    def __init__(self, proof_dir: Path) -> None:
        self.lock = threading.Lock()
        self.proof_dir = proof_dir
        self.proof_dir.mkdir(parents=True, exist_ok=True)
        self.vision_calls: list[dict[str, Any]] = []
        self.planner_calls: int = 0
        self.saved_site_id: str | None = None
        self.last_task_id: str | None = None
        self.detected_uv: tuple[float, float] | None = None
        self.phase: int = 1  # 1 = locate & approach, 2 = relocated closeup verify

    def handle_chat(self, req: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            messages = req.get("messages") or []
            tools = req.get("tools") or []

            # 1) Vision call (`inspect_camera` or `verify_target_closeup`): no `tools` array.
            if not tools:
                imgs = _decode_data_url_images(messages)
                dets = [_detect_cobalt_cabinet_in_image(raw) for _, raw in imgs]
                mimes = [mime for mime, _ in imgs]
                call_idx = len(self.vision_calls) + 1
                for i, (_, raw) in enumerate(imgs, start=1):
                    ext = "png" if raw.startswith(b"\x89PNG\r\n\x1a\n") else "jpg"
                    (self.proof_dir / f"vision_call_{call_idx}_img_{i}.{ext}").write_bytes(raw)
                record = {
                    "call_idx": call_idx,
                    "phase": self.phase,
                    "image_count": len(imgs),
                    "mimes": mimes,
                    "detections": dets,
                }
                self.vision_calls.append(record)

                prompt_text = ""
                for m in messages:
                    c = m.get("content")
                    if isinstance(c, list):
                        for p in c:
                            if isinstance(p, dict) and p.get("type") == "text":
                                prompt_text += str(p.get("text") or "")

                # Closeup verification expects strict JSON.
                if "empty_or_relocated" in prompt_text:
                    live_det = dets[-1] if dets else {"present": False, "u": None, "v": None, "pixel_count": 0}
                    present = bool(live_det.get("present"))
                    payload = {
                        "present": present,
                        "matches": present,
                        "empty_or_relocated": not present,
                        "u": live_det.get("u"),
                        "v": live_det.get("v"),
                        "summary": (
                            f"近景确认蓝色展示柜仍在原位（像素数 {live_det.get('pixel_count')}）"
                            if present
                            else f"对比参考图与当前实拍，原位已空无蓝色展示柜（实拍蓝像素 {live_det.get('pixel_count')}）"
                        ),
                    }
                    return {
                        "choices": [{"finish_reason": "stop", "message": {"role": "assistant", "content": json.dumps(payload, ensure_ascii=False)}}]
                    }

                # Normal inspect_camera call: store real pixel detection for next tool call.
                det0 = dets[0] if dets else {"present": False, "u": None, "v": None, "pixel_count": 0}
                if det0.get("present") and det0.get("u") is not None:
                    self.detected_uv = (float(det0["u"]), float(det0["v"]))
                    desc = (
                        f"画面前方发现钴蓝色展示柜，归一化像素中心 u={det0['u']}, v={det0['v']} "
                        f"（命中 {det0['pixel_count']} 像素）。"
                    )
                else:
                    self.detected_uv = None
                    desc = "画面前方未检测到蓝色展示柜。"
                return {"choices": [{"finish_reason": "stop", "message": {"role": "assistant", "content": desc}}]}

            # 2) ReAct tool-calling turns.
            self.planner_calls += 1
            tool_results = [m for m in messages if m.get("role") == "tool"]

            # Inspect previous tool outputs to drive the state machine strictly from live tool results.
            last_call_id = None
            last_tool_json: dict[str, Any] = {}
            if tool_results:
                last_m = tool_results[-1]
                last_call_id = last_m.get("tool_call_id")
                try:
                    last_tool_json = json.loads(str(last_m.get("content") or "{}"))
                except Exception:
                    last_tool_json = {}

            if self.phase == 1:
                if not tool_results:
                    return _tool_call_resp("tc_inspect", "inspect_camera", {"question": "找到大厅里的蓝色展示柜"})
                if last_call_id == "tc_inspect":
                    if self.detected_uv is None:
                        return _stop_resp("未能在相机画面中识别到蓝色展示柜。")
                    u, v = self.detected_uv
                    return _tool_call_resp(
                        "tc_approach",
                        "approach_target",
                        {
                            "u": u,
                            "v": v,
                            "label": "蓝色展示柜",
                            "description": "大厅中央钴蓝色展示柜",
                            "standoff_m": 0.85,
                        },
                    )
                if last_call_id == "tc_approach":
                    if last_tool_json.get("site_id"):
                        self.saved_site_id = str(last_tool_json["site_id"])
                    if last_tool_json.get("arrived"):
                        return _tool_call_resp(
                            "tc_verify1",
                            "verify_target_closeup",
                            {"target": "蓝色展示柜", "site_id": self.saved_site_id or ""},
                        )
                    tid = str((last_tool_json.get("nav") or {}).get("task_id") or "")
                    self.last_task_id = tid
                    return _tool_call_resp(
                        "tc_wait",
                        "wait_for_navigation",
                        {"task_id": tid, "timeout_s": 45.0},
                    )
                if last_call_id == "tc_wait":
                    return _tool_call_resp(
                        "tc_verify1",
                        "verify_target_closeup",
                        {"target": "蓝色展示柜", "site_id": self.saved_site_id or ""},
                    )
                return _stop_resp("已通过激光/深度投影贴近蓝色展示柜并完成近景复核与3D记忆保存。")

            # Phase 2: Dynamic relocation check using saved spatial site_id.
            if not tool_results:
                return _tool_call_resp(
                    "tc_verify2",
                    "verify_target_closeup",
                    {"target": "蓝色展示柜", "site_id": self.saved_site_id or ""},
                )
            return _stop_resp("对比参考照片与当前近景实拍，确认蓝色展示柜已搬离原位，旧记忆已自动退休。")


def _tool_call_resp(call_id: str, name: str, args: dict[str, Any]) -> dict[str, Any]:
    return {
        "choices": [
            {
                "finish_reason": "tool_calls",
                "message": {
                    "role": "assistant",
                    "content": "",
                    "tool_calls": [
                        {
                            "id": call_id,
                            "type": "function",
                            "function": {
                                "name": name,
                                "arguments": json.dumps(args, ensure_ascii=False),
                            },
                        }
                    ],
                },
            }
        ]
    }


def _stop_resp(text: str) -> dict[str, Any]:
    return {"choices": [{"finish_reason": "stop", "message": {"role": "assistant", "content": text}}]}


def _start_mock_gemini_server(state: VisionMockGeminiState) -> tuple[socketserver.TCPServer, int]:
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def do_GET(self) -> None:
            body = json.dumps({"ok": True}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self) -> None:
            length = int(self.headers.get("Content-Length") or "0")
            raw = self.rfile.read(length) if length > 0 else b"{}"
            req = json.loads(raw.decode("utf-8"))
            resp = state.handle_chat(req)
            body = json.dumps(resp, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), Handler)
    port = int(server.server_address[1])
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, port


class LiveMujocoCameraPublisher:
    """Renders real offscreen MuJoCo 4.1 RGB-D from the robot's live pose and publishes over Zenoh."""

    def __init__(
        self,
        xml_present: Path,
        publisher_bin: Path,
        domain_id: int,
        motion_log: Path,
        env: dict[str, str],
        log_path: Path,
    ) -> None:
        self._xml_present = xml_present
        self._motion_log = motion_log
        self._relocated = threading.Event()
        self._stop = threading.Event()
        self._frames_published = 0
        self._lock = threading.Lock()
        self._log_fh = log_path.open("w", encoding="utf-8")
        self._proc = subprocess.Popen(
            [
                str(publisher_bin),
                "--stdin-records",
                "--dds",
                "--stream",
                "camera",
                "--domain-id",
                str(domain_id),
            ],
            stdin=subprocess.PIPE,
            stdout=self._log_fh,
            stderr=subprocess.STDOUT,
            env=env,
            cwd=str(ROOT),
        )
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def set_relocated(self, relocated: bool) -> None:
        if relocated:
            self._relocated.set()
        else:
            self._relocated.clear()

    def frames_published(self) -> int:
        with self._lock:
            return self._frames_published

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5.0)
        try:
            if self._proc.stdin:
                self._proc.stdin.close()
        except Exception:
            pass
        try:
            self._proc.terminate()
            self._proc.wait(timeout=5.0)
        except Exception:
            self._proc.kill()
        try:
            self._log_fh.close()
        except Exception:
            pass

    def _run(self) -> None:
        w, h = 640, 480
        model = mujoco.MjModel.from_xml_path(str(self._xml_present))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, height=h, width=w)
        cab_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "sim_target_cabinet")
        cab_orig_pos = model.geom_pos[cab_gid].copy() if cab_gid >= 0 else None
        last_reloc = False

        fovy = float(getattr(model.vis.global_, "fovy", 45.0) or 45.0)
        fy = (0.5 * h) / math.tan(math.radians(fovy * 0.5))
        intr = SimpleNamespace(
            width=w,
            height=h,
            fx=fy,
            fy=fy,
            cx=0.5 * (w - 1),
            cy=0.5 * (h - 1),
            distortion=(0.0, 0.0, 0.0, 0.0, 0.0),
        )

        fallback_pose = (START_XYZ[0], START_XYZ[1], START_XYZ[2], math.radians(START_YAW_DEG))
        seq = 0
        assert self._proc.stdin is not None
        while not self._stop.is_set() and self._proc.poll() is None:
            pose = _latest_pose(self._motion_log, fallback_pose)
            bx, by, bz, yaw = pose
            ox, oy, oz = THUNDER_CAM_OFFSET
            cy, sy = math.cos(yaw), math.sin(yaw)
            cam_x = bx + cy * ox - sy * oy
            cam_y = by + sy * ox + cy * oy
            cam_z = bz + oz

            cam = mujoco.MjvCamera()
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            pitch_rad = math.radians(THUNDER_CAM_PITCH_DEG)
            look_dist = 2.0
            cam.lookat[:] = [
                cam_x + look_dist * math.cos(pitch_rad) * cy,
                cam_y + look_dist * math.cos(pitch_rad) * sy,
                cam_z + look_dist * math.sin(pitch_rad),
            ]
            cam.distance = look_dist
            cam.azimuth = math.degrees(yaw)
            cam.elevation = THUNDER_CAM_PITCH_DEG

            use_reloc = self._relocated.is_set()
            if cab_gid >= 0 and use_reloc != last_reloc:
                model.geom_pos[cab_gid] = (
                    np.array([100.0, 100.0, -5.0]) if use_reloc else cab_orig_pos
                )
                mujoco.mj_forward(model, data)
                last_reloc = use_reloc

            renderer.disable_depth_rendering()
            renderer.update_scene(data, camera=cam)
            rgb = np.ascontiguousarray(renderer.render(), dtype=np.uint8)

            renderer.enable_depth_rendering()
            renderer.update_scene(data, camera=cam)
            depth = np.asarray(renderer.render(), dtype=np.float32)
            renderer.disable_depth_rendering()
            depth = np.where(np.isfinite(depth) & (depth >= 0.0) & (depth <= 60.0), depth, 0.0)

            seq += 1
            now_s = time.time()
            try:
                self._proc.stdin.write(encode_camera_intrinsics(intr, timestamp_s=now_s, sequence=seq).wire)
                self._proc.stdin.write(encode_camera_rgb(rgb, intrinsics=intr, timestamp_s=now_s, sequence=seq).wire)
                self._proc.stdin.write(encode_camera_depth(depth, intrinsics=intr, timestamp_s=now_s, sequence=seq).wire)
                self._proc.stdin.flush()
            except BrokenPipeError:
                break
            with self._lock:
                self._frames_published = seq
            time.sleep(0.45)

        renderer.close()


def _wait_gateway_ready(base_url: str, timeout_s: float = 30.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            st, data = _http_json("GET", f"{base_url}/api/v1/health", timeout_s=2.0)
            if st == 200 and data:
                return
        except Exception:
            pass
        time.sleep(0.25)
    raise RuntimeError(f"lingtu_gateway not ready at {base_url}")


def _wait_nav_ready(nav_status: Path, procs: list[tuple[str, subprocess.Popen[Any], Any]], timeout_s: float = 90.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last: dict[str, Any] = {}
    while time.monotonic() < deadline:
        for name, proc, _ in procs:
            if proc.poll() is not None:
                raise RuntimeError(f"process '{name}' exited early with rc={proc.returncode}")
        if nav_status.is_file():
            try:
                last = json.loads(nav_status.read_text(encoding="utf-8"))
                if (last.get("input_gate") or {}).get("ready") is True:
                    return last
            except Exception:
                pass
        time.sleep(0.25)
    raise RuntimeError(f"navd input_gate not ready within {timeout_s}s: {last.get('input_gate')}")


def _wait_turn_done(base_url: str, cid: str, turn_id: str, timeout_s: float = 65.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last_snap: dict[str, Any] = {}
    while time.monotonic() < deadline:
        st, snap = _http_json("GET", f"{base_url}/api/v1/agent/conversations/{cid}", timeout_s=5.0)
        if st == 200:
            last_snap = snap
            for t in snap.get("turns") or []:
                if t.get("turn_id") == turn_id and t.get("state") in ("completed", "failed", "cancelled"):
                    return snap
        time.sleep(0.35)
    raise RuntimeError(f"conversation turn '{turn_id}' timed out; last={last_snap.get('turns')}")


def run_verify(out_dir: Path, domain_id: int) -> dict[str, Any]:
    if out_dir.exists():
        shutil.rmtree(out_dir, ignore_errors=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    maps_dir = out_dir / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    (maps_dir / "active_map.txt").write_text("office_sim\n", encoding="utf-8")
    trace_dir = out_dir / "nav_traces"

    navd_bin = _find_binary("navd")
    gateway_bin = _find_binary("lingtu_gateway")
    publisher_bin = _find_binary("lingtu_mujoco_sensor_publisher")
    driver_bridge_bin = _find_binary("lingtu_mujoco_driver_bridge")
    policy_path = resolve_robot_default_policy(ROOT, "thunderv4@1.0.3")["artifact"]

    xml_present = _build_scene_xml(out_dir / "scene_with_target.xml", include_target=True)

    nav_status_path = out_dir / "nav_status.json"
    motion_log_path = out_dir / "motion.jsonl"
    sensor_report_path = out_dir / "sensor_report.json"
    complete_marker = out_dir / "motion_complete.marker"

    mock_state = VisionMockGeminiState(out_dir / "vision_proof")
    mock_server, mock_port = _start_mock_gemini_server(mock_state)
    gw_port = _free_tcp_port()
    base_url = f"http://127.0.0.1:{gw_port}"
    boot_id = secrets.token_hex(12)

    env = dict(os.environ)
    env.update(
        {
            "PYTHONUNBUFFERED": "1",
            "LINGTU_ENV": "sim",
            "LINGTU_PRODUCT": "nav",
            "LINGTU_HOST_BOOT_ID": boot_id,
            "LINGTU_NAV_LOCAL_PLANNER_BACKEND": "scan",
            "LINGTU_MAP_ID": "office_sim",
            "LINGTU_MAP_CONTENT_EPOCH": "1",
            "LINGTU_MAP_FRAME": "map",
            "LINGTU_PRODUCT_SESSION_ID": f"rust-cloud-sim-{domain_id}",
            "LINGTU_SESSION_ROOT": str(out_dir.resolve()),
            "DOSO_VOICE_GATEWAY_TOKEN": "sim-test-token",
            "DOSO_NAV_LLM_MODEL": "gemini-2.5-flash",
            "LINGTU_NAV_TRACE_DIR": str(trace_dir.resolve()),
        }
    )

    procs: list[tuple[str, subprocess.Popen[Any], Any]] = []
    cam_pub: LiveMujocoCameraPublisher | None = None

    def spawn(label: str, cmd: list[str], log_name: str) -> subprocess.Popen[Any]:
        fh = (out_dir / log_name).open("w", encoding="utf-8")
        proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env, cwd=str(ROOT))
        procs.append((label, proc, fh))
        return proc

    try:
        spawn(
            "navd",
            [
                str(navd_bin),
                "--control-mode", "autonomy",
                "--local-planner", "scan",
                "--domain-id", str(domain_id),
                "--collision-cylinder-radius-m", "0.32",
                "--collision-cylinder-offset-m", "0.0",
                "--max-speed-mps", "0.95",
                "--max-accel-mps2", "1.0",
                "--tick-hz", "100",
                "--publish-cmd-vel", "true",
                "--check-obstacle", "true",
                "--use-traversability-cost", "false",
                "--odom-max-age-s", "1.0",
                "--tf-max-age-s", "1.0",
                "--cloud-max-age-s", "1.0",
                "--localization-health-max-age-s", "1.0",
                "--status-file", str(nav_status_path),
                "--status-s", "0.1",
            ],
            "navd.log",
        )
        spawn(
            "gateway",
            [
                str(gateway_bin),
                "--host", "127.0.0.1",
                "--port", str(gw_port),
                "--domain-id", str(domain_id),
                "--maps-dir", str(maps_dir),
                "--robot-model", "doso/thunder_v4",
                "--cloud-gateway-url", f"http://127.0.0.1:{mock_port}/v1beta/openai",
                "--brainstem-admin-url", "-",
                "--web-dist", "-",
            ],
            "gateway.log",
        )
        sx, sy, sz = START_XYZ
        spawn(
            "sensor",
            [
                sys.executable,
                str(SENSOR_RUNNER),
                "--world", str(xml_present),
                "--start", f"{sx},{sy},{sz}",
                "--start-yaw-deg", str(START_YAW_DEG),
                "--start-anchor", "off",
                "--duration", "75.0",
                "--settle-s", "1.0",
                "--warmup-s", "2.0",
                "--drive-ramp-s", "0",
                "--drive-mode", "policy",
                "--policy-path", str(policy_path),
                "--command-source", "dds",
                "--driver-bridge-bin", str(driver_bridge_bin),
                "--driver-expected-host-boot-id", boot_id,
                "--driver-max-linear-mps", "1.2",
                "--driver-max-angular-rps", "1.6",
                "--driver-command-timeout-ms", "1500",
                "--driver-heartbeat-timeout-ms", "10000",
                "--driver-apply-timeout-ms", "30000",
                "--publisher-bin", str(publisher_bin),
                "--domain-id", str(domain_id),
                "--navigation-fixture",
                "--publish-odom-prior",
                "--scan-time-profile", "instantaneous",
                "--publish-hz", "10.0",
                "--imu-hz", "200.0",
                "--mid360-samples-per-frame", "3000",
                "--sim-hardware-realtime-factor", "1.0",
                "--lidar-body-name", "lidar_link",
                "--lidar-site-name", "lidar_site",
                "--mujoco-memory", "128M",
                "--motion-log", str(motion_log_path),
                "--motion-log-hz", "10.0",
                "--motion-log-lidar-points", "320",
                "--nav-status-json", str(nav_status_path),
                "--motion-complete-marker", str(complete_marker),
                "--json-out", str(sensor_report_path),
            ],
            "sensor.log",
        )
        cam_pub = LiveMujocoCameraPublisher(
            xml_present,
            publisher_bin,
            domain_id,
            motion_log_path,
            env,
            out_dir / "camera_pub.log",
        )

        print(f"[sim] Waiting for pure-Rust lingtu_gateway ({base_url}) & navd...", flush=True)
        _wait_gateway_ready(base_url, timeout_s=30.0)
        _wait_nav_ready(nav_status_path, procs, timeout_s=90.0)

        # Wait until live camera + odom + LiDAR frames have arrived in lingtu_gateway.
        sensor_deadline = time.monotonic() + 20.0
        gw_status: dict[str, Any] = {}
        while time.monotonic() < sensor_deadline:
            _, gw_status = _http_json("GET", f"{base_url}/api/v1/status")
            if cam_pub.frames_published() >= 3 and gw_status.get("localization", {}).get("odom_fresh") is not False:
                time.sleep(1.5)
                break
            time.sleep(0.4)

        # Verify pure-Rust /api/v1/agent/options schema.
        st_opts, opts = _http_json("GET", f"{base_url}/api/v1/agent/options")
        assert st_opts == 200 and opts.get("available") is True, f"bad options: {st_opts} {opts}"

        # Create multi-turn conversation directly on pure-Rust lingtu_gateway.
        st_c, created = _http_json("POST", f"{base_url}/api/v1/agent/conversations?bot_id=lingtu-sim", {})
        assert st_c == 201, f"create conv failed: {st_c} {created}"
        cid = str(created["conversation_id"])

        # Turn 1: Vision inspect -> 3D DDA/RGB-D approach_target -> real MuJoCo walking -> closeup verify.
        print("[sim] Turn 1: Dispatching semantic approach instruction to pure-Rust gateway...", flush=True)
        st_t1, t1 = _http_json(
            "POST",
            f"{base_url}/api/v1/agent/conversations/{cid}/messages",
            {"message_id": "sim-m1", "text": "去找大厅前面的蓝色展示柜并靠近确认"},
        )
        assert st_t1 == 202, f"turn1 failed: {st_t1} {t1}"
        snap1 = _wait_turn_done(base_url, cid, str(t1["turn_id"]), timeout_s=60.0)
        pose_after_t1 = _latest_pose(motion_log_path, (sx, sy, sz, 0.0))

        # Inspect Turn 1 tool outputs from pure-Rust conversation snapshot.
        t1_tools: dict[str, dict[str, Any]] = {}
        for msg in snap1.get("messages") or []:
            if msg.get("role") == "tool":
                tname = str((msg.get("metadata") or {}).get("tool_name") or "")
                try:
                    t1_tools[tname] = json.loads(str(msg.get("text") or "{}"))
                except Exception:
                    t1_tools[tname] = {"raw": msg.get("text")}

        # Verify persisted 3D spatial memory + PNG snapshot endpoint + automatic patrol keyframes.
        st_mem, mem_q = _http_json(
            "GET",
            f"{base_url}/api/v1/spatial-memory?q={urllib.parse.quote('蓝色展示柜')}",
        )
        assert st_mem == 200 and mem_q.get("count", 0) >= 1, f"spatial memory missing: {mem_q}"
        saved_site = mem_q["sites"][0]["site"]
        site_id = str(saved_site["site_id"])

        st_snap, snap_bytes, snap_hdrs = _http_req(
            "GET",
            f"{base_url}/api/v1/spatial-memory/{site_id}/snapshot",
        )
        snap_is_valid_img = st_snap == 200 and (
            snap_bytes.startswith(b"\x89PNG\r\n\x1a\n") or snap_bytes.startswith(b"\xff\xd8\xff")
        )

        _, all_mem = _http_json("GET", f"{base_url}/api/v1/spatial-memory?limit=30")
        patrol_kfs = [
            s for s in (all_mem.get("sites") or [])
            if (s.get("site") or {}).get("label") == "patrol_keyframe"
        ]

        # Phase 2: Dynamic Relocation! Remove cabinet from MuJoCo camera world and wait for fresh frames.
        print("[sim] Phase 2: Relocating cabinet in MuJoCo & running 2-image closeup verification...", flush=True)
        mock_state.phase = 2
        cam_pub.set_relocated(True)
        before_reloc_frames = cam_pub.frames_published()
        reloc_deadline = time.monotonic() + 8.0
        while time.monotonic() < reloc_deadline and cam_pub.frames_published() < before_reloc_frames + 3:
            time.sleep(0.2)
        time.sleep(0.6)

        st_t2, t2 = _http_json(
            "POST",
            f"{base_url}/api/v1/agent/conversations/{cid}/messages",
            {"message_id": "sim-m2", "text": "再确认一下那台蓝色展示柜还在不在原位"},
        )
        assert st_t2 == 202, f"turn2 failed: {st_t2} {t2}"
        snap2 = _wait_turn_done(base_url, cid, str(t2["turn_id"]), timeout_s=30.0)

        t2_verify: dict[str, Any] = {}
        for msg in reversed(snap2.get("messages") or []):
            if msg.get("role") == "tool" and (msg.get("metadata") or {}).get("tool_name") == "verify_target_closeup":
                t2_verify = json.loads(str(msg.get("text") or "{}"))
                break

        _, mem_after = _http_json(
            "GET",
            f"{base_url}/api/v1/spatial-memory?q={urllib.parse.quote('蓝色展示柜')}&include_retired=true",
        )
        retired_entry = next(
            (s["site"] for s in (mem_after.get("sites") or []) if s["site"]["site_id"] == site_id),
            None,
        )

        # Signal sensor runner to finish cleanly.
        complete_marker.write_text("done\n", encoding="utf-8")
        time.sleep(0.8)

        motion = _motion_metrics(motion_log_path)
        approach_res = t1_tools.get("approach_target") or {}
        wait_res = t1_tools.get("wait_for_navigation") or {}
        hit_xyz = approach_res.get("hit_xyz") or saved_site.get("world_xyz") or [0.0, 0.0, 0.0]
        hit_err_m = math.hypot(float(hit_xyz[0]) - TARGET_FRONT_XY[0], float(hit_xyz[1]) - TARGET_FRONT_XY[1])
        final_dist_to_front_m = math.hypot(pose_after_t1[0] - TARGET_FRONT_XY[0], pose_after_t1[1] - TARGET_FRONT_XY[1])
        start_dist_to_front_m = math.hypot(START_XYZ[0] - TARGET_FRONT_XY[0], START_XYZ[1] - TARGET_FRONT_XY[1])
        walked_toward_m = start_dist_to_front_m - final_dist_to_front_m

        reloc_vision = mock_state.vision_calls[-1] if mock_state.vision_calls else {}
        reloc_two_images_ok = (
            reloc_vision.get("image_count") == 2
            and len(reloc_vision.get("detections") or []) == 2
            and bool(reloc_vision["detections"][0].get("present"))
            and not bool(reloc_vision["detections"][1].get("present"))
        )

        trace_files = list(trace_dir.glob("*.jsonl")) if trace_dir.is_dir() else []

        checks = {
            "gateway_native_rust_options": opts.get("reason") == "native_rust_agent",
            "vision_detected_cabinet_pixels": mock_state.detected_uv is not None,
            "raycast_source_metric_3d": approach_res.get("source") in ("lidar_voxel", "rgbd_depth"),
            "raycast_3d_error_le_0_65m": hit_err_m <= 0.65,
            "nav_wait_reached_real_navd": bool(wait_res.get("arrived")) or bool(approach_res.get("arrived")),
            "quadruped_walked_toward_target_ge_1_5m": walked_toward_m >= 1.5,
            "final_distance_to_front_le_1_35m": final_dist_to_front_m <= 1.35,
            "zero_obstacle_collisions": int(motion.get("acceptance_contacts", 999)) == 0,
            "spatial_memory_snapshot_served": snap_is_valid_img,
            "auto_patrol_keyframe_recorded": len(patrol_kfs) >= 1,
            "relocation_closeup_compared_2_images": reloc_two_images_ok,
            "relocation_auto_retired_site": (
                t2_verify.get("auto_retired_site_id") == site_id
                and (retired_entry or {}).get("status") == "retired_empty"
            ),
            "distillation_trace_written": len(trace_files) >= 1,
        }
        report = {
            "passed": all(checks.values()),
            "checks": checks,
            "metrics": {
                "raycast_source": approach_res.get("source"),
                "raycast_hit_xyz": hit_xyz,
                "true_cabinet_front_xy": list(TARGET_FRONT_XY),
                "raycast_3d_error_m": round(hit_err_m, 3),
                "start_dist_to_front_m": round(start_dist_to_front_m, 3),
                "final_dist_to_front_m": round(final_dist_to_front_m, 3),
                "walked_toward_target_m": round(walked_toward_m, 3),
                "pose_after_turn1": [round(v, 3) for v in pose_after_t1],
                "patrol_keyframes_recorded": len(patrol_kfs),
                "snapshot_content_type": snap_hdrs.get("Content-Type") or snap_hdrs.get("content-type"),
                "snapshot_bytes": len(snap_bytes),
                "trace_files": [p.name for p in trace_files],
            },
            "turn1_tools": t1_tools,
            "turn2_verify": t2_verify,
            "vision_calls": mock_state.vision_calls,
            "retired_site": retired_entry,
            "motion": motion,
        }
        (out_dir / "sim_verify_report.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return report
    finally:
        if cam_pub is not None:
            cam_pub.stop()
        mock_server.shutdown()
        for _, proc, fh in reversed(procs):
            try:
                proc.terminate()
                proc.wait(timeout=5.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass
            try:
                fh.close()
            except Exception:
                pass


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=ROOT / "build" / "sim_verify" / "rust_cloud_spatial",
    )
    parser.add_argument("--domain-id", type=int, default=191)
    args = parser.parse_args()
    report = run_verify(args.out_dir, args.domain_id)
    print(
        f"=== RUST CLOUD SPATIAL MUJOCO VERIFY: passed={report['passed']} "
        f"source={report['metrics']['raycast_source']} "
        f"hit_err={report['metrics']['raycast_3d_error_m']}m "
        f"final_dist={report['metrics']['final_dist_to_front_m']}m "
        f"walked={report['metrics']['walked_toward_target_m']}m "
        f"contacts={report['motion'].get('acceptance_contacts')} "
        f"kfs={report['metrics']['patrol_keyframes_recorded']} ===",
        flush=True,
    )
    for k, v in report["checks"].items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}", flush=True)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
