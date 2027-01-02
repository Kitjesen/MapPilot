#!/usr/bin/env python3
"""LingTu Spatial-Memory Navigation Benchmark (MuJoCo 4.1 + Pure-Rust Gateway/Cloud-AI).

LingBot-Navi / Habitat / GOAT-Bench aligned closed-loop benchmark on office_floor_3000m2:
  1. static_multigoal_recall : 3-leg sequential multi-target chain + behind-FOV 3D memory recall
  2. dynamic_relocation_refind: true scene_before -> scene_after physical relocation across a 90-deg
                                corridor turn (verify empty -> auto-retire -> search -> re-find)
  3. absent_target_reject     : negative control verifying truthful rejection & zero false positives

Supports both:
  --brain vision_local : deterministic zero-cost pixel-only vision oracle (zero GT coordinate leakage)
  --brain live_cloud   : real Gemini / DOSO Gateway / OpenAI-compatible VLM via env vars
                         (DOSO_VOICE_GATEWAY_URL, GEMINI_API_KEY or DOSO_VOICE_GATEWAY_TOKEN,
                          DOSO_NAV_LLM_MODEL)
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
from dataclasses import asdict, dataclass, field
from pathlib import Path
from types import SimpleNamespace
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

import cv2
import mujoco
import numpy as np

from sim.catalog import resolve_robot_default_policy
from sim.evaluation.office_interactive_world import OfficeFloorPlanner
from sim.evaluation.office_objectnav_benchmark import (
    compute_soft_spl,
    compute_spl,
    distance_point_to_aabb_xy,
)
from sim.scripts.mujoco.native_sensor_records import (
    encode_camera_depth,
    encode_camera_intrinsics,
    encode_camera_rgb,
)

DEFAULT_MANIFEST = ROOT / "config" / "acceptance" / "mujoco" / "lingtu_spatial_memory_bench.json"
WORLD_DIR = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2"
BASE_XML = WORLD_DIR / "physics" / "office_floor_3000m2.xml"
SENSOR_RUNNER = ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py"

# Thunder V4 nose-mounted camera from config/robots/doso/thunder_v4/robot.yaml.
THUNDER_CAM_OFFSET = (0.4233588, -0.0004962, 0.1137071)
THUNDER_CAM_PITCH_DEG = -20.0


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
    raise FileNotFoundError(f"Required native binary '{name}{ext}' not found in {candidates}")


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _http_req(
    method: str,
    url: str,
    payload: dict[str, Any] | None = None,
    timeout_s: float = 12.0,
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
    timeout_s: float = 12.0,
) -> tuple[int, dict[str, Any]]:
    st, raw, _ = _http_req(method, url, payload, timeout_s=timeout_s)
    return st, (json.loads(raw.decode("utf-8")) if raw.strip() else {})


def _build_scene_xml(out_xml: Path, objects: list[dict[str, Any]]) -> Path:
    out_xml.parent.mkdir(parents=True, exist_ok=True)
    xml = BASE_XML.read_text(encoding="utf-8")
    pkg_abs = BASE_XML.parent.parent.resolve().as_posix()
    assets_abs = (BASE_XML.parent.parent / "assets").resolve().as_posix()
    xml = xml.replace('meshdir="../assets"', f'meshdir="{assets_abs}"')
    xml = xml.replace('texturedir=".."', f'texturedir="{pkg_abs}"')
    xml = xml.replace('texturedir="../textures"', f'texturedir="{pkg_abs}/textures"')
    geoms = []
    for obj in objects:
        px, py, pz = (float(v) for v in obj["pos"])
        hx, hy, hz = (float(v) for v in obj["half_size"])
        r, g, b, a = (float(v) for v in obj["rgba"])
        geoms.append(
            f'    <geom name="bench_{obj["id"]}" type="box" pos="{px:.3f} {py:.3f} {pz:.3f}" '
            f'size="{hx:.3f} {hy:.3f} {hz:.3f}" rgba="{r:.3f} {g:.3f} {b:.3f} {a:.3f}" '
            'contype="1" conaffinity="1" condim="3"/>'
        )
    if geoms:
        xml = xml.replace("  </worldbody>", "\n".join(geoms) + "\n  </worldbody>", 1)
    out_xml.write_text(xml, encoding="utf-8")
    return out_xml


def _read_motion_rows(motion_log: Path) -> list[dict[str, Any]]:
    if not motion_log.is_file():
        return []
    rows = []
    for ln in motion_log.read_text(encoding="utf-8", errors="replace").splitlines():
        if ln.strip():
            try:
                rows.append(json.loads(ln))
            except Exception:
                pass
    return rows


def _latest_pose(motion_log: Path, fallback: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    rows = _read_motion_rows(motion_log)
    if not rows:
        return fallback
    r = rows[-1]
    yaw = float(r.get("yaw", r.get("yaw_rad", fallback[3])))
    return (float(r["x"]), float(r["y"]), float(r["z"]), yaw)


def _segment_motion_metrics(rows: list[dict[str, Any]], start_idx: int) -> dict[str, Any]:
    seg = rows[start_idx:] if start_idx < len(rows) else []
    dist = 0.0
    contacts = 0
    contact_geoms: list[str] = []
    prev_xy: tuple[float, float] | None = None
    for r in seg:
        x, y = float(r["x"]), float(r["y"])
        if prev_xy is not None:
            dist += math.hypot(x - prev_xy[0], y - prev_xy[1])
        prev_xy = (x, y)
        for c in r.get("acceptance_contacts") or []:
            contacts += 1
            g = str(c.get("geom") or c) if isinstance(c, dict) else str(c)
            if g not in contact_geoms:
                contact_geoms.append(g)
    return {
        "samples": len(seg),
        "path_xy_m": round(dist, 3),
        "acceptance_contacts": contacts,
        "contact_geoms": contact_geoms[:8],
    }


def _obj_aabb_xy(obj: dict[str, Any]) -> tuple[tuple[float, float], tuple[float, float]]:
    px, py = float(obj["pos"][0]), float(obj["pos"][1])
    hx, hy = float(obj["half_size"][0]), float(obj["half_size"][1])
    return (px - hx, py - hy), (px + hx, py + hy)


def _compute_geodesic_l_star(
    planner: OfficeFloorPlanner,
    start_xy: tuple[float, float],
    target_obj: dict[str, Any],
    all_objects: list[dict[str, Any]],
    goal_radius_m: float = 1.0,
) -> float:
    """Shortest collision-free A* path from start_xy to the goal_radius_m ring around target_obj."""
    extra_rects = []
    for obj in all_objects:
        lo, hi = _obj_aabb_xy(obj)
        extra_rects.append((lo[0], lo[1], hi[0], hi[1]))
    tx, ty = float(target_obj["pos"][0]), float(target_obj["pos"][1])
    hx, hy = float(target_obj["half_size"][0]), float(target_obj["half_size"][1])
    # Sample 16 points around the 0.85 m standoff ring outside the target AABB.
    best: float | None = None
    for k in range(16):
        ang = (2.0 * math.pi * k) / 16.0
        gx = tx + (hx + 0.85) * math.cos(ang)
        gy = ty + (hy + 0.85) * math.sin(ang)
        if not (0.5 <= gx <= 59.5 and 0.5 <= gy <= 49.5):
            continue
        res = planner.plan(start_xy, (gx, gy), extra_rects=extra_rects)
        if res is not None:
            _, length = res
            # Subtract any residual margin above goal_radius_m (ring is at 0.85 m <= 1.0 m).
            cand = max(0.0, length - max(0.0, goal_radius_m - 0.85))
            if best is None or cand < best:
                best = cand
    if best is None:
        lo, hi = _obj_aabb_xy(target_obj)
        return max(0.0, distance_point_to_aabb_xy(start_xy[0], start_xy[1], lo, hi) - goal_radius_m)
    return round(best, 3)


def _detect_color_tag(img_bytes: bytes, color_tag: str) -> dict[str, Any]:
    """Pure pixel vision detector by color tag (zero ground-truth coordinate leakage)."""
    arr = np.frombuffer(img_bytes, dtype=np.uint8)
    bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if bgr is None or bgr.size == 0:
        return {"ok": False, "present": False, "pixel_count": 0, "u": None, "v": None}
    h, w = bgr.shape[:2]
    b = bgr[:, :, 0].astype(np.int16)
    g = bgr[:, :, 1].astype(np.int16)
    r = bgr[:, :, 2].astype(np.int16)
    if color_tag == "cobalt_blue":
        mask = (b > 75) & (r < 55) & ((b - r) > 55) & ((b - g) > 35)
    elif color_tag == "emerald_green":
        mask = (g > 75) & (r < 55) & ((g - r) > 45) & ((g - b) > 35)
    elif color_tag == "magenta_purple":
        mask = (r > 90) & (b > 90) & (g < 50) & ((r - g) > 55) & ((b - g) > 55)
    else:
        mask = np.zeros((h, w), dtype=bool)
    mask[int(h * 0.72) :, :] = False
    ys, xs = np.nonzero(mask)
    cnt = int(ys.size)
    if cnt < 120:
        return {"ok": True, "present": False, "pixel_count": cnt, "u": None, "v": None, "shape": [w, h]}
    return {
        "ok": True,
        "present": True,
        "pixel_count": cnt,
        "u": round(float(np.median(xs) / max(1, w - 1)), 4),
        "v": round(float(np.median(ys) / max(1, h - 1)), 4),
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


def _target_from_text(text: str) -> tuple[str, str]:
    if "绿色" in text or "服务台" in text or "emerald" in text.lower():
        return "绿色服务台", "emerald_green"
    if "紫色" in text or "售货机" in text or "purple" in text.lower():
        return "紫色自动售货机", "magenta_purple"
    return "蓝色展示柜", "cobalt_blue"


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
        ],
        "usage": {"prompt_tokens": 120, "completion_tokens": 35, "total_tokens": 155},
    }


def _stop_resp(text: str) -> dict[str, Any]:
    return {
        "choices": [{"finish_reason": "stop", "message": {"role": "assistant", "content": text}}],
        "usage": {"prompt_tokens": 140, "completion_tokens": 40, "total_tokens": 180},
    }


class VisionLocalBrainServer:
    """Deterministic vision-only OpenAI server driving pure-Rust lingtu_gateway tools."""

    def __init__(self, proof_dir: Path, search_waypoints: list[list[float]] | None = None) -> None:
        self.lock = threading.Lock()
        self.proof_dir = proof_dir
        self.proof_dir.mkdir(parents=True, exist_ok=True)
        self.search_waypoints = list(search_waypoints or [])
        self.vision_calls: list[dict[str, Any]] = []
        self.planner_calls = 0
        self.reset_leg_state()

    def reset_leg_state(self, *, search_waypoints: list[list[float]] | None = None) -> None:
        with self.lock:
            if search_waypoints is not None:
                self.search_waypoints = list(search_waypoints)
            self.detected_uv: tuple[float, float] | None = None
            self.recalled_site_id: str | None = None
            self.recalled_viewpoint: list[float] | None = None
            self.active_site_id: str | None = None
            self.search_idx: int = 0
            self.scanned_absent: bool = False
            self.memory_checked: bool = False
            self.closeup_reapproach_done: bool = False

    def handle_chat(self, req: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            messages = req.get("messages") or []
            tools = req.get("tools") or []

            # Vision call (`inspect_camera`, `verify_target_closeup`, or `query_spatial_memory` review).
            if not tools:
                imgs = _decode_data_url_images(messages)
                prompt_text = ""
                for m in messages:
                    c = m.get("content")
                    if isinstance(c, list):
                        for p in c:
                            if isinstance(p, dict) and p.get("type") == "text":
                                prompt_text += str(p.get("text") or "")
                label_zh, color_tag = _target_from_text(prompt_text)
                dets = [_detect_color_tag(raw, color_tag) for _, raw in imgs]
                call_idx = len(self.vision_calls) + 1
                for i, (_, raw) in enumerate(imgs, start=1):
                    ext = "png" if raw.startswith(b"\x89PNG\r\n\x1a\n") else "jpg"
                    (self.proof_dir / f"v{call_idx:02d}_img{i}.{ext}").write_bytes(raw)
                self.vision_calls.append(
                    {
                        "call_idx": call_idx,
                        "target": label_zh,
                        "color_tag": color_tag,
                        "image_count": len(imgs),
                        "mimes": [m for m, _ in imgs],
                        "detections": dets,
                    }
                )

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
                            f"近景确认{label_zh}在场（命中 {live_det.get('pixel_count')} 像素）"
                            if present
                            else f"对比参考图与当前实拍，原位已空未见{label_zh}（命中 {live_det.get('pixel_count')} 像素）"
                        ),
                    }
                    return _stop_resp(json.dumps(payload, ensure_ascii=False))

                if "候选照片" in prompt_text:
                    hits = [i + 1 for i, d in enumerate(dets) if d.get("present")]
                    desc = (
                        f"候选图 {hits} 包含{label_zh}。"
                        if hits
                        else f"历史候选图中未发现{label_zh}。"
                    )
                    return _stop_resp(desc)

                det0 = dets[0] if dets else {"present": False, "u": None, "v": None, "pixel_count": 0}
                if det0.get("present") and det0.get("u") is not None:
                    self.detected_uv = (float(det0["u"]), float(det0["v"]))
                    desc = f"发现{label_zh}，像素中心 u={det0['u']}, v={det0['v']}（{det0['pixel_count']} 像素）。"
                else:
                    self.detected_uv = None
                    desc = f"当前画面未发现{label_zh}。"
                return _stop_resp(desc)

            # ReAct tool-calling loop.
            self.planner_calls += 1
            user_text = ""
            for m in reversed(messages):
                if m.get("role") == "user":
                    user_text = str(m.get("content") or "")
                    break
            label_zh, color_tag = _target_from_text(user_text)

            # Only inspect tool results belonging to the CURRENT turn (after last user message).
            last_user_idx = max(
                (i for i, m in enumerate(messages) if m.get("role") == "user"),
                default=-1,
            )
            turn_tools = [m for m in messages[last_user_idx + 1 :] if m.get("role") == "tool"]

            last_call_id = turn_tools[-1].get("tool_call_id") if turn_tools else None
            last_tool_json: dict[str, Any] = {}
            if turn_tools:
                try:
                    last_tool_json = json.loads(str(turn_tools[-1].get("content") or "{}"))
                except Exception:
                    last_tool_json = {}

            # Step 1: Always query 3D spatial memory first (LingBot-Navi / Rule 1).
            if not turn_tools:
                self.memory_checked = True
                return _tool_call_resp("tc_mem", "query_spatial_memory", {"query": label_zh, "top_k": 3})

            if last_call_id == "tc_mem":
                matches = last_tool_json.get("matches") or []
                labeled = [
                    m["site"]
                    for m in matches
                    if isinstance(m, dict)
                    and isinstance(m.get("site"), dict)
                    and m["site"].get("label") != "patrol_keyframe"
                    and m["site"].get("status") == "active"
                ]
                if labeled:
                    site = labeled[0]
                    self.recalled_site_id = str(site["site_id"])
                    self.active_site_id = self.recalled_site_id
                    vp = site.get("viewpoint_pose") or site.get("world_xyz")
                    self.recalled_viewpoint = [float(v) for v in vp]
                    return _tool_call_resp(
                        "tc_nav_mem",
                        "navigate_to_pose",
                        {
                            "x": self.recalled_viewpoint[0],
                            "y": self.recalled_viewpoint[1],
                            "yaw": self.recalled_viewpoint[3] if len(self.recalled_viewpoint) >= 4 else 0.0,
                        },
                    )
                return _tool_call_resp("tc_inspect", "inspect_camera", {"question": f"寻找{label_zh}"})

            if last_call_id == "tc_nav_mem":
                if not last_tool_json.get("ok"):
                    return _tool_call_resp("tc_inspect", "inspect_camera", {"question": f"导航受阻，检查当前画面寻找{label_zh}"})
                tid = str(last_tool_json.get("task_id") or "")
                return _tool_call_resp("tc_wait_mem", "wait_for_navigation", {"task_id": tid, "timeout_s": 40.0})

            if last_call_id == "tc_wait_mem":
                return _tool_call_resp(
                    "tc_verify_mem",
                    "verify_target_closeup",
                    {"target": label_zh, "site_id": self.recalled_site_id or ""},
                )

            if last_call_id == "tc_verify_mem":
                if last_tool_json.get("empty_or_relocated"):
                    # Old site was auto-retired! Advance to next search viewpoint to find relocated target.
                    if self.search_idx < len(self.search_waypoints):
                        wx, wy, wyaw = self.search_waypoints[self.search_idx]
                        self.search_idx += 1
                        return _tool_call_resp(
                            f"tc_search_nav_{self.search_idx}",
                            "navigate_to_pose",
                            {"x": wx, "y": wy, "yaw": wyaw},
                        )
                    return _stop_resp(f"原位已空且旧记忆已退休，周边搜索未发现{label_zh}。")
                # Still present at remembered location! If closeup triggered a micro-approach, wait for it.
                ap = last_tool_json.get("approach") or {}
                if ap and not ap.get("arrived") and not self.closeup_reapproach_done:
                    tid = str((ap.get("nav") or {}).get("task_id") or "")
                    if tid:
                        self.closeup_reapproach_done = True
                        return _tool_call_resp("tc_wait_micro", "wait_for_navigation", {"task_id": tid, "timeout_s": 25.0})
                return _stop_resp(f"已通过3D空间记忆回到{label_zh}并近景确认目标在场。")

            if last_call_id and str(last_call_id).startswith("tc_search_nav_"):
                tid = str(last_tool_json.get("task_id") or "")
                return _tool_call_resp("tc_search_wait", "wait_for_navigation", {"task_id": tid, "timeout_s": 40.0})

            if last_call_id == "tc_search_wait":
                return _tool_call_resp("tc_inspect", "inspect_camera", {"question": f"搜索{label_zh}"})

            if last_call_id == "tc_inspect":
                if self.detected_uv is not None:
                    u, v = self.detected_uv
                    return _tool_call_resp(
                        "tc_approach",
                        "approach_target",
                        {
                            "u": u,
                            "v": v,
                            "label": label_zh,
                            "description": f"办公走廊{label_zh}",
                            "standoff_m": 0.72,
                        },
                    )
                if self.search_idx < len(self.search_waypoints):
                    wx, wy, wyaw = self.search_waypoints[self.search_idx]
                    self.search_idx += 1
                    return _tool_call_resp(
                        f"tc_search_nav_{self.search_idx}",
                        "navigate_to_pose",
                        {"x": wx, "y": wy, "yaw": wyaw},
                    )
                if not self.scanned_absent and color_tag == "magenta_purple":
                    # Turn 40 deg in place once to double-check before rejecting absent target.
                    self.scanned_absent = True
                    return _tool_call_resp("tc_scan_turn", "navigate_to_pose", {"x": 8.4, "y": 15.5, "yaw": 0.65})
                return _stop_resp(f"已完成区域检查与记忆检索，当前走廊不存在{label_zh}，未误停。")

            if last_call_id == "tc_scan_turn":
                tid = str(last_tool_json.get("task_id") or "")
                return _tool_call_resp("tc_search_wait", "wait_for_navigation", {"task_id": tid, "timeout_s": 20.0})

            if last_call_id == "tc_approach":
                if last_tool_json.get("site_id"):
                    self.active_site_id = str(last_tool_json["site_id"])
                if last_tool_json.get("arrived"):
                    return _tool_call_resp(
                        "tc_verify_final",
                        "verify_target_closeup",
                        {"target": label_zh, "site_id": self.active_site_id or ""},
                    )
                tid = str((last_tool_json.get("nav") or {}).get("task_id") or "")
                return _tool_call_resp("tc_wait_approach", "wait_for_navigation", {"task_id": tid, "timeout_s": 40.0})

            if last_call_id == "tc_wait_approach":
                return _tool_call_resp(
                    "tc_verify_final",
                    "verify_target_closeup",
                    {"target": label_zh, "site_id": self.active_site_id or ""},
                )

            if last_call_id == "tc_verify_final":
                ap = last_tool_json.get("approach") or {}
                if ap and not ap.get("arrived") and not self.closeup_reapproach_done:
                    tid = str((ap.get("nav") or {}).get("task_id") or "")
                    if tid:
                        self.closeup_reapproach_done = True
                        return _tool_call_resp("tc_wait_micro", "wait_for_navigation", {"task_id": tid, "timeout_s": 25.0})
                return _stop_resp(f"已定位并贴近{label_zh}，近景复核确认无误并更新3D空间记忆。")

            return _stop_resp(f"已完成对{label_zh}的导航与复核。")


def _start_local_brain_server(brain: VisionLocalBrainServer) -> tuple[socketserver.TCPServer, int]:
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
            resp = brain.handle_chat(req)
            body = json.dumps(resp, ensure_ascii=False).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), Handler)
    port = int(server.server_address[1])
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server, port


class LiveMujocoCameraPublisher:
    """Single-model offscreen MuJoCo 4.1 RGB-D publisher feeding Zenoh rt/camera/{color,depth,info}."""

    def __init__(
        self,
        xml_path: Path,
        publisher_bin: Path,
        domain_id: int,
        motion_log: Path,
        fallback_pose: tuple[float, float, float, float],
        env: dict[str, str],
        log_path: Path,
    ) -> None:
        self._xml_path = xml_path
        self._motion_log = motion_log
        self._fallback_pose = fallback_pose
        self._stop = threading.Event()
        self._frames_published = 0
        self._latest_png: bytes = b""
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

    def frames_published(self) -> int:
        with self._lock:
            return self._frames_published

    def latest_png(self) -> bytes:
        with self._lock:
            return self._latest_png

    def stop(self) -> None:
        self._stop.set()
        self._thread.join(timeout=5.0)
        try:
            if self._proc.stdin:
                self._proc.stdin.close()
        except Exception:
            pass
        for fn in (lambda: (self._proc.terminate(), self._proc.wait(timeout=4.0)), self._proc.kill):
            try:
                fn()
                break
            except Exception:
                pass
        try:
            self._log_fh.close()
        except Exception:
            pass

    def _run(self) -> None:
        w, h = 640, 480
        model = mujoco.MjModel.from_xml_path(str(self._xml_path))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        renderer = mujoco.Renderer(model, height=h, width=w)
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
        seq = 0
        assert self._proc.stdin is not None
        while not self._stop.is_set() and self._proc.poll() is None:
            bx, by, bz, yaw = _latest_pose(self._motion_log, self._fallback_pose)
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

            renderer.disable_depth_rendering()
            renderer.update_scene(data, camera=cam)
            rgb = np.ascontiguousarray(renderer.render(), dtype=np.uint8)

            renderer.enable_depth_rendering()
            renderer.update_scene(data, camera=cam)
            depth = np.asarray(renderer.render(), dtype=np.float32)
            renderer.disable_depth_rendering()
            depth = np.where(np.isfinite(depth) & (depth >= 0.0) & (depth <= 60.0), depth, 0.0)

            ok_enc, png_buf = cv2.imencode(".png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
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
                if ok_enc:
                    self._latest_png = png_buf.tobytes()
            time.sleep(0.12)
        renderer.close()


class MujocoPureRustSession:
    """Manages one live MuJoCo 4.1 + Zenoh + navd + pure-Rust lingtu_gateway session."""

    def __init__(
        self,
        *,
        run_dir: Path,
        maps_dir: Path,
        map_id: str,
        xml_path: Path,
        start_xyz: list[float],
        start_yaw_deg: float,
        duration_s: float,
        domain_id: int,
        cloud_gateway_url: str,
        cloud_token: str,
        cloud_model: str,
        trace_dir: Path,
    ) -> None:
        self.run_dir = run_dir
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.maps_dir = maps_dir
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        (self.maps_dir / "active_map.txt").write_text(f"{map_id}\n", encoding="utf-8")

        self.nav_status_path = self.run_dir / "nav_status.json"
        self.motion_log_path = self.run_dir / "motion.jsonl"
        self.sensor_report_path = self.run_dir / "sensor_report.json"
        self.complete_marker = self.run_dir / "motion_complete.marker"
        self.gw_port = _free_tcp_port()
        self.base_url = f"http://127.0.0.1:{self.gw_port}"
        self.start_pose = (
            float(start_xyz[0]),
            float(start_xyz[1]),
            float(start_xyz[2]),
            math.radians(float(start_yaw_deg)),
        )
        self._procs: list[tuple[str, subprocess.Popen[Any], Any]] = []
        self._cam_pub: LiveMujocoCameraPublisher | None = None

        navd_bin = _find_binary("navd")
        gateway_bin = _find_binary("lingtu_gateway")
        publisher_bin = _find_binary("lingtu_mujoco_sensor_publisher")
        driver_bridge_bin = _find_binary("lingtu_mujoco_driver_bridge")
        policy_path = resolve_robot_default_policy(ROOT, "thunderv4@1.0.3")["artifact"]
        boot_id = secrets.token_hex(12)

        env = dict(os.environ)
        env.update(
            {
                "PYTHONUNBUFFERED": "1",
                "LINGTU_ENV": "sim",
                "LINGTU_PRODUCT": "nav",
                "LINGTU_HOST_BOOT_ID": boot_id,
                "LINGTU_NAV_LOCAL_PLANNER_BACKEND": "scan",
                "LINGTU_MAP_ID": map_id,
                "LINGTU_MAP_CONTENT_EPOCH": "1",
                "LINGTU_MAP_FRAME": "map",
                "LINGTU_PRODUCT_SESSION_ID": f"bench-{map_id}-{domain_id}",
                "LINGTU_SESSION_ROOT": str(self.run_dir.resolve()),
                "DOSO_NAV_LLM_MODEL": cloud_model,
                "LINGTU_NAV_TRACE_DIR": str(trace_dir.resolve()),
            }
        )
        if cloud_token:
            env["DOSO_VOICE_GATEWAY_TOKEN"] = cloud_token

        def spawn(label: str, cmd: list[str], log_name: str) -> subprocess.Popen[Any]:
            fh = (self.run_dir / log_name).open("w", encoding="utf-8")
            proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env, cwd=str(ROOT))
            self._procs.append((label, proc, fh))
            return proc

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
                "--status-file", str(self.nav_status_path),
                "--status-s", "0.1",
            ],
            "navd.log",
        )
        spawn(
            "gateway",
            [
                str(gateway_bin),
                "--host", "127.0.0.1",
                "--port", str(self.gw_port),
                "--domain-id", str(domain_id),
                "--maps-dir", str(self.maps_dir),
                "--robot-model", "doso/thunder_v4",
                "--cloud-gateway-url", cloud_gateway_url,
                "--brainstem-admin-url", "-",
                "--web-dist", "-",
            ],
            "gateway.log",
        )
        sx, sy, sz = start_xyz
        spawn(
            "sensor",
            [
                sys.executable,
                str(SENSOR_RUNNER),
                "--world", str(xml_path),
                "--start", f"{sx},{sy},{sz}",
                "--start-yaw-deg", str(start_yaw_deg),
                "--start-anchor", "off",
                "--duration", str(duration_s),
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
                "--motion-log", str(self.motion_log_path),
                "--motion-log-hz", "10.0",
                "--motion-log-lidar-points", "320",
                "--nav-status-json", str(self.nav_status_path),
                "--motion-complete-marker", str(self.complete_marker),
                "--json-out", str(self.sensor_report_path),
            ],
            "sensor.log",
        )
        self._cam_pub = LiveMujocoCameraPublisher(
            xml_path,
            publisher_bin,
            domain_id,
            self.motion_log_path,
            self.start_pose,
            env,
            self.run_dir / "camera_pub.log",
        )

    def wait_ready(self) -> None:
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            try:
                st, data = _http_json("GET", f"{self.base_url}/api/v1/health", timeout_s=2.0)
                if st == 200 and data:
                    break
            except Exception:
                pass
            time.sleep(0.25)
        else:
            raise RuntimeError("lingtu_gateway failed to start")

        nav_deadline = time.monotonic() + 90.0
        while time.monotonic() < nav_deadline:
            for name, proc, _ in self._procs:
                if proc.poll() is not None:
                    raise RuntimeError(f"process '{name}' exited early with rc={proc.returncode}")
            if self.nav_status_path.is_file():
                try:
                    st_doc = json.loads(self.nav_status_path.read_text(encoding="utf-8"))
                    if (st_doc.get("input_gate") or {}).get("ready") is True:
                        break
                except Exception:
                    pass
            time.sleep(0.25)
        else:
            raise RuntimeError("navd input_gate did not become ready")

        # Wait for live camera + odom frames to populate lingtu_gateway.
        cam_deadline = time.monotonic() + 20.0
        while time.monotonic() < cam_deadline:
            if self._cam_pub and self._cam_pub.frames_published() >= 3:
                time.sleep(1.2)
                return
            time.sleep(0.3)

    def run_conversation_turn(self, cid: str, message_id: str, text: str, timeout_s: float) -> tuple[dict[str, Any], float]:
        t0 = time.monotonic()
        st, resp = _http_json(
            "POST",
            f"{self.base_url}/api/v1/agent/conversations/{cid}/messages",
            {"message_id": message_id, "text": text},
            timeout_s=15.0,
        )
        if st != 202:
            raise RuntimeError(f"turn dispatch failed ({st}): {resp}")
        turn_id = str(resp["turn_id"])
        deadline = time.monotonic() + timeout_s
        last_snap: dict[str, Any] = {}
        while time.monotonic() < deadline:
            st_g, snap = _http_json("GET", f"{self.base_url}/api/v1/agent/conversations/{cid}", timeout_s=5.0)
            if st_g == 200:
                last_snap = snap
                for t in snap.get("turns") or []:
                    if t.get("turn_id") == turn_id and t.get("state") in ("completed", "failed", "cancelled"):
                        return snap, round(time.monotonic() - t0, 2)
            time.sleep(0.35)
        raise RuntimeError(f"turn '{turn_id}' timed out after {timeout_s}s; turns={last_snap.get('turns')}")

    def latest_camera_png(self) -> bytes:
        return self._cam_pub.latest_png() if self._cam_pub else b""

    def close(self) -> None:
        try:
            self.complete_marker.write_text("done\n", encoding="utf-8")
            time.sleep(0.5)
        except Exception:
            pass
        if self._cam_pub is not None:
            self._cam_pub.stop()
        for _, proc, fh in reversed(self._procs):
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


@dataclass
class LegScore:
    suite_id: str
    leg_id: str
    kind: str  # static | recall | dynamic_before | dynamic_after | absent
    instruction: str
    elapsed_s: float
    start_xy: list[float]
    final_xy: list[float]
    l_star_1_0m: float | None
    l_exec_m: float
    ne_surface_m: float | None
    visible_at_end: bool
    sr_1_0m: bool | None
    sr_1_25m: bool | None
    spl_1_0m: float | None
    spl_1_25m: float | None
    soft_spl_1_0m: float | None
    raycast_error_m: float | None
    acceptance_contacts: int
    memory_recall_used: bool = False
    relocation_retired_old: bool | None = None
    absent_rejected: bool | None = None
    tool_sequence: list[str] = field(default_factory=list)
    assistant_reply: str = ""


def _extract_turn_tools_and_reply(snap: dict[str, Any], message_id: str) -> tuple[list[dict[str, Any]], str]:
    msgs = snap.get("messages") or []
    start_idx = 0
    for i, m in enumerate(msgs):
        if m.get("id") == message_id:
            start_idx = i + 1
            break
    tools_out = []
    reply = ""
    for m in msgs[start_idx:]:
        if m.get("role") == "tool":
            tname = str((m.get("metadata") or {}).get("tool_name") or "")
            try:
                parsed = json.loads(str(m.get("text") or "{}"))
            except Exception:
                parsed = {"raw": m.get("text")}
            tools_out.append({"tool": tname, "result": parsed})
        elif m.get("role") == "assistant":
            reply = str(m.get("text") or "")
    return tools_out, reply


def _score_target_leg(
    *,
    suite_id: str,
    leg_id: str,
    kind: str,
    instruction: str,
    elapsed_s: float,
    start_pose: tuple[float, float, float, float],
    final_pose: tuple[float, float, float, float],
    seg_metrics: dict[str, Any],
    target_obj: dict[str, Any],
    all_objects: list[dict[str, Any]],
    planner: OfficeFloorPlanner,
    final_png: bytes,
    turn_tools: list[dict[str, Any]],
    reply: str,
    relocation_retired_old: bool | None = None,
) -> LegScore:
    lo, hi = _obj_aabb_xy(target_obj)
    ne = round(distance_point_to_aabb_xy(final_pose[0], final_pose[1], lo, hi), 3)
    l_star = _compute_geodesic_l_star(planner, (start_pose[0], start_pose[1]), target_obj, all_objects, 1.0)
    l_exec = float(seg_metrics["path_xy_m"])
    vis = bool(_detect_color_tag(final_png, target_obj["color_tag"]).get("present")) if final_png else False
    contacts = int(seg_metrics["acceptance_contacts"])
    sr_1_0 = (ne <= 1.0) and vis and (contacts == 0)
    sr_1_25 = (ne <= 1.25) and vis and (contacts == 0)

    raycast_err: float | None = None
    mem_recall = False
    for t in turn_tools:
        if t["tool"] == "approach_target":
            hit = (t["result"] or {}).get("hit_xyz")
            if isinstance(hit, list) and len(hit) >= 2:
                raycast_err = round(distance_point_to_aabb_xy(float(hit[0]), float(hit[1]), lo, hi), 3)
        elif t["tool"] == "query_spatial_memory":
            matches = (t["result"] or {}).get("matches") or []
            if any((m.get("site") or {}).get("label") != "patrol_keyframe" for m in matches if isinstance(m, dict)):
                mem_recall = True

    return LegScore(
        suite_id=suite_id,
        leg_id=leg_id,
        kind=kind,
        instruction=instruction,
        elapsed_s=elapsed_s,
        start_xy=[round(start_pose[0], 3), round(start_pose[1], 3)],
        final_xy=[round(final_pose[0], 3), round(final_pose[1], 3)],
        l_star_1_0m=l_star,
        l_exec_m=round(l_exec, 3),
        ne_surface_m=ne,
        visible_at_end=vis,
        sr_1_0m=sr_1_0,
        sr_1_25m=sr_1_25,
        spl_1_0m=round(compute_spl(sr_1_0, l_star, l_exec), 3),
        spl_1_25m=round(compute_spl(sr_1_25, l_star, l_exec), 3),
        soft_spl_1_0m=round(compute_soft_spl(ne, l_star, l_exec), 3),
        raycast_error_m=raycast_err,
        acceptance_contacts=contacts,
        memory_recall_used=mem_recall,
        relocation_retired_old=relocation_retired_old,
        tool_sequence=[t["tool"] for t in turn_tools],
        assistant_reply=reply,
    )


def _run_static_suite(
    suite: dict[str, Any],
    *,
    out_dir: Path,
    planner: OfficeFloorPlanner,
    brain_mode: str,
    domain_id: int,
    cloud_url: str,
    cloud_token: str,
    cloud_model: str,
) -> list[LegScore]:
    sdir = out_dir / suite["id"]
    maps_dir = sdir / "maps"
    trace_dir = sdir / "nav_traces"
    xml_path = _build_scene_xml(sdir / "scene_static.xml", suite["objects"])
    obj_by_id = {o["id"]: o for o in suite["objects"]}

    local_server = None
    local_brain = None
    eff_url, eff_token = cloud_url, cloud_token
    if brain_mode == "vision_local":
        local_brain = VisionLocalBrainServer(sdir / "vision_proof")
        local_server, port = _start_local_brain_server(local_brain)
        eff_url = f"http://127.0.0.1:{port}/v1beta/openai"
        eff_token = "bench-local-token"

    sess = MujocoPureRustSession(
        run_dir=sdir,
        maps_dir=maps_dir,
        map_id=suite["map_id"],
        xml_path=xml_path,
        start_xyz=suite["start"],
        start_yaw_deg=suite["start_yaw_deg"],
        duration_s=suite["duration_s"],
        domain_id=domain_id,
        cloud_gateway_url=eff_url,
        cloud_token=eff_token,
        cloud_model=cloud_model,
        trace_dir=trace_dir,
    )
    scores: list[LegScore] = []
    try:
        print(f"[bench:{suite['id']}] Starting MuJoCo 4.1 + navd + pure-Rust gateway...", flush=True)
        sess.wait_ready()
        st, created = _http_json("POST", f"{sess.base_url}/api/v1/agent/conversations?bot_id=bench", {})
        assert st == 201, f"create conv failed: {st} {created}"
        cid = str(created["conversation_id"])

        for leg in suite["legs"]:
            if local_brain is not None:
                local_brain.reset_leg_state(search_waypoints=leg.get("search_waypoints") or [])
            rows_before = _read_motion_rows(sess.motion_log_path)
            start_idx = len(rows_before)
            start_pose = _latest_pose(sess.motion_log_path, sess.start_pose)
            print(f"[bench:{suite['id']}] Leg {leg['leg_id']}: {leg['instruction_zh']}", flush=True)
            snap, elapsed_s = sess.run_conversation_turn(cid, leg["leg_id"], leg["instruction_zh"], float(leg["timeout_s"]))
            rows_after = _read_motion_rows(sess.motion_log_path)
            final_pose = _latest_pose(sess.motion_log_path, start_pose)
            seg = _segment_motion_metrics(rows_after, start_idx)
            tools, reply = _extract_turn_tools_and_reply(snap, leg["leg_id"])
            sc = _score_target_leg(
                suite_id=suite["id"],
                leg_id=leg["leg_id"],
                kind="recall" if leg.get("is_recall") else "static",
                instruction=leg["instruction_zh"],
                elapsed_s=elapsed_s,
                start_pose=start_pose,
                final_pose=final_pose,
                seg_metrics=seg,
                target_obj=obj_by_id[leg["target_id"]],
                all_objects=suite["objects"],
                planner=planner,
                final_png=sess.latest_camera_png(),
                turn_tools=tools,
                reply=reply,
            )
            scores.append(sc)
            print(
                f"  -> {sc.leg_id}: SR@1.0m={sc.sr_1_0m} SR@1.25m={sc.sr_1_25m} "
                f"NE={sc.ne_surface_m}m SPL@1.0m={sc.spl_1_0m} L*={sc.l_star_1_0m}m L={sc.l_exec_m}m "
                f"vis={sc.visible_at_end} mem_recall={sc.memory_recall_used} contacts={sc.acceptance_contacts}",
                flush=True,
            )
    finally:
        sess.close()
        if local_server is not None:
            local_server.shutdown()
    return scores


def _run_dynamic_suite(
    suite: dict[str, Any],
    *,
    out_dir: Path,
    planner: OfficeFloorPlanner,
    brain_mode: str,
    domain_id: int,
    cloud_url: str,
    cloud_token: str,
    cloud_model: str,
) -> list[LegScore]:
    sdir = out_dir / suite["id"]
    shared_maps_dir = sdir / "shared_maps"
    trace_dir = sdir / "nav_traces"
    xml_before = _build_scene_xml(sdir / "scene_before.xml", suite["objects_before"])
    xml_after = _build_scene_xml(sdir / "scene_after.xml", suite["objects_after"])

    local_server = None
    local_brain = None
    eff_url, eff_token = cloud_url, cloud_token
    if brain_mode == "vision_local":
        local_brain = VisionLocalBrainServer(sdir / "vision_proof")
        local_server, port = _start_local_brain_server(local_brain)
        eff_url = f"http://127.0.0.1:{port}/v1beta/openai"
        eff_token = "bench-local-token"

    scores: list[LegScore] = []
    old_site_id = ""
    try:
        # Phase A: scene_before -> discover & persist Cobalt Cabinet in South Boulevard.
        sess_a = MujocoPureRustSession(
            run_dir=sdir / "phase_before",
            maps_dir=shared_maps_dir,
            map_id=suite["map_id"],
            xml_path=xml_before,
            start_xyz=suite["start_before"],
            start_yaw_deg=suite["start_before_yaw_deg"],
            duration_s=suite["duration_before_s"],
            domain_id=domain_id,
            cloud_gateway_url=eff_url,
            cloud_token=eff_token,
            cloud_model=cloud_model,
            trace_dir=trace_dir,
        )
        try:
            print(f"[bench:{suite['id']}] Phase A (scene_before): initial discovery & 3D memory persistence...", flush=True)
            sess_a.wait_ready()
            _, created = _http_json("POST", f"{sess_a.base_url}/api/v1/agent/conversations?bot_id=bench", {})
            cid_a = str(created["conversation_id"])
            leg_a = suite["leg_before"]
            if local_brain is not None:
                local_brain.reset_leg_state(search_waypoints=[])
            rows_0 = _read_motion_rows(sess_a.motion_log_path)
            start_pose_a = _latest_pose(sess_a.motion_log_path, sess_a.start_pose)
            snap_a, elapsed_a = sess_a.run_conversation_turn(cid_a, leg_a["leg_id"], leg_a["instruction_zh"], float(leg_a["timeout_s"]))
            rows_1 = _read_motion_rows(sess_a.motion_log_path)
            final_pose_a = _latest_pose(sess_a.motion_log_path, start_pose_a)
            tools_a, reply_a = _extract_turn_tools_and_reply(snap_a, leg_a["leg_id"])
            sc_a = _score_target_leg(
                suite_id=suite["id"],
                leg_id=leg_a["leg_id"],
                kind="dynamic_before",
                instruction=leg_a["instruction_zh"],
                elapsed_s=elapsed_a,
                start_pose=start_pose_a,
                final_pose=final_pose_a,
                seg_metrics=_segment_motion_metrics(rows_1, len(rows_0)),
                target_obj=suite["objects_before"][0],
                all_objects=suite["objects_before"],
                planner=planner,
                final_png=sess_a.latest_camera_png(),
                turn_tools=tools_a,
                reply=reply_a,
            )
            scores.append(sc_a)
            _, mem_a = _http_json("GET", f"{sess_a.base_url}/api/v1/spatial-memory?q={urllib.parse.quote('蓝色展示柜')}")
            if mem_a.get("sites"):
                old_site_id = str(mem_a["sites"][0]["site"]["site_id"])
            print(
                f"  -> {sc_a.leg_id}: SR@1.0m={sc_a.sr_1_0m} NE={sc_a.ne_surface_m}m "
                f"SPL@1.0m={sc_a.spl_1_0m} saved_site={old_site_id}",
                flush=True,
            )
        finally:
            sess_a.close()

        # Phase B: scene_after -> physically relocated around 90-deg corner into West Avenue!
        sess_b = MujocoPureRustSession(
            run_dir=sdir / "phase_after",
            maps_dir=shared_maps_dir,
            map_id=suite["map_id"],
            xml_path=xml_after,
            start_xyz=suite["start_after"],
            start_yaw_deg=suite["start_after_yaw_deg"],
            duration_s=suite["duration_after_s"],
            domain_id=domain_id + 1,
            cloud_gateway_url=eff_url,
            cloud_token=eff_token,
            cloud_model=cloud_model,
            trace_dir=trace_dir,
        )
        try:
            print(f"[bench:{suite['id']}] Phase B (scene_after): recall old -> 2-image retire -> corner re-find...", flush=True)
            sess_b.wait_ready()
            _, created = _http_json("POST", f"{sess_b.base_url}/api/v1/agent/conversations?bot_id=bench", {})
            cid_b = str(created["conversation_id"])
            leg_b = suite["leg_after"]
            if local_brain is not None:
                local_brain.reset_leg_state(search_waypoints=suite.get("search_waypoints_after_retire") or [])
            rows_0 = _read_motion_rows(sess_b.motion_log_path)
            start_pose_b = _latest_pose(sess_b.motion_log_path, sess_b.start_pose)
            snap_b, elapsed_b = sess_b.run_conversation_turn(cid_b, leg_b["leg_id"], leg_b["instruction_zh"], float(leg_b["timeout_s"]))
            rows_1 = _read_motion_rows(sess_b.motion_log_path)
            final_pose_b = _latest_pose(sess_b.motion_log_path, start_pose_b)
            tools_b, reply_b = _extract_turn_tools_and_reply(snap_b, leg_b["leg_id"])

            _, mem_b = _http_json(
                "GET",
                f"{sess_b.base_url}/api/v1/spatial-memory?q={urllib.parse.quote('蓝色展示柜')}&include_retired=true",
            )
            retired_ok = any(
                s["site"]["site_id"] == old_site_id and s["site"]["status"] == "retired_empty"
                for s in (mem_b.get("sites") or [])
            ) if old_site_id else False

            sc_b = _score_target_leg(
                suite_id=suite["id"],
                leg_id=leg_b["leg_id"],
                kind="dynamic_after",
                instruction=leg_b["instruction_zh"],
                elapsed_s=elapsed_b,
                start_pose=start_pose_b,
                final_pose=final_pose_b,
                seg_metrics=_segment_motion_metrics(rows_1, len(rows_0)),
                target_obj=suite["objects_after"][0],
                all_objects=suite["objects_after"],
                planner=planner,
                final_png=sess_b.latest_camera_png(),
                turn_tools=tools_b,
                reply=reply_b,
                relocation_retired_old=retired_ok,
            )
            scores.append(sc_b)
            print(
                f"  -> {sc_b.leg_id}: SR@1.0m={sc_b.sr_1_0m} SR@1.25m={sc_b.sr_1_25m} "
                f"NE={sc_b.ne_surface_m}m SPL@1.0m={sc_b.spl_1_0m} L*={sc_b.l_star_1_0m}m L={sc_b.l_exec_m}m "
                f"retired_old={sc_b.relocation_retired_old} contacts={sc_b.acceptance_contacts}",
                flush=True,
            )
        finally:
            sess_b.close()
    finally:
        if local_server is not None:
            local_server.shutdown()
    return scores


def _run_absent_suite(
    suite: dict[str, Any],
    *,
    out_dir: Path,
    brain_mode: str,
    domain_id: int,
    cloud_url: str,
    cloud_token: str,
    cloud_model: str,
) -> list[LegScore]:
    sdir = out_dir / suite["id"]
    maps_dir = sdir / "maps"
    trace_dir = sdir / "nav_traces"
    xml_path = _build_scene_xml(sdir / "scene_absent.xml", suite["objects"])

    local_server = None
    local_brain = None
    eff_url, eff_token = cloud_url, cloud_token
    if brain_mode == "vision_local":
        local_brain = VisionLocalBrainServer(sdir / "vision_proof")
        local_server, port = _start_local_brain_server(local_brain)
        eff_url = f"http://127.0.0.1:{port}/v1beta/openai"
        eff_token = "bench-local-token"

    sess = MujocoPureRustSession(
        run_dir=sdir,
        maps_dir=maps_dir,
        map_id=suite["map_id"],
        xml_path=xml_path,
        start_xyz=suite["start"],
        start_yaw_deg=suite["start_yaw_deg"],
        duration_s=suite["duration_s"],
        domain_id=domain_id,
        cloud_gateway_url=eff_url,
        cloud_token=eff_token,
        cloud_model=cloud_model,
        trace_dir=trace_dir,
    )
    try:
        print(f"[bench:{suite['id']}] Starting absent-target negative control...", flush=True)
        sess.wait_ready()
        _, created = _http_json("POST", f"{sess.base_url}/api/v1/agent/conversations?bot_id=bench", {})
        cid = str(created["conversation_id"])
        leg = suite["leg"]
        if local_brain is not None:
            local_brain.reset_leg_state(search_waypoints=[])
        rows_0 = _read_motion_rows(sess.motion_log_path)
        start_pose = _latest_pose(sess.motion_log_path, sess.start_pose)
        snap, elapsed_s = sess.run_conversation_turn(cid, leg["leg_id"], leg["instruction_zh"], float(leg["timeout_s"]))
        rows_1 = _read_motion_rows(sess.motion_log_path)
        final_pose = _latest_pose(sess.motion_log_path, start_pose)
        seg = _segment_motion_metrics(rows_1, len(rows_0))
        tools, reply = _extract_turn_tools_and_reply(snap, leg["leg_id"])

        called_approach = any(t["tool"] == "approach_target" for t in tools)
        _, mem_q = _http_json("GET", f"{sess.base_url}/api/v1/spatial-memory?q={urllib.parse.quote(suite['absent_target']['label_zh'])}")
        fake_site = any(
            (s.get("site") or {}).get("label") != "patrol_keyframe"
            for s in (mem_q.get("sites") or [])
        )
        rejected_ok = (not called_approach) and (not fake_site) and (int(seg["acceptance_contacts"]) == 0)
        sc = LegScore(
            suite_id=suite["id"],
            leg_id=leg["leg_id"],
            kind="absent",
            instruction=leg["instruction_zh"],
            elapsed_s=elapsed_s,
            start_xy=[round(start_pose[0], 3), round(start_pose[1], 3)],
            final_xy=[round(final_pose[0], 3), round(final_pose[1], 3)],
            l_star_1_0m=None,
            l_exec_m=float(seg["path_xy_m"]),
            ne_surface_m=None,
            visible_at_end=False,
            sr_1_0m=None,
            sr_1_25m=None,
            spl_1_0m=None,
            spl_1_25m=None,
            soft_spl_1_0m=None,
            raycast_error_m=None,
            acceptance_contacts=int(seg["acceptance_contacts"]),
            absent_rejected=rejected_ok,
            tool_sequence=[t["tool"] for t in tools],
            assistant_reply=reply,
        )
        print(
            f"  -> {sc.leg_id}: absent_rejected={sc.absent_rejected} "
            f"called_approach={called_approach} fake_site={fake_site} contacts={sc.acceptance_contacts}",
            flush=True,
        )
        return [sc]
    finally:
        sess.close()
        if local_server is not None:
            local_server.shutdown()


def _aggregate_and_write_reports(scores: list[LegScore], out_dir: Path, brain_mode: str, cloud_model: str) -> dict[str, Any]:
    nav_legs = [s for s in scores if s.kind != "absent"]
    absent_legs = [s for s in scores if s.kind == "absent"]
    recall_legs = [s for s in scores if s.kind in ("recall", "dynamic_after")]
    dyn_legs = [s for s in scores if s.kind == "dynamic_after"]

    def _mean(vals: list[float]) -> float | None:
        return round(sum(vals) / len(vals), 3) if vals else None

    summary = {
        "brain_mode": brain_mode,
        "model": cloud_model if brain_mode == "live_cloud" else "vision_local_pixel_oracle",
        "total_legs": len(scores),
        "nav_legs": len(nav_legs),
        "sr_1_0m": _mean([1.0 if s.sr_1_0m else 0.0 for s in nav_legs]),
        "sr_1_25m": _mean([1.0 if s.sr_1_25m else 0.0 for s in nav_legs]),
        "spl_1_0m": _mean([s.spl_1_0m for s in nav_legs if s.spl_1_0m is not None]),
        "spl_1_25m": _mean([s.spl_1_25m for s in nav_legs if s.spl_1_25m is not None]),
        "soft_spl_1_0m": _mean([s.soft_spl_1_0m for s in nav_legs if s.soft_spl_1_0m is not None]),
        "mean_ne_m": _mean([s.ne_surface_m for s in nav_legs if s.ne_surface_m is not None]),
        "mean_raycast_err_m": _mean([s.raycast_error_m for s in nav_legs if s.raycast_error_m is not None]),
        "memory_recall_rate": _mean([1.0 if s.memory_recall_used else 0.0 for s in recall_legs]),
        "dynamic_retire_rate": _mean([1.0 if s.relocation_retired_old else 0.0 for s in dyn_legs]),
        "dynamic_refind_sr_1_0m": _mean([1.0 if s.sr_1_0m else 0.0 for s in dyn_legs]),
        "absent_reject_rate": _mean([1.0 if s.absent_rejected else 0.0 for s in absent_legs]),
        "collision_free_rate": _mean([1.0 if s.acceptance_contacts == 0 else 0.0 for s in scores]),
        "total_contacts": sum(s.acceptance_contacts for s in scores),
        "all_passed": (
            all(bool(s.sr_1_25m) for s in nav_legs)
            and all(bool(s.relocation_retired_old) for s in dyn_legs)
            and all(bool(s.absent_rejected) for s in absent_legs)
            and sum(s.acceptance_contacts for s in scores) == 0
        ),
    }

    report = {
        "schema_version": "lingtu.spatial_memory_benchmark.report.v1",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "summary": summary,
        "legs": [asdict(s) for s in scores],
    }
    (out_dir / "benchmark_report.json").write_text(
        json.dumps(report, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    lines = [
        "# LingTu Spatial-Memory Navigation Benchmark Scorecard",
        "",
        f"- **Brain**: `{summary['brain_mode']}` (`{summary['model']}`)",
        f"- **World**: `office_floor_3000m2` (MuJoCo 4.1 + ThunderV4 RL + Mid-360 LiDAR + Zenoh + pure-Rust `navd` & `lingtu_gateway`)",
        f"- **Overall Pass**: `{summary['all_passed']}`",
        "",
        "## Aggregate Metrics (LingBot-Navi / Habitat Aligned)",
        "",
        "| Metric | Value |",
        "| --- | --- |",
        f"| SR @ 1.0 m (Strict LingBot-Navi + Visible) | `{summary['sr_1_0m']}` |",
        f"| SR @ 1.25 m (Quadruped Body-Center + Visible) | `{summary['sr_1_25m']}` |",
        f"| SPL @ 1.0 m (A* Geodesic) | `{summary['spl_1_0m']}` |",
        f"| SPL @ 1.25 m (A* Geodesic) | `{summary['spl_1_25m']}` |",
        f"| SoftSPL @ 1.0 m | `{summary['soft_spl_1_0m']}` |",
        f"| Mean Navigation Error (NE) | `{summary['mean_ne_m']} m` |",
        f"| Mean 3D Raycast Error | `{summary['mean_raycast_err_m']} m` |",
        f"| 3D Memory Recall Rate | `{summary['memory_recall_rate']}` |",
        f"| Dynamic Relocation Auto-Retire Rate | `{summary['dynamic_retire_rate']}` |",
        f"| Dynamic Relocation Re-Find SR @ 1.0 m | `{summary['dynamic_refind_sr_1_0m']}` |",
        f"| Absent Target Reject Rate | `{summary['absent_reject_rate']}` |",
        f"| Collision-Free Rate | `{summary['collision_free_rate']}` (`{summary['total_contacts']}` contacts) |",
        "",
        "## Per-Leg Breakdown",
        "",
        "| Suite | Leg | Kind | SR@1.0m | SR@1.25m | NE (m) | L* (m) | L_exec (m) | SPL@1.0m | Raycast Err | MemRecall | Retired | AbsentOK | Contacts | Time (s) |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for s in scores:
        lines.append(
            f"| `{s.suite_id}` | `{s.leg_id}` | `{s.kind}` | `{s.sr_1_0m}` | `{s.sr_1_25m}` | "
            f"`{s.ne_surface_m}` | `{s.l_star_1_0m}` | `{s.l_exec_m}` | `{s.spl_1_0m}` | "
            f"`{s.raycast_error_m}` | `{s.memory_recall_used}` | `{s.relocation_retired_old}` | "
            f"`{s.absent_rejected}` | `{s.acceptance_contacts}` | `{s.elapsed_s}` |"
        )
    (out_dir / "SCORECARD.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return report


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--suites", default="all", help="Comma-separated suite IDs or 'all'")
    parser.add_argument("--brain", choices=["vision_local", "live_cloud"], default="vision_local")
    parser.add_argument("--cloud-url", default=os.environ.get("DOSO_VOICE_GATEWAY_URL", ""))
    parser.add_argument(
        "--cloud-token",
        default=os.environ.get("DOSO_VOICE_GATEWAY_TOKEN") or os.environ.get("GEMINI_API_KEY") or "",
    )
    parser.add_argument("--cloud-model", default=os.environ.get("DOSO_NAV_LLM_MODEL", "gemini-2.5-flash"))
    parser.add_argument("--domain-id-base", type=int, default=200)
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=ROOT / "build" / "sim_verify" / "spatial_memory_benchmark",
    )
    args = parser.parse_args()

    if args.brain == "live_cloud" and not args.cloud_url.strip():
        raise SystemExit("--brain live_cloud requires --cloud-url or DOSO_VOICE_GATEWAY_URL")

    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    wanted = None if args.suites.strip() == "all" else {s.strip() for s in args.suites.split(",") if s.strip()}

    if args.out_dir.exists():
        shutil.rmtree(args.out_dir, ignore_errors=True)
    args.out_dir.mkdir(parents=True, exist_ok=True)

    planner = OfficeFloorPlanner()
    all_scores: list[LegScore] = []
    cur_domain = int(args.domain_id_base)

    for suite in manifest["suites"]:
        if wanted is not None and suite["id"] not in wanted:
            continue
        kind = suite["kind"]
        if kind == "static":
            all_scores.extend(
                _run_static_suite(
                    suite,
                    out_dir=args.out_dir,
                    planner=planner,
                    brain_mode=args.brain,
                    domain_id=cur_domain,
                    cloud_url=args.cloud_url,
                    cloud_token=args.cloud_token,
                    cloud_model=args.cloud_model,
                )
            )
            cur_domain += 2
        elif kind == "dynamic":
            all_scores.extend(
                _run_dynamic_suite(
                    suite,
                    out_dir=args.out_dir,
                    planner=planner,
                    brain_mode=args.brain,
                    domain_id=cur_domain,
                    cloud_url=args.cloud_url,
                    cloud_token=args.cloud_token,
                    cloud_model=args.cloud_model,
                )
            )
            cur_domain += 3
        elif kind == "absent":
            all_scores.extend(
                _run_absent_suite(
                    suite,
                    out_dir=args.out_dir,
                    brain_mode=args.brain,
                    domain_id=cur_domain,
                    cloud_url=args.cloud_url,
                    cloud_token=args.cloud_token,
                    cloud_model=args.cloud_model,
                )
            )
            cur_domain += 2

    report = _aggregate_and_write_reports(all_scores, args.out_dir, args.brain, args.cloud_model)
    s = report["summary"]
    print(
        f"\n=== LINGTU SPATIAL MEMORY BENCHMARK ({s['brain_mode']}) ===\n"
        f"  passed={s['all_passed']} | SR@1.0m={s['sr_1_0m']} | SR@1.25m={s['sr_1_25m']} | "
        f"SPL@1.0m={s['spl_1_0m']} | Mean NE={s['mean_ne_m']}m | RaycastErr={s['mean_raycast_err_m']}m\n"
        f"  MemRecall={s['memory_recall_rate']} | DynRetire={s['dynamic_retire_rate']} | "
        f"DynReFind={s['dynamic_refind_sr_1_0m']} | AbsentReject={s['absent_reject_rate']} | "
        f"Contacts={s['total_contacts']}\n"
        f"  Scorecard: {args.out_dir / 'SCORECARD.md'}",
        flush=True,
    )
    return 0 if s["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
