"""Fixed 12-scenario dynamic MuJoCo 4.1.0 + YOLOv8n benchmark for Phases 2 & 3."""

from __future__ import annotations

import argparse
import base64
import json
import math
import sys
import tempfile
from pathlib import Path
from typing import Any

import cv2
import mujoco
import numpy as np
import onnxruntime as ort

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from decision.semantic_navigation.evidence_store import FrameObject
from decision.semantic_navigation.execution_critic import ExecutionCritic
from decision.semantic_navigation.guide_controller import GuideController
from decision.semantic_navigation.narration import NarrationRouter
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.semantic_navigation.verification import VerificationSample, verification_messages
from decision.semantic_navigation.world_interface import WorldInterface, render_snapshot_crop
from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from memory.modules.temporal import TemporalMemoryModule
from memory.spatial.identity import AppearanceCue, assess_site_identity
from memory.spatial.visibility import DepthView

WIDTH, HEIGHT = 720, 480
FOVY = 44.0
FX = HEIGHT / (2.0 * math.tan(math.radians(FOVY) / 2.0))
K = np.array(
    [[FX, 0.0, (WIDTH - 1) / 2.0], [0.0, FX, (HEIGHT - 1) / 2.0], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)
DEFAULT_YOLO = REPO_ROOT / "build" / "yolov8n.onnx"


def _vec(vals: list[float] | tuple[float, ...]) -> str:
    return " ".join(f"{float(v):.4f}" for v in vals)


def _mug_xml(
    pos: tuple[float, float, float],
    name: str,
    rgb: str,
    *,
    yaw_deg: float = 0.0,
    badge: str | None = None,
    badge_dir: tuple[float, float] = (0.0, -1.0),
) -> str:
    x, y, z = pos
    parts = [
        f'<body name="{name}" pos="{_vec((x, y, z))}" euler="0 0 {yaw_deg:.1f}">',
        f'<geom type="cylinder" pos="0 0 .065" size=".054 .065" rgba="{rgb} 1"/>',
        '<geom type="cylinder" pos="0 0 .129" size=".053 .002" rgba=".96 .92 .84 1"/>',
        '<geom type="cylinder" pos="0 0 .131" size=".047 .001" rgba=".18 .095 .066 1"/>',
        '<geom type="cylinder" pos="0 0 .012" size=".0541 .003" rgba=".98 .89 .77 1"/>',
    ]
    if badge:
        dx, dy = badge_dir
        norm = max(1e-6, math.hypot(dx, dy))
        ux, uy = dx / norm, dy / norm
        # Place high-contrast rectangular stripe flush on one side so rotation changes visibility.
        bx, by = 0.056 * ux, 0.056 * uy
        if abs(uy) >= abs(ux):
            size_str = ".020 .005 .022"
        else:
            size_str = ".005 .020 .022"
        parts.append(f'<geom type="box" pos="{bx:.4f} {by:.4f} .068" size="{size_str}" rgba="{badge} 1"/>')
        parts.append(f'<geom type="box" pos="{bx * 1.03:.4f} {by * 1.03:.4f} .068" size=".010 .006 .010" rgba=".98 .92 .18 1"/>')
    for i in range(12):
        a0 = math.pi * i / 12.0
        a1 = math.pi * (i + 1) / 12.0
        p0 = [0.05 + 0.043 * math.sin(a0), 0.0, 0.067 + 0.041 * math.cos(a0)]
        p1 = [0.05 + 0.043 * math.sin(a1), 0.0, 0.067 + 0.041 * math.cos(a1)]
        parts.append(f'<geom type="capsule" fromto="{_vec([*p0, *p1])}" size=".008" rgba="{rgb} 1"/>')
    parts.append("</body>")
    return "".join(parts)


def render_scene(
    *,
    eye: tuple[float, float, float],
    look_at: tuple[float, float, float],
    cups: list[dict[str, Any]] = (),
    occluder: dict[str, Any] | None = None,
    keycard: tuple[float, float, float] | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Render an offscreen MuJoCo 4.1.0 BGR+depth frame with optical camera transform."""
    e = np.array(eye, dtype=np.float64)
    t = np.array(look_at, dtype=np.float64)
    fwd = (t - e) / np.linalg.norm(t - e)
    right = np.cross(fwd, [0.0, 0.0, 1.0])
    right /= np.linalg.norm(right)
    up = np.cross(right, fwd)

    mugs_xml = "".join(
        _mug_xml(
            c["pos"],
            f"mug_{i}",
            c.get("rgb", ".77 .065 .045"),
            yaw_deg=float(c.get("yaw_deg", 0.0)),
            badge=c.get("badge"),
            badge_dir=c.get("badge_dir", (0.0, -1.0)),
        )
        for i, c in enumerate(cups)
    )
    occ_xml = ""
    if occluder is not None:
        occ_xml = (
            f'<geom name="occ" type="box" pos="{_vec(occluder["pos"])}" '
            f'size="{_vec(occluder["size"])}" rgba=".12 .28 .41 1"/>'
        )
    card_xml = ""
    if keycard is not None:
        card_xml = (
            f'<geom name="keycard" type="box" pos="{_vec(keycard)}" '
            'size=".06 .04 .005" rgba=".98 .86 .05 1"/>'
        )

    xml = f"""<mujoco>
    <visual>
      <global offwidth="{WIDTH}" offheight="{HEIGHT}"/>
      <quality shadowsize="2048" offsamples="4"/>
      <headlight ambient=".38 .38 .38" diffuse=".36 .36 .36" specular=".15 .15 .15"/>
      <map znear=".01" zfar="18"/>
    </visual>
    <worldbody>
      <light pos="-1 -2 3" dir=".35 .45 -1" diffuse=".72 .69 .64" castshadow="true"/>
      <light pos="6 -2 3" dir="-.15 .45 -1" diffuse=".66 .64 .59" castshadow="true"/>
      <camera name="cam" pos="{_vec(e.tolist())}" xyaxes="{_vec(right.tolist())} {_vec(up.tolist())}" fovy="{FOVY}"/>
      <geom type="plane" size="16 16 .05" rgba=".37 .41 .39 1"/>
      <geom type="box" pos="2 1.25 1.0" size="10 .06 2" rgba=".78 .82 .80 1"/>
      <!-- Desk A at x=0 (office desk with monitor) -->
      <geom type="box" pos="0 0 .709" size=".9 .45 .041" rgba=".71 .56 .40 1"/>
      <geom type="box" pos=".35 .26 .76" size=".17 .10 .01" rgba=".12 .14 .17 1"/>
      <geom type="box" pos=".35 .28 .82" size=".05 .02 .06" rgba=".24 .25 .26 1"/>
      <geom type="box" pos=".35 .25 1.00" size=".31 .016 .19" rgba=".13 .15 .17 1"/>
      <geom type="box" pos=".35 .23 1.00" size=".29 .003 .17" rgba=".18 .32 .37 1"/>
      <!-- Desk B at x=5.0 (kitchen table) -->
      <geom type="box" pos="5.0 0 .709" size=".9 .45 .041" rgba=".71 .56 .40 1"/>
      {occ_xml}
      {card_xml}
      {mugs_xml}
    </worldbody>
    </mujoco>"""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    optical = np.eye(4, dtype=np.float64)
    optical[:3, :3] = data.cam_xmat[0].reshape(3, 3) @ np.diag([1.0, -1.0, -1.0])
    optical[:3, 3] = data.cam_xpos[0]
    with mujoco.Renderer(model, height=HEIGHT, width=WIDTH) as renderer:
        renderer.update_scene(data, camera="cam")
        rgb = renderer.render().copy()
        renderer.enable_depth_rendering()
        depth = renderer.render().copy()
        renderer.disable_depth_rendering()
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), depth, optical


def detect_yolo_cups(
    session: ort.InferenceSession,
    bgr: np.ndarray,
    conf_th: float = 0.25,
) -> list[tuple[int, int, int, int, float]]:
    h, w = bgr.shape[:2]
    scale = min(640.0 / w, 640.0 / h)
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((640, 640, 3), 114, dtype=np.uint8)
    dw, dh = (640 - nw) // 2, (640 - nh) // 2
    canvas[dh : dh + nh, dw : dw + nw] = resized
    inp = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).transpose(2, 0, 1).astype(np.float32) / 255.0
    out = session.run(None, {session.get_inputs()[0].name: inp[None]})[0][0].T
    scores_all = out[:, 4 + 41]
    keep = np.where(scores_all >= conf_th)[0]
    boxes, scores = [], []
    for idx in keep:
        cx, cy, bw, bh = out[idx, :4]
        x0 = max(0, int((cx - 0.5 * bw - dw) / scale))
        y0 = max(0, int((cy - 0.5 * bh - dh) / scale))
        x1 = min(w, int((cx + 0.5 * bw - dw) / scale))
        y1 = min(h, int((cy + 0.5 * bh - dh) / scale))
        if x1 - x0 >= 8 and y1 - y0 >= 8:
            boxes.append([x0, y0, x1 - x0, y1 - y0])
            scores.append(float(scores_all[idx]))
    if not boxes:
        return []
    nms = cv2.dnn.NMSBoxes(boxes, scores, conf_th, 0.45)
    found = []
    for k in np.asarray(nms).ravel():
        x, y, bw, bh = boxes[int(k)]
        found.append((x, y, x + bw, y + bh, scores[int(k)]))
    return sorted(found, key=lambda b: b[0])


def project_box(
    center_xyz: tuple[float, float, float],
    half_xyz: tuple[float, float, float],
    tf: np.ndarray,
) -> tuple[int, int, int, int]:
    cx, cy, cz = center_xyz
    hx, hy, hz = half_xyz
    pts = np.array(
        [[cx + dx, cy + dy, cz + dz] for dx in (-hx, hx) for dy in (-hy, hy) for dz in (-hz, hz)],
        dtype=np.float64,
    )
    cam = (pts - tf[:3, 3]) @ tf[:3, :3]
    z = np.maximum(cam[:, 2], 0.1)
    proj = (cam @ K.T)[:, :2] / z[:, None]
    u0 = max(0, int(math.floor(float(proj[:, 0].min()))) - 4)
    v0 = max(0, int(math.floor(float(proj[:, 1].min()))) - 4)
    u1 = min(WIDTH, int(math.ceil(float(proj[:, 0].max()))) + 4)
    v1 = min(HEIGHT, int(math.ceil(float(proj[:, 1].max()))) + 4)
    return u0, v0, max(u0 + 8, min(WIDTH, u1)), max(v0 + 8, min(HEIGHT, v1))


def _observe_and_snap(
    mem: OnlineSceneMemory,
    bgr: np.ndarray,
    depth: np.ndarray,
    tf: np.ndarray,
    objs: list[FrameObject],
    *,
    ts: float,
    seq: int,
    yaw: float = math.pi / 2.0,
) -> list[dict[str, Any]]:
    cam = DepthView(depth, 1.0, K, tf, (0.2, 10.0))
    FrameObject.measure_many(objs, bgr, cam)
    changed, reviews = mem.observe_frame(objs, cam, ts=ts, sequence=seq)
    mem.record_snapshot(
        bgr,
        float(tf[0, 3]),
        float(tf[1, 3]),
        0.0,
        yaw,
        ts=ts,
        sequence=seq,
        labels=tuple(o.target.label for o in objs),
        objects=tuple(o.target for o in objs),
        regions=tuple(objs),
        reviews=reviews,
        changed=changed,
    )
    return list(reviews)


def _new_mem(tmp_dir: str, boot_id: str, map_id: str = "bench-map", epoch: int = 1):
    temporal = TemporalMemoryModule(save_dir=tmp_dir)
    temporal.start()
    mem = OnlineSceneMemory()
    mem.use_history(temporal, boot_id)
    mem.bind_context((boot_id, map_id, epoch))
    return temporal, mem


def _open_grid() -> tuple[np.ndarray, float, float]:
    return np.ones((64, 64), dtype=np.uint8), -4.0, 0.2


def _room_path_length(start_xy: tuple[float, float], ordered: list[dict[str, Any]]) -> float:
    cur = start_xy
    total = 0.0
    for f in ordered:
        nxt = (float(f["x"]), float(f["y"]))
        total += math.hypot(nxt[0] - cur[0], nxt[1] - cur[1])
        cur = nxt
        if f.get("is_goal"):
            break
    return total


def run_benchmark(yolo_path: Path = DEFAULT_YOLO) -> dict[str, Any]:
    yolo = ort.InferenceSession(str(yolo_path), providers=["CPUExecutionProvider"])
    scenarios: list[dict[str, Any]] = []

    def record(sid: str, group: str, passed: bool, detail: dict[str, Any]) -> None:
        scenarios.append({"id": sid, "group": group, "passed": bool(passed), **detail})

    clearance_fp = 0
    clearance_fn = 0
    clearance_total_empty = 0
    clearance_total_blocked = 0

    with tempfile.TemporaryDirectory() as root:
        # S01: 1.18m overhead empty desk clearance -> clear.
        mem = OnlineSceneMemory()
        bgr1, d1, tf1 = render_scene(eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.05, 0.85), cups=[{"pos": (0.0, 0.0, 0.75)}])
        det1 = detect_yolo_cups(yolo, bgr1)
        obj1 = FrameObject(ObjectTarget("c1", "cup", (0.0, 0.0, 0.815)), det1[0][4] if det1 else 0.9, det1[0][:4] if det1 else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf1), colour="red")
        _observe_and_snap(mem, bgr1, d1, tf1, [obj1], ts=1.0, seq=1)
        bgr1b, d1b, tf1b = render_scene(eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.05, 0.85), cups=[])
        rev1 = _observe_and_snap(mem, bgr1b, d1b, tf1b, [], ts=2.0, seq=2)
        s01_state = rev1[0]["state"] if rev1 else "none"
        clearance_total_empty += 1
        if s01_state != "clear":
            clearance_fn += 1
        record("S01_overhead_empty_desk", "clearance", s01_state == "clear" and len(det1) >= 1, {"state": s01_state, "yolo_cups": len(det1)})

        # S02: genuine foreground occluder -> blocked (zero FP).
        mem = OnlineSceneMemory()
        obj2 = FrameObject(ObjectTarget("c2", "cup", (0.0, 0.0, 0.815)), 0.9, det1[0][:4] if det1 else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf1), colour="red")
        _observe_and_snap(mem, bgr1, d1, tf1, [obj2], ts=1.0, seq=1)
        bgr2, d2, tf2 = render_scene(
            eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.05, 0.85), cups=[],
            occluder={"pos": (0.0, -0.45, 0.92), "size": (0.45, 0.03, 0.25)},
        )
        rev2 = _observe_and_snap(mem, bgr2, d2, tf2, [], ts=2.0, seq=2)
        s02_state = rev2[0]["state"] if rev2 else "none"
        clearance_total_blocked += 1
        if s02_state == "clear":
            clearance_fp += 1
        record("S02_foreground_occluder", "clearance", s02_state == "blocked", {"state": s02_state})

        # S03: partial occluder -> partial or blocked (zero FP).
        mem = OnlineSceneMemory()
        obj3 = FrameObject(ObjectTarget("c3", "cup", (0.0, 0.0, 0.815)), 0.9, det1[0][:4] if det1 else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf1), colour="red")
        _observe_and_snap(mem, bgr1, d1, tf1, [obj3], ts=1.0, seq=1)
        bgr3, d3, tf3 = render_scene(
            eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.05, 0.85), cups=[],
            occluder={"pos": (0.04, -0.45, 0.92), "size": (0.045, 0.03, 0.25)},
        )
        rev3 = _observe_and_snap(mem, bgr3, d3, tf3, [], ts=2.0, seq=2)
        s03_state = rev3[0]["state"] if rev3 else "none"
        clearance_total_blocked += 1
        if s03_state == "clear":
            clearance_fp += 1
        record("S03_partial_occluder", "clearance", s03_state in {"partial", "blocked"}, {"state": s03_state})

        # S04: relocated object -> old site clear, new site seen.
        mem = OnlineSceneMemory()
        obj4 = FrameObject(ObjectTarget("c4", "cup", (0.0, 0.0, 0.815)), 0.9, det1[0][:4] if det1 else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf1), colour="red")
        _observe_and_snap(mem, bgr1, d1, tf1, [obj4], ts=1.0, seq=1)
        rev4 = _observe_and_snap(mem, bgr1b, d1b, tf1b, [], ts=2.0, seq=2)
        bgr4b, d4b, tf4b = render_scene(eye=(5.0, -1.05, 1.18), look_at=(5.0, 0.05, 0.85), cups=[{"pos": (4.85, 0.0, 0.75)}])
        det4b = detect_yolo_cups(yolo, bgr4b)
        obj4b = FrameObject(ObjectTarget("c4b", "cup", (4.85, 0.0, 0.815)), det4b[0][4] if det4b else 0.9, det4b[0][:4] if det4b else project_box((4.85, 0.0, 0.815), (0.06, 0.06, 0.065), tf4b), colour="red")
        _observe_and_snap(mem, bgr4b, d4b, tf4b, [obj4b], ts=3.0, seq=3)
        old_s = rev4[0]["state"] if rev4 else "none"
        clearance_total_empty += 1
        if old_s != "clear":
            clearance_fn += 1
        hist4 = mem.location_history("cup")
        s04_ok = old_s == "clear" and any(r["state"] == "seen" for r in hist4) and any(r["state"] == "clear" for r in hist4)
        record("S04_relocated_old_clear", "clearance", s04_ok, {"old_state": old_s, "sites": len(hist4)})

        # S05: rotated badged mug across 3 azimuths on Desk B persisted in SQLite, RAM wiped & reloaded.
        s05_dir = str(Path(root) / "s05")
        t5, mem5 = _new_mem(s05_dir, "b1", "map-s05")
        mug_cfg = {"pos": (5.0, 0.0, 0.75), "badge": ".02 .10 .95"}
        obs_angles = [
            ((5.0, -1.05, 1.05), math.pi / 2.0, 10.0, 1),     # front (badge visible)
            ((3.95, 0.0, 1.05), 0.0, 11.0, 2),                # side (-90 deg)
            ((5.0, 1.05, 1.05), -math.pi / 2.0, 12.0, 3),     # back (180 deg, plain)
        ]
        site_a = ""
        single_cues: list[AppearanceCue] = []
        for eye_p, yaw_p, ts_p, seq_p in obs_angles:
            bgr_p, d_p, tf_p = render_scene(eye=eye_p, look_at=(5.0, 0.0, 0.82), cups=[mug_cfg])
            det_p = detect_yolo_cups(yolo, bgr_p)
            box_p = det_p[0][:4] if det_p else project_box((5.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf_p)
            obj_p = FrameObject(ObjectTarget("m5", "cup", (5.0, 0.0, 0.815)), det_p[0][4] if det_p else 0.9, box_p, colour="red")
            _observe_and_snap(mem5, bgr_p, d_p, tf_p, [obj_p], ts=ts_p, seq=seq_p, yaw=yaw_p)
            single_cues.append(AppearanceCue(obj_p.lab_hist, obj_p.patches, None, obj_p.colour))
            site_a = site_a or obj_p.site
        # Clear old Desk B before relocation.
        bgr5_clr, d5_clr, tf5_clr = render_scene(eye=(5.0, -1.05, 1.18), look_at=(5.0, 0.05, 0.85), cups=[])
        _observe_and_snap(mem5, bgr5_clr, d5_clr, tf5_clr, [], ts=20.0, seq=4)
        saved_bins = mem5._prototypes.bins_for(site_a)
        events_a = mem5._site_events(sites={site_a}).get(site_a, [])
        t5.stop()

        # Reload fresh memory (simulates process restart).
        t5b, mem5b = _new_mem(s05_dir, "b2", "map-s05")
        reloaded_bins = mem5b._prototypes.bins_for(site_a)
        # Re-observe same badged mug relocated to Desk A and rotated 180 deg (badge hidden on back).
        bgr5_new, d5_new, tf5_new = render_scene(
            eye=(0.0, -1.05, 1.05), look_at=(0.0, 0.0, 0.82),
            cups=[{"pos": (0.0, 0.0, 0.75), "badge": ".02 .10 .95", "yaw_deg": 180.0}],
        )
        det5_new = detect_yolo_cups(yolo, bgr5_new)
        box5_new = det5_new[0][:4] if det5_new else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf5_new)
        obj5_new = FrameObject(ObjectTarget("m5b", "cup", (0.0, 0.0, 0.815)), det5_new[0][4] if det5_new else 0.9, box5_new, colour="red")
        _observe_and_snap(mem5b, bgr5_new, d5_new, tf5_new, [obj5_new], ts=30.0, seq=5)
        verdict5 = mem5b.assess_sites(site_a, obj5_new.site)
        events_b = mem5b._site_events(sites={obj5_new.site}).get(obj5_new.site, [])
        new_cue = AppearanceCue(obj5_new.lab_hist, obj5_new.patches, None, obj5_new.colour)
        sv5 = assess_site_identity(events_a, events_b, single_cues[0], new_cue)
        t5b.stop()
        s05_ok = len(reloaded_bins) >= 2 and reloaded_bins == saved_bins and verdict5["state"] in {"relocated_candidate", "uncertain_lookalike"} and (verdict5.get("patch_mnn_frac") or 0.0) >= 0.35
        record("S05_rotated_mug_restart", "identity", s05_ok, {
            "saved_bins": saved_bins,
            "reloaded_bins": reloaded_bins,
            "verdict": verdict5["state"],
            "patch_mnn_frac": verdict5.get("patch_mnn_frac"),
            "patch_mnn_sim": verdict5.get("patch_mnn_sim"),
            "singleview_verdict": sv5.state,
            "singleview_patch_mnn_frac": sv5.patch_mnn_frac,
            "singleview_passed": sv5.state == "relocated_candidate",
        })

        # S06: co-visible dual red mugs -> distinct_co_visible (is_proven=True).
        mem6 = OnlineSceneMemory()
        bgr6, d6, tf6 = render_scene(
            eye=(5.0, -1.05, 1.18), look_at=(5.0, 0.05, 0.85),
            cups=[{"pos": (4.80, 0.0, 0.75)}, {"pos": (5.22, 0.0, 0.75)}],
        )
        det6 = detect_yolo_cups(yolo, bgr6)
        boxes6 = [b[:4] for b in det6[:2]] if len(det6) >= 2 else [
            project_box((4.80, 0.0, 0.815), (0.06, 0.06, 0.065), tf6),
            project_box((5.22, 0.0, 0.815), (0.06, 0.06, 0.065), tf6),
        ]
        objs6 = [
            FrameObject(ObjectTarget("d6a", "cup", (4.80, 0.0, 0.815)), 0.9, boxes6[0], colour="red"),
            FrameObject(ObjectTarget("d6b", "cup", (5.22, 0.0, 0.815)), 0.9, boxes6[1], colour="red"),
        ]
        _observe_and_snap(mem6, bgr6, d6, tf6, objs6, ts=1.0, seq=1)
        v6 = mem6.assess_sites(objs6[0].site, objs6[1].site)
        record("S06_covisible_dual_mugs", "identity", v6["state"] == "distinct_co_visible" and v6["is_proven"] is True, {"verdict": v6["state"], "is_proven": v6["is_proven"]})

        # S07: red mug swapped for blue mug at same site -> distinct appearance / appearance_changed.
        mem7 = OnlineSceneMemory()
        obj7a = FrameObject(ObjectTarget("c7a", "cup", (0.0, 0.0, 0.815)), 0.9, det1[0][:4] if det1 else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf1), colour="red")
        _observe_and_snap(mem7, bgr1, d1, tf1, [obj7a], ts=1.0, seq=1)
        bgr7b, d7b, tf7b = render_scene(eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.05, 0.85), cups=[{"pos": (0.0, 0.0, 0.75), "rgb": ".08 .22 .82"}])
        det7b = detect_yolo_cups(yolo, bgr7b)
        obj7b = FrameObject(ObjectTarget("c7b", "cup", (0.0, 0.0, 0.815)), 0.9, det7b[0][:4] if det7b else project_box((0.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf7b), colour="blue")
        rev7 = _observe_and_snap(mem7, bgr7b, d7b, tf7b, [obj7b], ts=2.0, seq=2)
        v7 = mem7.assess_sites(obj7a.site, obj7b.site) if obj7b.site != obj7a.site else {"state": "appearance_changed" if any(r["state"] == "appearance_changed" for r in rev7) else "same"}
        s07_ok = any(r["state"] == "appearance_changed" for r in rev7) or v7["state"] == "distinct_appearance"
        record("S07_swapped_color_mug", "identity", s07_ok, {"reviews": [r["state"] for r in rev7], "verdict": v7["state"]})

        # S08: ambiguity-driven unseen-side NBV reveals hidden badge on Desk B (no monitor behind).
        mem8 = OnlineSceneMemory()
        cup8_back = {"pos": (5.0, 0.0, 0.75), "badge": ".02 .10 .95", "badge_dir": (0.0, 1.0)}
        bgr8_front, d8_front, tf8_front = render_scene(eye=(5.0, -1.05, 1.05), look_at=(5.0, 0.0, 0.82), cups=[cup8_back])
        det8_f = detect_yolo_cups(yolo, bgr8_front)
        obj8_f = FrameObject(ObjectTarget("c8", "cup", (5.0, 0.0, 0.815)), 0.9, det8_f[0][:4] if det8_f else project_box((5.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf8_front), colour="red")
        _observe_and_snap(mem8, bgr8_front, d8_front, tf8_front, [obj8_f], ts=1.0, seq=1)
        grid8, origin8, res8 = np.ones((128, 128), dtype=np.uint8), -2.0, 0.125
        nbv8 = mem8.propose_disambiguation_views(obj8_f.site, grid8, origin8, res8, (5.0, -1.05))
        top8 = nbv8[0] if nbv8 else None
        sep_deg = 0.0
        badge_px_f = 0
        badge_px_n = 0

        def _blue_px(img: np.ndarray, box: tuple[int, int, int, int]) -> int:
            x0, y0, x1, y1 = box
            roi = img[y0:y1, x0:x1]
            if not roi.size:
                return 0
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            return int(np.count_nonzero((hsv[:, :, 0] >= 95) & (hsv[:, :, 0] <= 135) & (hsv[:, :, 1] >= 120) & (hsv[:, :, 2] >= 60)))

        badge_px_f = _blue_px(bgr8_front, obj8_f.box)
        if top8 is not None:
            v_old = np.array([0.0, -1.05])
            v_new = np.array([top8["x"] - 5.0, top8["y"]])
            cos_t = float(np.clip(np.dot(v_old, v_new) / (np.linalg.norm(v_old) * np.linalg.norm(v_new) + 1e-8), -1.0, 1.0))
            sep_deg = round(math.degrees(math.acos(cos_t)), 1)
            bgr8_nbv, d8_nbv, tf8_nbv = render_scene(eye=(top8["x"], top8["y"], 1.05), look_at=(5.0, 0.0, 0.82), cups=[cup8_back])
            det8_n = detect_yolo_cups(yolo, bgr8_nbv)
            obj8_n = FrameObject(ObjectTarget("c8n", "cup", (5.0, 0.0, 0.815)), 0.9, det8_n[0][:4] if det8_n else project_box((5.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf8_nbv), colour="red")
            _observe_and_snap(mem8, bgr8_nbv, d8_nbv, tf8_nbv, [obj8_n], ts=2.0, seq=2, yaw=top8["yaw"])
            badge_px_n = _blue_px(bgr8_nbv, obj8_n.box)
        s08_ok = (
            top8 is not None
            and top8["requires_authorization"] is True
            and sep_deg >= 90.0
            and badge_px_f == 0
            and badge_px_n >= 100
            and len(mem8._prototypes.bins_for(obj8_f.site)) >= 2
        )
        record("S08_ambiguity_nbv_unseen_side", "identity", s08_ok, {"sep_deg": sep_deg, "bins": mem8._prototypes.bins_for(obj8_f.site), "badge_px_front": badge_px_f, "badge_px_nbv": badge_px_n, "auth_required": bool(top8 and top8["requires_authorization"])})

        # S09: room prior + cleared-site suppression vs nearest-frontier baseline.
        mem9 = OnlineSceneMemory()
        mem9.observe_landmark("bed", (-3.0, 0.0, 0.5), 0.95)
        mem9.observe_landmark("bed", (-3.0, 0.0, 0.5), 0.95)
        mem9.observe_landmark("refrigerator", (6.0, 0.0, 0.9), 0.95)
        mem9.observe_landmark("refrigerator", (6.0, 0.0, 0.9), 0.95)
        obj9 = FrameObject(ObjectTarget("c9", "cup", (-2.6, 0.0, 0.815)), 0.9, (100, 100, 160, 160), colour="red")
        _observe_and_snap(mem9, bgr1, d1, tf1, [obj9], ts=1.0, seq=1)
        frontiers9 = [
            {"id": "f_bed", "x": -2.5, "y": 0.0, "score": 1.0, "distance_m": 2.5, "is_goal": False},
            {"id": "f_bath", "x": 2.8, "y": 0.0, "score": 1.0, "distance_m": 2.8, "is_goal": False},
            {"id": "f_kitchen", "x": 6.0, "y": 0.0, "score": 1.0, "distance_m": 6.0, "is_goal": True},
        ]
        # Clear bedroom wrong lead? Actually test room prior directly for microwave -> kitchen.
        baseline9 = sorted(frontiers9, key=lambda f: f["distance_m"])
        ranked9 = mem9.rank_frontiers_with_memory(frontiers9, "microwave", now_ts=5.0)
        base_dist9 = _room_path_length((0.0, 0.0), baseline9)
        mem_dist9 = _room_path_length((0.0, 0.0), ranked9)
        savings9 = round((base_dist9 - mem_dist9) / max(1e-6, base_dist9), 3)
        record("S09_room_and_clear_prior", "exploration", ranked9[0]["id"] == "f_kitchen" and savings9 > 0.0, {"first": ranked9[0]["id"], "base_m": round(base_dist9, 2), "mem_m": round(mem_dist9, 2), "savings": savings9})

        # S10: relation anchor prior ("monitor旁边的cup") across 3 desks.
        mem10 = OnlineSceneMemory()
        mem10.observe_landmark("monitor", (7.0, 0.0, 1.0), 0.98)
        mem10.observe_landmark("monitor", (7.0, 0.0, 1.0), 0.98)
        frontiers10 = [
            {"id": "desk_left", "x": -3.0, "y": 0.0, "score": 1.0, "distance_m": 3.0, "is_goal": False},
            {"id": "desk_mid", "x": 0.0, "y": 4.0, "score": 1.0, "distance_m": 4.0, "is_goal": False},
            {"id": "desk_mon", "x": 7.0, "y": 0.0, "score": 1.0, "distance_m": 7.0, "is_goal": True},
        ]
        baseline10 = sorted(frontiers10, key=lambda f: f["distance_m"])
        ranked10 = mem10.rank_frontiers_with_memory(frontiers10, "monitor旁边的cup", now_ts=5.0)
        base_dist10 = _room_path_length((0.0, 0.0), baseline10)
        mem_dist10 = _room_path_length((0.0, 0.0), ranked10)
        savings10 = round((base_dist10 - mem_dist10) / max(1e-6, base_dist10), 3)
        record("S10_relation_anchor_prior", "exploration", ranked10[0]["id"] == "desk_mon" and savings10 > 0.0, {"first": ranked10[0]["id"], "base_m": round(base_dist10, 2), "mem_m": round(mem_dist10, 2), "savings": savings10})

        # S11: multi-room companion guide + proactive narration + mid-tour QA + critic + YOLOv8n arrival check.
        s11_dir = str(Path(root) / "s11")
        t11, mem11 = _new_mem(s11_dir, "b1", "map-s11")
        mem11._places.upsert_zone("office", (0.0, 0.0), ("desk", "monitor"), ts=1.0, snapshot_id="s1")
        mem11._places.upsert_zone("corridor", (2.5, 0.0), ("doorway",), ts=2.0, snapshot_id="s2")
        mem11._places.upsert_zone("kitchen", (5.0, 0.0), ("cup", "sink"), ts=3.0, snapshot_id="s3")
        mem11.remember_place("茶水间", (5.0, 0.0, 0.0), room="kitchen", ts=4.0)
        t11.stop()
        t11b, mem11b = _new_mem(s11_dir, "b2", "map-s11")
        pacing_calls: list[str] = []
        guide = GuideController(
            narration_router=NarrationRouter(min_interval_s=0.0, min_move_m=0.0),
            critic=ExecutionCritic(target_recede_m=0.35),
            pause_fn=lambda tid, _r: pacing_calls.append(f"pause:{tid}"),
            resume_fn=lambda tid, _r: pacing_calls.append(f"resume:{tid}"),
            speed_fn=lambda tid, spd, _r: pacing_calls.append(f"speed:{tid}:{spd}"),
        )
        gstate = guide.start_guide("带我去茶水间", mem11b, (0.0, 0.0, 0.0, 0.0), task_id="nav-s11", ts=10.0)
        c1 = guide.step_escort((0.2, 0.0, 0.0, 0.0), ts=11.0, memory=mem11b, companion_distance_m=1.0)
        c2 = guide.step_escort((2.5, 0.0, 0.0, 0.0), ts=15.0, memory=mem11b, companion_distance_m=4.2)  # pause
        qa11 = guide.handle_reactive_qa("办公区有什么", memory=mem11b)
        c3 = guide.step_escort((2.6, 0.0, 0.0, 0.0), ts=19.0, memory=mem11b, companion_distance_m=1.1)  # resume
        c4 = guide.step_escort((1.2, 0.0, 0.0, math.pi), ts=23.0, memory=mem11b, companion_distance_m=1.0)  # critic alert
        c5 = guide.step_escort((4.9, 0.0, 0.0, 0.0), ts=28.0, memory=mem11b, companion_distance_m=1.0)
        bgr11, _, _ = render_scene(eye=(5.0, -1.05, 1.18), look_at=(5.0, 0.05, 0.85), cups=[{"pos": (5.0, 0.0, 0.75)}])
        det11 = detect_yolo_cups(yolo, bgr11)
        arr_cue = guide.mark_arrived((4.9, 0.0, 0.0, 0.0), confirmed=len(det11) >= 1, ts=30.0)
        t11b.stop()
        all_texts = [c.text for c in gstate.cues]
        s11_ok = (
            "pause:nav-s11" in pacing_calls
            and "resume:nav-s11" in pacing_calls
            and qa11["active_task_id"] == "nav-s11"
            and qa11["active_task_preserved"] is True
            and len(gstate.critic_alerts) >= 1
            and arr_cue is not None
            and len(det11) >= 1
            and len(all_texts) == len(set(all_texts))
            and not any(k in c1 for k in ("cmd_vel", "vx", "wz"))
            and bool(c2["cues"]) and bool(c3["cues"]) and bool(c4["alerts"]) and c5["arrival_pose"] is not None
        )
        record("S11_multiroom_guide_loop", "guide_and_retro", s11_ok, {
            "pacing_calls": pacing_calls,
            "cues": len(all_texts),
            "critic_alerts": len(gstate.critic_alerts),
            "qa_preserved": qa11["active_task_preserved"],
            "yolo_arrival_cups": len(det11),
        })

        # S12: support-surface 640px hi-res crop survives restart and retains unlabelled yellow keycard.
        s12_dir = str(Path(root) / "s12")
        t12, mem12 = _new_mem(s12_dir, "b1", "map-s12")
        bgr12, d12, tf12 = render_scene(eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.0, 0.78), cups=[], keycard=(-0.15, -0.05, 0.755))
        desk_box = project_box((0.0, 0.0, 0.75), (0.85, 0.42, 0.08), tf12)
        desk_obj = FrameObject(ObjectTarget("d12", "desk", (0.0, 0.0, 0.709)), 0.99, desk_box)
        _observe_and_snap(mem12, bgr12, d12, tf12, [desk_obj], ts=100.0, seq=1)
        t12.stop()

        t12b, mem12b = _new_mem(s12_dir, "b2", "map-s12")
        retro = mem12b.recall("yellow keycard", support_surfaces=True)
        yellow_px = 0
        crop_size = [0, 0]
        s12_snap_id = ""
        if retro["views"]:
            crop_size = retro["views"][0]["size"]
            s12_snap_id = str(retro["views"][0]["snapshot_id"])
            raw_b64 = retro["image_data_urls"][0].split(",", 1)[1]
            crop = cv2.imdecode(np.frombuffer(base64.b64decode(raw_b64), np.uint8), cv2.IMREAD_COLOR)
            if crop is not None:
                hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
                yellow_px = int(np.count_nonzero((hsv[:, :, 0] >= 18) & (hsv[:, :, 0] <= 38) & (hsv[:, :, 1] >= 120) & (hsv[:, :, 2] >= 120)))
        s12_ok = bool(retro["views"]) and max(crop_size) > 320 and yellow_px >= 40
        record("S12_support_hires_retro_recall", "guide_and_retro", s12_ok, {"crop_size": crop_size, "yellow_px": yellow_px})

        # S13: compound room + colour + relation target resolution across 3 mugs.
        mem13 = OnlineSceneMemory()
        mem13._places.upsert_zone("office", (0.0, 0.0), ("desk", "monitor"), ts=1.0, snapshot_id="s13_o")
        mem13._places.upsert_zone("kitchen", (5.0, 0.0), ("desk", "cup"), ts=2.0, snapshot_id="s13_k")
        bgr13_o, d13_o, tf13_o = render_scene(
            eye=(0.0, -1.05, 1.18), look_at=(0.0, 0.05, 0.85),
            cups=[{"pos": (0.05, 0.05, 0.75)}, {"pos": (-0.45, 0.05, 0.75), "rgb": ".08 .22 .82"}],
        )
        objs13_o = [
            FrameObject(ObjectTarget("m13", "monitor", (0.35, 0.25, 1.00)), 0.98, project_box((0.35, 0.25, 1.00), (0.31, 0.02, 0.19), tf13_o)),
            FrameObject(ObjectTarget("c13r", "cup", (0.05, 0.05, 0.815)), 0.92, project_box((0.05, 0.05, 0.815), (0.06, 0.06, 0.065), tf13_o), colour="red"),
            FrameObject(ObjectTarget("c13b", "cup", (-0.45, 0.05, 0.815)), 0.92, project_box((-0.45, 0.05, 0.815), (0.06, 0.06, 0.065), tf13_o), colour="blue"),
        ]
        _observe_and_snap(mem13, bgr13_o, d13_o, tf13_o, objs13_o, ts=10.0, seq=1)
        bgr13_k, d13_k, tf13_k = render_scene(
            eye=(5.0, -1.05, 1.18), look_at=(5.0, 0.05, 0.85),
            cups=[{"pos": (5.0, 0.0, 0.75)}],
        )
        obj13_k = FrameObject(ObjectTarget("c13k", "cup", (5.0, 0.0, 0.815)), 0.92, project_box((5.0, 0.0, 0.815), (0.06, 0.06, 0.065), tf13_k), colour="red")
        _observe_and_snap(mem13, bgr13_k, d13_k, tf13_k, [obj13_k], ts=20.0, seq=2)

        r_kit = mem13.resolve_target("茶水间红杯")
        r_blue = mem13.resolve_target("办公室蓝杯")
        r_rel = mem13.resolve_target("办公室显示器旁边的红杯")
        s13_ok = (
            r_kit["status"] == "resolved_exact" and r_kit["best"]["site"] == obj13_k.site and r_kit["clarity_score"] >= 0.85
            and r_blue["status"] == "resolved_exact" and r_blue["best"]["site"] == objs13_o[2].site and r_blue["clarity_score"] >= 0.85
            and r_rel["status"] == "resolved_exact" and r_rel["best"]["site"] == objs13_o[1].site and r_rel["clarity_score"] >= 0.85
        )
        record("S13_compound_room_colour_relation", "target_clarity", s13_ok, {
            "kitchen_clarity": r_kit["clarity_score"],
            "blue_clarity": r_blue["clarity_score"],
            "rel_clarity": r_rel["clarity_score"],
            "kitchen_site_ok": bool(r_kit["best"] and r_kit["best"]["site"] == obj13_k.site),
            "blue_site_ok": bool(r_blue["best"] and r_blue["best"]["site"] == objs13_o[2].site),
            "rel_site_ok": bool(r_rel["best"] and r_rel["best"]["site"] == objs13_o[1].site),
        })

        # S14: ambiguous red mug across two rooms triggers clarification, refined query resolves cleanly.
        r_amb = mem13.resolve_target("红杯")
        g_amb = GuideController().anchor_destination("找红杯", mem13, (0.0, -1.5, 0.0, 0.0))
        r_ref = mem13.resolve_target("显示器旁边的红杯")
        g_ref = GuideController().anchor_destination("找显示器旁边的红杯", mem13, (0.0, -1.5, 0.0, 0.0))
        s14_ok = (
            r_amb["status"] == "ambiguous"
            and r_amb["clarity_score"] < 0.65
            and len(r_amb["alternatives"]) >= 1
            and r_amb["clarification"] is not None
            and len(r_amb["clarification"]["options"]) >= 2
            and g_amb.needs_clarification is True
            and r_ref["status"] == "resolved_exact"
            and r_ref["clarity_score"] >= 0.85
            and g_ref.needs_clarification is False
        )
        record("S14_ambiguous_target_disambiguation", "target_clarity", s14_ok, {
            "amb_status": r_amb["status"],
            "amb_clarity": r_amb["clarity_score"],
            "options": r_amb["clarification"]["options"] if r_amb["clarification"] else [],
            "ref_status": r_ref["status"],
            "ref_clarity": r_ref["clarity_score"],
        })

        # S15: stored hi-res keycard sub-crop zoom via WorldInterface + verification reticle/upscale clarity.
        wi = WorldInterface(lambda: mem12b)
        kx0, ky0, kx1, ky1 = project_box((-0.15, -0.05, 0.755), (0.06, 0.04, 0.01), tf12)
        keycard_norm = [
            round(kx0 / WIDTH * 1000.0, 1),
            round(ky0 / HEIGHT * 1000.0, 1),
            round(kx1 / WIDTH * 1000.0, 1),
            round(ky1 / HEIGHT * 1000.0, 1),
        ]
        panel_hi, meta_hi = wi.inspect_view(None, source=s12_snap_id, bbox_norm=keycard_norm)
        snap12 = mem12b.get_snapshot(s12_snap_id)
        t12b.stop()
        psnr_gain_db = 0.0
        mae_hi = 0.0
        mae_th = 0.0
        px_gain = 1.0
        if panel_hi is not None and snap12 is not None:
            panel_th, _ = render_snapshot_crop(snap12.bgr, keycard_norm, title="thumb")
            panel_gt, _ = render_snapshot_crop(bgr12, keycard_norm, title="gt")
            tile_hi = panel_hi[28:236, 324:636]
            tile_th = panel_th[28:236, 324:636]
            tile_gt = panel_gt[28:236, 324:636]
            psnr_gain_db = round(float(cv2.PSNR(tile_gt, tile_hi) - cv2.PSNR(tile_gt, tile_th)), 2)
            mae_hi = round(float(np.mean(np.abs(tile_gt.astype(np.float32) - tile_hi.astype(np.float32)))), 2)
            mae_th = round(float(np.mean(np.abs(tile_gt.astype(np.float32) - tile_th.astype(np.float32)))), 2)
            sub_sz = meta_hi.get("sub_crop_size") or [0, 0]
            th_w = max(1.0, (kx1 - kx0) * (snap12.bgr.shape[1] / float(WIDTH)))
            th_h = max(1.0, (ky1 - ky0) * (snap12.bgr.shape[0] / float(HEIGHT)))
            px_gain = round((sub_sz[0] * sub_sz[1]) / max(1.0, th_w * th_h), 2)
        v_sample = VerificationSample(101.0, (-0.15, -0.05, 0.755), (0.0, -1.05, 1.18), (kx0, ky0, kx1, ky1), bgr12)
        v_msgs = verification_messages(
            "find yellow keycard on desk",
            ObjectTarget("k15", "keycard", (-0.15, -0.05, 0.755)),
            v_sample,
            pad_ratio=0.18,
            min_crop_dim=224,
            target_spec={"label": "keycard", "colour": "yellow", "anchor": "desk"},
        )
        ctx_bytes = base64.b64decode(v_msgs[1]["content"][1]["image_url"]["url"].split(",", 1)[1])
        crop_bytes = base64.b64decode(v_msgs[1]["content"][2]["image_url"]["url"].split(",", 1)[1])
        ctx_dec = cv2.imdecode(np.frombuffer(ctx_bytes, np.uint8), cv2.IMREAD_COLOR)
        crop_dec = cv2.imdecode(np.frombuffer(crop_bytes, np.uint8), cv2.IMREAD_COLOR)
        if ctx_dec is not None:
            ref_ctx = cv2.resize(bgr12, (ctx_dec.shape[1], ctx_dec.shape[0]), interpolation=cv2.INTER_AREA)
            reticle_diff = float(np.mean(np.abs(ctx_dec.astype(np.float32) - ref_ctx.astype(np.float32))))
        else:
            reticle_diff = 0.0
        v_payload = json.loads(v_msgs[1]["content"][0]["text"])
        s15_ok = (
            panel_hi is not None
            and meta_hi.get("crop_source") == "stored_capture"
            and max(meta_hi.get("source_crop_size") or [0, 0]) > 320
            and px_gain >= 2.0
            and psnr_gain_db >= 6.0
            and mae_hi < mae_th
            and reticle_diff > 0.2
            and crop_dec is not None
            and max(crop_dec.shape[:2]) >= 224
            and "target_spec" in v_payload
        )
        record("S15_visual_zoom_and_verif_clarity", "target_clarity", s15_ok, {
            "crop_source": meta_hi.get("crop_source"),
            "source_crop_size": meta_hi.get("source_crop_size"),
            "sub_crop_size": meta_hi.get("sub_crop_size"),
            "pixel_area_gain": px_gain,
            "psnr_gain_db": psnr_gain_db,
            "mae_hi": mae_hi,
            "mae_th": mae_th,
            "reticle_diff": round(reticle_diff, 3),
            "verif_crop_shape": list(crop_dec.shape[:2]) if crop_dec is not None else [],
        })

    passed = sum(1 for s in scenarios if s["passed"])
    id_rows = [s for s in scenarios if s["group"] == "identity"]
    exp_rows = [s for s in scenarios if s["group"] == "exploration"]
    guide_rows = [s for s in scenarios if s["group"] == "guide_and_retro"]
    clarity_rows = [s for s in scenarios if s["group"] == "target_clarity"]
    s15_row = next((s for s in clarity_rows if s["id"] == "S15_visual_zoom_and_verif_clarity"), {})

    return {
        "mujoco_version": mujoco.__version__,
        "rust_vision_core": not is_vision_core_disabled() and load_vision_fn("patch_mnn_batch", None) is not None,
        "total": len(scenarios),
        "passed": passed,
        "status": "ALL_PASSED" if passed == len(scenarios) else "FAILED",
        "metrics": {
            "clearance": {
                "fpr": round(clearance_fp / max(1, clearance_total_blocked), 4),
                "fnr": round(clearance_fn / max(1, clearance_total_empty), 4),
            },
            "identity": {
                "multiview_accuracy": round(sum(1 for s in id_rows if s["passed"]) / max(1, len(id_rows)), 4),
                "singleview_baseline_accuracy": round(
                    sum(1 for s in id_rows if s.get("singleview_passed", s["passed"])) / max(1, len(id_rows)), 4
                ),
            },
            "exploration": {
                "avg_path_savings": round(sum(s["savings"] for s in exp_rows) / max(1, len(exp_rows)), 4),
            },
            "guide_and_retro": {
                "completion_rate": round(sum(1 for s in guide_rows if s["passed"]) / max(1, len(guide_rows)), 4),
            },
            "target_clarity": {
                "compound_accuracy": round(sum(1 for s in clarity_rows if s["passed"]) / max(1, len(clarity_rows)), 4),
                "ambiguity_detection_ok": any(s["id"] == "S14_ambiguous_target_disambiguation" and s["passed"] for s in clarity_rows),
                "visual_psnr_gain_db": float(s15_row.get("psnr_gain_db", 0.0)),
                "visual_pixel_area_gain": float(s15_row.get("pixel_area_gain", 1.0)),
            },
        },
        "scenarios": scenarios,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run 15-scenario dynamic MuJoCo 4.1.0 memory/guide benchmark")
    parser.add_argument("--out", default="build/dynamic_memory_guide_benchmark.json", help="Output JSON report path")
    parser.add_argument("--yolo", default=str(DEFAULT_YOLO), help="Path to yolov8n.onnx")
    args = parser.parse_args(argv)
    report = run_benchmark(Path(args.yolo))
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({k: v for k, v in report.items() if k != "scenarios"}, indent=2, ensure_ascii=False))
    for row in report["scenarios"]:
        mark = "PASS" if row["passed"] else "FAIL"
        print(f"[{mark}] {row['id']}: {json.dumps({k: v for k, v in row.items() if k not in ('id', 'group', 'passed')}, ensure_ascii=False)}")
    return 0 if report["status"] == "ALL_PASSED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
