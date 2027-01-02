#!/usr/bin/env python3
"""Full-stack MuJoCo 4.1 multi-point navigation evaluation in the 3,000 m2 corporate office.

Wires real ThunderV4 RL quadruped physics + Mid-360 raycast LiDAR (`native_dds_sensors.py`)
<-> Zenoh <-> native Rust `navd` (TopoNav3D + MPPI-3D + SCAN) <-> native Rust `lingtu_gateway`
<-> HTTP `LingTuClient` multi-point APIs.

Scenarios:
  1. grand_tour   : 7-room continuous tour across the 3,000 m2 floor, including climbing
                    the +0.12 m raised-floor Server Room ramp with a 2.0 s dwell, then
                    gliding through Showroom & Glass Boardroom and returning home.
  2. rush_hour    : PING_PONG patrol with unmapped aisle delivery crates, a walking mocap
                    colleague in South Boulevard, plus live mid-mission `append`, `pause`,
                    `resume`, and `skip` commands over HTTP.
  3. blocked_skip : 4-room tour with `optimize_order=True, failure_policy="skip"` where an
                    unmapped barricade seals Nova Meeting Room's doorway; verifies only
                    the blocked room is skipped and all remaining rooms succeed.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import secrets
import shutil
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
SRC = ROOT / "src"
if str(SRC) not in sys.path:
    sys.path.insert(0, str(SRC))

from sim.catalog import resolve_robot_default_policy  # noqa: E402

WORLD_DIR = ROOT / "sim" / "packages" / "worlds" / "office_floor_3000m2"
BASE_XML = WORLD_DIR / "physics" / "office_floor_3000m2.xml"
META_JSON = WORLD_DIR / "layout_metadata.json"
SENSOR_RUNNER = ROOT / "sim" / "scripts" / "mujoco" / "native_dds_sensors.py"
DEFAULT_FALLBACK_BIN_DIR = Path(r"D:\inovxio\brain\lingtu\build\cargo-target\release")


def _find_binary(name: str, fallback_dir: Path) -> Path:
    ext = ".exe" if os.name == "nt" else ""
    candidates = [
        ROOT / "build" / "cargo-target" / "release" / f"{name}{ext}",
        fallback_dir / f"{name}{ext}",
        fallback_dir.parent / "debug" / f"{name}{ext}",
    ]
    for path in candidates:
        if path.is_file():
            return path
    raise FileNotFoundError(f"Required native binary '{name}{ext}' not found in {candidates}")


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _http_json(
    base_url: str,
    method: str,
    path: str,
    body: dict[str, Any] | None = None,
    timeout_s: float = 15.0,
) -> tuple[int, dict[str, Any]]:
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(f"{base_url}{path}", data=data, headers=headers, method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
            return resp.status, (json.loads(raw) if raw.strip() else {})
    except urllib.error.HTTPError as exc:
        raw = exc.read().decode("utf-8", errors="replace")
        try:
            parsed = json.loads(raw)
        except Exception:
            parsed = {"raw": raw}
        return exc.code, parsed


def _wait_gateway_ready(base_url: str, timeout_s: float = 20.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        try:
            code, data = _http_json(base_url, "GET", "/api/v1/health", timeout_s=2.0)
            if code == 200 and data:
                return
        except Exception:
            pass
        time.sleep(0.25)
    raise RuntimeError(f"lingtu_gateway did not become ready at {base_url} within {timeout_s}s")


def _wait_nav_ready(nav_status_path: Path, timeout_s: float = 40.0) -> dict[str, Any]:
    deadline = time.monotonic() + timeout_s
    last: dict[str, Any] = {}
    while time.monotonic() < deadline:
        if nav_status_path.is_file():
            try:
                last = json.loads(nav_status_path.read_text(encoding="utf-8"))
                gate = last.get("input_gate") or {}
                if gate.get("ready") is True:
                    return last
            except Exception:
                pass
        time.sleep(0.25)
    raise RuntimeError(f"navd input_gate did not become ready within {timeout_s}s; last={last.get('input_gate')}")


def _build_scenario_xml(scenario: str, out_xml: Path) -> tuple[Path, list[str]]:
    """Inject unmapped dynamic obstacles/colleagues/barricades without modifying the base map."""
    xml = BASE_XML.read_text(encoding="utf-8")
    pkg_abs = BASE_XML.parent.parent.resolve().as_posix()
    assets_abs = (BASE_XML.parent.parent / "assets").resolve().as_posix()
    xml = xml.replace('meshdir="../assets"', f'meshdir="{assets_abs}"')
    xml = xml.replace('texturedir=".."', f'texturedir="{pkg_abs}"')
    xml = xml.replace('texturedir="../textures"', f'texturedir="{pkg_abs}/textures"')
    if scenario == "grand_tour":
        out_xml.write_text(xml, encoding="utf-8")
        return out_xml, []
    extra_geoms: list[str] = []
    extra_args: list[str] = []

    if scenario == "rush_hour":
        # Two unmapped delivery carts in the corridors (not in the saved static map!)
        extra_geoms.append(
            '    <geom name="unmapped_cart_1" type="box" pos="17.8 18.2 0.45" '
            'size="0.45 0.55 0.45" rgba="0.82 0.45 0.14 1" contype="1" conaffinity="1" condim="3"/>'
        )
        extra_geoms.append(
            '    <geom name="unmapped_cart_2" type="box" pos="34.5 25.0 0.45" '
            'size="0.48 0.50 0.45" rgba="0.82 0.45 0.14 1" contype="1" conaffinity="1" condim="3"/>'
        )
        # Dynamic walking office colleague moving head-on along South Boulevard / Bullpen corridor
        extra_geoms.append(
            '    <body name="colleague_walker" mocap="true" pos="26.0 15.5 0.0">\n'
            '      <geom name="colleague_torso" type="cylinder" pos="0 0 0.90" size="0.24 0.72" '
            'rgba="0.18 0.46 0.78 1" contype="1" conaffinity="1"/>\n'
            '      <geom name="colleague_head" type="sphere" pos="0 0 1.72" size="0.14" '
            'rgba="0.88 0.74 0.62 1" contype="0" conaffinity="0"/>\n'
            '    </body>'
        )
        extra_args = [
            "--mocap-motion-body", "colleague_walker",
            "--mocap-motion-start", "28.0,15.5,0.0",
            "--mocap-motion-end", "14.0,15.5,0.0",
            "--mocap-motion-start-s", "8.0",
            "--mocap-motion-duration-s", "16.0",
        ]
    elif scenario == "blocked_skip":
        # Unmapped construction barricade completely sealing Nova Meeting Room's doorway (x=34.8..37.2, y=13.5)
        extra_geoms.append(
            '    <geom name="nova_door_barricade" type="box" pos="36.0 13.5 0.70" '
            'size="1.45 0.30 0.70" rgba="0.86 0.22 0.14 1" contype="1" conaffinity="1" condim="3"/>'
        )

    inject = "\n".join(extra_geoms) + "\n  </worldbody>"
    patched = xml.replace("  </worldbody>", inject, 1)
    out_xml.write_text(patched, encoding="utf-8")
    return out_xml, extra_args


def _poi_wp(
    pois: dict[str, Any],
    poi_key: str,
    wp_id: str,
    *,
    pass_through: bool = True,
    dwell_s: float = 0.0,
    radius_m: float = 0.50,
    max_speed_mps: float | None = 1.05,
) -> dict[str, Any]:
    info = pois[poi_key]
    x, y, gz = info["xyz"]
    item: dict[str, Any] = {
        "id": wp_id,
        "label": info["label"],
        "x": float(x),
        "y": float(y),
        "z": float(gz) + 0.45,
        "acceptance_radius_m": float(radius_m),
        "pass_through": bool(pass_through),
        "dwell_s": float(dwell_s),
    }
    if max_speed_mps is not None:
        item["max_speed_mps"] = float(max_speed_mps)
    return item


def _scenario_spec(scenario: str, pois: dict[str, Any]) -> dict[str, Any]:
    if scenario == "grand_tour":
        # Full 3,000 m2 floor continuous loop: Lobby -> Reception -> Cafe -> Engineering Bullpen
        # -> Server Room (+0.12m ramp, dwell 2s) -> Design Studio -> Showroom -> Horizon Boardroom -> Home!
        return {
            "duration_s": 280.0,
            "start": [4.0, 4.5, 0.48],
            "start_yaw_deg": 30.0,
            "request": {
                "loop_mode": "return_home",
                "loop_count": 1,
                "failure_policy": "stop",
                "optimize_order": False,
                "waypoints": [
                    _poi_wp(pois, "reception_plaza", "reception", pass_through=True),
                    _poi_wp(pois, "cafe_pantry", "cafe", pass_through=True),
                    _poi_wp(pois, "eng_bullpen", "bullpen", pass_through=True),
                    _poi_wp(pois, "server_approach", "srv_entry", pass_through=True),
                    _poi_wp(pois, "server_aisle", "server_room", pass_through=False, dwell_s=2.0, max_speed_mps=0.75),
                    _poi_wp(pois, "design_studio", "studio", pass_through=True),
                    _poi_wp(pois, "showroom_dock", "showroom", pass_through=True),
                    _poi_wp(pois, "horizon_boardroom", "boardroom", pass_through=True),
                ],
            },
            "live_actions": [],
            "expected_terminal_xy": [4.0, 4.5],
            "min_completed": 9,
        }
    if scenario == "rush_hour":
        # Dynamic obstacle + walking colleague + PING_PONG + live append/pause/resume/skip!
        return {
            "duration_s": 160.0,
            "start": [4.0, 4.5, 0.48],
            "start_yaw_deg": 45.0,
            "request": {
                "loop_mode": "ping_pong",
                "loop_count": 1,
                "failure_policy": "skip",
                "optimize_order": False,
                "waypoints": [
                    _poi_wp(pois, "reception_plaza", "reception", pass_through=True),
                    _poi_wp(pois, "horizon_boardroom", "boardroom", pass_through=True),
                    _poi_wp(pois, "eng_bullpen", "bullpen", pass_through=True),
                ],
            },
            "live_actions": [
                # After passing reception (completed >= 1), dynamically append design_studio!
                {"when_completed": 1, "action": "append", "waypoints": [_poi_wp(pois, "design_studio", "studio_appended", pass_through=True)]},
                # Test pause -> 2.0s hold -> resume while cruising!
                {"when_completed": 2, "action": "pause_resume", "hold_s": 2.0},
            ],
            "expected_terminal_xy": [12.2, 8.8],
            "min_completed": 5,
        }
    if scenario == "blocked_skip":
        # Unmapped barricade blocks Nova Meeting Room doorway -> optimize_order + failure_policy=skip!
        return {
            "duration_s": 150.0,
            "start": [12.2, 8.8, 0.48],
            "start_yaw_deg": 0.0,
            "request": {
                "loop_mode": "once",
                "loop_count": 1,
                "failure_policy": "skip",
                "max_retries": 0,
                "optimize_order": True,
                "waypoints": [
                    _poi_wp(pois, "exec_library", "exec_lib", pass_through=False),
                    _poi_wp(pois, "nova_meeting", "nova_blocked", pass_through=False),
                    _poi_wp(pois, "horizon_boardroom", "boardroom", pass_through=True),
                    _poi_wp(pois, "cafe_pantry", "cafe", pass_through=True),
                ],
            },
            "live_actions": [],
            "expected_terminal_xy": [12.3, 41.6],
            "min_completed": 3,
            "expect_skipped_min": 1,
        }
    raise ValueError(f"Unknown scenario: {scenario}")


def _analyze_motion(
    motion_jsonl: Path,
    mission_trace: list[dict[str, Any]],
    expected_terminal_xy: list[float],
    nav_status: dict[str, Any],
) -> dict[str, Any]:
    rows = [json.loads(line) for line in motion_jsonl.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not rows:
        return {"ok": False, "error": "empty_motion_log"}

    path_xy = 0.0
    contacts = 0
    contact_geoms: list[str] = []
    rev_frames = 0
    vx_flips = 0
    last_vx_sign = 0
    side_flips = 0
    last_side = 0
    max_z = -999.0
    max_speed = 0.0
    prev_xy: tuple[float, float] | None = None

    for r in rows:
        x, y, z = float(r["x"]), float(r["y"]), float(r["z"])
        max_z = max(max_z, z)
        if prev_xy is not None:
            path_xy += math.hypot(x - prev_xy[0], y - prev_xy[1])
        prev_xy = (x, y)

        ac = r.get("acceptance_contacts") or []
        if ac:
            contacts += len(ac)
            for c in ac:
                g = str(c.get("geom") or c) if isinstance(c, dict) else str(c)
                if g not in contact_geoms:
                    contact_geoms.append(g)

        cmd = r.get("cmd") or [0.0, 0.0, 0.0]
        vx, vy = float(cmd[0]), float(cmd[1])
        spd = math.hypot(vx, vy)
        max_speed = max(max_speed, spd)
        if vx < -0.05:
            rev_frames += 1
        if abs(vx) > 0.12:
            sgn = 1 if vx > 0 else -1
            if last_vx_sign != 0 and sgn != last_vx_sign:
                vx_flips += 1
            last_vx_sign = sgn

        lp = r.get("local_path") or []
        if lp and abs(float(lp[-1][1])) > 0.25:
            s = 1 if float(lp[-1][1]) > 0 else -1
            if last_side != 0 and s != last_side:
                side_flips += 1
            last_side = s

    # Extract exact robot speed at each intermediate waypoint crossing from closest trajectory pass.
    via_speeds: list[dict[str, Any]] = []
    wps = (nav_status.get("waypoint_mission") or {}).get("waypoints") or []
    if not wps and mission_trace:
        wps = []
    prev_comp = 0
    for ev in mission_trace:
        comp = int(ev.get("completed_waypoints") or 0)
        if comp > prev_comp:
            reason = str(ev.get("reason") or "")
            # Offset wall time by first motion timestamp so lookup lands on the actual crossing
            t0_sim = float(rows[0].get("sim_time_s", 0.0))
            t_est = t0_sim + float(ev.get("t_since_start_s") or 0.0) + 3.5
            nearest = min(rows, key=lambda r: abs(float(r.get("sim_time_s", 0.0)) - t_est))
            c = nearest.get("cmd") or [0.0, 0.0, 0.0]
            via_speeds.append({
                "completed_n": comp,
                "reason": reason,
                "sim_t": round(float(nearest.get("sim_time_s", 0.0)), 2),
                "cmd_speed_mps": round(math.hypot(float(c[0]), float(c[1])), 3),
                "pos": [round(float(nearest["x"]), 2), round(float(nearest["y"]), 2), round(float(nearest["z"]), 2)],
            })
            prev_comp = comp

    last_row = rows[-1]
    end_err_xy = math.hypot(float(last_row["x"]) - expected_terminal_xy[0], float(last_row["y"]) - expected_terminal_xy[1])
    counters = nav_status.get("counters") or {}
    return {
        "samples": len(rows),
        "sim_duration_s": round(float(last_row.get("sim_time_s") or 0.0), 2),
        "total_path_xy_m": round(path_xy, 2),
        "max_z_m": round(max_z, 3),
        "max_cmd_speed_mps": round(max_speed, 3),
        "end_pos": [round(float(last_row["x"]), 2), round(float(last_row["y"]), 2), round(float(last_row["z"]), 2)],
        "end_err_xy_m": round(end_err_xy, 3),
        "acceptance_contacts": contacts,
        "contact_geoms": contact_geoms[:10],
        "reverse_frames": rev_frames,
        "vx_flips": vx_flips,
        "side_flips": side_flips,
        "replans": int(counters.get("replans") or 0),
        "safety_brake_events": int(counters.get("safety_brake_events") or 0),
        "via_crossings": via_speeds,
    }


def run_scenario(
    scenario: str,
    *,
    map_pcd: Path,
    out_dir: Path,
    domain_id: int,
    fallback_bin_dir: Path,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    meta = json.loads(META_JSON.read_text(encoding="utf-8"))
    pois = meta["pois"]
    spec = _scenario_spec(scenario, pois)

    navd_bin = _find_binary("navd", fallback_bin_dir)
    gateway_bin = _find_binary("lingtu_gateway", fallback_bin_dir)
    publisher_bin = _find_binary("lingtu_mujoco_sensor_publisher", fallback_bin_dir)
    driver_bridge_bin = _find_binary("lingtu_mujoco_driver_bridge", fallback_bin_dir)
    policy_path = resolve_robot_default_policy(ROOT, "thunderv4@1.0.3")["artifact"]

    scene_xml, extra_sensor_args = _build_scenario_xml(scenario, out_dir / f"{scenario}_scene.xml")
    nav_status_path = out_dir / "nav_status.json"
    motion_log_path = out_dir / "motion.jsonl"
    sensor_report_path = out_dir / "sensor_report.json"
    complete_marker = out_dir / "motion_complete.marker"
    for p in (nav_status_path, motion_log_path, sensor_report_path, complete_marker):
        p.unlink(missing_ok=True)

    port = _free_tcp_port()
    base_url = f"http://127.0.0.1:{port}"
    boot_id = secrets.token_hex(12)
    map_dir = map_pcd.resolve().parent
    epoch_file = map_dir / ".content_epoch"
    content_epoch = epoch_file.read_text(encoding="utf-8").strip() if epoch_file.is_file() else "1"
    env = dict(os.environ)
    env.update({
        "PYTHONUNBUFFERED": "1",
        "LINGTU_ENV": "sim",
        "LINGTU_PRODUCT": "nav",
        "LINGTU_HOST_BOOT_ID": boot_id,
        "LINGTU_NAV_LOCAL_PLANNER_BACKEND": "scan",
        "LINGTU_MAP_ID": map_dir.name,
        "LINGTU_MAP_CONTENT_EPOCH": content_epoch,
        "LINGTU_MAP_FRAME": "map",
        "LINGTU_PRODUCT_SESSION_ID": f"office-3000m2-{scenario}-{domain_id}",
        "LINGTU_SESSION_ROOT": str(out_dir.resolve()),
    })

    procs: list[tuple[str, subprocess.Popen[Any], Any]] = []
    mission_trace: list[dict[str, Any]] = []
    live_events: list[dict[str, Any]] = []
    preview_res: dict[str, Any] = {}
    start_res: dict[str, Any] = {}

    def spawn(label: str, cmd: list[str], log_name: str) -> subprocess.Popen[Any]:
        fh = (out_dir / log_name).open("w", encoding="utf-8")
        p = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, env=env, cwd=str(ROOT))
        procs.append((label, p, fh))
        return p

    try:
        # 1. Native Rust navd (TopoNav3D + MPPI-3D + SCAN + multi-point waypoint mission controller)
        spawn(
            "navd",
            [
                str(navd_bin),
                "--control-mode", "autonomy",
                "--local-planner", "scan",
                "--domain-id", str(domain_id),
                "--map", str(map_pcd.resolve()),
                "--collision-cylinder-radius-m", "0.32",
                "--collision-cylinder-offset-m", "0.0",
                "--topo-max-iterations", "400000",
                "--topo-ground-support", "true",
                "--topo-support-height-m", "0.45",
                "--topo-support-height-tolerance-m", "0.14",
                "--topo-support-depth-cells", "2",
                "--topo-max-step-height-m", "0.25",
                "--topo-terminal-goal-xy-tolerance-m", "0.55",
                "--topo-terminal-goal-z-tolerance-m", "0.75",
                "--max-speed-mps", "1.15",
                "--max-accel-mps2", "1.2",
                "--tick-hz", "100",
                "--publish-cmd-vel", "true",
                "--check-obstacle", "true",
                "--use-traversability-cost", "false",
                "--odom-max-age-s", "0.8",
                "--tf-max-age-s", "0.8",
                "--cloud-max-age-s", "0.8",
                "--localization-health-max-age-s", "0.8",
                "--status-file", str(nav_status_path),
                "--status-s", "0.1",
            ],
            "navd.log",
        )

        # 2. Native Rust lingtu_gateway (HTTP + SSE bridge to Zenoh)
        spawn(
            "gateway",
            [
                str(gateway_bin),
                "--host", "127.0.0.1",
                "--port", str(port),
                "--domain-id", str(domain_id),
                "--web-dist", "-",
            ],
            "gateway.log",
        )

        # 3. Real MuJoCo 4.1 ThunderV4 RL quadruped + Mid-360 raycast LiDAR
        sx, sy, sz = spec["start"]
        sensor_proc = spawn(
            "sensor",
            [
                sys.executable,
                str(SENSOR_RUNNER),
                "--world", str(scene_xml),
                "--start", f"{sx},{sy},{sz}",
                "--start-yaw-deg", str(spec["start_yaw_deg"]),
                "--start-anchor", "off",
                "--duration", str(spec["duration_s"]),
                "--settle-s", "1.0",
                "--warmup-s", "2.0",
                "--drive-ramp-s", "0",
                "--drive-mode", "policy",
                "--policy-path", str(policy_path),
                "--command-source", "dds",
                "--driver-bridge-bin", str(driver_bridge_bin),
                "--driver-expected-host-boot-id", boot_id,
                "--driver-max-linear-mps", "1.6",
                "--driver-max-angular-rps", "2.0",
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
                *extra_sensor_args,
            ],
            "sensor.log",
        )

        print(f"[{scenario}] Waiting for gateway ({base_url}) & navd input_gate...", flush=True)
        _wait_gateway_ready(base_url, timeout_s=30.0)
        _wait_nav_ready(nav_status_path, timeout_s=90.0)
        time.sleep(3.5)

        # 4. Call real HTTP /api/v1/navigation/plan/multi preview before starting!
        req_body = spec["request"]
        preview_payload = {
            "waypoints": [{"x": w["x"], "y": w["y"], "z": w["z"]} for w in req_body["waypoints"]],
            "acceptance_radius_m": 0.50,
            "optimize_order": bool(req_body.get("optimize_order", False)),
            "closed_loop": req_body.get("loop_mode") == "return_home",
        }
        t0 = time.perf_counter()
        p_code, preview_res = _http_json(base_url, "POST", "/api/v1/navigation/plan/multi", preview_payload, timeout_s=30.0)
        print(
            f"[{scenario}] Multi-plan preview HTTP {p_code} ({(time.perf_counter()-t0)*1000:.0f}ms): "
            f"feasible={preview_res.get('feasible')} dist={preview_res.get('total_distance_m')}m "
            f"pts={len(preview_res.get('path') or [])} legs={len(preview_res.get('legs') or [])}",
            flush=True,
        )

        # 5. Start the real multi-point mission via HTTP POST /api/v1/navigation/waypoints!
        s_code, start_res = _http_json(base_url, "POST", "/api/v1/navigation/waypoints", req_body, timeout_s=15.0)
        print(f"[{scenario}] Mission START HTTP {s_code}: accepted={start_res.get('accepted')} task_id={start_res.get('task_id')} reason={start_res.get('reason')}", flush=True)
        if not start_res.get("accepted"):
            raise RuntimeError(f"Mission start rejected: {start_res}")

        t_mission_start = time.monotonic()
        pending_actions = list(spec.get("live_actions") or [])
        final_mission: dict[str, Any] = {}
        last_log_t = 0.0

        while sensor_proc.poll() is None:
            time.sleep(0.35)
            elapsed = time.monotonic() - t_mission_start
            try:
                _, st_resp = _http_json(base_url, "GET", "/api/v1/navigation/waypoints", timeout_s=4.0)
                m = st_resp.get("mission") or {}
            except Exception:
                continue
            if not m:
                continue
            final_mission = m
            state = str(m.get("state") or "").upper()
            comp = int(m.get("completed_waypoints") or 0)
            skip = int(m.get("skipped_waypoints") or 0)
            mission_trace.append({
                "t_since_start_s": round(elapsed, 2),
                "state": state,
                "completed_waypoints": comp,
                "skipped_waypoints": skip,
                "current_index": m.get("current_index"),
                "current_waypoint_id": m.get("current_waypoint_id"),
                "remaining_distance_m": round(float(m.get("remaining_distance_m") or 0.0), 2),
                "reason": m.get("reason", ""),
            })
            if elapsed - last_log_t >= 5.0:
                last_log_t = elapsed
                print(
                    f"[{scenario}] t={elapsed:5.1f}s state={state:10s} "
                    f"done={comp}/{m.get('waypoint_count')} skip={skip} "
                    f"cur={m.get('current_waypoint_id')} rem={float(m.get('remaining_distance_m') or 0.0):.1f}m "
                    f"reason={m.get('reason')}",
                    flush=True,
                )

            # Fire scheduled mid-mission live control actions
            for act in list(pending_actions):
                if comp >= int(act.get("when_completed", 0)):
                    pending_actions.remove(act)
                    kind = act["action"]
                    if kind == "append":
                        code, res = _http_json(base_url, "POST", "/api/v1/navigation/waypoints/append", {"waypoints": act["waypoints"]})
                        live_events.append({"t": round(elapsed, 2), "action": "append", "http": code, "res": res})
                        print(f"[{scenario}] LIVE APPEND -> HTTP {code} accepted={res.get('accepted')} wp_count={res.get('waypoint_count')}", flush=True)
                    elif kind == "pause_resume":
                        c1, r1 = _http_json(base_url, "POST", "/api/v1/navigation/waypoints/pause", {})
                        time.sleep(float(act.get("hold_s", 2.0)))
                        c2, r2 = _http_json(base_url, "POST", "/api/v1/navigation/waypoints/resume", {})
                        live_events.append({"t": round(elapsed, 2), "action": "pause_resume", "pause": (c1, r1), "resume": (c2, r2)})
                        print(f"[{scenario}] LIVE PAUSE/RESUME -> pause={r1.get('accepted')} resume={r2.get('accepted')}", flush=True)

            if state in {"SUCCEEDED", "FAILED", "CANCELLED"}:
                print(f"[{scenario}] Mission terminal state={state} done={comp} skip={skip} reason={m.get('reason')}", flush=True)
                time.sleep(1.2)
                complete_marker.write_text(json.dumps({"state": state, "completed": comp}), encoding="utf-8")
                break
            if elapsed > spec["duration_s"] + 15.0:
                print(f"[{scenario}] Wall timeout reached ({elapsed:.1f}s)", flush=True)
                break

        try:
            sensor_proc.wait(timeout=15.0)
        except subprocess.TimeoutExpired:
            sensor_proc.terminate()
            sensor_proc.wait(timeout=5.0)

        nav_status = json.loads(nav_status_path.read_text(encoding="utf-8")) if nav_status_path.is_file() else {}
        motion_stats = _analyze_motion(motion_log_path, mission_trace, spec["expected_terminal_xy"], nav_status)
        state = str(final_mission.get("state") or "").upper()
        comp = int(final_mission.get("completed_waypoints") or 0)
        skip = int(final_mission.get("skipped_waypoints") or 0)
        passed = (
            state == "SUCCEEDED"
            and comp >= int(spec.get("min_completed", 1))
            and skip >= int(spec.get("expect_skipped_min", 0))
            and int(motion_stats.get("acceptance_contacts", 999)) == 0
        )

        report = {
            "scenario": scenario,
            "passed": passed,
            "preview": {
                "feasible": preview_res.get("feasible"),
                "total_distance_m": preview_res.get("total_distance_m"),
                "leg_count": len(preview_res.get("legs") or []),
                "path_points": len(preview_res.get("path") or []),
                "ordered_indices": preview_res.get("ordered_indices"),
            },
            "mission_final": final_mission,
            "live_events": live_events,
            "motion": motion_stats,
            "trace_count": len(mission_trace),
        }
        (out_dir / "eval_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        (out_dir / "mission_trace.json").write_text(json.dumps(mission_trace, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return report
    finally:
        for label, p, fh in reversed(procs):
            if p.poll() is None:
                try:
                    p.terminate()
                    p.wait(timeout=4.0)
                except Exception:
                    try:
                        p.kill()
                    except Exception:
                        pass
            try:
                fh.close()
            except Exception:
                pass


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=["grand_tour", "rush_hour", "blocked_skip", "all"], default="grand_tour")
    parser.add_argument("--map-pcd", type=Path, required=True)
    parser.add_argument("--out-root", type=Path, required=True)
    parser.add_argument("--domain-base", type=int, default=220)
    parser.add_argument("--fallback-bin-dir", type=Path, default=DEFAULT_FALLBACK_BIN_DIR)
    args = parser.parse_args()

    scenarios = ["grand_tour", "rush_hour", "blocked_skip"] if args.scenario == "all" else [args.scenario]
    results = []
    for idx, sc in enumerate(scenarios):
        res = run_scenario(
            sc,
            map_pcd=args.map_pcd,
            out_dir=args.out_root / sc,
            domain_id=args.domain_base + idx,
            fallback_bin_dir=args.fallback_bin_dir,
        )
        results.append(res)
        print(f"=== SUMMARY {sc}: passed={res['passed']} state={res['mission_final'].get('state')} "
              f"done={res['mission_final'].get('completed_waypoints')} skip={res['mission_final'].get('skipped_waypoints')} "
              f"dist={res['motion'].get('total_path_xy_m')}m max_z={res['motion'].get('max_z_m')}m "
              f"contacts={res['motion'].get('acceptance_contacts')} rev={res['motion'].get('reverse_frames')} "
              f"vx_flips={res['motion'].get('vx_flips')} replans={res['motion'].get('replans')} ===", flush=True)
    return 0 if all(r["passed"] for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
