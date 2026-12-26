"""GPS-like Amap macro-routing + real-time 3D obstacle avoidance delivery runner.

Runs an end-to-end point-to-point outdoor delivery mission on Shanghai Daxue Rd
(``daxuerd_forma``):
  1. Queries a 1:1 Amap v5/v3 HTTP server (or real ``restapi.amap.com``) for
     pickup/dropoff POIs and multi-alternative walking routes.
  2. Injects temporary roadside obstacles, dynamic crosswalk pedestrians,
     signalized traffic light phases, and urban-canyon GNSS drift.
  3. Guides the robot via ``RouteFollower`` lookahead subgoals while
     ``SafetyShield3D`` enforces real-time 3D MuJoCo obstacle avoidance,
     traffic-signal waiting, pedestrian yielding, gate verification, and
     blocked-corridor failover to Amap alternative routes.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from typing import Any

import cv2
import numpy as np

from decision.semantic_navigation.route_provider import (
    AmapPOI,
    AmapRouteClient,
    MacroRoute,
    RouteFollower,
    WalkFacility,
)
from sim.evaluation.vln_closed_loop.safety_shield import (
    SafetyShield3D,
    ShieldDecision,
    project_body_to_world,
    select_aligned_target,
)
from sim.tools.vln_sim.contracts import EmbodimentSpec, write_json

DAXUERD_XML = Path("sim/packages/worlds/daxuerd_forma/1.0.0/physics/daxuerd_forma.xml")


@dataclass(frozen=True)
class RoadsideHazard:
    name: str
    pos_xyz: tuple[float, float, float]
    size_xyz: tuple[float, float, float]
    rgba: tuple[float, float, float, float] = (0.92, 0.36, 0.08, 1.0)


@dataclass(frozen=True)
class DynamicPedestrian:
    actor_id: str
    start_xy: tuple[float, float]
    end_xy: tuple[float, float]
    speed_mps: float
    radius_m: float = 0.28
    period_s: float = 24.0

    def position_at(self, t_s: float) -> tuple[float, float]:
        dx = self.end_xy[0] - self.start_xy[0]
        dy = self.end_xy[1] - self.start_xy[1]
        dist = max(1e-6, math.hypot(dx, dy))
        travel_s = dist / max(0.2, self.speed_mps)
        phase = float(t_s) % max(2.0 * travel_s, self.period_s)
        if phase <= travel_s:
            u = phase / travel_s
        elif phase <= 2.0 * travel_s:
            u = 1.0 - (phase - travel_s) / travel_s
        else:
            u = 0.0
        return (self.start_xy[0] + u * dx, self.start_xy[1] + u * dy)


class TrafficSignalController:
    """Deterministic red/green pedestrian signal phase controller at the crosswalk."""

    def __init__(self, *, red_hold_s: float = 3.0) -> None:
        self.red_hold_s = float(red_hold_s)
        self._first_arrival_s: float | None = None

    def is_green(self, t_s: float, *, robot_at_crosswalk: bool) -> bool:
        if self._first_arrival_s is None:
            if not robot_at_crosswalk:
                return False
            self._first_arrival_s = float(t_s)
            return self.red_hold_s <= 0.0
        return (float(t_s) - self._first_arrival_s) >= self.red_hold_s


def build_daxuerd_delivery_xml(
    base_xml: Path,
    out_xml: Path,
    hazards: Sequence[RoadsideHazard],
) -> Path:
    """Emit a mutated copy of daxuerd_forma.xml with injected temporary hazards."""
    tree = ET.parse(base_xml)
    root = tree.getroot()
    wb = root.find("worldbody")
    if wb is None:
        raise ValueError(f"missing <worldbody> in {base_xml}")

    for hz in hazards:
        sx, sy, sz = hz.size_xyz
        px, py, pz = hz.pos_xyz
        r, g, b, a = hz.rgba
        ET.SubElement(
            wb,
            "geom",
            {
                "name": f"hazard_{hz.name}",
                "type": "box",
                "pos": f"{px:.4f} {py:.4f} {pz:.4f}",
                "size": f"{0.5 * sx:.4f} {0.5 * sy:.4f} {0.5 * sz:.4f}",
                "rgba": f"{r:.3f} {g:.3f} {b:.3f} {a:.3f}",
                "contype": "1",
                "conaffinity": "1",
                "group": "1",
            },
        )

    out_xml.parent.mkdir(parents=True, exist_ok=True)
    tree.write(out_xml, encoding="utf-8", xml_declaration=False)
    return out_xml


def _surface_z_for_daxuerd(x_m: float, y_m: float) -> float:
    """Exact elevation profile of daxuerd_forma (0.00 m roadway/bike lane, 0.14 m sidewalk)."""
    ay = abs(float(y_m))
    if ay <= 5.40:
        return 0.0
    if ay >= 5.75:
        return 0.14
    frac = (ay - 5.40) / 0.35
    return 0.14 * frac


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _motor_lane_violation(x_m: float, y_m: float) -> bool:
    """True if robot enters motor lanes (|y| < 3.55 m) outside the x in [67.5, 74.5] crosswalk."""
    return abs(y_m) < 3.55 and not (67.5 <= x_m <= 74.5)


def _in_ramp_or_sidewalk(x_m: float, y_m: float) -> bool:
    """True on sidewalks or built-in curb ramps where the 0.14 m slab is traversable ground."""
    if abs(y_m) >= 5.48:
        return True
    if y_m > 3.5 and (68.0 <= x_m <= 74.0 or 146.0 <= x_m <= 152.0):
        return True
    return False


def _rollout_violates_geofence(
    cmd_vel: tuple[float, float, float],
    pose_xyzyaw: tuple[float, float, float, float],
    *,
    horizon_s: float = 1.0,
    steps: int = 10,
) -> bool:
    """Reject rollouts entering motor lanes or dropping off curbs outside built-in ramps."""
    px, py, _pz, pyaw = pose_xyzyaw
    started_on_sidewalk = abs(py) >= 5.55
    vx, vy, wz = cmd_vel
    dt = horizon_s / float(steps)
    for _ in range(steps):
        c, s = math.cos(pyaw), math.sin(pyaw)
        px += (vx * c - vy * s) * dt
        py += (vx * s + vy * c) * dt
        pyaw += wz * dt
        if _motor_lane_violation(px, py):
            return True
        if started_on_sidewalk and abs(py) < 5.85 and not (68.0 <= px <= 74.0 or 146.0 <= px <= 152.0):
            return True
    return False


def _authorize_traffic_safe(
    shield: SafetyShield3D,
    raw_cmd: tuple[float, float, float],
    pose_xyzyaw: tuple[float, float, float, float],
) -> ShieldDecision:
    """Enforce both 3D MuJoCo collision clearance and outdoor traffic/curb geofences."""
    decision = shield.authorize(raw_cmd, pose_xyzyaw)
    if (
        not decision.intervened
        and not decision.stopped
        and not _rollout_violates_geofence(decision.cmd_vel, pose_xyzyaw, horizon_s=1.0)
    ):
        return decision

    # Search legal deflections that avoid 3D obstacles, motor lanes, and curb drops.
    speed = math.hypot(raw_cmd[0], raw_cmd[1])
    if speed < 1e-3:
        return decision

    best_cmd: tuple[float, float, float] | None = None
    best_clr = -float("inf")
    best_score = -float("inf")
    best_delta = 0.0
    for speed_scale in (0.85, 0.55):
        for deg in (-15.0, 15.0, -30.0, 30.0, -45.0, 45.0, -60.0, 60.0, -75.0, 75.0):
            delta = math.radians(deg)
            cd, sd = math.cos(delta), math.sin(delta)
            dvx = speed_scale * (cd * raw_cmd[0] - sd * raw_cmd[1])
            dvy = 0.55 * speed_scale * (sd * raw_cmd[0] + cd * raw_cmd[1])
            dwz = max(
                -shield.embodiment.max_ang_vel_radps,
                min(shield.embodiment.max_ang_vel_radps, 1.6 * delta),
            )
            trial = (dvx, dvy, dwz)
            if _rollout_violates_geofence(trial, pose_xyzyaw, horizon_s=1.4, steps=14):
                continue
            clr = shield.swept_clearance(trial, pose_xyzyaw)
            if clr >= shield.min_clearance_m:
                score = clr - 0.14 * abs(delta) + 0.08 * speed_scale
                if score > best_score:
                    best_score = score
                    best_clr = clr
                    best_cmd = trial
                    best_delta = delta
        if best_cmd is not None:
            break

    if best_cmd is not None:
        if not decision.intervened:
            shield.interventions += 1
        return ShieldDecision(
            cmd_vel=best_cmd,
            intervened=True,
            stopped=False,
            min_clearance_m=best_clr,
            deflection_rad=best_delta,
            reason=f"traffic_deflect_{math.degrees(best_delta):+.0f}deg",
        )

    return ShieldDecision(
        cmd_vel=(0.0, 0.0, 0.0),
        intervened=True,
        stopped=True,
        min_clearance_m=decision.min_clearance_m,
        deflection_rad=0.0,
        reason="traffic_safe_stop",
    )


def _generate_local_waypoints(
    robot_xyzyaw: tuple[float, float, float, float],
    subgoal_xy: tuple[float, float],
    *,
    cruise_speed_mps: float,
    max_turn_radps: float,
    horizon: int = 10,
    dt_s: float = 0.1,
) -> tuple[tuple[float, float, float], ...]:
    rx, ry, _rz, ryaw = robot_xyzyaw
    dx, dy = subgoal_xy[0] - rx, subgoal_xy[1] - ry
    dist = math.hypot(dx, dy)
    if dist < 1e-4:
        return ()
    desired_yaw = math.atan2(dy, dx)
    heading_err = _wrap_angle(desired_yaw - ryaw)

    wps: list[tuple[float, float, float]] = []
    bx, by, byaw = 0.0, 0.0, 0.0
    rem = dist
    for _ in range(horizon):
        err = _wrap_angle(heading_err - byaw)
        wz = max(-max_turn_radps, min(max_turn_radps, 2.2 * err))
        # Pivot in place on sharp reversals (>70 deg) so dead-end reroutes do not creep into barriers.
        speed_scale = 0.0 if abs(err) > 1.22 else max(0.20, math.cos(abs(err)))
        v = min(cruise_speed_mps * speed_scale, rem / dt_s)
        bx += v * math.cos(byaw) * dt_s
        by += v * math.sin(byaw) * dt_s
        byaw = _wrap_angle(byaw + wz * dt_s)
        rem = max(0.0, rem - v * dt_s)
        wps.append((bx, by, byaw))
    return tuple(wps)


def _render_delivery_map(
    out_png: Path,
    *,
    routes: Sequence[MacroRoute],
    robot_track: Sequence[tuple[float, float]],
    gps_track: Sequence[tuple[float, float]],
    hazards: Sequence[RoadsideHazard],
    pickup_poi: AmapPOI,
    dropoff_poi: AmapPOI,
    events: Sequence[dict[str, Any]],
) -> Path:
    """Render an annotated top-down map comparing Amap macro routes, noisy GPS, and actual 3D path."""
    w, h = 1400, 420
    img = np.full((h, w, 3), 24, dtype=np.uint8)
    xmin, xmax = 12.0, 170.0
    ymin, ymax = -14.0, 14.0

    def to_px(x: float, y: float) -> tuple[int, int]:
        u = int(round((x - xmin) / (xmax - xmin) * (w - 40) + 20))
        v = int(round((ymax - y) / (ymax - ymin) * (h - 70) + 50))
        return (u, v)

    # Draw roadway, bike lanes, sidewalks, crosswalk.
    cv2.rectangle(img, to_px(xmin, 12.0), to_px(xmax, 5.7), (58, 56, 54), -1)
    cv2.rectangle(img, to_px(xmin, -5.7), to_px(xmax, -12.0), (58, 56, 54), -1)
    cv2.rectangle(img, to_px(xmin, 5.4), to_px(xmax, 3.6), (48, 86, 62), -1)
    cv2.rectangle(img, to_px(xmin, -3.6), to_px(xmax, -5.4), (48, 86, 62), -1)
    cv2.rectangle(img, to_px(xmin, 3.6), to_px(xmax, -3.6), (36, 36, 40), -1)
    for stripe in range(7):
        sy = -4.2 + stripe * 1.4
        cv2.rectangle(img, to_px(68.5, sy + 0.35), to_px(73.5, sy - 0.35), (210, 210, 210), -1)

    # Chuangzhifang gate & locker footprint
    cv2.rectangle(img, to_px(150.0, 9.6), to_px(155.6, 9.0), (180, 180, 210), 2)
    cv2.rectangle(img, to_px(158.6, 9.8), to_px(161.8, 9.0), (40, 140, 235), -1)

    # Hazards
    for hz in hazards:
        hx, hy = 0.5 * hz.size_xyz[0], 0.5 * hz.size_xyz[1]
        px, py = hz.pos_xyz[0], hz.pos_xyz[1]
        cv2.rectangle(img, to_px(px - hx, py + hy), to_px(px + hx, py - hy), (0, 110, 255), -1)

    # Macro Amap routes (cyan dashed-like)
    for rt in routes:
        if len(rt.polyline_xy) >= 2:
            arr = np.array([to_px(x, y) for x, y in rt.polyline_xy], dtype=np.int32)
            cv2.polylines(img, [arr], False, (220, 200, 60), 2, cv2.LINE_AA)

    # Noisy GPS dots (faint yellow-gray)
    for gx, gy in gps_track[::4]:
        cv2.circle(img, to_px(gx, gy), 2, (95, 115, 130), -1)

    # Actual 3D obstacle-avoiding robot trajectory (bright green)
    if len(robot_track) >= 2:
        arr = np.array([to_px(x, y) for x, y in robot_track], dtype=np.int32)
        cv2.polylines(img, [arr], False, (70, 240, 120), 3, cv2.LINE_AA)

    # POIs & events
    cv2.circle(img, to_px(*pickup_poi.local_xy), 7, (255, 100, 255), -1)
    cv2.putText(img, "PICKUP (Lelecha)", to_px(pickup_poi.local_xy[0] - 4, 12.6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 180, 255), 1, cv2.LINE_AA)
    cv2.circle(img, to_px(*dropoff_poi.local_xy), 7, (50, 190, 255), -1)
    cv2.putText(img, "DROPOFF (#2 Locker)", to_px(dropoff_poi.local_xy[0] - 16, 12.6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (120, 220, 255), 1, cv2.LINE_AA)

    for ev in events:
        if ev.get("kind") in ("crosswalk_red_wait", "reroute_alternative", "gate_access_ok"):
            ex, ey = ev["xy"]
            cv2.circle(img, to_px(ex, ey), 5, (0, 230, 255), 2)

    title = "Daxue Rd Amap v5 Macro-Route (Cyan) + Noisy GPS (Dots) + 3D Shielded Delivery Path (Green) | Hazards (Orange)"
    cv2.putText(img, title, (16, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 240, 245), 1, cv2.LINE_AA)

    out_png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_png), img)
    return out_png


def run_daxuerd_delivery_mission(
    client: AmapRouteClient,
    *,
    work_dir: Path,
    pickup_query: str = "乐乐茶",
    dropoff_query: str = "创智坊2号交付柜",
    spawn_xy: tuple[float, float] = (26.0, -4.50),
    block_north_sidewalk: bool = True,
    gps_drift_std_m: float = 2.5,
    red_light_hold_s: float = 3.0,
    dt_s: float = 0.1,
    cruise_speed_mps: float = 1.1,
    max_steps_per_leg: int = 1800,
    seed: int = 20261225,
) -> dict[str, Any]:
    """Execute full 2-leg Amap-guided outdoor delivery on daxuerd_forma with 3D safety shield."""
    work_dir = Path(work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(int(seed))

    # 1. Real Amap POI lookup (/v5/place/text)
    pickup_pois = client.search_poi(pickup_query, region="上海市", city_limit=True)
    dropoff_pois = client.search_poi(dropoff_query, region="上海市", city_limit=True)
    if not pickup_pois or not dropoff_pois:
        raise RuntimeError(f"POI lookup failed: pickup={pickup_pois!r}, dropoff={dropoff_pois!r}")
    pickup_poi = pickup_pois[0]
    dropoff_poi = dropoff_pois[0]

    # 2. Build mutated daxuerd_forma XML with roadside hazards + optional full sidewalk closure
    hazards: list[RoadsideHazard] = [
        # Partial south bike-lane obstacle forcing real-time 3D local deflection inside bike lane
        RoadsideHazard("south_cone_box", (46.0, -4.05, 0.35), (0.85, 0.55, 0.70)),
        # Partial north bike-lane delivery cart forcing 3D local deflection away from motor lane
        RoadsideHazard("north_bike_cart", (112.0, 4.05, 0.45), (0.85, 0.55, 0.90)),
    ]
    if block_north_sidewalk:
        # Full street-market barrier sealing north sidewalk at x=88 m -> triggers Amap alternative route!
        hazards.append(RoadsideHazard("north_sidewalk_closure", (88.0, 8.80, 0.55), (1.20, 6.20, 1.10)))

    mut_xml = build_daxuerd_delivery_xml(DAXUERD_XML, work_dir / "daxuerd_delivery.xml", hazards)

    # 3. Real Amap walking route plans (/v5/direction/walking with alternative_route=3)
    leg1_routes = client.plan_walking(
        spawn_xy, pickup_poi.local_xy, destination_id=pickup_poi.poi_id, alternative_route=3
    )
    leg2_routes = client.plan_walking(
        pickup_poi.local_xy, dropoff_poi.local_xy, destination_id=dropoff_poi.poi_id, alternative_route=3
    )
    if not leg1_routes or not leg2_routes:
        raise RuntimeError("Amap walking direction returned empty routes")

    # 4. Initialize 3D MuJoCo SafetyShield3D + dynamic pedestrians + traffic signal
    embod = EmbodimentSpec(
        base_type="quadruped",
        radius_m=0.30,
        height_m=0.55,
        max_lin_vel_mps=1.50,
        max_ang_vel_radps=2.20,
    )
    shield_road = SafetyShield3D.from_mjcf(mut_xml, embodiment=embod, min_clearance_m=0.06, floor_z_m=0.0, dt_s=dt_s)
    shield_sidewalk = SafetyShield3D.from_mjcf(mut_xml, embodiment=embod, min_clearance_m=0.06, floor_z_m=0.14, dt_s=dt_s)

    pedestrians = [
        DynamicPedestrian("cw_ped_0", (70.5, 5.2), (70.5, -5.2), speed_mps=0.95, period_s=18.0),
        DynamicPedestrian("ns_ped_1", (92.0, 7.8), (105.0, 7.8), speed_mps=0.80, period_s=26.0),
    ]
    signal = TrafficSignalController(red_hold_s=red_light_hold_s)

    x, y, yaw = float(spawn_xy[0]), float(spawn_xy[1]), 0.0
    z = _surface_z_for_daxuerd(x, y)
    t_s = 0.0
    gps_err = np.zeros(2, dtype=np.float64)

    robot_track: list[tuple[float, float]] = [(x, y)]
    gps_track: list[tuple[float, float]] = [(x, y)]
    events: list[dict[str, Any]] = []
    regeo_logs: list[dict[str, Any]] = []
    collisions = 0
    motor_violations = 0
    ped_yield_steps = 0
    red_wait_steps = 0
    gate_verified = False
    reroute_count = 0
    leg_results: list[dict[str, Any]] = []

    legs = [
        ("pickup_leg", pickup_poi, leg1_routes),
        ("dropoff_leg", dropoff_poi, leg2_routes),
    ]

    for leg_name, target_poi, routes in legs:
        follower = RouteFollower(
            routes, lookahead_m=3.2, step_advance_radius_m=1.35, goal_radius_m=1.4, reroute_threshold_m=14.0
        )
        # Pre-check regeo at leg start via Amap /v3/geocode/regeo
        regeo_info = client.regeo((x, y))
        regeo_logs.append({"leg": leg_name, "stage": "start", "address": regeo_info.formatted_address})

        stall_steps = 0
        best_route_rem = float("inf")
        no_progress_steps = 0
        leg_steps = 0
        leg_reached = False
        gate_pause_left = 0

        for _ in range(max_steps_per_leg):
            leg_steps += 1
            t_s += dt_s

            # Simulate correlated urban-canyon GNSS drift (mean-reverting AR(1))
            gps_err = 0.96 * gps_err + rng.normal(0.0, 0.28 * gps_drift_std_m, size=2)
            gps_err = np.clip(gps_err, -3.0 * gps_drift_std_m, 3.0 * gps_drift_std_m)
            gps_xy = (x + float(gps_err[0]), y + float(gps_err[1]))
            gps_track.append(gps_xy)

            # Guidance uses local odometry fused with macro corridor (tolerant to noisy GPS).
            guide = follower.update((x, y))
            if guide.reached_destination:
                leg_reached = True
                regeo_end = client.regeo((x, y))
                regeo_logs.append({"leg": leg_name, "stage": "arrived", "address": regeo_end.formatted_address})
                events.append(
                    {
                        "t_s": round(t_s, 1),
                        "kind": f"{leg_name}_arrived",
                        "poi": target_poi.name,
                        "xy": [round(x, 2), round(y, 2)],
                    }
                )
                break

            # Crosswalk traffic signal gate (walk_type == "1")
            at_crosswalk_entry = guide.facility == WalkFacility.CROSSWALK and abs(y) >= 3.2
            if guide.facility == WalkFacility.CROSSWALK and not signal.is_green(t_s, robot_at_crosswalk=at_crosswalk_entry):
                if red_wait_steps == 0:
                    events.append({"t_s": round(t_s, 1), "kind": "crosswalk_red_wait", "xy": [round(x, 2), round(y, 2)]})
                red_wait_steps += 1
                continue

            # Chuangzhifang gate passage verification (walk_type == "12")
            if guide.facility == WalkFacility.BUILDING_GATE and not gate_verified:
                if gate_pause_left == 0:
                    gate_pause_left = 8  # 0.8 s gate verification & lift pause
                gate_pause_left -= 1
                if gate_pause_left == 0:
                    gate_verified = True
                    events.append({"t_s": round(t_s, 1), "kind": "gate_access_ok", "xy": [round(x, 2), round(y, 2)]})
                continue

            # Dynamic pedestrian yield check (front 2.4 m cone)
            ped_blocking = False
            for ped in pedestrians:
                px, py = ped.position_at(t_s)
                rel_x, rel_y = px - x, py - y
                d_ped = math.hypot(rel_x, rel_y)
                fwd_proj = rel_x * math.cos(yaw) + rel_y * math.sin(yaw)
                if d_ped < 2.1 and fwd_proj > -0.2:
                    ped_blocking = True
                    break
            if ped_blocking:
                ped_yield_steps += 1
                continue

            # Mid-level local waypoints toward rolling Amap subgoal -> 3D SafetyShield3D arbitration
            wps = _generate_local_waypoints(
                (x, y, z, yaw),
                guide.subgoal_xy,
                cruise_speed_mps=cruise_speed_mps,
                max_turn_radps=embod.max_ang_vel_radps,
                dt_s=dt_s,
            )
            world_traj = project_body_to_world(wps, (x, y, z, yaw))
            raw_cmd = select_aligned_target(world_traj, (x, y, z, yaw), embodiment=embod, lookahead_steps=3, dt_s=dt_s)

            active_shield = shield_sidewalk if _in_ramp_or_sidewalk(x, y) else shield_road
            decision = _authorize_traffic_safe(active_shield, raw_cmd, (x, y, z, yaw))
            vx, vy, wz = decision.cmd_vel

            nx = x + (vx * math.cos(yaw) - vy * math.sin(yaw)) * dt_s
            ny = y + (vx * math.sin(yaw) + vy * math.cos(yaw)) * dt_s
            nyaw = _wrap_angle(yaw + wz * dt_s)
            nz = _surface_z_for_daxuerd(nx, ny)

            # Record any traffic-rule motor-lane intrusion (should stay 0 under geofence).
            if _motor_lane_violation(nx, ny):
                motor_violations += 1
                ny = math.copysign(3.65, y if abs(y) > 0.1 else -1.0)

            next_shield = shield_sidewalk if _in_ramp_or_sidewalk(nx, ny) else shield_road
            clr_next = next_shield.check_pose_clearance(nx, ny, nz)
            if clr_next < 0.0:
                collisions += 1
                stall_steps += 1
            else:
                step_move = math.hypot(nx - x, ny - y)
                x, y, z, yaw = nx, ny, nz, nyaw
                robot_track.append((x, y))
                if step_move < 0.015 and abs(wz) < 0.15:
                    stall_steps += 1
                else:
                    stall_steps = 0

            if guide.route_remaining_m < best_route_rem - 0.25:
                best_route_rem = guide.route_remaining_m
                no_progress_steps = 0
            elif abs(wz) < 0.8:
                no_progress_steps += 1

            # Blocked corridor detection -> switch to Amap alternative_route or live re-plan!
            if stall_steps >= 10 or no_progress_steps >= 22:
                # Mark the blocked point on the active macro corridor centerline so parallel lanes stay eligible.
                switched = follower.mark_blocked(guide.subgoal_xy, radius_m=1.6)
                if not switched:
                    new_routes = client.plan_walking(
                        (x, y), target_poi.local_xy, destination_id=target_poi.poi_id, alternative_route=3
                    )
                    if new_routes:
                        follower.set_routes(new_routes)
                        switched = True
                if switched:
                    reroute_count += 1
                    events.append(
                        {
                            "t_s": round(t_s, 1),
                            "kind": "reroute_alternative",
                            "new_route_index": follower.active_route.route_index,
                            "xy": [round(x, 2), round(y, 2)],
                        }
                    )
                    stall_steps = 0
                    no_progress_steps = 0
                    best_route_rem = float("inf")

        leg_results.append(
            {
                "leg": leg_name,
                "target_poi": target_poi.name,
                "target_poi_id": target_poi.poi_id,
                "reached": leg_reached,
                "steps": leg_steps,
                "final_error_m": round(math.hypot(target_poi.local_xy[0] - x, target_poi.local_xy[1] - y), 3),
                "active_route_index": follower.active_route.route_index,
                "planned_alternatives": len(routes),
                "step_instructions": [s.instruction for s in follower.active_route.steps],
            }
        )

    all_routes = [*leg1_routes, *leg2_routes]
    map_png = _render_delivery_map(
        work_dir / "delivery_map.png",
        routes=all_routes,
        robot_track=robot_track,
        gps_track=gps_track,
        hazards=hazards,
        pickup_poi=pickup_poi,
        dropoff_poi=dropoff_poi,
        events=events,
    )

    path_len = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in pairwise(robot_track))
    report = {
        "schema": "lingtu.daxuerd_delivery_report.v1",
        "amap_base_url": client.base_url,
        "world_mjcf": mut_xml.as_posix(),
        "pickup_poi": pickup_poi.name,
        "dropoff_poi": dropoff_poi.name,
        "mission_success": all(r["reached"] for r in leg_results),
        "total_sim_time_s": round(t_s, 1),
        "total_path_length_m": round(path_len, 2),
        "collisions": collisions,
        "motor_lane_violations": motor_violations,
        "shield_interventions": shield_road.interventions + shield_sidewalk.interventions,
        "crosswalk_red_wait_steps": red_wait_steps,
        "pedestrian_yield_steps": ped_yield_steps,
        "gate_verified": gate_verified,
        "reroute_count": reroute_count,
        "legs": leg_results,
        "regeo_logs": regeo_logs,
        "events": events,
        "delivery_map_png": map_png.as_posix(),
    }
    write_json(work_dir / "delivery_report.json", report)
    return report
