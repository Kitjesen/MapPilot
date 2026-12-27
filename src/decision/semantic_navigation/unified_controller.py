"""Unified zero-prior interactive navigation controller for armless quadrupeds.

Combines Rust-accelerated dynamic occupancy mapping (`online_grid`), geometric doorway/blocker
detection (DBSCAN + PCA hinge synthesis), strictly observable torque-slip impedance estimation
with freshness-decayed Beta movability memory, 4-state 3D swept depth grounding, and active
multi-view NBV occlusion-escape peeking (`score_nbv_ring`) inside one scenario-agnostic loop.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from decision.semantic_navigation.active_viewpoints import MemorySiteHint, propose_inspection_views
from decision.semantic_navigation.interactive_perception import (
    BlockerObservation,
    OnlineInteractiveMap,
    PushPlan,
    SpatialAffordanceEntry,
    SpatialAffordanceIndex,
    detect_corridor_blockers,
    path_crosses_blocker,
    synthesize_push_plan,
)
from decision.semantic_navigation.proprio_impedance import (
    BetaResistanceBelief,
    ProprioImpedanceEstimator,
    expected_push_cost,
)
from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

_rust_sweep = load_vision_fn("sweep_rollouts_4state", None)


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _depth_open_side(depth: np.ndarray) -> float:
    h, w = depth.shape[:2]
    band = depth[h // 3 : (2 * h) // 3, :]
    lv = band[:, : w // 2]
    rv = band[:, w // 2 :]
    l_ok = lv[np.isfinite(lv) & (lv >= 0.15) & (lv <= 15.0)]
    r_ok = rv[np.isfinite(rv) & (rv >= 0.15) & (rv <= 15.0)]
    l_med = float(np.median(l_ok)) if l_ok.size > 0 else 0.0
    r_med = float(np.median(r_ok)) if r_ok.size > 0 else 0.0
    return 1.0 if l_med >= r_med else -1.0


def _lookahead_carrot(wps: list[tuple[float, float]] | None, rx: float, ry: float, look_m: float = 2.8) -> tuple[float, float] | None:
    if not wps:
        return None
    if len(wps) == 1:
        return wps[0]
    best_i = 0
    best_d = 1e9
    for i, (wx, wy) in enumerate(wps):
        d = math.hypot(wx - rx, wy - ry)
        if d < best_d:
            best_d = d
            best_i = i
    acc = 0.0
    px, py = wps[best_i]
    for j in range(best_i + 1, len(wps)):
        nx, ny = wps[j]
        seg = math.hypot(nx - px, ny - py)
        if acc + seg >= look_m:
            frac = (look_m - acc) / max(1e-6, seg)
            return (px + frac * (nx - px), py + frac * (ny - py))
        acc += seg
        px, py = nx, ny
    return wps[-1]


def _steer(tx: float, ty: float, rx: float, ry: float, yaw: float, max_vx: float = 0.50) -> tuple[float, float]:
    dx, dy = tx - rx, ty - ry
    dist = math.hypot(dx, dy)
    if dist < 1e-3:
        return 0.0, 0.0
    err = _wrap(math.atan2(dy, dx) - yaw)
    if abs(err) > 0.85:
        return 0.0, max(-0.85, min(0.85, 1.35 * err))
    if abs(err) > 0.45:
        return min(max_vx, 0.20), max(-0.85, min(0.85, 1.25 * err))
    vx = min(max_vx, max(0.18, 0.85 * dist)) * max(0.35, math.cos(err))
    wz = max(-0.75, min(0.75, 1.25 * err))
    return vx, wz


def _verify_clear_3probe(
    depth: np.ndarray,
    k_mat: np.ndarray,
    cam_t: np.ndarray,
    target_xy: tuple[float, float],
    robot_z: float,
) -> tuple[bool, float]:
    """Live 3-probe depth clearance check (zero GT door angles)."""
    h, w = depth.shape[:2]
    fx, fy = float(k_mat[0, 0]), float(k_mat[1, 1])
    cx_k, cy_k = float(k_mat[0, 2]), float(k_mat[1, 2])
    rot, trans = cam_t[:3, :3], cam_t[:3, 3]
    dx, dy = target_xy[0] - float(trans[0]), target_xy[1] - float(trans[1])
    nrm = max(1e-6, math.hypot(dx, dy))
    nx, ny = -dy / nrm, dx / nrm
    ex: list[float] = []
    for lam in (-0.22, 0.0, 0.22):
        pw = np.array([target_xy[0] + lam * nx, target_xy[1] + lam * ny, robot_z + 0.12], dtype=np.float64)
        pc = (pw - trans) @ rot
        if pc[2] <= 0.20:
            continue
        u = int(round(fx * (pc[0] / pc[2]) + cx_k))
        v = int(round(fy * (pc[1] / pc[2]) + cy_k))
        if not (0 <= u < w and 0 <= v < h):
            continue
        patch = depth[max(0, v - 1) : min(h, v + 2), max(0, u - 1) : min(w, u + 2)]
        ok = patch[np.isfinite(patch) & (patch >= 0.12) & (patch <= 20.0)]
        if ok.size > 0:
            ex.append(float(np.median(ok)) - float(pc[2]))
    if len(ex) < 2:
        return False, 0.0
    min_e = min(ex)
    return (min_e >= 0.65), min_e


@dataclass
class UnifiedConfig:
    """Behavior switches enabling clean controlled ablations over one unified engine."""

    policy_mode: str = "ours"  # "ours" | "hybrid_a" | "namo_unc" | "vl_affordance"
    use_impedance: bool = True
    use_active_nbv: bool = True
    use_persist_mem: bool = True
    use_four_state: bool = True
    replan_every_ticks: int = 15
    push_max_ticks: int = 480
    reverse_ticks: int = 72
    max_peek_travel_m: float = 2.4
    nbv_cooldown_s: float = 6.0
    nbv_ocl_thresh: float = 0.22


@dataclass
class UnifiedTelemetry:
    """Per-episode observable counters collected causally during execution."""

    probes_started: int = 0
    aborts: int = 0
    abort_reasons: list[str] = field(default_factory=list)
    nbv_peeks: int = 0
    hidden_detected: int = 0
    portal_verifies: int = 0
    portal_cleared: int = 0
    peak_leg_torque: float = 0.0
    peak_wheel_torque: float = 0.0
    peak_resistance: float = 0.0
    first_abort_latency_s: float | None = None
    replan_calls: int = 0
    push_time_s: float = 0.0
    peek_time_s: float = 0.0


class UnifiedInteractiveController:
    """Scenario-agnostic closed-loop interactive navigator over empty shell + live RGB-D."""

    def __init__(
        self,
        omap: OnlineInteractiveMap,
        affordances: SpatialAffordanceIndex,
        cfg: UnifiedConfig | None = None,
        *,
        visual_prior_fn: Callable[[np.ndarray, BlockerObservation], float] | None = None,
    ) -> None:
        self.omap = omap
        self.affordances = affordances
        self.cfg = cfg if cfg is not None else UnifiedConfig()
        self.visual_prior_fn = visual_prior_fn
        self.imp = ProprioImpedanceEstimator()
        self.tel = UnifiedTelemetry()

        self.state: str = "CRUISE"
        self.global_wps: list[tuple[float, float]] = []
        self._tick: int = 0
        self._rev_left: int = 0
        self._dwell_left: int = 0
        self._push_ticks: int = 0
        self._push_start_t: float = 0.0
        self._contact_start_t: float | None = None
        self._active_plan: PushPlan | None = None
        self._active_entry: SpatialAffordanceEntry | None = None
        self._active_blocker: BlockerObservation | None = None
        self._push_phase: int = 0  # 0=pre, 1=contact, 2=follow
        self._peek_xy: tuple[float, float] | None = None
        self._peek_yaw: float = 0.0
        self._peek_shadow_xy: tuple[float, float] | None = None
        self._peek_ticks: int = 0
        self._peeked_pockets: list[tuple[float, float, float]] = []
        self._last_cmd: tuple[float, float] = (0.0, 0.0)
        self._local_target: tuple[float, float] | None = None
        self._last_blockers: list[BlockerObservation] = []
        self._vl_cache: dict[tuple[int, int], float] = {}

    def reset_episode(self, *, clear_persistent: bool = False) -> None:
        self.omap.reset_dynamic()
        if clear_persistent or not self.cfg.use_persist_mem:
            self.affordances.entries.clear()
            self.affordances.graph.reset()
        # Do NOT stamp taboo circles blindly before live depth observation; stale memory is
        # checked/revoked via live 3-probe depth on approach (0-probe bypass if still blocked).
        self.imp = ProprioImpedanceEstimator()
        self.tel = UnifiedTelemetry()
        self.state = "CRUISE"
        self.global_wps = []
        self._tick = 0
        self._rev_left = 0
        self._dwell_left = 0
        self._push_ticks = 0
        self._contact_start_t = None
        self._active_plan = None
        self._active_entry = None
        self._active_blocker = None
        self._push_phase = 0
        self._peek_xy = None
        self._peek_shadow_xy = None
        self._peek_ticks = 0
        self._peeked_pockets.clear()
        self._last_cmd = (0.0, 0.0)
        self._local_target = None
        self._last_blockers = []
        self._vl_cache.clear()

    def _should_push_blocker(
        self,
        entry: SpatialAffordanceEntry,
        blocker: BlockerObservation,
        rgb: np.ndarray | None,
        p_len: float,
        d_len: float | None,
        now_ts: float,
    ) -> bool:
        mode = self.cfg.policy_mode
        if mode == "hybrid_a":
            if d_len is None or not math.isfinite(d_len):
                return True
            return (d_len - p_len) > 4.50
        if mode == "namo_unc":
            if d_len is None or not math.isfinite(d_len):
                return True
            c_best = 0.8 + p_len + 1.2 + 0.4
            c_worst = 0.8 + (d_len + 0.6) + 1.5 + 0.4
            return 0.50 * (c_best + c_worst) < d_len
        if mode == "vl_affordance":
            p_vis = 0.65
            key = (int(round(blocker.centroid_xy[0] * 2)), int(round(blocker.centroid_xy[1] * 2)))
            if key in self._vl_cache:
                p_vis = self._vl_cache[key]
            elif rgb is not None and self.visual_prior_fn is not None:
                p_vis = float(self.visual_prior_fn(rgb, blocker))
                self._vl_cache[key] = p_vis
            if d_len is None or not math.isfinite(d_len):
                return p_vis >= 0.25
            b = BetaResistanceBelief(alpha=p_vis * 4.0, beta=(1.0 - p_vis) * 4.0, updated_ts=now_ts)
            go, _, _ = expected_push_cost(b, p_len, d_len, now_ts, lambda_r=0.0)
            return go
        # Ours: Beta movability belief + learned resistance effort (or fixed prior if w/o Impedance).
        if not self.cfg.use_impedance:
            b_noimp = BetaResistanceBelief(
                alpha=entry.belief.alpha, beta=entry.belief.beta, resistance_mean=8.0,
                updated_ts=entry.belief.updated_ts, is_immovable=entry.belief.is_immovable,
            )
            go, _, _ = expected_push_cost(b_noimp, p_len, d_len, now_ts, lambda_r=0.0)
            return go
        go, _, _ = expected_push_cost(entry.belief, p_len, d_len, now_ts)
        return go

    def _run_sweeps(
        self,
        depth: np.ndarray,
        k_mat: np.ndarray,
        cam_t: np.ndarray,
        rx: float,
        ry: float,
        rz: float,
        yaw: float,
        goal_xy: tuple[float, float],
    ) -> list[dict[str, Any]]:
        curvs = [-0.50, -0.24, 0.0, 0.24, 0.50]
        scurves = [(-0.55, 0.55), (0.55, -0.55)]
        ext = None
        if len(self.global_wps) >= 2:
            ext = [[[p[0], p[1], rz] for p in self.global_wps[:6]]]
        d0 = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry)
        max_range_m = max(0.8, min(3.0, d0 + 0.25))
        if not is_vision_core_disabled() and _rust_sweep is not None:
            # Fuse live dynamic occupancy (incl. obstacles revealed by Active NBV peek) into 4-state rollouts.
            occ_u8 = np.where(self.omap.grid == 2, 100, 0).astype(np.uint8)
            raw = _rust_sweep(
                np.ascontiguousarray(depth, dtype=np.float32),
                np.ascontiguousarray(k_mat, dtype=np.float64),
                np.ascontiguousarray(cam_t, dtype=np.float64),
                (rx, ry),
                yaw,
                0.02,
                curvs,
                scurves,
                ext,
                max_range_m,
                0.20,
                0.26,
                0.08,
                occ_u8,
                (self.omap.origin, self.omap.origin),
                self.omap.res,
            )
        else:
            raw = []
        for rc in raw:
            gx, gy = float(rc["goal_xy"][0]), float(rc["goal_xy"][1])
            d_gain = d0 - math.hypot(goal_xy[0] - gx, goal_xy[1] - gy)
            occ_r = float(rc["occ_ratio"])
            oof_r = float(rc["oof_ratio"])
            vf = float(rc["verified_free_m"])
            blocked = bool(rc["blocked"])
            if self.cfg.use_four_state:
                exec_ok = (not blocked or float(rc["arc_len"]) >= 0.55) and occ_r < 0.65 and vf >= 0.45
            else:
                # 2-state ablation: treat any occluded ray as blocked obstacle!
                exec_ok = (not blocked) and occ_r <= 0.02 and float(rc["arc_len"]) >= 0.55
            rc["executable"] = exec_ok
            rc["score"] = 0.65 * d_gain + 0.9 * float(rc["arc_len"]) - 0.25 * float(rc["turn_cost"]) - 0.60 * (occ_r + oof_r)
        raw.sort(key=lambda r: (bool(r["executable"]), float(r["score"])), reverse=True)
        return raw

    def _pick_nbv_peek(
        self,
        shadow_xy: tuple[float, float],
        rx: float,
        ry: float,
        rz: float,
        now_ts: float,
    ) -> tuple[tuple[float, float], float] | None:
        if any(math.hypot(shadow_xy[0] - px, shadow_xy[1] - py) <= 0.95 and (now_ts - pt) < self.cfg.nbv_cooldown_s for px, py, pt in self._peeked_pockets):
            return None
        hint = MemorySiteHint(
            site="shadow",
            label="occluded_corridor",
            position=(shadow_xy[0], shadow_xy[1], rz),
            state="partial",
            age_s=0.0,
            blocked_observer_poses=((rx, ry),),
        )
        # Rust score_nbv_ring checks collision-free cells & LOS on online_grid!
        cands = propose_inspection_views(
            self.omap.grid,
            self.omap.origin,
            self.omap.res,
            hint,
            (rx, ry),
            robot_z=rz,
            radii=(1.0, 1.45, 1.9),
            n_angles=16,
            dist_weight=0.30,
            max_views=6,
        )
        for c in cands:
            if c.occlusion_escape >= 0.25 and c.travel_m <= self.cfg.max_peek_travel_m and c.travel_m >= 0.55:
                return (c.x, c.y), c.yaw
        return None

    def step(
        self,
        *,
        rx: float,
        ry: float,
        rz: float,
        yaw: float,
        v_fwd: float,
        tilt_deg: float,
        wheel_vel: object,
        tau_wheel: object,
        tau_leg: object,
        goal_xy: tuple[float, float],
        depth: np.ndarray,
        rgb: np.ndarray | None,
        k_mat: np.ndarray,
        cam_t: np.ndarray,
        now_ts: float,
        dt_s: float = 0.02,
    ) -> tuple[float, float]:
        """Compute one 50 Hz `(vx, wz)` velocity command strictly from observable sensors."""
        self._tick += 1
        snap = self.imp.step(
            xy=(rx, ry),
            z=rz,
            v_fwd=v_fwd,
            v_cmd=self._last_cmd[0],
            tilt_deg=tilt_deg,
            wheel_vel=wheel_vel,
            tau_wheel=tau_wheel,
            tau_leg=tau_leg,
            active_probe=(self.state == "PUSHING"),
        )
        if snap.tau_leg_norm > self.tel.peak_leg_torque:
            self.tel.peak_leg_torque = snap.tau_leg_norm
        if snap.tau_wheel_mean > self.tel.peak_wheel_torque:
            self.tel.peak_wheel_torque = snap.tau_wheel_mean
        if self.state == "CRUISE":
            self.imp.observe_free_walk(tau_wheel, tau_leg, v_fwd, tilt_deg)

        # 1) Reverse recovery after abort.
        if self.state == "RECOVERING":
            self._rev_left -= 1
            if self._rev_left <= 0:
                self.state = "CRUISE"
                self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
                self._replan_global(rx, ry, goal_xy)
            self._last_cmd = (-0.28, 0.0)
            return self._last_cmd

        # 2) Active NBV peeking state: drive laterally -> rotate toward shadow -> integrate second view!
        if self.state == "PEEKING" and self._peek_xy is not None:
            self.tel.peek_time_s += dt_s
            self._peek_ticks += 1
            dist_p = math.hypot(self._peek_xy[0] - rx, self._peek_xy[1] - ry)
            if self._dwell_left > 0:
                self._dwell_left -= 1
                self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
                blockers = detect_corridor_blockers(depth, k_mat, cam_t, self.omap)
                self._last_blockers = blockers
                if self._peek_shadow_xy is not None:
                    for bl in blockers:
                        if math.hypot(bl.centroid_xy[0] - self._peek_shadow_xy[0], bl.centroid_xy[1] - self._peek_shadow_xy[1]) <= 1.35:
                            self.tel.hidden_detected += 1
                            break
                if self._dwell_left <= 0:
                    self.state = "CRUISE"
                    self._replan_global(rx, ry, goal_xy)
                err = _wrap(self._peek_yaw - yaw)
                self._last_cmd = (0.0, max(-0.75, min(0.75, 1.4 * err)))
                return self._last_cmd
            if dist_p <= 0.42 or self._peek_ticks > 130:
                self._dwell_left = 10
                self._last_cmd = (0.0, 0.0)
                return self._last_cmd
            vx, wz = _steer(self._peek_xy[0], self._peek_xy[1], rx, ry, yaw, max_vx=0.44)
            self._last_cmd = (vx, wz)
            return self._last_cmd

        # 3) Active interaction push state (PCA-synthesized trajectory + early torque-slip abort!).
        if self.state == "PUSHING" and self._active_plan is not None:
            self.tel.push_time_s += dt_s
            self._push_ticks += 1
            if (
                self._contact_start_t is None
                and math.hypot(self._active_plan.contact_xy[0] - rx, self._active_plan.contact_xy[1] - ry) < 1.15
                and (snap.delta_tau_eff >= 7.0 or (self._push_ticks >= 30 and snap.slip_ratio >= 0.45))
            ):
                self._contact_start_t = now_ts
            abort_now = False
            reason = ""
            if self.cfg.use_impedance:
                if snap.abort:
                    abort_now = True
                    reason = snap.reason
            else:
                # Without torque-slip impedance: only slow tilt/height/odom stall abort.
                if snap.abort and snap.reason in ("imu_tilt", "height_drop", "odom_stall"):
                    abort_now = True
                    reason = snap.reason
            if self._push_ticks >= self.cfg.push_max_ticks and not abort_now:
                abort_now = True
                reason = "push_timeout"

            if abort_now:
                self.tel.aborts += 1
                self.tel.abort_reasons.append(reason)
                if self.imp.peak_resistance > self.tel.peak_resistance:
                    self.tel.peak_resistance = self.imp.peak_resistance
                if self.tel.first_abort_latency_s is None:
                    t_ref = self._contact_start_t if self._contact_start_t is not None else self._push_start_t
                    self.tel.first_abort_latency_s = max(0.0, now_ts - t_ref)
                if self._active_blocker is not None:
                    bx, by = self._active_blocker.centroid_xy
                    self.omap.set_taboo_circle(bx, by, 0.72)
                if self._active_entry is not None and reason != "push_timeout":
                    self.affordances.record_outcome(
                        self._active_entry,
                        succeeded=False,
                        peak_resistance=self.imp.peak_resistance,
                        now_ts=now_ts,
                    )
                self._active_plan = None
                self._active_entry = None
                self._active_blocker = None
                self._rev_left = self.cfg.reverse_ticks
                self.state = "RECOVERING"
                self._last_cmd = (-0.28, 0.0)
                return self._last_cmd

            pts = [self._active_plan.pre_xy, self._active_plan.contact_xy, self._active_plan.follow_xy]
            tx, ty = pts[min(self._push_phase, 2)]
            c_xy, f_xy = self._active_plan.contact_xy, self._active_plan.follow_xy
            fdx, fdy = f_xy[0] - c_xy[0], f_xy[1] - c_xy[1]
            flen = math.hypot(fdx, fdy)
            past_push = (
                self._push_phase >= 1
                and flen > 1e-3
                and (((rx - c_xy[0]) * fdx + (ry - c_xy[1]) * fdy) / flen >= 0.70)
            )
            if math.hypot(tx - rx, ty - ry) <= 0.45 or past_push:
                self._push_phase = 3 if past_push else (self._push_phase + 1)
                if self._push_phase >= 3:
                    # Push completed — live 3-probe depth verification for doors!
                    cleared = True
                    if self._active_plan.is_door:
                        self.tel.portal_verifies += 1
                        ok_v, _ = _verify_clear_3probe(depth, k_mat, cam_t, self._active_plan.contact_xy, rz)
                        cleared = ok_v
                        if ok_v:
                            self.tel.portal_cleared += 1
                    if self._active_entry is not None:
                        self.affordances.record_outcome(
                            self._active_entry,
                            succeeded=cleared,
                            peak_resistance=self.imp.peak_resistance,
                            now_ts=now_ts,
                        )
                    self._active_plan = None
                    self._active_entry = None
                    self._active_blocker = None
                    self.state = "CRUISE"
                    self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
                    self._replan_global(rx, ry, goal_xy)
                    self._last_cmd = (0.15, 0.0)
                    return self._last_cmd
                tx, ty = pts[self._push_phase]
            vx, wz = _steer(tx, ty, rx, ry, yaw, max_vx=0.46)
            self._last_cmd = (vx, wz)
            return self._last_cmd

        # 4) CRUISE: periodic Rust perception, affordance arbitration, NBV trigger & 4-state tracking.
        if (self._tick == 1) or (self._tick % self.cfg.replan_every_ticks == 0) or not self.global_wps:
            self.omap.integrate_depth(depth, k_mat, cam_t, rx, ry)
            self._replan_global(rx, ry, goal_xy)
            # Check persistent immovable entries along route via live depth BEFORE probing (handles cleared portals!).
            if self.cfg.use_persist_mem:
                for mem_e in list(self.affordances.entries.values()):
                    if not (mem_e.belief.is_immovable and mem_e.belief.p_movable(now_ts) < 0.25):
                        continue
                    dist_m = math.hypot(mem_e.xy[0] - rx, mem_e.xy[1] - ry)
                    if dist_m > 3.6 or not path_crosses_blocker(self.global_wps, mem_e.xy, hit_radius_m=0.80):
                        continue
                    self.tel.portal_verifies += 1
                    ok_clr, _ = _verify_clear_3probe(depth, k_mat, cam_t, mem_e.xy, rz)
                    if ok_clr:
                        self.tel.portal_cleared += 1
                        mem_e.belief.is_immovable = False
                        mem_e.belief.alpha = mem_e.belief.alpha_prior + 2.0
                        mem_e.belief.beta = mem_e.belief.beta_prior
                        mem_e.belief.updated_ts = float(now_ts)
                        self.omap.taboo_masks = [
                            t for t in self.omap.taboo_masks if math.hypot(t[0] - mem_e.xy[0], t[1] - mem_e.xy[1]) > 0.85
                        ]
                        self._replan_global(rx, ry, goal_xy)
                    else:
                        self.omap.set_taboo_circle(mem_e.xy[0], mem_e.xy[1], 0.72)
                        self._replan_global(rx, ry, goal_xy)
            blockers = detect_corridor_blockers(depth, k_mat, cam_t, self.omap)
            self._last_blockers = blockers
            for bl in blockers:
                dist_b = math.hypot(bl.centroid_xy[0] - rx, bl.centroid_xy[1] - ry)
                if dist_b > 2.8 or not path_crosses_blocker(self.global_wps, bl.centroid_xy, hit_radius_m=0.68):
                    continue
                entry = self.affordances.lookup_or_create(bl.centroid_xy, is_door=bl.is_door_like, now_ts=now_ts)
                # Fast-path bypass if persistent memory already verified immovable and fresh (not cleared by depth).
                if self.cfg.use_persist_mem and entry.belief.is_immovable and entry.belief.p_movable(now_ts) < 0.25:
                    self.omap.set_taboo_circle(entry.xy[0], entry.xy[1], 0.72)
                    self._replan_global(rx, ry, goal_xy)
                    continue
                _, p_len, d_wps, d_len = self.omap.plan_dual_around((rx, ry), goal_xy, bl.centroid_xy, block_radius_m=0.72)
                if p_len is None:
                    continue
                if self._should_push_blocker(entry, bl, rgb, p_len, d_len, now_ts):
                    lat_dir = _depth_open_side(depth)
                    self._active_plan = synthesize_push_plan(bl, (rx, ry), goal_xy, self.omap, lateral_clearance_dir=lat_dir)
                    self._active_entry = entry
                    self._active_blocker = bl
                    self._push_phase = 0 if math.hypot(self._active_plan.pre_xy[0] - rx, self._active_plan.pre_xy[1] - ry) > 0.65 else 1
                    self._push_ticks = 0
                    self._push_start_t = now_ts
                    self._contact_start_t = None
                    self.imp.reset_probe((rx, ry))
                    self.tel.probes_started += 1
                    self.state = "PUSHING"
                    break
                elif d_wps is not None:
                    self.omap.set_taboo_circle(bl.centroid_xy[0], bl.centroid_xy[1], 0.65)
                    self.global_wps = d_wps

            if self.state == "CRUISE":
                carrot = _lookahead_carrot(self.global_wps, rx, ry, look_m=2.8) or goal_xy
                cands = self._run_sweeps(depth, k_mat, cam_t, rx, ry, rz, yaw, carrot)
                # Trigger Active NBV lateral peek only on genuine non-wall corridor occlusion
                # (skip open doorways/jambs where forward path is clear!).
                if self.cfg.use_active_nbv and cands:
                    fwd_c = max(cands, key=lambda c: -abs(float(c["k1"])) - (1.0 if c["shape"] == 1 else 0.0))
                    near_door = any(math.hypot(rx - dw.center_xy[0], ry - dw.center_xy[1]) <= 2.4 for dw in self.omap.doorways)
                    if (
                        not near_door
                        and float(fwd_c["occ_ratio"]) >= self.cfg.nbv_ocl_thresh
                        and fwd_c["shadow_xy"] is not None
                    ):
                        sh_xy = (float(fwd_c["shadow_xy"][0]), float(fwd_c["shadow_xy"][1]))
                        wall_pad = any(
                            self.omap.is_static_wall(sh_xy[0] + dx, sh_xy[1] + dy)
                            for dx, dy in ((0.0, 0.0), (0.35, 0.0), (-0.35, 0.0), (0.0, 0.35), (0.0, -0.35))
                        )
                        if math.hypot(sh_xy[0] - rx, sh_xy[1] - ry) <= 3.0 and not wall_pad:
                            pick = self._pick_nbv_peek(sh_xy, rx, ry, rz, now_ts)
                            if pick is not None:
                                self._peek_xy, self._peek_yaw = pick
                                self._peek_shadow_xy = sh_xy
                                self._peek_ticks = 0
                                self._dwell_left = 0
                                self._peeked_pockets.append((sh_xy[0], sh_xy[1], now_ts))
                                self.tel.nbv_peeks += 1
                                self.state = "PEEKING"
                                vx, wz = _steer(self._peek_xy[0], self._peek_xy[1], rx, ry, yaw, max_vx=0.44)
                                self._last_cmd = (vx, wz)
                                return self._last_cmd
                d_goal = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry)
                exec_cands = [c for c in cands if c["executable"]]
                if d_goal <= 1.25 and any(
                    not bool(c["blocked"])
                    and math.hypot(float(c["goal_xy"][0]) - goal_xy[0], float(c["goal_xy"][1]) - goal_xy[1]) <= 0.85
                    for c in exec_cands
                ):
                    self._local_target = goal_xy
                elif exec_cands:
                    self._local_target = (float(exec_cands[0]["goal_xy"][0]), float(exec_cands[0]["goal_xy"][1]))
                else:
                    self._local_target = carrot

        tgt = self._local_target or _lookahead_carrot(self.global_wps, rx, ry, look_m=2.6) or goal_xy
        vx, wz = _steer(tgt[0], tgt[1], rx, ry, yaw, max_vx=0.50)
        self._last_cmd = (vx, wz)
        return self._last_cmd

    def _replan_global(self, rx: float, ry: float, goal_xy: tuple[float, float]) -> None:
        self.tel.replan_calls += 1
        # Plan over permanent shell + verified immovable taboos only so unclassified doors/boxes
        # remain on the candidate route for expected-cost push-vs-detour arbitration (never pre-bypassed).
        res = self.omap.plan_path((rx, ry), goal_xy, use_dynamic=False)
        self.global_wps = res[0] if res is not None else [goal_xy]
