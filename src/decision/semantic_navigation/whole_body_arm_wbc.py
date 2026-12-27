"""Hierarchical whole-body arm-base controller V2 (Route B) for quadruped door manipulation.

Combines:
- 200 Hz SO(3) operational-space anisotropic impedance + tare-subtracted 12 Hz LPF world
  wrench + radial zero-force admittance + dynamic singularity-safe nullspace posture.
- 50 Hz wheel-legged ONNX RL base locomotion with manipulability-aware whole-body coordination.
- Zero-GT perception entrypoint (`PerceivedDoorTarget` from onboard RGB-D), compliant
  push->pull `PROBE_SWING` auto-discovery, velocity-aligned hinge-free tangent estimation,
  double-probe deadbolt abort (`BetaResistanceBelief` + A* detour), and `HOLD_OPEN_TRAVERSE`
  arm propping for self-closing spring doors.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from decision.semantic_navigation.interactive_perception import (
    OnlineInteractiveMap,
    SpatialAffordanceEntry,
    SpatialAffordanceIndex,
)
from decision.semantic_navigation.proprio_impedance import expected_push_cost
from decision.semantic_navigation.visual_door_handle import PerceivedDoorTarget

ARM_JOINT_NAMES = (
    "piper_joint1", "piper_joint2", "piper_joint3",
    "piper_joint4", "piper_joint5", "piper_joint6",
)
ARM_GRIP_NAMES = ("piper_joint7", "piper_joint8")
ARM_TORQUE_LIMITS = np.array([40.0, 55.0, 45.0, 25.0, 20.0, 18.0], dtype=np.float64)

Q_STOW = np.array([0.0, 0.15, -0.25, 0.0, 0.25, 0.0], dtype=np.float64)
Q_MANIP = np.array([0.0, 2.35, -1.65, 0.0, -0.61, math.pi * 0.5], dtype=np.float64)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _unit2(v: np.ndarray, fallback: tuple[float, float] = (0.0, 1.0)) -> np.ndarray:
    n = float(np.linalg.norm(v[:2]))
    if n < 1e-6:
        return np.array(fallback, dtype=np.float64)
    return v[:2] / n


def _so3_grasp_rot(n_in: np.ndarray) -> np.ndarray:
    """Right-handed SO(3) grasp orientation (det=+1): +X_ee inward, +Y_ee vertical jaw axis."""
    nx, ny = float(n_in[0]), float(n_in[1])
    return np.array(
        [
            [nx, 0.0, ny],
            [ny, 0.0, -nx],
            [0.0, 1.0, 0.0],
        ],
        dtype=np.float64,
    )


def _rot_err_vec(r_des: np.ndarray, r_cur: np.ndarray) -> np.ndarray:
    """Exact SO(3) log-map rotation error vector in world frame mapping r_cur -> r_des."""
    r_err = r_des @ r_cur.T
    cos_th = max(-1.0, min(1.0, 0.5 * (float(np.trace(r_err)) - 1.0)))
    th = math.acos(cos_th)
    skew = 0.5 * (r_err - r_err.T)
    v = np.array([skew[2, 1], skew[0, 2], skew[1, 0]], dtype=np.float64)
    s_th = math.sin(th)
    if th > 1e-4 and abs(s_th) > 1e-4:
        return v * (th / s_th)
    return v


def _task_mat(e_t: np.ndarray, e_r: np.ndarray, diag_vals: tuple[float, float, float]) -> np.ndarray:
    r_task = np.array(
        [
            [e_t[0], e_r[0], 0.0],
            [e_t[1], e_r[1], 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    return r_task @ np.diag(diag_vals) @ r_task.T


def _lookahead(wps: list[tuple[float, float]], rx: float, ry: float, look_m: float = 0.80) -> tuple[float, float]:
    if not wps:
        return (rx, ry)
    if len(wps) == 1:
        return wps[0]
    best_i = min(range(len(wps)), key=lambda i: math.hypot(wps[i][0] - rx, wps[i][1] - ry))
    acc = 0.0
    px, py = wps[best_i]
    for j in range(best_i + 1, len(wps)):
        nx, ny = wps[j]
        seg = math.hypot(nx - px, ny - py)
        if acc + seg >= look_m:
            f = (look_m - acc) / max(1e-6, seg)
            return (px + f * (nx - px), py + f * (ny - py))
        acc += seg
        px, py = nx, ny
    return wps[-1]


def _steer_base(tx: float, ty: float, rx: float, ry: float, yaw: float, max_vx: float = 0.48) -> tuple[float, float, float]:
    dx, dy = tx - rx, ty - ry
    dist = math.hypot(dx, dy)
    if dist < 0.05:
        return (0.0, 0.0, 0.0)
    err = _wrap(math.atan2(dy, dx) - yaw)
    if abs(err) > 0.85:
        return (0.0, 0.0, max(-0.80, min(0.80, 1.35 * err)))
    if abs(err) > 0.40:
        return (min(max_vx, 0.22), 0.0, max(-0.80, min(0.80, 1.25 * err)))
    vx = min(max_vx, max(0.14, 0.85 * dist)) * max(0.4, math.cos(err))
    return (vx, 0.0, max(-0.70, min(0.70, 1.25 * err)))


@dataclass
class ArmWBCIndices:
    """Cached MuJoCo address lookups for the 6-DoF arm, gripper, and wrist sensors."""

    arm_qpos: np.ndarray
    arm_dof: np.ndarray
    arm_act: np.ndarray
    grip_qpos: np.ndarray
    grip_dof: np.ndarray
    grip_act: np.ndarray
    ee_site_id: int
    ee_force_adr: int
    ee_torque_adr: int
    all_arm_dof: np.ndarray

    @classmethod
    def resolve(cls, model: mujoco.MjModel) -> ArmWBCIndices:
        arm_jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ARM_JOINT_NAMES]
        grip_jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ARM_GRIP_NAMES]
        if any(j < 0 for j in arm_jids + grip_jids):
            raise ValueError("Missing arm/gripper joints in MuJoCo model")
        arm_acts = []
        for jid in arm_jids:
            aid = next((i for i in range(int(model.nu)) if int(model.actuator_trnid[i, 0]) == jid), -1)
            if aid < 0:
                raise ValueError(f"Missing actuator for arm joint id {jid}")
            arm_acts.append(aid)
        grip_acts = []
        for jid in grip_jids:
            aid = next((i for i in range(int(model.nu)) if int(model.actuator_trnid[i, 0]) == jid), -1)
            if aid < 0:
                raise ValueError(f"Missing actuator for gripper joint id {jid}")
            grip_acts.append(aid)
        site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "ee_site")
        f_sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "ee_force")
        t_sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "ee_torque")
        if site_id < 0 or f_sid < 0 or t_sid < 0:
            raise ValueError("Missing ee_site / ee_force / ee_torque in MuJoCo model")
        arm_dof = np.array([int(model.jnt_dofadr[j]) for j in arm_jids], dtype=np.intp)
        grip_dof = np.array([int(model.jnt_dofadr[j]) for j in grip_jids], dtype=np.intp)
        return cls(
            arm_qpos=np.array([int(model.jnt_qposadr[j]) for j in arm_jids], dtype=np.intp),
            arm_dof=arm_dof,
            arm_act=np.array(arm_acts, dtype=np.intp),
            grip_qpos=np.array([int(model.jnt_qposadr[j]) for j in grip_jids], dtype=np.intp),
            grip_dof=grip_dof,
            grip_act=np.array(grip_acts, dtype=np.intp),
            ee_site_id=int(site_id),
            ee_force_adr=int(model.sensor_adr[f_sid]),
            ee_torque_adr=int(model.sensor_adr[t_sid]),
            all_arm_dof=arm_dof,
        )


class OperationalSpaceArmImpedance:
    """200 Hz Jacobian operational-space anisotropic impedance + LPF world wrench."""

    def __init__(self, model: mujoco.MjModel, idx: ArmWBCIndices) -> None:
        self.model = model
        self.idx = idx
        self._jacp = np.zeros((3, model.nv), dtype=np.float64)
        self._jacr = np.zeros((3, model.nv), dtype=np.float64)
        self.last_tau = np.zeros(6, dtype=np.float64)
        self._f_tare_site = np.zeros(3, dtype=np.float64)
        self._t_tare_site = np.zeros(3, dtype=np.float64)
        self._f_lp_w = np.zeros(3, dtype=np.float64)
        self._t_lp_w = np.zeros(3, dtype=np.float64)
        self.f_ext_w = np.zeros(3, dtype=np.float64)
        self.tau_ext_w = np.zeros(3, dtype=np.float64)

    def ee_pose(self, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        return (
            data.site_xpos[self.idx.ee_site_id].copy(),
            data.site_xmat[self.idx.ee_site_id].reshape(3, 3).copy(),
        )

    def ee_force_norm(self, data: mujoco.MjData) -> float:
        a = self.idx.ee_force_adr
        return float(np.linalg.norm(data.sensordata[a : a + 3]))

    def read_ee_wrench_world(self, data: mujoco.MjData) -> tuple[np.ndarray, np.ndarray]:
        r_cur = data.site_xmat[self.idx.ee_site_id].reshape(3, 3)
        fa, ta = self.idx.ee_force_adr, self.idx.ee_torque_adr
        return r_cur @ data.sensordata[fa : fa + 3], r_cur @ data.sensordata[ta : ta + 3]

    def tare_wrench(self, data: mujoco.MjData) -> None:
        # Store tare in sensor frame so rotating the wrist never creates phantom world forces.
        fa, ta = self.idx.ee_force_adr, self.idx.ee_torque_adr
        self._f_tare_site = data.sensordata[fa : fa + 3].copy()
        self._t_tare_site = data.sensordata[ta : ta + 3].copy()
        self._f_lp_w[:] = 0.0
        self._t_lp_w[:] = 0.0
        self.f_ext_w[:] = 0.0
        self.tau_ext_w[:] = 0.0

    def update_wrench_200hz(self, data: mujoco.MjData) -> None:
        """12 Hz EMA low-pass filter on site-tared world wrench with soft deadband."""
        r_cur = data.site_xmat[self.idx.ee_site_id].reshape(3, 3)
        fa, ta = self.idx.ee_force_adr, self.idx.ee_torque_adr
        f_w = r_cur @ (data.sensordata[fa : fa + 3] - self._f_tare_site)
        t_w = r_cur @ (data.sensordata[ta : ta + 3] - self._t_tare_site)
        alpha = 0.274  # fc = 12 Hz @ 200 Hz (dt = 0.005 s).
        self._f_lp_w = alpha * f_w + (1.0 - alpha) * self._f_lp_w
        self._t_lp_w = alpha * t_w + (1.0 - alpha) * self._t_lp_w
        fn = float(np.linalg.norm(self._f_lp_w))
        self.f_ext_w = self._f_lp_w * ((fn - 1.5) / fn) if fn > 1.5 else np.zeros(3, dtype=np.float64)
        tn = float(np.linalg.norm(self._t_lp_w))
        self.tau_ext_w = self._t_lp_w * ((tn - 0.15) / tn) if tn > 0.15 else np.zeros(3, dtype=np.float64)

    def write_posture_ctrl(self, data: mujoco.MjData, q_des: np.ndarray, grip_open: bool, grip_force: float = 0.0) -> None:
        self.update_wrench_200hz(data)
        q = data.qpos[self.idx.arm_qpos]
        dq = data.qvel[self.idx.arm_dof]
        bias = data.qfrc_bias[self.idx.arm_dof]
        kp = np.array([38.0, 60.0, 48.0, 22.0, 16.0, 14.0], dtype=np.float64)
        kd = np.array([4.0, 6.4, 5.0, 2.2, 1.6, 1.4], dtype=np.float64)
        tau = np.clip(kp * (q_des - q) - kd * dq + bias, -ARM_TORQUE_LIMITS, ARM_TORQUE_LIMITS)
        data.ctrl[self.idx.arm_act] = tau
        self.last_tau = tau
        self._write_grip(data, open_jaw=grip_open, clamp_force=grip_force)

    def write_osc_ctrl(
        self,
        data: mujoco.MjData,
        *,
        p_des: np.ndarray,
        r_des: np.ndarray,
        kp_pos: np.ndarray | float = 280.0,
        kd_pos: np.ndarray | float = 34.0,
        kp_rot: np.ndarray | float = (3.5, 16.0, 14.0),
        kd_rot: float = 2.4,
        f_ff: np.ndarray | None = None,
        free_wrist_null: bool = False,
        k_null: float = 4.5,
        d_null: float = 1.4,
        grip_open: bool = True,
        grip_force: float = 0.0,
    ) -> None:
        self.update_wrench_200hz(data)
        mujoco.mj_jacSite(self.model, data, self._jacp, self._jacr, self.idx.ee_site_id)
        jp = self._jacp[:, self.idx.arm_dof]
        jr = self._jacr[:, self.idx.arm_dof]
        j_full = np.vstack([jp, jr])

        q = data.qpos[self.idx.arm_qpos]
        dq = data.qvel[self.idx.arm_dof]
        bias = data.qfrc_bias[self.idx.arm_dof]

        p_cur = data.site_xpos[self.idx.ee_site_id]
        r_cur = data.site_xmat[self.idx.ee_site_id].reshape(3, 3)
        v_cur = self._jacp @ data.qvel
        w_cur = self._jacr @ data.qvel

        kp_arr = np.asarray(kp_pos, dtype=np.float64)
        kd_arr = np.asarray(kd_pos, dtype=np.float64)
        err_p = p_des - p_cur
        f_cmd = (kp_arr @ err_p) if kp_arr.ndim == 2 else (np.broadcast_to(kp_arr, (3,)) * err_p)
        f_cmd = f_cmd - ((kd_arr @ v_cur) if kd_arr.ndim == 2 else (np.broadcast_to(kd_arr, (3,)) * v_cur))
        if f_ff is not None:
            f_cmd = f_cmd + f_ff

        # Apply anisotropic rotational stiffness in EE frame so jaws conform to lever tilt.
        m_err_w = _rot_err_vec(r_des, r_cur)
        kp_r = np.broadcast_to(np.asarray(kp_rot, dtype=np.float64), (3,))
        m_cmd = r_cur @ (kp_r * (r_cur.T @ m_err_w)) - kd_rot * w_cur

        tau_task = jp.T @ f_cmd + jr.T @ m_cmd
        jjt = j_full @ j_full.T + 0.030 * np.eye(6)
        j_pinv = j_full.T @ np.linalg.inv(jjt)
        null_proj = np.eye(6) - j_pinv @ j_full
        if free_wrist_null:
            # Leave shoulder yaw (j1), forearm roll (j4), and wrist roll (j6) unconstrained along hinge arcs.
            q_null = np.array([q[0], 2.40, -1.65, q[3], -0.66, q[5]], dtype=np.float64)
        else:
            q_null = Q_MANIP
        tau_null = null_proj @ (k_null * (q_null - q) - d_null * dq)

        tau = np.clip(tau_task + tau_null + bias, -ARM_TORQUE_LIMITS, ARM_TORQUE_LIMITS)
        data.ctrl[self.idx.arm_act] = tau
        self.last_tau = tau
        self._write_grip(data, open_jaw=grip_open, clamp_force=grip_force)

    def _write_grip(self, data: mujoco.MjData, *, open_jaw: bool, clamp_force: float) -> None:
        # PiPER opposing slides: piper_joint7 opens to +0.0475, piper_joint8 opens to -0.0475.
        g_q = data.qpos[self.idx.grip_qpos]
        g_dq = data.qvel[self.idx.grip_dof]
        signs = np.array([1.0, -1.0], dtype=np.float64)
        if open_jaw:
            q_tgt = signs * 0.0475
            f = np.clip(180.0 * (q_tgt - g_q) - 3.5 * g_dq, -45.0, 45.0)
        else:
            q_tgt = signs * 0.002
            f = np.clip(200.0 * (q_tgt - g_q) - 4.0 * g_dq - signs * abs(clamp_force), -55.0, 55.0)
        data.ctrl[self.idx.grip_act] = f


@dataclass
class WristImpedanceMonitor:
    """Strictly observable deadbolt/lock detector using filtered wrench, slip-drop & EE progress."""

    f_crit_n: float = 21.0
    tau_crit_nm: float = 26.0
    progress_min_m: float = 0.025
    stall_ticks_req: int = 12  # 0.24 s sustained stall @ 50 Hz (tolerates slow heavy doors).
    _streak: int = 0
    _anchor_ee: np.ndarray | None = None
    _start_ee: np.ndarray | None = None
    _base_force: float = 0.0
    peak_force_n: float = 0.0
    peak_arm_tau: float = 0.0
    _high_load_early: bool = False
    _spike_ticks: int = 0
    _drop_ticks: int = 0

    def reset(self, ee_pos: np.ndarray, base_force_n: float = 0.0) -> None:
        self._streak = 0
        self._anchor_ee = ee_pos.copy()
        self._start_ee = ee_pos.copy()
        self._base_force = float(base_force_n)
        self.peak_force_n = 0.0
        self.peak_arm_tau = 0.0
        self._high_load_early = False
        self._spike_ticks = 0
        self._drop_ticks = 0

    def update(
        self, ee_pos: np.ndarray, ee_force_n: float, arm_tau: np.ndarray, ee_speed_xy: float = 0.0
    ) -> tuple[bool, float]:
        net_f = max(0.0, float(ee_force_n) - self._base_force)
        tau_n = float(np.linalg.norm(arm_tau))
        self.peak_force_n = max(self.peak_force_n, net_f)
        self.peak_arm_tau = max(self.peak_arm_tau, tau_n)
        if self._start_ee is None:
            self._start_ee = ee_pos.copy()
        total_travel = float(np.linalg.norm(ee_pos[:2] - self._start_ee[:2]))
        # Early spike-and-slip catches locked bars popping out of jaws before opening.
        if net_f >= 21.0 and total_travel < 0.14 and ee_speed_xy < 0.04:
            self._high_load_early = True
            self._spike_ticks += 1
            self._drop_ticks = 0
        elif self._high_load_early and self._spike_ticks >= 2 and net_f <= 6.5 and total_travel < 0.14:
            self._drop_ticks += 1
            if self._drop_ticks >= 6:
                return True, net_f
        if self._anchor_ee is None:
            self._anchor_ee = ee_pos.copy()
        disp = float(np.linalg.norm(ee_pos[:2] - self._anchor_ee[:2]))
        if disp >= self.progress_min_m:
            self._anchor_ee = ee_pos.copy()
            self._streak = 0
            return False, net_f
        if net_f >= self.f_crit_n or tau_n >= self.tau_crit_nm:
            self._streak += 1
        else:
            self._streak = max(0, self._streak - 1)
        return (self._streak >= self.stall_ticks_req), net_f


@dataclass
class WBCTelemetry:
    phase: str = "CRUISE_NAV"
    aborted: bool = False
    abort_reason: str = ""
    abort_latency_s: float | None = None
    discovered_swing_mode: str = ""
    inferred_hinge_side: str = ""
    spring_detected: bool = False
    peak_ee_force_n: float = 0.0
    peak_arm_tau_nm: float = 0.0
    max_handle_deg_obs: float = 0.0
    max_door_deg_obs: float = 0.0
    ee_arc_travel_m: float = 0.0
    reached_goal: bool = False
    fallen: bool = False
    arm_probes: int = 0
    probe_swing_runs: int = 0
    hold_check_runs: int = 0
    memory_hit: str = ""
    events: list[tuple[float, str]] = field(default_factory=list)


class WholeBodyDoorController:
    """Zero-prior hinge-free navigator + compliant arm-base WBC for latched doors."""

    def __init__(
        self,
        model: mujoco.MjModel,
        omap: OnlineInteractiveMap,
        affordances: SpatialAffordanceIndex,
        *,
        perceived_door: PerceivedDoorTarget | None = None,
        door_meta: dict[str, Any] | None = None,
        swing_mode: str | None = None,
        goal_xy: tuple[float, float],
        use_memory: bool = True,
        start_ts: float = 0.0,
    ) -> None:
        self.idx = ArmWBCIndices.resolve(model)
        self.arm = OperationalSpaceArmImpedance(model, self.idx)
        self.omap = omap
        self.affordances = affordances
        self.goal_xy = (float(goal_xy[0]), float(goal_xy[1]))
        self.use_memory = bool(use_memory)
        self._start_ts = float(start_ts)
        self._skip_locked_on_start = False
        self._reused_spring: bool | None = None

        if perceived_door is not None:
            hx, hy, hz = perceived_door.handle_xyz
            self.handle_xy = (float(hx), float(hy))
            self.handle_z = float(hz)
            self.door_normal = _unit2(np.array(perceived_door.door_normal, dtype=np.float64), (0.0, 1.0))
            self.doorway_center_xy = (float(perceived_door.doorway_center_xy[0]), float(perceived_door.doorway_center_xy[1]))
            self.swing_mode = swing_mode if swing_mode in ("push", "pull") else "unknown"
        elif door_meta is not None:
            self.handle_xy = (float(door_meta["handle_xy"][0]), float(door_meta["handle_xy"][1]))
            self.handle_z = float(door_meta["handle_z"])
            self.door_normal = np.array([0.0, 1.0], dtype=np.float64)
            self.doorway_center_xy = self.handle_xy
            req_mode = swing_mode if swing_mode is not None else str(door_meta.get("swing_mode", "unknown"))
            self.swing_mode = req_mode if req_mode in ("push", "pull") else "unknown"
        else:
            raise ValueError("Provide either perceived_door or door_meta")

        self.r_grasp = _so3_grasp_rot(self.door_normal)
        self.entry: SpatialAffordanceEntry = self.affordances.lookup_or_create(
            self.handle_xy, is_door=True, now_ts=self._start_ts
        )

        self.mon = WristImpedanceMonitor()
        self.tel = WBCTelemetry()
        if self.use_memory:
            p_mov = self.entry.belief.p_movable(self._start_ts)
            if self.entry.belief.is_immovable and p_mov < 0.30:
                self.tel.memory_hit = "immovable_skip"
                self.omap.set_taboo_circle(self.doorway_center_xy[0], self.doorway_center_xy[1], 0.90)
                self._skip_locked_on_start = True
            elif self.entry.belief.observations > 0 and p_mov >= 0.45:
                if self.swing_mode == "unknown" and self.entry.known_swing_mode in ("push", "pull"):
                    self.swing_mode = self.entry.known_swing_mode
                    self.tel.discovered_swing_mode = self.swing_mode
                    self.tel.memory_hit = "kinematics_reuse"
                if self.entry.known_spring is not None:
                    self._reused_spring = bool(self.entry.known_spring)
                    if not self.tel.memory_hit:
                        self.tel.memory_hit = "kinematics_reuse"
        self.phase: str = "CRUISE_NAV"
        self._phase_t: float = 0.0
        self._probe_start_t: float = 0.0
        self._probe_sub: int = 0
        self._probe_sub_t: float = 0.0
        self._probe_stall_ticks: int = 0
        self._probe_p0 = np.zeros(2, dtype=np.float64)
        self._swing_start_t: float = 0.0
        self._swing_p0 = np.zeros(2, dtype=np.float64)
        self._swing_t0 = -self.door_normal.copy()
        self._swing_t_hat = -self.door_normal.copy()
        self._swing_theta_hat: float = 0.0
        self._swing_prev_ee = np.zeros(2, dtype=np.float64)
        self._swing_v_r_adm: float = 0.0
        self._swing_f_ret_avg: float = 0.0
        self._hold_u_open = np.array([1.0, 0.0], dtype=np.float64)
        self._hold_t_hat = self.door_normal.copy()
        self._hold_check_p0 = np.zeros(2, dtype=np.float64)
        self._hold_back_drift: float = 0.0
        self._hold_p0_set: bool = False
        self._rel_p0 = np.zeros(3, dtype=np.float64)
        self._rel_p0_set: bool = False
        self._cost_checked_start: bool = False
        self._wrench_tared: bool = False
        self._detour_anchor_xy: tuple[float, float] | None = None
        self._detour_anchor_t: float = 0.0

        self._base_cmd: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._wps: list[tuple[float, float]] = []
        self._p_des = np.array(
            [self.handle_xy[0] - 0.14 * self.door_normal[0], self.handle_xy[1] - 0.14 * self.door_normal[1], self.handle_z],
            dtype=np.float64,
        )
        self._r_des = self.r_grasp.copy()
        self._arm_mode = "posture"
        self._q_des = Q_STOW.copy()
        self._grip_open = True
        self._grip_force = 0.0
        self._kp_pos: np.ndarray = np.array([280.0, 280.0, 280.0], dtype=np.float64)
        self._kd_pos: np.ndarray = np.array([34.0, 34.0, 34.0], dtype=np.float64)
        self._kp_rot: tuple[float, float, float] = (3.5, 16.0, 14.0)
        self._free_wrist_null: bool = False
        self._k_null: float = 4.5
        self._f_ff = np.zeros(3, dtype=np.float64)

    def _replan_door_wps(self, start_xy: tuple[float, float]) -> None:
        res = self.omap.plan_path(start_xy, self.goal_xy, use_dynamic=False)
        if res is None:
            # Back off along -door_normal when start_xy sits inside the inflated taboo disk.
            nx, ny = float(self.door_normal[0]), float(self.door_normal[1])
            for step in (0.4, 0.8, 1.2, 1.6):
                probe = (start_xy[0] - step * nx, start_xy[1] - step * ny)
                res = self.omap.plan_path(probe, self.goal_xy, use_dynamic=False)
                if res is not None:
                    self._wps = [probe, *res[0]]
                    return
            self._wps = [self.goal_xy]
            return
        self._wps = res[0]

    def _set_phase(self, new_phase: str, now_ts: float) -> None:
        if new_phase != self.phase:
            self.phase = new_phase
            self.tel.phase = new_phase
            self._phase_t = now_ts
            if new_phase == "GRASP_AND_DEPRESS":
                self.tel.arm_probes += 1
            elif new_phase == "PROBE_SWING":
                self.tel.probe_swing_runs += 1
            elif new_phase == "HOLD_CHECK":
                self.tel.hold_check_runs += 1
            elif new_phase == "RELEASE_AND_STOW":
                self._rel_p0_set = False
            self.tel.events.append((round(now_ts, 2), new_phase))

    def _stance_xy(self) -> tuple[float, float]:
        return (
            self.handle_xy[0] - 0.72 * float(self.door_normal[0]),
            self.handle_xy[1] - 0.72 * float(self.door_normal[1]),
        )

    def _open_side_vec(self) -> np.ndarray:
        """Unit vector along doorway plane pointing away from hinge toward the open lane."""
        # Regardless of west/east hinge or push/pull, t_hat bends toward the hinge; -t_hat perp points open!
        perp = -self._swing_t_hat - float(np.dot(-self._swing_t_hat, self.door_normal)) * self.door_normal
        if float(np.linalg.norm(perp)) < 1e-4:
            # Fallback orthogonal vector before swing curvature is observed.
            return np.array([float(self.door_normal[1]), -float(self.door_normal[0])], dtype=np.float64)
        return perp / float(np.linalg.norm(perp))

    def _init_swing_state(self, data: mujoco.MjData, ee_pos: np.ndarray, now_ts: float, p0_xy: np.ndarray | None = None) -> None:
        self._swing_start_t = now_ts
        self._swing_p0 = (ee_pos[:2].copy() if p0_xy is None else p0_xy.copy())
        self._swing_t0 = (-self.door_normal.copy() if self.swing_mode == "pull" else self.door_normal.copy())
        self._swing_t_hat = self._swing_t0.copy()
        self._swing_theta_hat = 0.0
        self._swing_prev_ee = ee_pos[:2].copy()
        self._swing_v_r_adm = 0.0
        self._p_des = ee_pos.copy()
        self.mon.reset(ee_pos, base_force_n=min(12.0, self.arm.ee_force_norm(data)))

    def _trigger_deadbolt_abort(self, rx: float, ry: float, now_ts: float, ref_start_t: float) -> tuple[float, float, float]:
        self.tel.aborted = True
        self.tel.abort_reason = "deadbolt_locked"
        self.tel.abort_latency_s = round(now_ts - ref_start_t, 3)
        self.entry.known_spring = None
        self.affordances.record_outcome(
            self.entry,
            succeeded=False,
            peak_resistance=max(45.0, self.mon.peak_force_n * 2.0),
            now_ts=self._start_ts + now_ts,
        )
        self.omap.set_taboo_circle(self.doorway_center_xy[0], self.doorway_center_xy[1], 0.90)
        self._replan_door_wps((rx, ry))
        self._set_phase("ABORT_RELEASE", now_ts)
        return (-0.28, 0.0, 0.0)

    def _finish_swing(self, now_ts: float) -> tuple[float, float, float]:
        if self.use_memory and self._reused_spring is not None:
            self.affordances.record_outcome(
                self.entry,
                succeeded=True,
                peak_resistance=self.mon.peak_force_n,
                now_ts=self._start_ts + now_ts,
            )
            self.affordances.record_door_kinematics(
                self.entry,
                swing_mode=self.swing_mode,
                hinge_side=self.tel.inferred_hinge_side,
                spring_detected=self._reused_spring,
            )
            self.tel.spring_detected = bool(self._reused_spring)
            if self.tel.spring_detected:
                self._hold_u_open = self._open_side_vec()
                self._hold_t_hat = self._swing_t_hat.copy()
                self._swing_f_ret_avg = 18.0
                self._set_phase("HOLD_OPEN_TRAVERSE", now_ts)
            else:
                self._set_phase("RELEASE_AND_STOW", now_ts)
            return (0.0, 0.0, 0.0)
        self._hold_p0_set = False
        self._hold_back_drift = 0.0
        self._set_phase("HOLD_CHECK", now_ts)
        return (0.0, 0.0, 0.0)

    def _build_traverse_wps(self) -> list[tuple[float, float]]:
        p0 = self._swing_p0
        n_in = self.door_normal
        u_open = self._open_side_vec()
        if self.swing_mode == "pull":
            return [
                (float(p0[0] - 0.10 * u_open[0] - 2.00 * n_in[0]), float(p0[1] - 0.10 * u_open[1] - 2.00 * n_in[1])),
                (float(p0[0] - 0.12 * u_open[0] - 0.90 * n_in[0]), float(p0[1] - 0.12 * u_open[1] - 0.90 * n_in[1])),
                (float(p0[0] - 0.24 * u_open[0] + 0.35 * n_in[0]), float(p0[1] - 0.24 * u_open[1] + 0.35 * n_in[1])),
                (float(p0[0] - 0.28 * u_open[0] + 1.55 * n_in[0]), float(p0[1] - 0.28 * u_open[1] + 1.55 * n_in[1])),
                self.goal_xy,
            ]
        return [
            (float(p0[0] - 0.22 * u_open[0] + 1.05 * n_in[0]), float(p0[1] - 0.22 * u_open[1] + 1.05 * n_in[1])),
            self.goal_xy,
        ]

    def update_50hz(
        self,
        data: mujoco.MjData,
        *,
        rx: float,
        ry: float,
        rz: float,
        yaw: float,
        now_ts: float,
    ) -> tuple[float, float, float]:
        """Advance high-level WBC state machine at 50 Hz and return base (vx, vy, wz)."""
        ee_pos, _ = self.arm.ee_pose(data)
        ee_f = self.arm.ee_force_norm(data)
        self.tel.peak_ee_force_n = max(self.tel.peak_ee_force_n, ee_f)
        self.tel.peak_arm_tau_nm = max(self.tel.peak_arm_tau_nm, float(np.linalg.norm(self.arm.last_tau)))
        elapsed = now_ts - self._phase_t
        n_in = self.door_normal
        yaw_in = math.atan2(float(n_in[1]), float(n_in[0]))

        if self.use_memory and not self._cost_checked_start:
            self._cost_checked_start = True
            if self._skip_locked_on_start:
                self._skip_locked_on_start = False
                self._replan_door_wps((rx, ry))
                self._set_phase("DETOUR_NAV", now_ts)
                self._arm_mode = "posture"
                self._q_des = Q_STOW
                self._grip_open = True
                self._grip_force = 0.0
                self._base_cmd = (0.0, 0.0, 0.0)
                return self._base_cmd
            if self.entry.belief.observations > 0:
                _, push_len, _, detour_len = self.omap.plan_dual_around(
                    (rx, ry), self.goal_xy, self.doorway_center_xy, block_radius_m=0.90
                )
                if push_len is not None and detour_len is not None:
                    should_push, _, _ = expected_push_cost(
                        self.entry.belief, push_len, detour_len, self._start_ts
                    )
                    if not should_push:
                        self.tel.memory_hit = "cost_detour_skip"
                        self.omap.set_taboo_circle(self.doorway_center_xy[0], self.doorway_center_xy[1], 0.90)
                        self._replan_door_wps((rx, ry))
                        self._set_phase("DETOUR_NAV", now_ts)
                        self._arm_mode = "posture"
                        self._q_des = Q_STOW
                        self._grip_open = True
                        self._grip_force = 0.0
                        self._base_cmd = (0.0, 0.0, 0.0)
                        return self._base_cmd
        elif self._skip_locked_on_start:
            self._skip_locked_on_start = False
            self._replan_door_wps((rx, ry))
            self._set_phase("DETOUR_NAV", now_ts)
            self._arm_mode = "posture"
            self._q_des = Q_STOW
            self._grip_open = True
            self._grip_force = 0.0
            self._base_cmd = (0.0, 0.0, 0.0)
            return self._base_cmd

        # 1) Cruise toward doorway stance with arm safely stowed.
        if self.phase == "CRUISE_NAV":
            self._arm_mode = "posture"
            self._q_des = Q_STOW
            self._grip_open = True
            self._grip_force = 0.0
            st_xy = self._stance_xy()
            if math.hypot(st_xy[0] - rx, st_xy[1] - ry) <= 1.25:
                self._set_phase("APPROACH_STANCE", now_ts)
                return self._base_cmd
            self._base_cmd = _steer_base(st_xy[0], st_xy[1], rx, ry, yaw, max_vx=0.44)
            return self._base_cmd

        # 2) Align precisely at manipulation stance facing inward door normal.
        if self.phase == "APPROACH_STANCE":
            self._arm_mode = "posture"
            self._q_des = Q_MANIP
            self._grip_open = True
            st_xy = self._stance_xy()
            ex, ey = st_xy[0] - rx, st_xy[1] - ry
            yaw_err = _wrap(yaw_in - yaw)
            dist = math.hypot(ex, ey)
            if (dist <= 0.08 and abs(yaw_err) <= 0.12) or elapsed >= 6.0:
                self._base_cmd = (0.0, 0.0, 0.0)
                self._set_phase("REACH_HANDLE", now_ts)
                return self._base_cmd
            cy, sy = math.cos(yaw), math.sin(yaw)
            vx = max(-0.28, min(0.32, 0.9 * (ex * cy + ey * sy)))
            vy = max(-0.26, min(0.26, 0.9 * (-ex * sy + ey * cy)))
            wz = max(-0.65, min(0.65, 1.35 * yaw_err))
            self._base_cmd = (vx, vy, wz)
            return self._base_cmd

        # 3) Move EE smoothly from pre-grasp standoff to wrap parallel jaws over lever.
        if self.phase == "REACH_HANDLE":
            self._base_cmd = (0.0, 0.0, 0.0)
            self._arm_mode = "osc"
            self._free_wrist_null = False
            self._kp_pos = np.array([340.0, 340.0, 380.0], dtype=np.float64)
            self._kd_pos = np.array([38.0, 38.0, 42.0], dtype=np.float64)
            self._kp_rot = (18.0, 20.0, 20.0)
            self._f_ff = np.zeros(3, dtype=np.float64)
            self._r_des = self.r_grasp
            self._grip_open = True
            self._grip_force = 0.0
            if not self._wrench_tared and elapsed >= 0.50:
                # Tare in free air at pre-grasp standoff before lever contact preload.
                self.arm.tare_wrench(data)
                self._wrench_tared = True
            if elapsed < 0.75:
                off = -0.14
            elif elapsed < 1.35:
                off = -0.14 + (0.018 + 0.14) * ((elapsed - 0.75) / 0.60)
            else:
                off = 0.018
            self._p_des = np.array(
                [self.handle_xy[0] + off * n_in[0], self.handle_xy[1] + off * n_in[1], self.handle_z],
                dtype=np.float64,
            )
            err = float(np.linalg.norm(self._p_des - ee_pos))
            if (elapsed >= 1.85 and err <= 0.045) or elapsed >= 2.9:
                self._set_phase("GRASP_AND_DEPRESS", now_ts)
            return self._base_cmd

        # 4) Clamp jaws onto lever and apply compliant downward motion to retract latch bolt.
        if self.phase == "GRASP_AND_DEPRESS":
            self._base_cmd = (0.0, 0.0, 0.0)
            self._arm_mode = "osc"
            self._free_wrist_null = False
            self._grip_open = False
            self._grip_force = 38.0
            self._kp_pos = np.array([280.0, 300.0, 440.0], dtype=np.float64)
            self._kd_pos = np.array([30.0, 32.0, 44.0], dtype=np.float64)
            self._kp_rot = (12.0, 18.0, 16.0)
            self._r_des = self.r_grasp
            if elapsed < 0.55:
                self._p_des = np.array(
                    [self.handle_xy[0] + 0.018 * n_in[0], self.handle_xy[1] + 0.018 * n_in[1], self.handle_z],
                    dtype=np.float64,
                )
                self._f_ff = np.zeros(3, dtype=np.float64)
            else:
                frac = min(1.0, (elapsed - 0.55) / 0.75)
                self._p_des = np.array(
                    [self.handle_xy[0] + 0.018 * n_in[0], self.handle_xy[1] + 0.018 * n_in[1], self.handle_z - 0.110 * frac],
                    dtype=np.float64,
                )
                self._f_ff = np.array([0.0, 0.0, -28.0 * frac], dtype=np.float64)
            if elapsed >= 1.48:
                if self.swing_mode == "unknown":
                    self._probe_start_t = now_ts
                    self._probe_sub = 0
                    self._probe_sub_t = now_ts
                    self._probe_stall_ticks = 0
                    self._probe_p0 = ee_pos[:2].copy()
                    self._p_des = ee_pos.copy()
                    self.mon.reset(ee_pos, base_force_n=min(12.0, ee_f))
                    self._set_phase("PROBE_SWING", now_ts)
                else:
                    self._init_swing_state(data, ee_pos, now_ts)
                    self._set_phase("WHOLE_BODY_SWING", now_ts)
            return self._base_cmd

        # 4b) Blind compliant double-probe (push -> pull) when swing_mode is unknown.
        if self.phase == "PROBE_SWING":
            self._arm_mode = "osc"
            self._free_wrist_null = True
            self._grip_open = False
            self._grip_force = 48.0
            probe_dir = n_in if self._probe_sub == 0 else -n_in
            sub_el = now_ts - self._probe_sub_t
            e_r = np.array([-probe_dir[1], probe_dir[0]], dtype=np.float64)
            self._kp_pos = _task_mat(probe_dir, e_r, (240.0, 20.0, 320.0))
            self._kd_pos = _task_mat(probe_dir, e_r, (30.0, 24.0, 36.0))
            self._kp_rot = (3.0, 14.0, 12.0)
            self._r_des = self.r_grasp
            disp = float(np.dot(ee_pos[:2] - self._probe_p0, probe_dir))
            # Use probe-axis force only so perpendicular lever preload never triggers false stalls.
            f_axis = float(np.dot(self.arm.f_ext_w[:2], probe_dir))
            f_ext_n = max(f_axis, max(0.0, ee_f - self.mon._base_force))
            if self._probe_sub == 0:
                f_mag = 30.0
                lead_m = min(0.09, 0.22 * sub_el)
                self._base_cmd = (0.12, 0.0, 0.0) if (disp > 0.022 and f_ext_n < 8.0) else (0.0, 0.0, 0.0)
            else:
                f_mag = 24.0
                lead_m = min(0.06, 0.14 * sub_el)
                self._base_cmd = (0.0, 0.0, 0.0)
            self._p_des[:2] = self._probe_p0 + lead_m * probe_dir
            self._p_des[2] = self.handle_z - 0.055
            self._f_ff = np.array([f_mag * probe_dir[0], f_mag * probe_dir[1], -6.0], dtype=np.float64)

            if disp >= 0.045 and f_ext_n < 20.0:
                self.swing_mode = "push" if self._probe_sub == 0 else "pull"
                self.tel.discovered_swing_mode = self.swing_mode
                self._init_swing_state(data, ee_pos, now_ts, p0_xy=self._probe_p0)
                self._set_phase("WHOLE_BODY_SWING", now_ts)
                return self._base_cmd
            if sub_el >= 0.15 and f_ext_n >= 18.0 and disp < 0.028:
                self._probe_stall_ticks += 1
            else:
                self._probe_stall_ticks = max(0, self._probe_stall_ticks - 1)
            if self._probe_sub == 0:
                if self._probe_stall_ticks >= 10 or sub_el >= 0.58:
                    self._probe_sub = 1
                    self._probe_sub_t = now_ts
                    self._probe_stall_ticks = 0
                    self._p_des[:2] = self._probe_p0.copy()
            elif self._probe_stall_ticks >= 12 or sub_el >= 0.62:
                return self._trigger_deadbolt_abort(rx, ry, now_ts, self._probe_start_t)
            return self._base_cmd

        # 5) Hinge-free inscribed-angle tangent + 200 Hz radial zero-force admittance swing.
        if self.phase == "WHOLE_BODY_SWING":
            self._arm_mode = "osc"
            self._free_wrist_null = True
            self._grip_open = False
            self._grip_force = 48.0

            dp = ee_pos[:2] - self._swing_p0
            chord_len = float(np.linalg.norm(dp))
            self.tel.ee_arc_travel_m = max(self.tel.ee_arc_travel_m, chord_len)
            dt = 0.02
            ee_speed_vec = (ee_pos[:2] - self._swing_prev_ee) / dt
            self._swing_prev_ee = ee_pos[:2].copy()
            ee_speed_xy = float(np.linalg.norm(ee_speed_vec))

            # Velocity-aligned hinge-free tangent estimation eliminates 2x chord overshoot & hinge tension.
            if chord_len >= 0.14 and ee_speed_xy >= 0.055:
                v_dir = ee_speed_vec / ee_speed_xy
                t0 = self._swing_t0
                if float(np.dot(v_dir, self._swing_t_hat)) >= 0.35:
                    ang_cur = math.atan2(float(t0[0] * self._swing_t_hat[1] - t0[1] * self._swing_t_hat[0]), float(np.dot(t0, self._swing_t_hat)))
                    ang_v = math.atan2(float(t0[0] * v_dir[1] - t0[1] * v_dir[0]), float(np.dot(t0, v_dir)))
                    ang_tgt = max(-math.radians(92.0), min(math.radians(92.0), ang_v))
                    max_step = dt * max(0.12, ee_speed_xy / 0.85)
                    ang_new = ang_cur + max(-max_step, min(max_step, 0.22 * (ang_tgt - ang_cur)))
                    ca, sa = math.cos(ang_new), math.sin(ang_new)
                    self._swing_t_hat = np.array([ca * t0[0] - sa * t0[1], sa * t0[0] + ca * t0[1]], dtype=np.float64)
                    self._swing_theta_hat = ang_new
                    self.tel.max_door_deg_obs = max(self.tel.max_door_deg_obs, abs(math.degrees(self._swing_theta_hat)))
                    if abs(self._swing_theta_hat) >= math.radians(10.0):
                        u_open = self._open_side_vec()
                        n_right = np.array([n_in[1], -n_in[0]], dtype=np.float64)
                        self.tel.inferred_hinge_side = "left" if float(np.dot(u_open, n_right)) > 0.0 else "right"

            t_hat = self._swing_t_hat
            r_hat = np.array([-t_hat[1], t_hat[0]], dtype=np.float64)
            n_hat = -t_hat if self.swing_mode == "pull" else t_hat

            # Radial zero-force admittance yields freely to unknown door radius & hinge side.
            f_r = float(np.dot(r_hat, self.arm.f_ext_w[:2]))
            self._swing_v_r_adm = max(-0.22, min(0.22, (1.5 * self._swing_v_r_adm + dt * f_r) / (1.5 + 18.0 * dt)))

            # Manipulability / reach rate-gating prevents arm saturation when base lags on pull.
            v_t = float(np.dot(ee_speed_vec, t_hat))
            sh_xy = np.array([rx + 0.14 * math.cos(yaw), ry + 0.14 * math.sin(yaw)], dtype=np.float64)
            reach = float(np.linalg.norm(ee_pos[:2] - sh_xy))
            reach_scale = 1.0 if reach <= 0.62 else max(0.20, 1.0 - (reach - 0.62) / 0.12)
            v_open = (0.26 if self.swing_mode == "pull" else 0.32) * reach_scale

            # Advance tangential reference with anti-windup lead cap.
            p_next = self._p_des[:2] + dt * (v_open * t_hat + self._swing_v_r_adm * r_hat)
            delta_p = p_next - ee_pos[:2]
            lead_t = max(-0.02, min(0.065, float(np.dot(delta_p, t_hat))))
            lead_r = max(-0.05, min(0.05, float(np.dot(delta_p, r_hat))))
            self._p_des[:2] = ee_pos[:2] + lead_t * t_hat + lead_r * r_hat
            self._p_des[2] = self.handle_z - (0.060 if abs(math.degrees(self._swing_theta_hat)) < 14.0 else 0.025)

            self._kp_pos = _task_mat(t_hat, r_hat, (240.0, 18.0, 320.0))
            self._kd_pos = _task_mat(t_hat, r_hat, (32.0, 24.0, 36.0))
            self._kp_rot = (3.5, 14.0, 12.0)
            self._r_des = _so3_grasp_rot(n_hat)

            # Adaptive tangential feedforward ramps up on heavy/damped or spring-loaded doors.
            f_t_ff = 28.0 if self.swing_mode == "pull" else 30.0
            if 0.008 <= v_t < 0.065:
                f_t_ff = 38.0
            z_ff = -6.0 if abs(math.degrees(self._swing_theta_hat)) < 14.0 else 0.0
            self._f_ff = np.array([f_t_ff * t_hat[0], f_t_ff * t_hat[1], z_ff], dtype=np.float64)

            # Strictly observable deadbolt detection: once opened >= 0.35 m, never classify as locked.
            abort_now, _ = self.mon.update(ee_pos, ee_f, self.arm.last_tau, ee_speed_xy=ee_speed_xy)
            if abort_now and elapsed >= 0.30:
                if self.tel.ee_arc_travel_m >= 0.85:
                    self._base_cmd = self._finish_swing(now_ts)
                    return self._base_cmd
                if self.tel.ee_arc_travel_m < 0.35:
                    return self._trigger_deadbolt_abort(rx, ry, now_ts, self._swing_start_t)

            # Whole-body base coordination: pull follows door normal, push stays clear of doorway jambs.
            if self.swing_mode == "pull":
                tgt_b = ee_pos[:2] - 0.72 * n_hat
                yaw_tgt = math.atan2(float(n_hat[1]), float(n_hat[0]))
            else:
                u_open = self._open_side_vec()
                shift = 0.14 * abs(math.sin(self._swing_theta_hat))
                tgt_b = ee_pos[:2] - 0.72 * n_in - shift * u_open
                yaw_tgt = yaw_in
            cy, sy = math.cos(yaw), math.sin(yaw)
            ex, ey = float(tgt_b[0]) - rx, float(tgt_b[1]) - ry
            vx = max(-0.38, min(0.38, 1.25 * (ex * cy + ey * sy)))
            vy = max(-0.34, min(0.34, 1.25 * (-ex * sy + ey * cy)))
            wz = max(-0.60, min(0.60, 1.10 * _wrap(yaw_tgt - yaw)))
            self._base_cmd = (vx, vy, wz)

            if (abs(math.degrees(self._swing_theta_hat)) >= 72.0 and self.tel.ee_arc_travel_m >= 1.04) or self.tel.ee_arc_travel_m >= 1.22 or elapsed >= 6.8:
                self._base_cmd = self._finish_swing(now_ts)
            return self._base_cmd

        # 5b) Zero-stiffness passive drift check after 0.25 s recoil settling to detect spring closers.
        if self.phase == "HOLD_CHECK":
            self._base_cmd = (0.0, 0.0, 0.0)
            self._arm_mode = "osc"
            self._free_wrist_null = True
            self._k_null = 0.0
            self._grip_open = False
            self._grip_force = 40.0
            t_hat = self._swing_t_hat
            r_hat = np.array([-t_hat[1], t_hat[0]], dtype=np.float64)
            self._kp_pos = np.array([0.0, 0.0, 220.0], dtype=np.float64)
            self._kd_pos = _task_mat(t_hat, r_hat, (4.0, 10.0, 28.0))
            self._kp_rot = (0.0, 0.0, 0.0)
            self._f_ff = np.zeros(3, dtype=np.float64)
            if elapsed >= 0.28:
                if not self._hold_p0_set:
                    self._hold_check_p0 = ee_pos[:2].copy()
                    self._hold_p0_set = True
                back_drift = float(np.dot(self._hold_check_p0 - ee_pos[:2], t_hat))
                self._hold_back_drift = max(self._hold_back_drift, back_drift)
            if elapsed >= 0.95:
                self.affordances.record_outcome(
                    self.entry, succeeded=True, peak_resistance=self.mon.peak_force_n, now_ts=self._start_ts + now_ts
                )
                spring = bool(self._hold_back_drift >= 0.025)
                self.affordances.record_door_kinematics(
                    self.entry,
                    swing_mode=self.swing_mode,
                    hinge_side=self.tel.inferred_hinge_side,
                    spring_detected=spring,
                )
                if spring:
                    self.tel.spring_detected = True
                    self._hold_u_open = self._open_side_vec()
                    self._hold_t_hat = self._swing_t_hat.copy()
                    self._swing_f_ret_avg = max(14.0, 18.0)
                    self._set_phase("HOLD_OPEN_TRAVERSE", now_ts)
                else:
                    self._set_phase("RELEASE_AND_STOW", now_ts)
            return self._base_cmd

        # 5c) Self-closing spring door: keep arm bracing door open while chassis clears portal.
        if self.phase == "HOLD_OPEN_TRAVERSE":
            u_open = self._hold_u_open
            t_hat = self._hold_t_hat
            self._arm_mode = "osc"
            self._free_wrist_null = True
            self._grip_open = (self.swing_mode == "push")
            self._grip_force = 0.0 if self.swing_mode == "push" else 34.0
            f_prop = max(16.0, min(32.0, 1.35 * self._swing_f_ret_avg))
            self._kp_pos = _task_mat(t_hat, np.array([-t_hat[1], t_hat[0]]), (180.0, 20.0, 260.0))
            self._kd_pos = _task_mat(t_hat, np.array([-t_hat[1], t_hat[0]]), (26.0, 22.0, 30.0))
            self._f_ff = np.array([f_prop * t_hat[0], f_prop * t_hat[1], 0.0], dtype=np.float64)
            self._p_des = np.array([ee_pos[0] + 0.06 * t_hat[0], ee_pos[1] + 0.06 * t_hat[1], self.handle_z], dtype=np.float64)
            base_along = float(np.dot(np.array([rx, ry]) - self._swing_p0, n_in))
            if self.swing_mode == "push":
                tgt = self._swing_p0 + 0.12 * u_open + 1.25 * n_in
                self._base_cmd = _steer_base(float(tgt[0]), float(tgt[1]), rx, ry, yaw, max_vx=0.42)
                if base_along >= 0.65 or elapsed >= 4.5:
                    self._wps = self._build_traverse_wps()
                    self._set_phase("TRAVERSE_DOOR", now_ts)
            else:
                tgt = self._swing_p0 + 0.30 * u_open - 0.15 * n_in
                self._base_cmd = _steer_base(float(tgt[0]), float(tgt[1]), rx, ry, yaw, max_vx=0.38)
                if base_along >= -0.20 or elapsed >= 4.0:
                    self._wps = self._build_traverse_wps()
                    self._set_phase("TRAVERSE_DOOR", now_ts)
            return self._base_cmd

        # 6) Safe abort release: open jaws, back away, stow arm, plan detour around taboo.
        if self.phase == "ABORT_RELEASE":
            self._arm_mode = "posture"
            self._q_des = Q_STOW
            self._grip_open = True
            self._grip_force = 0.0
            if elapsed < 1.15:
                self._base_cmd = (-0.28, 0.0, 0.0)
            else:
                self._replan_door_wps((rx, ry))
                self._set_phase("DETOUR_NAV", now_ts)
                self._base_cmd = (0.0, 0.0, 0.0)
            return self._base_cmd

        # 7) Successful non-spring open: open jaws clear BEFORE retracting and stowing arm.
        if self.phase == "RELEASE_AND_STOW":
            if not self._rel_p0_set:
                self._rel_p0 = ee_pos.copy()
                self._rel_p0_set = True
            self._grip_open = True
            self._grip_force = 0.0
            n_hat = -self._swing_t_hat if self.swing_mode == "pull" else self._swing_t_hat
            if elapsed < 0.22:
                self._arm_mode = "osc"
                self._free_wrist_null = True
                self._kp_pos = np.array([90.0, 90.0, 180.0], dtype=np.float64)
                self._kd_pos = np.array([18.0, 18.0, 26.0], dtype=np.float64)
                self._f_ff = np.zeros(3, dtype=np.float64)
                self._p_des = self._rel_p0.copy()
                self._base_cmd = (0.0, 0.0, 0.0)
            elif elapsed < 0.62:
                self._arm_mode = "osc"
                self._free_wrist_null = True
                self._kp_pos = np.array([90.0, 90.0, 180.0], dtype=np.float64)
                self._kd_pos = np.array([18.0, 18.0, 26.0], dtype=np.float64)
                self._f_ff = np.zeros(3, dtype=np.float64)
                frac = (elapsed - 0.22) / 0.40
                self._p_des = self._rel_p0 - (0.16 * frac) * np.array([n_hat[0], n_hat[1], 0.0], dtype=np.float64)
                self._base_cmd = (-0.26 if self.swing_mode == "pull" else 0.0, 0.0, 0.0)
            elif elapsed < 1.35:
                self._arm_mode = "posture"
                self._q_des = Q_STOW
                self._base_cmd = (-0.24 if self.swing_mode == "pull" else 0.0, 0.0, 0.0)
            else:
                self._arm_mode = "posture"
                self._q_des = Q_STOW
                self._wps = self._build_traverse_wps()
                self._set_phase("TRAVERSE_DOOR", now_ts)
                self._base_cmd = (0.0, 0.0, 0.0)
            return self._base_cmd

        # 8) Traverse through opened door or along alternate A* detour.
        self._arm_mode = "posture"
        self._q_des = Q_STOW
        self._grip_open = True
        self._grip_force = 0.0
        if self.phase == "TRAVERSE_DOOR":
            if math.hypot(self._wps[0][0] - rx, self._wps[0][1] - ry) <= 0.42 and len(self._wps) > 1:
                self._wps.pop(0)
            tgt = self._wps[0]
            self._base_cmd = _steer_base(tgt[0], tgt[1], rx, ry, yaw, max_vx=0.48)
        else:
            if not self._wps:
                self._replan_door_wps((rx, ry))
            if self._detour_anchor_xy is None:
                self._detour_anchor_xy = (rx, ry)
                self._detour_anchor_t = now_ts
            elif math.hypot(rx - self._detour_anchor_xy[0], ry - self._detour_anchor_xy[1]) >= 0.25:
                self._detour_anchor_xy = (rx, ry)
                self._detour_anchor_t = now_ts
            elif (now_ts - self._detour_anchor_t) >= 2.5:
                self._replan_door_wps((rx, ry))
                self._detour_anchor_xy = (rx, ry)
                self._detour_anchor_t = now_ts
            tgt = _lookahead(self._wps, rx, ry, look_m=0.80)
            self._base_cmd = _steer_base(tgt[0], tgt[1], rx, ry, yaw, max_vx=0.60)
        return self._base_cmd

    def apply_arm_200hz(self, data: mujoco.MjData) -> None:
        if self._arm_mode == "osc":
            self.arm.write_osc_ctrl(
                data,
                p_des=self._p_des,
                r_des=self._r_des,
                kp_pos=self._kp_pos,
                kd_pos=self._kd_pos,
                kp_rot=self._kp_rot,
                f_ff=self._f_ff,
                free_wrist_null=self._free_wrist_null,
                k_null=(0.0 if self.phase == "HOLD_CHECK" else 4.5),
                grip_open=self._grip_open,
                grip_force=self._grip_force,
            )
        else:
            self.arm.write_posture_ctrl(
                data, self._q_des, grip_open=self._grip_open, grip_force=self._grip_force
            )


def step_wbc_tick(
    engine: Any,
    wbc: WholeBodyDoorController,
    base_cmd: tuple[float, float, float],
    latch_cb: Callable[[mujoco.MjModel, mujoco.MjData], None] | None = None,
) -> Any:
    """Advance one 50 Hz control tick (4 x 200 Hz physics substeps with arm impedance + latch)."""
    from sim.compat.engine.core.engine import VelocityCommand

    engine.set_cmd_vel(VelocityCommand(linear_x=base_cmd[0], linear_y=base_cmd[1], angular_z=base_cmd[2]))
    with engine._data_lock:
        engine._watchdog_cmd_vel()
        engine._step_policy()
        if hasattr(engine, "_wheel_brake_qpos_mj"):
            # Keep parking wheel-lock disengaged under whole-body arm compliance control.
            engine._wheel_brake_qpos_mj = None
            engine._wheel_brake_idle_s = 0.0
        engine._last_policy_update_sim_time = engine._sim_time
        n_sub = max(1, round(engine._control_dt / engine._physics_dt))
        for _ in range(n_sub):
            engine._refresh_leg_torque_ctrl()
            wbc.apply_arm_200hz(engine._data)
            if latch_cb is not None:
                latch_cb(engine._model, engine._data)
            mujoco.mj_step(engine._model, engine._data)
        engine._sim_time += engine._control_dt
    return engine.get_robot_state()
