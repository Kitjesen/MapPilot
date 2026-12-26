"""Headless Thunder V4 6-DoF gait-jitter extractor and SE(3) pose overlay."""

from __future__ import annotations

import json
import math
import warnings
from pathlib import Path
from typing import Any, Sequence

import numpy as np
from scipy.signal import butter, sosfiltfilt
from sim.tools.vln_sim.contracts import SCHEMA_VERSION, GaitBin, GaitJitterBank

DEFAULT_DT_S = 0.02
DEFAULT_WARMUP_S = 1.0
THUNDER_ROBOT_ID = "thunder_v4_policy"
ANALYTIC_ROBOT_ID = "quadruped_analytic"
DEFAULT_GAIT_BINS: tuple[tuple[str, float, float], ...] = (
    ("idle", 0.0, 0.0),
    ("slow_walk", 0.4, 0.0),
    ("fast_walk", 0.9, 0.0),
    ("turn_left", 0.3, 0.8),
    ("turn_right", 0.3, -0.8),
)

_REPO_ROOT = Path(__file__).resolve().parents[4]
_DEFAULT_ROBOT_XML = _REPO_ROOT / "sim" / "packages" / "robots" / "doso" / "thunder_v4" / "mjcf" / "thunderv4.xml"


def _resolve_default_assets(
    robot_xml: Path | None = None,
    policy_path: Path | None = None,
) -> tuple[Path | None, Path | None]:
    xml_path = Path(robot_xml) if robot_xml is not None else _DEFAULT_ROBOT_XML
    if not xml_path.is_file():
        xml_path = None

    pol_path: Path | None = None
    if policy_path is not None:
        cand = Path(policy_path)
        pol_path = cand if cand.is_file() else None
    else:
        try:
            from sim.catalog import resolve_robot_default_policy

            cand = Path(resolve_robot_default_policy(_REPO_ROOT, "thunderv4@1.0.3")["artifact"])
            if cand.is_file():
                pol_path = cand
        except Exception:
            pol_path = None
    return xml_path, pol_path


def thunder_assets_available(
    robot_xml: Path | None = None,
    policy_path: Path | None = None,
) -> bool:
    """Return True when MuJoCo, ONNX Runtime, and Thunder V4 assets are usable."""
    try:
        import mujoco
        import onnxruntime
    except Exception:
        return False
    xml_path, pol_path = _resolve_default_assets(robot_xml=robot_xml, policy_path=policy_path)
    return xml_path is not None and pol_path is not None


def _rpy_from_wxyz(quat_wxyz: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = (float(quat_wxyz[i]) for i in range(4))
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def _rot_zyx(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _rpy_from_rot(rot: np.ndarray) -> tuple[float, float, float]:
    sin_pitch = max(-1.0, min(1.0, float(-rot[2, 0])))
    pitch = math.asin(sin_pitch)
    roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
    yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    return roll, pitch, yaw


def _detrend_body_residuals(
    world_poses_6dof: np.ndarray,
    dt_s: float,
    highpass_hz: float = 0.25,
) -> np.ndarray:
    """Project world poses into body-frame increments and isolate periodic residuals."""
    n = len(world_poses_6dof)
    yaw_u = np.unwrap(world_poses_6dof[:, 5])
    if n >= 2:
        dxy = np.diff(world_poses_6dof[:, :2], axis=0)
        mid_yaw = 0.5 * (yaw_u[:-1] + yaw_u[1:])
        c, s = np.cos(mid_yaw), np.sin(mid_yaw)
        bx = np.concatenate(([0.0], np.cumsum(c * dxy[:, 0] + s * dxy[:, 1])))
        by = np.concatenate(([0.0], np.cumsum(-s * dxy[:, 0] + c * dxy[:, 1])))
    else:
        bx = np.zeros(n, dtype=np.float64)
        by = np.zeros(n, dtype=np.float64)

    raw = np.column_stack(
        (bx, by, world_poses_6dof[:, 2], world_poses_6dof[:, 3], world_poses_6dof[:, 4], yaw_u)
    )
    t = np.arange(n, dtype=np.float64) * dt_s
    fs = 1.0 / dt_s
    use_hp = n >= 20 and 0.0 < highpass_hz < 0.45 * fs
    sos = butter(2, highpass_hz, btype="highpass", fs=fs, output="sos") if use_hp else None

    residuals = np.empty_like(raw)
    for col in range(6):
        sig = raw[:, col]
        if n >= 2:
            slope, intercept = np.polyfit(t, sig, 1)
            det = sig - (slope * t + intercept)
        else:
            det = np.zeros_like(sig)
        if sos is not None:
            det = sosfiltfilt(sos, det)
        residuals[:, col] = det - float(np.mean(det))
    return residuals


def _rollout_thunder_bin(
    model: Any,
    policy: Any,
    *,
    mj_qadrs: np.ndarray,
    mj_dadrs: np.ndarray,
    dart_aids: np.ndarray,
    key_id: int,
    vx_mps: float,
    wz_radps: float,
    warmup_s: float,
    duration_s: float,
    control_dt: float,
    physics_dt: float,
) -> np.ndarray:
    """Step Thunder V4 headlessly for one velocity bin and return world 6-DoF poses."""
    import mujoco
    from sim.runtime.control.thunder.joints import MJ_TO_DART

    data = mujoco.MjData(model)
    if key_id >= 0:
        mujoco.mj_resetDataKeyframe(model, data, key_id)
    else:
        mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    pos_mask = policy.kp > 0.0
    n_sub = max(1, round(control_dt / physics_dt))

    # Brief stand hold before enabling policy so ground contacts settle cleanly.
    init_dart = data.qpos[mj_qadrs][MJ_TO_DART].copy()
    for _ in range(max(1, round(0.1 / physics_dt))):
        jp_dart = data.qpos[mj_qadrs][MJ_TO_DART]
        jv_dart = data.qvel[mj_dadrs][MJ_TO_DART]
        tau = np.where(
            pos_mask,
            policy.kp * (init_dart - jp_dart) - policy.kd * jv_dart,
            policy.kd * (init_dart - jv_dart),
        )
        data.ctrl[dart_aids] = policy.clip_torques(tau, jv_dart)
        mujoco.mj_step(model, data)

    rot_buf = np.empty(9, dtype=np.float64)
    gravity_world = np.array([0.0, 0.0, -1.0], dtype=np.float64)

    def read_imu() -> tuple[np.ndarray, np.ndarray]:
        mujoco.mju_quat2Mat(rot_buf, data.qpos[3:7])
        rot = rot_buf.reshape(3, 3)
        # Free-joint qvel[3:6] in MuJoCo is already angular velocity in base frame.
        return data.qvel[3:6].copy(), rot.T @ gravity_world

    gyro, pg = read_imu()
    policy.reset()
    policy.warm_up(gyro, pg, data.qpos[mj_qadrs], data.qvel[mj_dadrs])

    warmup_steps = max(0, int(round(warmup_s / control_dt)))
    stand_hold_steps = min(warmup_steps, max(1, int(round(0.2 / control_dt))))
    record_steps = max(2, int(round(duration_s / control_dt)))
    total_steps = warmup_steps + record_steps

    cmd_target = np.array([vx_mps, 0.0, wz_radps], dtype=np.float64)
    zero_cmd = np.zeros(3, dtype=np.float64)
    zero_wheels_at_idle = bool(getattr(policy, "zero_wheels_at_idle", False))

    recorded = np.empty((record_steps, 6), dtype=np.float64)
    for step in range(total_steps):
        cmd = zero_cmd if step < stand_hold_steps else cmd_target
        gyro, pg = read_imu()
        obs = policy.build_obs(gyro, pg, cmd, data.qpos[mj_qadrs], data.qvel[mj_dadrs])
        target_dart = policy.infer(obs)
        if float(np.linalg.norm(cmd)) <= 1e-4 and zero_wheels_at_idle:
            target_dart[12:] = 0.0

        for _ in range(n_sub):
            jp_dart = data.qpos[mj_qadrs][MJ_TO_DART]
            jv_dart = data.qvel[mj_dadrs][MJ_TO_DART]
            tau = np.where(
                pos_mask,
                policy.kp * (target_dart - jp_dart) - policy.kd * jv_dart,
                policy.kd * (target_dart - jv_dart),
            )
            data.ctrl[dart_aids] = policy.clip_torques(tau, jv_dart)
            mujoco.mj_step(model, data)

        if step >= warmup_steps:
            idx = step - warmup_steps
            pos = data.qpos[:3]
            quat = data.qpos[3:7]
            if not (np.isfinite(pos).all() and np.isfinite(quat).all()) or float(pos[2]) < 0.20:
                raise RuntimeError(
                    f"Thunder V4 diverged or fell during gait bin (vx={vx_mps}, wz={wz_radps}) at z={float(pos[2]):.3f}"
                )
            roll, pitch, yaw = _rpy_from_wxyz(quat)
            recorded[idx] = (float(pos[0]), float(pos[1]), float(pos[2]), roll, pitch, yaw)

    return recorded


def build_synthetic_quadruped_bank(
    *,
    duration_per_bin_s: float = 4.0,
    dt_s: float = DEFAULT_DT_S,
    bins_spec: Sequence[tuple[str, float, float]] = DEFAULT_GAIT_BINS,
) -> GaitJitterBank:
    """Analytical quadruped trot jitter bank (clearly labeled quadruped_analytic)."""
    if not (math.isfinite(duration_per_bin_s) and duration_per_bin_s > 0.0):
        raise ValueError(f"duration_per_bin_s must be finite and > 0, got {duration_per_bin_s}")
    if not (math.isfinite(dt_s) and dt_s > 0.0):
        raise ValueError(f"dt_s must be finite and > 0, got {dt_s}")
    if not bins_spec:
        raise ValueError("bins_spec must be non-empty")

    n_steps = max(2, int(round(duration_per_bin_s / dt_s)))
    period_s = n_steps * dt_s
    t = np.arange(n_steps, dtype=np.float64) * dt_s
    bins: list[GaitBin] = []

    for name, vx, wz in bins_spec:
        speed = math.hypot(vx, 0.45 * wz)
        if speed < 0.05:
            # Idle postural micro-sway.
            f_idle = max(1.0, round(0.75 * period_s)) / period_s
            w = 2.0 * math.pi * f_idle * t
            dx = 0.0010 * np.sin(w)
            dy = 0.0008 * np.cos(w)
            dz = 0.0015 * np.sin(2.0 * w)
            droll = math.radians(0.15) * np.sin(w)
            dpitch = math.radians(0.18) * np.cos(w)
            dyaw = math.radians(0.08) * np.sin(w + 0.4)
        else:
            # Quantize stride frequency in [2.2, 2.8] Hz to integer cycles for seamless wrap.
            raw_freq = 2.2 + min(1.0, speed / 1.0) * 0.6
            freq = max(1.0, round(raw_freq * period_s)) / period_s
            w = 2.0 * math.pi * freq * t
            scale = min(1.0, speed / 0.9)
            turn_sign = 1.0 if wz >= 0.0 else -1.0
            turn_frac = min(1.0, abs(wz) / 0.8)

            amp_dz = 0.015 + 0.012 * scale  # 1.5 - 2.7 cm vertical bounce
            amp_dx = 0.007 + 0.006 * scale
            amp_dy = 0.005 + 0.005 * scale + 0.003 * turn_frac
            amp_roll = math.radians(1.6 + 1.2 * scale + 0.8 * turn_frac)
            amp_pitch = math.radians(1.7 + 1.8 * scale)
            amp_yaw = math.radians(0.7 + 0.5 * scale + 0.8 * turn_frac)

            dx = amp_dx * (0.85 * np.sin(2.0 * w + 0.3) + 0.15 * np.cos(w))
            dy = amp_dy * np.sin(w + 0.25 * turn_sign)
            dz = amp_dz * (0.88 * np.sin(2.0 * w) + 0.12 * np.sin(w + 0.5))
            droll = amp_roll * (0.85 * np.sin(w + 0.4 * turn_sign) + 0.15 * np.sin(2.0 * w))
            dpitch = amp_pitch * (0.80 * np.cos(2.0 * w - 0.2) + 0.20 * np.sin(w))
            dyaw = amp_yaw * np.sin(w - 0.3 * turn_sign)

        arr = np.column_stack((dx, dy, dz, droll, dpitch, dyaw))
        arr -= np.mean(arr, axis=0, keepdims=True)
        bins.append(
            GaitBin(
                name=str(name),
                vx_mps=float(vx),
                wz_radps=float(wz),
                dt_s=float(dt_s),
                residuals_6dof=tuple(tuple(float(v) for v in row) for row in arr),
            )
        )

    return GaitJitterBank(robot_id=ANALYTIC_ROBOT_ID, dt_s=float(dt_s), bins=tuple(bins))


def extract_thunder_gait_bank(
    out_path: Path | None = None,
    *,
    duration_per_bin_s: float = 4.0,
    warmup_s: float = DEFAULT_WARMUP_S,
    bins_spec: Sequence[tuple[str, float, float]] = DEFAULT_GAIT_BINS,
    robot_xml: Path | None = None,
    policy_path: Path | None = None,
    allow_fallback: bool = False,
) -> GaitJitterBank:
    """Extract real 6-DoF torso gait residuals by driving Thunder V4 headlessly in MuJoCo."""
    if not (math.isfinite(duration_per_bin_s) and duration_per_bin_s > 0.0):
        raise ValueError(f"duration_per_bin_s must be finite and > 0, got {duration_per_bin_s}")
    if not (math.isfinite(warmup_s) and warmup_s >= 0.0):
        raise ValueError(f"warmup_s must be finite and >= 0, got {warmup_s}")
    if not bins_spec:
        raise ValueError("bins_spec must be non-empty")

    xml_path, pol_path = _resolve_default_assets(robot_xml=robot_xml, policy_path=policy_path)
    missing_reason: str | None = None
    if xml_path is None:
        missing_reason = f"Thunder V4 MJCF not found: {robot_xml or _DEFAULT_ROBOT_XML}"
    elif pol_path is None:
        missing_reason = "Thunder V4 CTS ONNX policy artifact not found"
    else:
        try:
            import mujoco
            import onnxruntime
        except Exception as exc:
            missing_reason = f"MuJoCo/ONNX Runtime unavailable: {exc}"

    if missing_reason is not None:
        if not allow_fallback:
            raise FileNotFoundError(
                f"{missing_reason}. Pass allow_fallback=True or call build_synthetic_quadruped_bank() explicitly."
            )
        warnings.warn(
            f"{missing_reason}; falling back to labeled '{ANALYTIC_ROBOT_ID}' bank.",
            RuntimeWarning,
            stacklevel=2,
        )
        bank = build_synthetic_quadruped_bank(
            duration_per_bin_s=duration_per_bin_s,
            bins_spec=bins_spec,
        )
        if out_path is not None:
            save_gait_bank_npz(bank, out_path)
        return bank

    from sim.runtime.control.policy_loader import load_policy
    from sim.runtime.control.thunder.legacy_controller import DART_ACTUATOR_ORDER, MUJOCO_ACTUATOR_ORDER

    assert xml_path is not None and pol_path is not None
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    policy = load_policy(str(pol_path), cpu_threads=1)
    physics_dt = float(policy.contract["physics_dt"])
    control_dt = float(policy.contract["dt"])
    model.opt.timestep = physics_dt

    mj_jids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in MUJOCO_ACTUATOR_ORDER]
    dart_aids = np.array(
        [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in DART_ACTUATOR_ORDER],
        dtype=np.intp,
    )
    if any(j < 0 for j in mj_jids) or bool((dart_aids < 0).any()):
        raise RuntimeError("Thunder V4 MJCF is missing required leg/wheel joints or actuators")
    mj_qadrs = np.array([model.jnt_qposadr[j] for j in mj_jids], dtype=np.intp)
    mj_dadrs = np.array([model.jnt_dofadr[j] for j in mj_jids], dtype=np.intp)
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "v4_board_stand")

    bins: list[GaitBin] = []
    for name, vx, wz in bins_spec:
        world_poses = _rollout_thunder_bin(
            model,
            policy,
            mj_qadrs=mj_qadrs,
            mj_dadrs=mj_dadrs,
            dart_aids=dart_aids,
            key_id=key_id,
            vx_mps=float(vx),
            wz_radps=float(wz),
            warmup_s=float(warmup_s),
            duration_s=float(duration_per_bin_s),
            control_dt=control_dt,
            physics_dt=physics_dt,
        )
        residuals = _detrend_body_residuals(world_poses, control_dt)
        bins.append(
            GaitBin(
                name=str(name),
                vx_mps=float(vx),
                wz_radps=float(wz),
                dt_s=control_dt,
                residuals_6dof=tuple(tuple(float(v) for v in row) for row in residuals),
            )
        )

    bank = GaitJitterBank(robot_id=THUNDER_ROBOT_ID, dt_s=control_dt, bins=tuple(bins))
    if out_path is not None:
        save_gait_bank_npz(bank, out_path)
    return bank


def save_gait_bank_npz(bank: GaitJitterBank, path: Path | str) -> Path:
    """Save a GaitJitterBank into a compact self-contained .npz archive with JSON metadata."""
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    arrays: dict[str, np.ndarray] = {}
    bin_meta: list[dict[str, Any]] = []
    for idx, gbin in enumerate(bank.bins):
        key = f"bin_{idx}"
        arrays[key] = np.asarray(gbin.residuals_6dof, dtype=np.float64).reshape(-1, 6)
        bin_meta.append(
            {
                "name": gbin.name,
                "vx_mps": float(gbin.vx_mps),
                "wz_radps": float(gbin.wz_radps),
                "dt_s": float(gbin.dt_s),
                "array_key": key,
            }
        )
    metadata = {
        "schema": SCHEMA_VERSION,
        "robot_id": bank.robot_id,
        "dt_s": float(bank.dt_s),
        "bins": bin_meta,
    }
    arrays["metadata_json"] = np.array(json.dumps(metadata, ensure_ascii=False))
    with out.open("wb") as fh:
        np.savez_compressed(fh, **arrays)
    return out


def load_gait_bank_npz(path: Path | str) -> GaitJitterBank:
    """Load a GaitJitterBank saved by save_gait_bank_npz."""
    src = Path(path)
    with np.load(src, allow_pickle=False) as data:
        meta = json.loads(str(data["metadata_json"].item()))
        bins: list[GaitBin] = []
        for entry in meta["bins"]:
            arr = np.asarray(data[entry["array_key"]], dtype=np.float64)
            if arr.ndim != 2 or arr.shape[1] != 6:
                raise ValueError(f"GaitBin array {entry['array_key']!r} must have shape (N, 6), got {arr.shape}")
            bins.append(
                GaitBin(
                    name=str(entry["name"]),
                    vx_mps=float(entry["vx_mps"]),
                    wz_radps=float(entry["wz_radps"]),
                    dt_s=float(entry["dt_s"]),
                    residuals_6dof=tuple(tuple(float(v) for v in row) for row in arr),
                )
            )
    return GaitJitterBank(
        robot_id=str(meta["robot_id"]),
        dt_s=float(meta["dt_s"]),
        bins=tuple(bins),
    )


def _sample_bin_periodic(arr: np.ndarray, bin_dt: float, t_query: np.ndarray) -> np.ndarray:
    """Sample a (N, 6) residual waveform at times t_query with periodic linear interpolation."""
    n = len(arr)
    if n == 1:
        return np.repeat(arr, len(t_query), axis=0)
    phase_idx = (t_query / bin_dt) % float(n)
    i0 = np.floor(phase_idx).astype(np.int64) % n
    i1 = (i0 + 1) % n
    frac = (phase_idx - np.floor(phase_idx))[:, None]
    return (1.0 - frac) * arr[i0] + frac * arr[i1]


def apply_gait_jitter(
    poses_xyzyaw: np.ndarray,
    *,
    bank: GaitJitterBank,
    dt_s: float = 0.1,
    mount_xyz: tuple[float, float, float] = (0.32, 0.0, 0.48),
    mount_pitch_deg: float = -6.0,
    mount_pitch_perturb_deg: float = 3.0,
    seed: int = 0,
) -> tuple[np.ndarray, np.ndarray]:
    """Overlay velocity-indexed 6-DoF SE(3) gait jitter and camera mount offset onto nominal poses."""
    poses = np.asarray(poses_xyzyaw, dtype=np.float64)
    if poses.ndim != 2 or poses.shape[1] != 4 or len(poses) == 0:
        raise ValueError(f"poses_xyzyaw must have shape (T, 4) with T >= 1, got {poses.shape}")
    if not np.isfinite(poses).all():
        raise ValueError("poses_xyzyaw must contain only finite values")
    if not (math.isfinite(dt_s) and dt_s > 0.0):
        raise ValueError(f"dt_s must be finite and > 0, got {dt_s}")
    if not bank.bins:
        raise ValueError("bank must contain at least one GaitBin")
    if len(mount_xyz) != 3 or not all(math.isfinite(float(v)) for v in mount_xyz):
        raise ValueError(f"mount_xyz must be 3 finite floats, got {mount_xyz}")
    if not (math.isfinite(mount_pitch_deg) and math.isfinite(mount_pitch_perturb_deg) and mount_pitch_perturb_deg >= 0.0):
        raise ValueError("mount_pitch_deg must be finite and mount_pitch_perturb_deg must be >= 0")

    t_count = len(poses)
    yaw_u = np.unwrap(poses[:, 3])
    if t_count == 1:
        vx = np.zeros(1, dtype=np.float64)
        wz = np.zeros(1, dtype=np.float64)
    else:
        dx_w = np.gradient(poses[:, 0], dt_s)
        dy_w = np.gradient(poses[:, 1], dt_s)
        vx = dx_w * np.cos(poses[:, 3]) + dy_w * np.sin(poses[:, 3])
        wz = np.gradient(yaw_u, dt_s)

    rng = np.random.default_rng(int(seed))
    phase_s = float(rng.uniform(0.0, max(1.0, max(len(b.residuals_6dof) * b.dt_s for b in bank.bins))))
    t_query = phase_s + np.arange(t_count, dtype=np.float64) * dt_s

    bin_arrays = [np.asarray(b.residuals_6dof, dtype=np.float64).reshape(-1, 6) for b in bank.bins]
    bin_vx = np.array([b.vx_mps for b in bank.bins], dtype=np.float64)
    bin_wz = np.array([b.wz_radps for b in bank.bins], dtype=np.float64)

    # Smooth Gaussian-kernel blending over normalized (vx, wz) distances.
    d2 = ((vx[:, None] - bin_vx[None, :]) / 0.25) ** 2 + ((wz[:, None] - bin_wz[None, :]) / 0.35) ** 2
    logits = -2.0 * d2
    logits -= np.max(logits, axis=1, keepdims=True)
    weights = np.exp(logits)
    weights /= np.sum(weights, axis=1, keepdims=True)

    blended_res = np.zeros((t_count, 6), dtype=np.float64)
    for b_idx, (gbin, arr) in enumerate(zip(bank.bins, bin_arrays)):
        sampled = _sample_bin_periodic(arr, gbin.dt_s, t_query)
        blended_res += weights[:, b_idx : b_idx + 1] * sampled

    pitch_perturb = float(rng.uniform(-mount_pitch_perturb_deg, mount_pitch_perturb_deg)) if mount_pitch_perturb_deg > 0.0 else 0.0
    mount_pitch_rad = math.radians(mount_pitch_deg + pitch_perturb)
    p_mount = np.array(mount_xyz, dtype=np.float64)
    r_mount = _rot_zyx(0.0, mount_pitch_rad, 0.0)

    cam_poses = np.empty((t_count, 6), dtype=np.float64)
    for i in range(t_count):
        p_base = poses[i, :3]
        r_base = _rot_zyx(0.0, 0.0, float(poses[i, 3]))
        dx, dy, dz, droll, dpitch, dyaw = (float(v) for v in blended_res[i])
        r_jit = _rot_zyx(droll, dpitch, dyaw)

        r_world_jit = r_base @ r_jit
        p_world_cam = p_base + r_base @ np.array([dx, dy, dz]) + r_world_jit @ p_mount
        r_world_cam = r_world_jit @ r_mount
        roll, pitch, yaw = _rpy_from_rot(r_world_cam)
        cam_poses[i] = (
            float(p_world_cam[0]),
            float(p_world_cam[1]),
            float(p_world_cam[2]),
            roll,
            pitch,
            yaw,
        )

    return cam_poses, wz
