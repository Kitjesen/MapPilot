"""Startup calibration self-check — validates sensor calibration before system start.

Called automatically by Host assembly when native SLAM or camera is enabled.
Returns structured results so callers can block startup on FAIL-level issues.
"""

from __future__ import annotations

import logging
import math
import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

logger = logging.getLogger(__name__)

REPO_ROOT = Path(__file__).resolve().parents[5]

# Plausible LiDAR<->IMU clock offset range (seconds). Hardware-synchronised systems
# typically calibrate to <10 ms; values beyond this likely indicate a parsing bug
# or hardware sync failure.
TIME_OFFSET_MAX_ABS_S = 0.1


def _allclose(a, b, *, atol: float) -> bool:
    try:
        av = [float(v) for v in a]
        bv = [float(v) for v in b]
    except (TypeError, ValueError):
        return False
    return len(av) == len(bv) and all(abs(x - y) <= atol for x, y in zip(av, bv))


def _matrix3(values) -> list[list[float]] | None:
    flat: list[float] = []
    try:
        for value in values:
            if isinstance(value, (list, tuple)):
                flat.extend(float(v) for v in value)
            else:
                flat.append(float(value))
    except (TypeError, ValueError):
        return None
    if len(flat) != 9:
        return None
    return [flat[0:3], flat[3:6], flat[6:9]]


def _matmul3(
    left: list[list[float]],
    right: list[list[float]],
) -> list[list[float]]:
    return [[sum(left[row][k] * right[k][col] for k in range(3)) for col in range(3)] for row in range(3)]


def _matvec3(matrix: list[list[float]], vector: list[float]) -> list[float]:
    return [sum(matrix[row][col] * vector[col] for col in range(3)) for row in range(3)]


def _rotation_from_rpy(roll: float, pitch: float, yaw: float) -> list[list[float]]:
    """Return the URDF fixed-axis Rz(yaw) * Ry(pitch) * Rx(roll) rotation."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def _matrix_max_delta(left: list[list[float]], right: list[list[float]]) -> float:
    return max(abs(left[row][col] - right[row][col]) for row in range(3) for col in range(3))


def _det3(m: list[list[float]]) -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _orthogonality_error3(m: list[list[float]]) -> float:
    max_err = 0.0
    for row in range(3):
        for col in range(3):
            value = sum(m[k][row] * m[k][col] for k in range(3))
            expected = 1.0 if row == col else 0.0
            max_err = max(max_err, abs(value - expected))
    return max_err


def _resolve_repo_path(raw: Path | str) -> Path:
    path = Path(raw)
    return path if path.is_absolute() else REPO_ROOT / path


def resolve_ltlio_config(
    config: Any = None,
    ltlio_config: Path | str | None = None,
) -> Path | None:
    """Resolve the active robot's LTLIO sensor config without hardcoding a robot model.

    Resolution order:
    1. Explicit ``ltlio_config`` argument.
    2. ``LINGTU_SLAM_CONFIG`` environment variable (emitted by RunPlan compilation).
    3. ``sensors/mid360_ltlio.yaml`` adjacent to ``LINGTU_CONFIG_PATH``.
    4. Matching ``config/robots/<vendor>/<model>/sensors/mid360_ltlio.yaml`` for
       ``config.raw["robot"]["hw_id"]``.
    """
    if ltlio_config is not None:
        return _resolve_repo_path(ltlio_config)

    env_slam = os.environ.get("LINGTU_SLAM_CONFIG", "").strip()
    if env_slam:
        return _resolve_repo_path(env_slam)

    env_cfg = os.environ.get("LINGTU_CONFIG_PATH", "").strip()
    if env_cfg:
        candidate = _resolve_repo_path(env_cfg).parent / "sensors" / "mid360_ltlio.yaml"
        if candidate.is_file():
            return candidate

    raw = getattr(config, "raw", None)
    robot_section = raw.get("robot") if isinstance(raw, dict) else None
    hw_id = str(robot_section.get("hw_id") or "").strip() if isinstance(robot_section, dict) else ""
    if hw_id:
        robots_dir = REPO_ROOT / "config" / "robots"
        for candidate in sorted(robots_dir.glob("*/*/sensors/mid360_ltlio.yaml")):
            if f"{candidate.parents[2].name}_{candidate.parents[1].name}" == hw_id:
                return candidate
    return None


def _load_ltlio_config(
    path: Path | None,
    report: CalibrationReport,
    *,
    required: bool,
) -> dict[str, Any] | None:
    if path is None or not path.exists():
        return None
    try:
        with open(path, encoding="utf-8") as fh:
            payload = yaml.safe_load(fh) or {}
        if not isinstance(payload, dict):
            raise TypeError(f"expected mapping, got {type(payload).__name__}")
    except (OSError, UnicodeError, yaml.YAMLError, TypeError) as exc:
        message = f"Cannot read LTLIO calibration data: {exc}"
        if required:
            report.errors.append(message)
        else:
            report.warnings.append(message)
        return None
    return payload


@dataclass
class CalibrationReport:
    """Structured calibration check results."""

    errors: list[str] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    info: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        """Return whether calibration has no hard errors."""
        return len(self.errors) == 0

    def summary(self) -> str:
        """Return a compact operator-facing report summary."""
        parts = []
        if self.errors:
            parts.append(f"{len(self.errors)} ERROR(s)")
        if self.warnings:
            parts.append(f"{len(self.warnings)} warning(s)")
        if not parts:
            return "All calibration checks passed"
        return "Calibration: " + ", ".join(parts)


def run_calibration_check(
    config=None,
    require_camera: bool = False,
    require_slam: bool = False,
    *,
    ltlio_config: Path | str | None = None,
) -> CalibrationReport:
    """Run all calibration sanity checks against RobotConfig and its LTLIO config."""
    if config is None:
        from runtime.config import get_config

        config = get_config()

    report = CalibrationReport()

    _check_calibration_approval(
        config,
        report,
        require_camera=require_camera,
        require_slam=require_slam,
    )
    _check_camera_intrinsics(config, report, require_camera)
    _check_camera_extrinsics(config, report, require_camera)
    _check_lidar_extrinsics(config, report)
    _check_depth_scale(config, report)

    lio = _load_ltlio_config(
        resolve_ltlio_config(config, ltlio_config),
        report,
        required=require_slam,
    )
    if lio is not None:
        _check_lidar_imu_consistency(config, lio, report, require_slam)
        _check_rotation_validity(lio, report)
        _check_time_offset(lio, report, require_slam)

    for msg in report.errors:
        logger.error("CALIB FAIL: %s", msg)
    for msg in report.warnings:
        logger.warning("CALIB WARN: %s", msg)
    for msg in report.info:
        logger.info("CALIB OK: %s", msg)

    return report


def _check_calibration_approval(
    config,
    report: CalibrationReport,
    *,
    require_camera: bool,
    require_slam: bool,
) -> None:
    raw = getattr(config, "raw", {})
    calibration = raw.get("calibration") if isinstance(raw, dict) else None
    if not isinstance(calibration, dict):
        return

    for scope, label, required in (
        ("slam", "SLAM/LiDAR-IMU", require_slam),
        ("camera", "Camera", require_camera),
    ):
        approval = calibration.get(scope)
        if not isinstance(approval, dict):
            if required:
                report.errors.append(f"{label} calibration has no verification record")
            continue
        status = str(approval.get("status") or "unverified").strip().lower()
        reason = str(approval.get("reason") or "no verification record").strip()
        if status == "verified":
            report.info.append(f"{label} calibration is marked verified: {reason}")
        elif required:
            report.errors.append(f"{label} calibration is {status}: {reason}")
        else:
            report.warnings.append(f"{label} calibration is {status}: {reason}")


def _check_camera_intrinsics(config, report: CalibrationReport, required: bool) -> None:
    """Validate camera focal length and principal point."""
    cam = getattr(config, "camera", None)
    if cam is None:
        msg = "Camera calibration config missing"
        if required:
            report.errors.append(msg)
        else:
            report.warnings.append(msg)
        return
    fx, fy = cam.fx, cam.fy

    if fx <= 0 or fy <= 0:
        report.errors.append(f"Camera focal length non-positive: fx={fx}, fy={fy}")
        return

    if abs(fx - fy) / max(fx, fy) > 0.15:
        report.warnings.append(f"Camera fx ({fx:.1f}) and fy ({fy:.1f}) differ by >{15}%")

    w, h = cam.width, cam.height
    if w <= 0 or h <= 0:
        report.errors.append(f"Camera image size invalid: {w}x{h}")
        return

    cx_off = abs(cam.cx - w / 2) / w
    cy_off = abs(cam.cy - h / 2) / h
    if cx_off > 0.2 or cy_off > 0.2:
        report.warnings.append(
            f"Principal point ({cam.cx:.1f}, {cam.cy:.1f}) far from center "
            f"({w / 2:.0f}, {h / 2:.0f}) — may need intrinsic calibration"
        )

    diag = math.hypot(w, h)
    fov_deg = 2 * math.degrees(math.atan2(diag / 2, fx))
    if fov_deg < 20 or fov_deg > 170:
        report.warnings.append(f"Implied FOV {fov_deg:.0f} deg seems unusual (expected 40-120)")
    else:
        report.info.append(f"Camera intrinsics: {w}x{h}, fx={fx:.1f}, FOV~{fov_deg:.0f} deg")


def _check_camera_extrinsics(config, report: CalibrationReport, required: bool) -> None:
    """Validate camera mounting position in body frame."""
    cam = getattr(config, "camera", None)
    if cam is None:
        return
    pos = (cam.position_x, cam.position_y, cam.position_z)

    if all(v == 0.0 for v in pos):
        msg = "Camera extrinsics position is all zeros — 3D projections will be wrong"
        if required:
            report.errors.append(msg)
        else:
            report.warnings.append(msg)
        return

    mag = math.sqrt(sum(v**2 for v in pos))
    if mag > 3.0:
        report.warnings.append(f"Camera position magnitude {mag:.2f}m seems too large for quadruped")
    else:
        report.info.append(f"Camera extrinsics: ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) m")

    # Identity rotation aligns camera Z with body Z (up); a forward-facing camera needs pitch or yaw.
    # Optical-to-body forward mounts (e.g. roll=-110 deg, yaw=-90 deg -> norm ~142 deg) are normal;
    # only warn above 180 deg where Euler components indicate corrupted/unnormalized angles.
    rot = (cam.roll, cam.pitch, cam.yaw)
    rot_mag = math.sqrt(sum(r**2 for r in rot))
    if rot_mag < 0.01 and not all(v == 0 for v in pos):
        report.warnings.append(
            "Camera rotation is identity — camera Z-axis aligns with body Z (up), "
            "not forward. A forward-facing camera needs pitch or yaw rotation. "
            "See tools/calibration/camera_lidar/README.md for the offline workflow."
        )
    elif math.degrees(rot_mag) > 180:
        report.warnings.append(f"Camera rotation {math.degrees(rot_mag):.1f} deg is very large")


def _check_lidar_extrinsics(config, report: CalibrationReport) -> None:
    """Validate LiDAR mounting offset."""
    lidar = getattr(config, "lidar", None)
    if lidar is None:
        report.warnings.append("LiDAR calibration config missing")
        return
    ox, oy, oz = lidar.offset_x, lidar.offset_y, lidar.offset_z
    mag = math.sqrt(ox**2 + oy**2 + oz**2)

    if mag < 0.001:
        report.warnings.append("LiDAR offset near zero — may not be calibrated")
    elif mag > 0.5:
        report.warnings.append(f"LiDAR offset {mag:.4f}m seems large for body-mounted sensor")
    else:
        report.info.append(f"LiDAR offset: ({ox:.5f}, {oy:.5f}, {oz:.5f}) m = {mag:.4f}m")


def _check_depth_scale(config, report: CalibrationReport) -> None:
    """Validate depth_scale is set correctly."""
    cam = getattr(config, "camera", None)
    if cam is None:
        return
    ds = cam.depth_scale
    if ds <= 0:
        report.errors.append(f"depth_scale is non-positive: {ds}")
    elif ds > 1.0:
        report.warnings.append(f"depth_scale={ds} > 1.0 — raw depth values would be amplified")
    elif ds == 1.0:
        report.warnings.append("depth_scale=1.0 (identity) — confirm depth sensor outputs meters")
    else:
        report.info.append(f"depth_scale: {ds} (raw -> meters)")


def _check_lidar_imu_consistency(
    config,
    lio: dict[str, Any],
    report: CalibrationReport,
    required: bool,
) -> None:
    """Cross-check the composed LTLIO body-to-LiDAR mount transform."""
    t_il_raw = lio.get("t_il")
    if not t_il_raw:
        return

    lidar = getattr(config, "lidar", None)
    if lidar is None:
        msg = "LiDAR calibration config missing; cannot compare against lio.yaml"
        if required:
            report.errors.append(msg)
        else:
            report.warnings.append(msg)
        return
    try:
        t_il = [float(value) for value in t_il_raw]
        t_bi = [float(value) for value in lio.get("navigation_body_from_imu_translation", [0.0, 0.0, 0.0])]
    except (TypeError, ValueError):
        report.errors.append("LTLIO LiDAR/IMU translations must be numeric xyz vectors")
        return
    if len(t_il) != 3 or len(t_bi) != 3:
        report.errors.append("LTLIO LiDAR/IMU translations must contain exactly 3 values")
        return

    identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    r_il = _matrix3(lio.get("r_il", identity))
    r_bi = _matrix3(lio.get("navigation_body_from_imu_rotation", identity))
    if r_il is None or r_bi is None:
        report.errors.append("LTLIO LiDAR/IMU rotations must be 3x3 matrices")
        return

    # LTLIO uses p_imu = R_il * p_lidar + t_il; public navigation uses
    # p_body = R_bi * p_imu + t_bi, so compose both before comparing to RobotConfig.
    r_bl = _matmul3(r_bi, r_il)
    rotated_t_il = _matvec3(r_bi, t_il)
    t_bl = [t_bi[index] + rotated_t_il[index] for index in range(3)]
    t_cfg = [float(lidar.offset_x), float(lidar.offset_y), float(lidar.offset_z)]
    r_cfg = _rotation_from_rpy(
        float(getattr(lidar, "roll", 0.0)),
        float(getattr(lidar, "pitch", 0.0)),
        float(getattr(lidar, "yaw", 0.0)),
    )

    mismatches: list[str] = []
    if not _allclose(t_bl, t_cfg, atol=0.002):
        mismatches.append(f"LiDAR mount translation mismatch: robot_config={t_cfg} vs composed LTLIO={t_bl}")
    rotation_delta = _matrix_max_delta(r_bl, r_cfg)
    if rotation_delta > 0.002:
        mismatches.append(
            "LiDAR mount rotation mismatch: "
            f"robot_config RPY={[lidar.roll, lidar.pitch, lidar.yaw]} vs composed "
            f"LTLIO rotation (max matrix delta={rotation_delta:.6f})"
        )

    if mismatches:
        destination = report.errors if required else report.warnings
        destination.extend(mismatches)
    else:
        report.info.append("LiDAR body-to-lidar mount matches composed LTLIO IMU/LiDAR transforms")

    # Omitted densities keep the native LTLIO defaults; validate only overrides.
    for name in ("na", "ng"):
        if name not in lio:
            continue
        try:
            noise = float(lio[name])
        except (TypeError, ValueError):
            report.errors.append(f"SLAM IMU noise must be numeric: {name}={lio[name]}")
            continue
        if not math.isfinite(noise) or noise <= 0:
            report.errors.append(f"SLAM IMU noise must be finite and positive: {name}={noise}")
        elif noise > 0.5:
            report.warnings.append(f"High IMU noise: {name}={noise} — consider Allan variance calibration")


def _check_time_offset(lio: dict[str, Any], report: CalibrationReport, required: bool) -> None:
    """Validate the LTLIO LiDAR<->IMU time offset physical range."""
    lio_offset = lio.get("time_diff_lidar_to_imu")
    if lio_offset is None:
        return
    try:
        lio_offset = float(lio_offset)
    except (TypeError, ValueError):
        report.errors.append("lio.yaml time_diff_lidar_to_imu must be numeric")
        return
    if abs(lio_offset) > TIME_OFFSET_MAX_ABS_S:
        msg = (
            f"lio.yaml time_diff_lidar_to_imu = {lio_offset:.6f}s exceeds plausible "
            f"±{TIME_OFFSET_MAX_ABS_S}s range — calibration likely wrong"
        )
        if required:
            report.errors.append(msg)
        else:
            report.warnings.append(msg)


def _check_rotation_validity(lio: dict[str, Any], report: CalibrationReport) -> None:
    """Validate rotation matrices in SLAM config are proper rotations."""
    for name in ("r_il", "navigation_body_from_imu_rotation"):
        values = lio.get(name)
        if not values:
            continue
        rotation = _matrix3(values)
        if rotation is None:
            report.errors.append(f"{name} is not a 3x3 rotation matrix")
            continue
        det = _det3(rotation)

        if abs(det - 1.0) > 0.01:
            report.errors.append(f"{name} is not a valid rotation: det(R) = {det:.6f} (expected 1.0)")
        elif abs(det - 1.0) > 0.001:
            report.warnings.append(f"{name} determinant slightly off: {det:.6f}")

        ortho_err = _orthogonality_error3(rotation)
        if ortho_err > 0.01:
            report.errors.append(f"{name} not orthogonal: max |R^T R - I| = {ortho_err:.6f}")
