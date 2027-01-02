"""Timestamped SE(3) pose ring buffer with thread-safe linear + SLERP interpolation."""

from __future__ import annotations

import bisect
import math
import threading
from collections import deque
from dataclasses import dataclass

from runtime.msgs.numpy_compat import np


def wrap_pi(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    return wrapped + 2.0 * math.pi if wrapped <= -math.pi else wrapped


def quat_from_rpy(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    """Return unit quaternion (qw, qx, qy, qz) from ZYX Euler roll/pitch/yaw (rad)."""
    cr, sr = math.cos(0.5 * roll), math.sin(0.5 * roll)
    cp, sp = math.cos(0.5 * pitch), math.sin(0.5 * pitch)
    cy, sy = math.cos(0.5 * yaw), math.sin(0.5 * yaw)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return _normalize_quat((qw, qx, qy, qz))


def _normalize_quat(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if not math.isfinite(n) or n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def slerp_quat(
    q0: tuple[float, float, float, float],
    q1: tuple[float, float, float, float],
    alpha: float,
) -> tuple[float, float, float, float]:
    """Shortest-arc spherical linear interpolation between two unit quaternions (w,x,y,z)."""
    a = _normalize_quat(q0)
    b = _normalize_quat(q1)
    dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]
    if dot < 0.0:
        b = (-b[0], -b[1], -b[2], -b[3])
        dot = -dot
    if dot > 0.9995:
        out = tuple(a[i] + alpha * (b[i] - a[i]) for i in range(4))
        return _normalize_quat(out)  # type: ignore[arg-type]
    theta_0 = math.acos(max(-1.0, min(1.0, dot)))
    sin_0 = math.sin(theta_0)
    w0 = math.sin((1.0 - alpha) * theta_0) / sin_0
    w1 = math.sin(alpha * theta_0) / sin_0
    return _normalize_quat(
        (
            w0 * a[0] + w1 * b[0],
            w0 * a[1] + w1 * b[1],
            w0 * a[2] + w1 * b[2],
            w0 * a[3] + w1 * b[3],
        )
    )


@dataclass(frozen=True, slots=True)
class Pose3D:
    """Right-handed SE(3) pose in world/map or odom frame (quaternion w,x,y,z)."""

    stamp_s: float
    x: float
    y: float
    z: float
    qw: float = 1.0
    qx: float = 0.0
    qy: float = 0.0
    qz: float = 0.0

    @classmethod
    def from_xyz_rpy(
        cls,
        stamp_s: float,
        x: float,
        y: float,
        z: float,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
    ) -> Pose3D:
        qw, qx, qy, qz = quat_from_rpy(roll, pitch, yaw)
        return cls(stamp_s=stamp_s, x=x, y=y, z=z, qw=qw, qx=qx, qy=qy, qz=qz)

    @property
    def pitch(self) -> float:
        sinp = max(-1.0, min(1.0, 2.0 * (self.qw * self.qy - self.qz * self.qx)))
        return math.asin(sinp)

    @property
    def yaw(self) -> float:
        siny_cosp = 2.0 * (self.qw * self.qz + self.qx * self.qy)
        cosy_cosp = 1.0 - 2.0 * (self.qy * self.qy + self.qz * self.qz)
        return math.atan2(siny_cosp, cosy_cosp)

    def rotation_matrix(self) -> np.ndarray:
        qw, qx, qy, qz = _normalize_quat((self.qw, self.qx, self.qy, self.qz))
        return np.array(
            [
                [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
                [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
                [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
            ],
            dtype=np.float64,
        )

    def as_matrix(self) -> np.ndarray:
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = self.rotation_matrix()
        T[:3, 3] = (self.x, self.y, self.z)
        return T


class PoseHistoryBuffer:
    """Thread-safe bounded chronological ring buffer for capture-time pose interpolation."""

    def __init__(self, *, max_samples: int = 3000, max_extrapolation_s: float = 0.25) -> None:
        self._max_samples = max(16, int(max_samples))
        self._max_extrapolation_s = max(0.0, float(max_extrapolation_s))
        self._stamps: deque[float] = deque()
        self._poses: deque[Pose3D] = deque()
        self._lock = threading.RLock()

    def __len__(self) -> int:
        with self._lock:
            return len(self._poses)

    def clear(self) -> None:
        with self._lock:
            self._stamps.clear()
            self._poses.clear()

    def push(self, pose: Pose3D) -> None:
        if not math.isfinite(pose.stamp_s):
            return
        with self._lock:
            if self._stamps and pose.stamp_s < self._stamps[-1]:
                if self._stamps[-1] - pose.stamp_s > 2.0:
                    self._stamps.clear()
                    self._poses.clear()
                else:
                    return
            self._stamps.append(pose.stamp_s)
            self._poses.append(pose)
            while len(self._poses) > self._max_samples:
                self._stamps.popleft()
                self._poses.popleft()

    def latest(self) -> Pose3D | None:
        with self._lock:
            return self._poses[-1] if self._poses else None

    def interpolate(self, stamp_s: float) -> Pose3D | None:
        """Interpolate pose at ``stamp_s`` using linear position + quaternion SLERP."""
        if not math.isfinite(stamp_s):
            return None
        with self._lock:
            n = len(self._stamps)
            if n == 0:
                return None
            if n == 1:
                p0 = self._poses[0]
                if abs(stamp_s - p0.stamp_s) <= self._max_extrapolation_s:
                    return Pose3D(stamp_s, p0.x, p0.y, p0.z, p0.qw, p0.qx, p0.qy, p0.qz)
                return None
            if stamp_s <= self._stamps[0]:
                p0 = self._poses[0]
                if p0.stamp_s - stamp_s <= self._max_extrapolation_s:
                    return Pose3D(stamp_s, p0.x, p0.y, p0.z, p0.qw, p0.qx, p0.qy, p0.qz)
                return None
            if stamp_s >= self._stamps[-1]:
                p_last = self._poses[-1]
                if stamp_s - p_last.stamp_s <= self._max_extrapolation_s:
                    return Pose3D(
                        stamp_s,
                        p_last.x,
                        p_last.y,
                        p_last.z,
                        p_last.qw,
                        p_last.qx,
                        p_last.qy,
                        p_last.qz,
                    )
                return None
            idx = bisect.bisect_left(self._stamps, stamp_s)
            if self._stamps[idx] == stamp_s:
                return self._poses[idx]
            p0 = self._poses[idx - 1]
            p1 = self._poses[idx]
        dt = p1.stamp_s - p0.stamp_s
        if dt <= 1e-9:
            return p1
        alpha = (stamp_s - p0.stamp_s) / dt
        qw, qx, qy, qz = slerp_quat(
            (p0.qw, p0.qx, p0.qy, p0.qz),
            (p1.qw, p1.qx, p1.qy, p1.qz),
            alpha,
        )
        return Pose3D(
            stamp_s=stamp_s,
            x=p0.x + alpha * (p1.x - p0.x),
            y=p0.y + alpha * (p1.y - p0.y),
            z=p0.z + alpha * (p1.z - p0.z),
            qw=qw,
            qx=qx,
            qy=qy,
            qz=qz,
        )
