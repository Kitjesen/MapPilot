"""Immutable panoramic ObservationTicket and 360-to-4x90 perspective view projection."""

from __future__ import annotations

import base64
import math
from dataclasses import dataclass, field
from typing import Any

import cv2

from decision.openxnav.pose_buffer import Pose3D
from runtime.msgs.numpy_compat import np

VIEW_NAMES: tuple[str, ...] = ("front", "right", "back", "left")
# Yaw of each panoramic view relative to robot body +X forward (right-handed Z-up).
VIEW_YAW_OFFSETS_RAD: tuple[float, ...] = (0.0, -0.5 * math.pi, math.pi, 0.5 * math.pi)


@dataclass(frozen=True, slots=True)
class CameraIntrinsics:
    """Pinhole camera intrinsics for one perspective view."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov_deg: float = 90.0) -> CameraIntrinsics:
        f = 0.5 * float(width) / math.tan(0.5 * math.radians(hfov_deg))
        return cls(
            fx=f,
            fy=f,
            cx=0.5 * float(width - 1),
            cy=0.5 * float(height - 1),
            width=int(width),
            height=int(height),
        )

    def as_matrix(self) -> np.ndarray:
        return np.array(
            [
                [self.fx, 0.0, self.cx],
                [0.0, self.fy, self.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )


def build_camera_extrinsic(
    body_pose: Pose3D,
    *,
    mount_offset_body_m: tuple[float, float, float] = (0.0, 0.0, 0.40),
    view_yaw_rad: float = 0.0,
    view_pitch_rad: float = 0.0,
) -> np.ndarray:
    """Build 4x4 OpenCV-basis ``T_world_cam`` (+X right, +Y down, +Z forward).

    ``view_yaw_rad`` rotates around body +Z (0=front, -pi/2=right, pi=back, +pi/2=left).
    ``view_pitch_rad`` pitches the optical axis upward (+pitch up, -pitch down).
    """
    cy, sy = math.cos(view_yaw_rad), math.sin(view_yaw_rad)
    cp, sp = math.cos(view_pitch_rad), math.sin(view_pitch_rad)

    # Camera axes expressed in body frame (+X fwd, +Y left, +Z up).
    fwd_b = np.array([cp * cy, cp * sy, sp], dtype=np.float64)
    fwd_b /= max(1e-9, float(np.linalg.norm(fwd_b)))
    right_b = np.array([sy, -cy, 0.0], dtype=np.float64)
    right_b /= max(1e-9, float(np.linalg.norm(right_b)))
    down_b = np.cross(fwd_b, right_b)
    down_b /= max(1e-9, float(np.linalg.norm(down_b)))

    T_body_cam = np.eye(4, dtype=np.float64)
    T_body_cam[:3, :3] = np.stack([right_b, down_b, fwd_b], axis=1)
    T_body_cam[:3, 3] = np.array(mount_offset_body_m, dtype=np.float64)
    return body_pose.as_matrix() @ T_body_cam


@dataclass(frozen=True, slots=True)
class GnssSnapshot:
    """Optional outdoor WGS-84 position and True-North heading at capture time."""

    latitude: float
    longitude: float
    altitude: float = 0.0
    accuracy_m: float | None = None
    heading_deg: float | None = None
    fix_type: int = 0


@dataclass(frozen=True)
class CameraView:
    """One perspective view anchored to its exact capture-time ``T_world_cam``."""

    view_idx: int
    name: str
    image_bgr: np.ndarray
    intrinsics: CameraIntrinsics
    T_world_cam: np.ndarray
    depth_m: np.ndarray | None = None

    def encode_jpeg_data_url(self, *, max_width: int = 640, quality: int = 80) -> str:
        img = self.image_bgr
        h, w = img.shape[:2]
        if max_width > 0 and w > max_width:
            scale = max_width / float(w)
            img = cv2.resize(img, (max_width, max(1, int(round(h * scale)))), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError(f"failed to JPEG-encode view {self.view_idx}")
        b64 = base64.b64encode(buf.tobytes()).decode("ascii")
        return f"data:image/jpeg;base64,{b64}"


@dataclass(frozen=True)
class ObservationTicket:
    """Immutable capture-time panoramic observation bound to exact robot/camera poses.

    Passing ``obs_id`` back via ``move_pixel(obs_id, view_idx, u, v)`` ensures ray
    back-projection always uses the camera pose at image capture ``capture_ts``,
    never the drifted pose 2-5 s later when VLM inference returns.
    """

    obs_id: str
    capture_ts: float
    body_pose: Pose3D
    views: tuple[CameraView, ...]
    gnss: GnssSnapshot | None = None
    metadata: dict[str, Any] = field(default_factory=dict)

    def get_view(self, view_idx: int) -> CameraView | None:
        for view in self.views:
            if view.view_idx == view_idx:
                return view
        return None

    def pose_summary_text(self) -> str:
        p = self.body_pose
        parts = [
            f"obs_id={self.obs_id}",
            f"t={self.capture_ts:.2f}s",
            f"pos=({p.x:.2f}, {p.y:.2f}, {p.z:.2f})m",
            f"yaw={p.yaw:.3f}rad ({math.degrees(p.yaw):.1f}deg)",
            f"views=[{', '.join(f'{v.view_idx}:{v.name}' for v in self.views)}]",
        ]
        if self.gnss is not None and self.gnss.fix_type > 0:
            acc = f", acc={self.gnss.accuracy_m:.2f}m" if self.gnss.accuracy_m is not None else ""
            hdg = f", north_hdg={self.gnss.heading_deg:.1f}deg" if self.gnss.heading_deg is not None else ""
            parts.append(f"gnss=({self.gnss.latitude:.6f}, {self.gnss.longitude:.6f}{acc}{hdg})")
        return " | ".join(parts)


_REMAP_CACHE: dict[tuple[int, int, int, int, float], tuple[tuple[np.ndarray, np.ndarray], ...]] = {}


def _equirect_remap_tables(
    src_h: int,
    src_w: int,
    out_w: int,
    out_h: int,
    hfov_deg: float,
) -> tuple[tuple[np.ndarray, np.ndarray], ...]:
    key = (src_h, src_w, out_w, out_h, round(hfov_deg, 2))
    cached = _REMAP_CACHE.get(key)
    if cached is not None:
        return cached
    intr = CameraIntrinsics.from_hfov(out_w, out_h, hfov_deg)
    u_grid, v_grid = np.meshgrid(
        np.arange(out_w, dtype=np.float32),
        np.arange(out_h, dtype=np.float32),
    )
    xc = (u_grid - intr.cx) / intr.fx
    yc = (v_grid - intr.cy) / intr.fy
    zc = np.ones_like(xc)

    tables: list[tuple[np.ndarray, np.ndarray]] = []
    # Equirectangular center column (u=0.5) faces forward (+X); right is +lon, down is -lat.
    for view_yaw in VIEW_YAW_OFFSETS_RAD:
        cy, sy = math.cos(view_yaw), math.sin(view_yaw)
        # Camera frame (+X right, +Y down, +Z fwd) -> body frame (+X fwd, +Y left, +Z up)
        bx = zc * cy + xc * sy
        by = zc * sy - xc * cy
        bz = -yc
        lon = np.arctan2(-by, bx)  # clockwise from forward (+X): +pi/2 = right
        lat = np.arctan2(bz, np.hypot(bx, by))
        map_x = ((lon / (2.0 * math.pi)) + 0.5) * float(src_w - 1)
        map_y = (0.5 - (lat / math.pi)) * float(src_h - 1)
        tables.append((map_x.astype(np.float32), map_y.astype(np.float32)))
    result = tuple(tables)
    if len(_REMAP_CACHE) > 8:
        _REMAP_CACHE.clear()
    _REMAP_CACHE[key] = result
    return result


def split_equirectangular_4views(
    equirect_bgr: np.ndarray,
    *,
    body_pose: Pose3D,
    obs_id: str,
    capture_ts: float,
    out_size: tuple[int, int] = (512, 512),
    hfov_deg: float = 90.0,
    mount_offset_body_m: tuple[float, float, float] = (0.0, 0.0, 0.42),
    gnss: GnssSnapshot | None = None,
) -> ObservationTicket:
    """Project one 360-deg equirectangular image into 4x90 deg perspective views (0..3)."""
    src_h, src_w = equirect_bgr.shape[:2]
    out_w, out_h = int(out_size[0]), int(out_size[1])
    intr = CameraIntrinsics.from_hfov(out_w, out_h, hfov_deg)
    tables = _equirect_remap_tables(src_h, src_w, out_w, out_h, hfov_deg)
    views: list[CameraView] = []
    for idx, (name, yaw_off, (mx, my)) in enumerate(zip(VIEW_NAMES, VIEW_YAW_OFFSETS_RAD, tables)):
        rect = cv2.remap(
            equirect_bgr,
            mx,
            my,
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_WRAP,
        )
        T_world_cam = build_camera_extrinsic(
            body_pose,
            mount_offset_body_m=mount_offset_body_m,
            view_yaw_rad=yaw_off,
        )
        views.append(
            CameraView(
                view_idx=idx,
                name=name,
                image_bgr=rect,
                intrinsics=intr,
                T_world_cam=T_world_cam,
            )
        )
    return ObservationTicket(
        obs_id=obs_id,
        capture_ts=capture_ts,
        body_pose=body_pose,
        views=tuple(views),
        gnss=gnss,
    )
