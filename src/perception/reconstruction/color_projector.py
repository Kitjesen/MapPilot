"""
color_projector.py — RGB-D 帧 → 世界坐标系彩色点云

原理:
  每帧 RGB-D: 深度图反投影 → 相机坐标系点云 → 变换到世界坐标系 → 存入体素颜色表
  发布时: 查询体素颜色表 → 输出彩色点云

体素颜色表: dict[(ix, iy, iz)] -> (r, g, b, timestamp)
  分辨率 VOXEL_SIZE (默认 5cm)，越新的观测覆盖越旧的。
  支持 TTL 衰减: voxel_ttl > 0 时，超过 TTL 秒未被观测的体素在查询时被剔除。
  支持动态物体遮罩: exclude_boxes 跳过被检测为动态物体的像素投影。
"""

import math
import threading
import time

import numpy as np

VOXEL_SIZE = 0.05          # 体素边长 (m)
SUBSAMPLE_STEP = 4         # 像素降采样步长 (每 4 像素取一个，降低 CPU)
MIN_DEPTH = 0.3            # 最小有效深度 (m)
MAX_DEPTH = 6.0            # 最大有效深度 (m)
DEFAULT_TTL = 0.0          # 体素 TTL (s)，0 = 永不过期

_VOXEL_KEY_BIAS = 1 << 20
_VOXEL_AXIS_MASK = (1 << 21) - 1
_VOXEL_MIN_COORD = -_VOXEL_KEY_BIAS
_VOXEL_MAX_COORD = _VOXEL_KEY_BIAS - 1


def _pack_voxel_tuple(key: tuple[int, int, int]) -> int | None:
    ix, iy, iz = int(key[0]), int(key[1]), int(key[2])
    if (
        ix < _VOXEL_MIN_COORD or ix > _VOXEL_MAX_COORD
        or iy < _VOXEL_MIN_COORD or iy > _VOXEL_MAX_COORD
        or iz < _VOXEL_MIN_COORD or iz > _VOXEL_MAX_COORD
    ):
        return None
    return ((ix + _VOXEL_KEY_BIAS) << 42) | ((iy + _VOXEL_KEY_BIAS) << 21) | (iz + _VOXEL_KEY_BIAS)


def _pack_world_points(
    points_world: np.ndarray,
    voxel_size: float,
) -> tuple[np.ndarray, np.ndarray | None]:
    """Floor world coordinates to voxel indices and pack in-range keys to int64."""
    if len(points_world) == 0:
        return np.empty((0,), dtype=np.int64), None
    floored = np.floor(points_world / voxel_size)
    lo = float(_VOXEL_MIN_COORD)
    hi = float(_VOXEL_MAX_COORD)
    if lo <= float(floored.min()) and float(floored.max()) <= hi:
        idx = floored.astype(np.int32)
        in_range = None
    else:
        in_range = (
            np.isfinite(floored).all(axis=1)
            & (floored >= lo).all(axis=1)
            & (floored <= hi).all(axis=1)
        )
        if not in_range.any():
            return np.empty((0,), dtype=np.int64), in_range
        idx = floored[in_range].astype(np.int32)
    x = idx[:, 0].astype(np.int64) + _VOXEL_KEY_BIAS
    y = idx[:, 1].astype(np.int64) + _VOXEL_KEY_BIAS
    z = idx[:, 2].astype(np.int64) + _VOXEL_KEY_BIAS
    return (x << 42) | (y << 21) | z, in_range


def _project_rgbd_frame(
    color_bgr: np.ndarray,
    depth_mm: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    camera_to_world: np.ndarray,
    voxel_size: float,
    exclude_boxes: np.ndarray | None = None,
    depth_scale: float = 0.001,
) -> tuple[np.ndarray, np.ndarray, int]:
    """Project subsampled RGB-D pixels to sorted unique biased voxel keys and RGB colors."""
    if (
        depth_mm is None
        or color_bgr is None
        or camera_to_world is None
        or depth_mm.ndim != 2
        or color_bgr.ndim != 3
        or color_bgr.shape[2] < 3
        or camera_to_world.ndim != 2
        or camera_to_world.shape[0] < 3
        or camera_to_world.shape[1] < 4
        or not (
            math.isfinite(fx)
            and math.isfinite(fy)
            and fx != 0.0
            and fy != 0.0
            and math.isfinite(cx)
            and math.isfinite(cy)
            and math.isfinite(voxel_size)
            and voxel_size > 0.0
            and math.isfinite(depth_scale)
            and depth_scale > 0.0
        )
    ):
        return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0

    h = min(int(depth_mm.shape[0]), int(color_bgr.shape[0]))
    w = min(int(depth_mm.shape[1]), int(color_bgr.shape[1]))
    if h <= 0 or w <= 0:
        return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0

    rows = np.arange(0, h, SUBSAMPLE_STEP, dtype=np.int64)
    cols = np.arange(0, w, SUBSAMPLE_STEP, dtype=np.int64)
    cc, rr = np.meshgrid(cols, rows)
    cc = cc.ravel()
    rr = rr.ravel()

    depths = depth_mm[rr, cc].astype(np.float64) * float(depth_scale)
    valid = np.isfinite(depths) & (depths > MIN_DEPTH) & (depths < MAX_DEPTH)
    cc, rr, depths = cc[valid], rr[valid], depths[valid]
    if len(depths) == 0:
        return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0

    if exclude_boxes is not None and exclude_boxes.ndim == 2 and exclude_boxes.shape[1] >= 4 and len(exclude_boxes) > 0:
        dynamic_mask = np.zeros(len(cc), dtype=bool)
        for box in exclude_boxes:
            x1, y1, x2, y2 = float(box[0]), float(box[1]), float(box[2]), float(box[3])
            if not (math.isfinite(x1) and math.isfinite(y1) and math.isfinite(x2) and math.isfinite(y2)):
                continue
            in_box = (cc >= x1) & (cc <= x2) & (rr >= y1) & (rr <= y2)
            dynamic_mask |= in_box
        keep = ~dynamic_mask
        cc, rr, depths = cc[keep], rr[keep], depths[keep]
        if len(depths) == 0:
            return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0

    c2w = np.asarray(camera_to_world[:3, :4], dtype=np.float64)
    if not np.isfinite(c2w).all():
        return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0

    x_cam = (cc.astype(np.float64) - float(cx)) * depths / float(fx)
    y_cam = (rr.astype(np.float64) - float(cy)) * depths / float(fy)
    z_cam = depths

    wx = (c2w[0, 0] * x_cam + c2w[0, 1] * y_cam + c2w[0, 2] * z_cam) + c2w[0, 3]
    wy = (c2w[1, 0] * x_cam + c2w[1, 1] * y_cam + c2w[1, 2] * z_cam) + c2w[1, 3]
    wz = (c2w[2, 0] * x_cam + c2w[2, 1] * y_cam + c2w[2, 2] * z_cam) + c2w[2, 3]
    pts_world = np.stack([wx, wy, wz], axis=1)

    colors_rgb = color_bgr[rr, cc, :3][:, ::-1]

    packed, in_range = _pack_world_points(pts_world, voxel_size)
    if len(packed) == 0:
        return np.empty((0,), dtype=np.int64), np.empty((0, 3), dtype=np.uint8), 0
    src_colors = colors_rgb if in_range is None else colors_rgb[in_range]
    n_valid = len(packed)

    u_keys, rev_first = np.unique(packed[::-1], return_index=True)
    u_colors = np.ascontiguousarray(src_colors[(n_valid - 1) - rev_first], dtype=np.uint8)
    return u_keys, u_colors, n_valid


def _unpack_colored_cloud(
    keys: np.ndarray,
    colors: np.ndarray,
    voxel_size: float,
) -> np.ndarray:
    """Unpack 63-bit biased voxel keys and RGB bytes into (N, 6) float32 cloud."""
    if (
        keys is None
        or colors is None
        or keys.ndim != 1
        or colors.ndim != 2
        or colors.shape[1] < 3
        or not (math.isfinite(voxel_size) and voxel_size > 0.0)
    ):
        return np.empty((0, 6), dtype=np.float32)
    n = min(len(keys), len(colors))
    if n == 0:
        return np.empty((0, 6), dtype=np.float32)
    k = np.asarray(keys[:n], dtype=np.int64)
    c = np.asarray(colors[:n, :3], dtype=np.uint8)
    out = np.empty((n, 6), dtype=np.float32)
    vs = np.float32(voxel_size)
    half = np.float32(0.5)
    out[:, 0] = (((k >> 42) - _VOXEL_KEY_BIAS).astype(np.float32) + half) * vs
    out[:, 1] = ((((k >> 21) & _VOXEL_AXIS_MASK) - _VOXEL_KEY_BIAS).astype(np.float32) + half) * vs
    out[:, 2] = (((k & _VOXEL_AXIS_MASK) - _VOXEL_KEY_BIAS).astype(np.float32) + half) * vs
    out[:, 3:] = c
    return out


class _VoxelDictView:
    """Read-only mapping view over ColorProjector's packed voxel arrays."""

    def __init__(self, projector: "ColorProjector") -> None:
        self._projector = projector

    def __contains__(self, key: object) -> bool:
        if not isinstance(key, tuple) or len(key) != 3:
            return False
        packed = _pack_voxel_tuple(key)
        if packed is None:
            return False
        with self._projector._lock:
            keys = self._projector._keys
            if len(keys) == 0:
                return False
            pos = int(np.searchsorted(keys, packed))
            return pos < len(keys) and int(keys[pos]) == packed

    def __len__(self) -> int:
        return self._projector.voxel_count

    def __getitem__(self, key: tuple[int, int, int]) -> list:
        packed = _pack_voxel_tuple(key)
        if packed is None:
            raise KeyError(key)
        with self._projector._lock:
            keys = self._projector._keys
            pos = int(np.searchsorted(keys, packed))
            if pos >= len(keys) or int(keys[pos]) != packed:
                raise KeyError(key)
            rgb = self._projector._colors[pos]
            ts = self._projector._timestamps[pos]
            return [int(rgb[0]), int(rgb[1]), int(rgb[2]), float(ts)]

    def __iter__(self):
        with self._projector._lock:
            keys = self._projector._keys.copy()
        ix = ((keys >> 42) - _VOXEL_KEY_BIAS).tolist()
        iy = (((keys >> 21) & _VOXEL_AXIS_MASK) - _VOXEL_KEY_BIAS).tolist()
        iz = ((keys & _VOXEL_AXIS_MASK) - _VOXEL_KEY_BIAS).tolist()
        return zip(ix, iy, iz)

    def clear(self) -> None:
        self._projector.clear()


class ColorProjector:
    """维护一个全局体素颜色+时间戳表，将 RGB-D 帧投影到世界坐标系。

    Parameters
    ----------
    voxel_size : float
        体素边长 (m)，默认 5 cm。
    voxel_ttl : float
        体素存活时间 (s)。0 表示永不过期；正值则超时后在 get_colored_cloud()
        调用时被懒惰剔除，适用于动态场景。
    """

    def __init__(self, voxel_size: float = VOXEL_SIZE, voxel_ttl: float = DEFAULT_TTL):
        self._voxel_size = voxel_size
        self._voxel_ttl = float(voxel_ttl)
        self._keys: np.ndarray = np.empty((0,), dtype=np.int64)
        self._colors: np.ndarray = np.empty((0, 3), dtype=np.uint8)
        self._timestamps: np.ndarray = np.empty((0,), dtype=np.float64)
        self._lock = threading.Lock()
        self._voxels = _VoxelDictView(self)

    # ── 公开接口 ────────────────────────────────────────────────

    def update_from_frame(
        self,
        color_bgr: np.ndarray,       # (H, W, 3) BGR uint8
        depth_mm: np.ndarray,        # (H, W) uint16，单位 mm
        fx: float, fy: float, cx: float, cy: float,
        camera_to_world: np.ndarray, # 4×4 float64 变换矩阵
        exclude_boxes: np.ndarray | None = None,  # (M, 4) [x1,y1,x2,y2] 动态遮罩
        depth_scale: float = 0.001,  # 深度值单位到米的缩放，默认 mm→m
    ) -> int:
        """用一帧 RGB-D 数据更新体素颜色表，返回新增/更新的体素数。

        Parameters
        ----------
        exclude_boxes : (M, 4) float array [x1, y1, x2, y2] in pixel coords
            被检测为动态物体的边界框。落在任意框内的像素将跳过投影，
            以避免把运动物体写入静态地图。
        depth_scale : float
            原始深度值 → 米的缩放因子（uint16 毫米深度图用 0.001；
            float32 米深度图用 1.0）。
        """
        ts_now = time.time()
        u_keys, u_colors, n_valid = _project_rgbd_frame(
            color_bgr,
            depth_mm,
            float(fx),
            float(fy),
            float(cx),
            float(cy),
            camera_to_world,
            float(self._voxel_size),
            exclude_boxes,
            float(depth_scale),
        )
        if n_valid == 0 or len(u_keys) == 0:
            return 0

        with self._lock:
            if len(self._keys) == 0:
                self._keys = u_keys
                self._colors = u_colors
                self._timestamps = np.full(len(u_keys), ts_now, dtype=np.float64)
            else:
                pos = np.searchsorted(self._keys, u_keys)
                in_b = pos < len(self._keys)
                matched = np.zeros(len(u_keys), dtype=bool)
                matched[in_b] = self._keys[pos[in_b]] == u_keys[in_b]
                if matched.any():
                    hit_pos = pos[matched]
                    self._colors[hit_pos] = u_colors[matched]
                    self._timestamps[hit_pos] = ts_now
                is_new = ~matched
                if is_new.any():
                    new_keys = u_keys[is_new]
                    new_colors = u_colors[is_new]
                    new_ts = np.full(len(new_keys), ts_now, dtype=np.float64)
                    merged_keys = np.concatenate([self._keys, new_keys])
                    order = np.argsort(merged_keys, kind="mergesort")
                    self._keys = merged_keys[order]
                    self._colors = np.concatenate([self._colors, new_colors], axis=0)[order]
                    self._timestamps = np.concatenate([self._timestamps, new_ts])[order]

        return n_valid

    def get_colored_cloud(self) -> np.ndarray:
        """返回体素彩色点云，shape (N, 6)，列为 [x, y, z, r, g, b]。

        若 voxel_ttl > 0，超时体素在此懒惰删除。
        """
        ttl = self._voxel_ttl
        now = time.time()

        with self._lock:
            if ttl > 0 and len(self._keys) > 0:
                keep = (now - self._timestamps) <= ttl
                if not keep.all():
                    self._keys = self._keys[keep]
                    self._colors = self._colors[keep]
                    self._timestamps = self._timestamps[keep]

            if len(self._keys) == 0:
                return np.empty((0, 6), dtype=np.float32)

            keys = self._keys
            # Copy colors under lock because update_from_frame mutates _colors in place.
            colors = self._colors.copy()

        return _unpack_colored_cloud(keys, colors, float(self._voxel_size))

    def prune_stale(self) -> int:
        """主动删除超过 TTL 的体素，返回删除数量。TTL=0 时无操作。"""
        if self._voxel_ttl <= 0:
            return 0
        now = time.time()
        with self._lock:
            if len(self._keys) == 0:
                return 0
            stale = (now - self._timestamps) > self._voxel_ttl
            removed = int(np.count_nonzero(stale))
            if removed > 0:
                keep = ~stale
                self._keys = self._keys[keep]
                self._colors = self._colors[keep]
                self._timestamps = self._timestamps[keep]
        return removed

    def remove_voxels_in_boxes_world(
        self,
        boxes_world: np.ndarray,  # (M, 6) [xmin, ymin, zmin, xmax, ymax, zmax]
    ) -> int:
        """删除位于给定世界坐标 AABB 内的体素（用于去除已检测到的动态物体残留）。

        Returns
        -------
        int
            删除的体素数量。
        """
        if len(boxes_world) == 0:
            return 0
        boxes = np.asarray(boxes_world, dtype=np.float64)
        vs = float(self._voxel_size)
        with self._lock:
            n = len(self._keys)
            if n == 0:
                return 0
            wx = ((self._keys >> 42) - _VOXEL_KEY_BIAS + 0.5) * vs
            wy = (((self._keys >> 21) & _VOXEL_AXIS_MASK) - _VOXEL_KEY_BIAS + 0.5) * vs
            wz = ((self._keys & _VOXEL_AXIS_MASK) - _VOXEL_KEY_BIAS + 0.5) * vs
            remove_mask = np.zeros(n, dtype=bool)
            for box in boxes:
                remove_mask |= (
                    (wx >= box[0]) & (wx <= box[3])
                    & (wy >= box[1]) & (wy <= box[4])
                    & (wz >= box[2]) & (wz <= box[5])
                )
            removed = int(np.count_nonzero(remove_mask))
            if removed > 0:
                keep = ~remove_mask
                self._keys = self._keys[keep]
                self._colors = self._colors[keep]
                self._timestamps = self._timestamps[keep]
        return removed

    def colorize_slam_cloud(
        self, points_world: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        """用体素颜色表为 SLAM 点云上色。

        Returns
        -------
        xyzrgb : (N, 6) float32
        has_color : (N,) bool — 是否找到颜色
        """
        if len(points_world) == 0:
            return np.empty((0, 6), dtype=np.float32), np.array([], dtype=bool)

        n = len(points_world)
        xyzrgb = np.zeros((n, 6), dtype=np.float32)
        xyzrgb[:, :3] = points_world
        has_color = np.zeros(n, dtype=bool)

        packed, in_range = _pack_world_points(points_world, self._voxel_size)
        if len(packed) == 0:
            return xyzrgb, has_color

        with self._lock:
            keys = self._keys
            v_colors = self._colors
            if len(keys) > 0:
                pos = np.searchsorted(keys, packed)
                in_b = pos < len(keys)
                matched = np.zeros(len(packed), dtype=bool)
                matched[in_b] = keys[pos[in_b]] == packed[in_b]
                if matched.any():
                    if in_range is None:
                        xyzrgb[matched, 3:] = v_colors[pos[matched]]
                        has_color[matched] = True
                    else:
                        valid_idx = np.flatnonzero(in_range)[matched]
                        xyzrgb[valid_idx, 3:] = v_colors[pos[matched]]
                        has_color[valid_idx] = True

        return xyzrgb, has_color

    @property
    def voxel_count(self) -> int:
        with self._lock:
            return len(self._keys)

    def clear(self) -> None:
        with self._lock:
            self._keys = np.empty((0,), dtype=np.int64)
            self._colors = np.empty((0, 3), dtype=np.uint8)
            self._timestamps = np.empty((0,), dtype=np.float64)


from kernels.perception.vision_core.loader import load_vision_fn

_py_project_rgbd_frame = _project_rgbd_frame
_py_unpack_colored_cloud = _unpack_colored_cloud
_project_rgbd_frame = load_vision_fn("project_rgbd_frame", _py_project_rgbd_frame)
_unpack_colored_cloud = load_vision_fn("unpack_colored_cloud", _py_unpack_colored_cloud)
