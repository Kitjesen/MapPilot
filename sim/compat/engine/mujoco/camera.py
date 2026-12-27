"""MuJoCo camera rendering -- RGB + depth + glass segmentation mask."""

import math
import threading

import numpy as np

from sim.compat.engine.core.engine import CameraData
from sim.compat.engine.core.sensor import CameraConfig

_GLASS_TOKENS = ("glass", "window", "vitrine")


def classify_glass_geoms(
    model,
    mujoco_module=None,
    *,
    alpha_threshold: float = 0.60,
) -> np.ndarray:
    """Return a boolean mask over ``model.ngeom`` identifying transparent or frosted glass geoms."""
    if mujoco_module is None:
        import mujoco as mujoco_module

    ngeom = int(model.ngeom)
    mask = np.zeros(ngeom, dtype=bool)
    if ngeom == 0:
        return mask

    geom_matid = np.asarray(model.geom_matid, dtype=np.int32)
    geom_rgba = np.asarray(model.geom_rgba, dtype=np.float32)
    geom_group = np.asarray(model.geom_group, dtype=np.int32)
    mat_rgba = np.asarray(model.mat_rgba, dtype=np.float32)
    has_mat = geom_matid >= 0
    alpha = geom_rgba[:, 3].copy()
    if mat_rgba.shape[0] > 0 and bool(np.any(has_mat)):
        alpha[has_mat] = mat_rgba[geom_matid[has_mat], 3]
    visible = alpha > 0.01
    non_proxy = (geom_group != 3) & (geom_group != 4)
    mask[:] = visible & non_proxy & (alpha < float(alpha_threshold))

    # Resolve material names once per unique mat_id instead of repeating nj_id2name per geom.
    geom_type = mujoco_module.mjtObj.mjOBJ_GEOM
    mat_type = mujoco_module.mjtObj.mjOBJ_MATERIAL
    mat_glass_cache: dict[int, bool] = {-1: False}
    for gid in np.flatnonzero(visible & ~mask):
        gid_int = int(gid)
        mat_id = int(geom_matid[gid_int])
        mat_hit = mat_glass_cache.get(mat_id)
        if mat_hit is None:
            mat_name = (mujoco_module.mj_id2name(model, mat_type, mat_id) or "").lower()
            mat_hit = any(tok in mat_name for tok in _GLASS_TOKENS)
            mat_glass_cache[mat_id] = mat_hit
        if mat_hit:
            mask[gid_int] = True
            continue
        geom_name = (mujoco_module.mj_id2name(model, geom_type, gid_int) or "").lower()
        if any(tok in geom_name for tok in _GLASS_TOKENS):
            mask[gid_int] = True
    return mask


class MuJoCoCamera:
    """MuJoCo camera renderer."""

    def __init__(self, model, config: CameraConfig) -> None:
        import mujoco

        self._model = model
        self._config = config
        self._camera_name = config.name

        cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, config.name)
        if cam_id < 0:
            raise ValueError(
                f"[MuJoCoCamera] Camera '{config.name}' not found in MuJoCo model. "
                f"Check robot.xml camera definitions."
            )
        self._cam_id = cam_id
        if config.fovy > 0:
            model.cam_fovy[cam_id] = float(config.fovy)
        self._mujoco = mujoco
        self._geom_obj_type = int(mujoco.mjtObj.mjOBJ_GEOM)
        self._glass_geom_mask = classify_glass_geoms(model, mujoco)
        self._glass_geom_ids = np.flatnonzero(self._glass_geom_mask).astype(np.int32)
        self._has_glass_geoms = self._glass_geom_ids.size > 0
        self._min_glass_gid = int(self._glass_geom_ids[0]) if self._has_glass_geoms else 0
        self._max_glass_gid = int(self._glass_geom_ids[-1]) if self._has_glass_geoms else -1
        rbound_all = getattr(model, "geom_rbound", None)
        self._glass_rbound = (
            np.asarray(rbound_all, dtype=np.float32)[self._glass_geom_ids]
            if self._has_glass_geoms and rbound_all is not None
            else np.empty(0, dtype=np.float32)
        )
        self._renderer: object | None = None
        self._renderer_thread_id: int | None = None
        self._snapshot_data: object | None = None
        self._render_lock = threading.Lock()

        print(
            f"[MuJoCoCamera] Ready: {config.name} ({config.width}x{config.height}, "
            f"fovy={config.fovy}deg, depth={config.render_depth})"
        )

    def render(self, data) -> CameraData:
        """Render current frame and return CameraData."""
        with self._render_lock:
            frame, _ = self._render_locked(data, with_glass_mask=False)
            return frame

    def render_with_glass_mask(self, data) -> tuple[CameraData, np.ndarray]:
        """Render RGB + depth + glass segmentation mask in a single scene update."""
        with self._render_lock:
            frame, glass_mask = self._render_locked(data, with_glass_mask=True)
            assert glass_mask is not None
            return frame, glass_mask

    def extract_glass_mask(self, data) -> np.ndarray:
        """Return (H, W) bool mask of transparent/frosted glass geoms visible in the camera frame."""
        if not self._has_glass_geoms or not self._any_glass_in_frustum(data):
            return np.zeros((self._config.height, self._config.width), dtype=bool)
        with self._render_lock:
            self._ensure_renderer()
            if not hasattr(self._renderer, "enable_segmentation_rendering"):
                return np.zeros((self._config.height, self._config.width), dtype=bool)
            self._renderer.update_scene(data, camera=self._camera_name)
            return self._render_glass_mask_on_scene()

    def extract_glass_mask_snapshot(self, snapshot) -> np.ndarray:
        """Extract glass mask from an immutable integration-state snapshot on the calling thread."""
        if snapshot is None:
            raise ValueError("camera snapshot is required")
        if not self._has_glass_geoms:
            return np.zeros((self._config.height, self._config.width), dtype=bool)
        with self._render_lock:
            self._load_snapshot_data(snapshot)
            if not self._any_glass_in_frustum(self._snapshot_data):
                return np.zeros((self._config.height, self._config.width), dtype=bool)
            self._ensure_renderer()
            if not hasattr(self._renderer, "enable_segmentation_rendering"):
                return np.zeros((self._config.height, self._config.width), dtype=bool)
            self._renderer.update_scene(self._snapshot_data, camera=self._camera_name)
            return self._render_glass_mask_on_scene()

    def render_snapshot(self, snapshot) -> CameraData:
        """Render an immutable integration-state snapshot on the calling thread."""
        if snapshot is None:
            raise ValueError("camera snapshot is required")
        with self._render_lock:
            self._load_snapshot_data(snapshot)
            frame, _ = self._render_locked(self._snapshot_data, with_glass_mask=False)
            return frame

    def _load_snapshot_data(self, snapshot) -> None:
        if self._snapshot_data is None:
            self._snapshot_data = self._mujoco.MjData(self._model)
        self._mujoco.mj_setState(
            self._model,
            self._snapshot_data,
            np.asarray(snapshot, dtype=np.float64),
            self._mujoco.mjtState.mjSTATE_INTEGRATION,
        )
        self._mujoco.mj_forward(self._model, self._snapshot_data)

    def _render_locked(
        self,
        data,
        *,
        with_glass_mask: bool = False,
    ) -> tuple[CameraData, np.ndarray | None]:
        self._ensure_renderer()
        self._renderer.update_scene(data, camera=self._camera_name)
        rgb = self._renderer.render().copy()

        if self._config.render_depth:
            self._renderer.enable_depth_rendering()
            try:
                depth_raw = self._renderer.render()
            finally:
                self._renderer.disable_depth_rendering()
            depth_meters = self._coerce_depth_meters(
                depth_raw,
                self._config.depth_near,
                self._config.depth_far,
            )
        else:
            depth_meters = np.zeros((self._config.height, self._config.width), dtype=np.float32)

        glass_mask: np.ndarray | None = None
        if with_glass_mask:
            if (
                self._has_glass_geoms
                and hasattr(self._renderer, "enable_segmentation_rendering")
                and self._any_glass_in_frustum(data)
            ):
                glass_mask = self._render_glass_mask_on_scene()
            else:
                glass_mask = np.zeros((self._config.height, self._config.width), dtype=bool)

        frame = CameraData(
            rgb=rgb,
            depth=depth_meters,
            intrinsics=self._config.intrinsics,
            timestamp=float(data.time),
        )
        return frame, glass_mask

    def _any_glass_in_frustum(self, data) -> bool:
        """Conservative bounding-sphere frustum check to skip OpenGL segmentation passes when clear."""
        if not self._has_glass_geoms:
            return False
        if self._glass_rbound.size != self._glass_geom_ids.size:
            return True
        geom_xpos = getattr(data, "geom_xpos", None)
        cam_xpos = getattr(data, "cam_xpos", None)
        cam_xmat = getattr(data, "cam_xmat", None)
        if geom_xpos is None or cam_xpos is None or cam_xmat is None:
            return True

        # Unbounded/proxy geoms (rbound <= 0) cannot be safely sphere-culled.
        rbound = self._glass_rbound
        unbounded = rbound <= 0.0
        if bool(np.all(unbounded)):
            return True

        cam_pos = np.asarray(cam_xpos[self._cam_id], dtype=np.float32)
        rot = np.asarray(cam_xmat[self._cam_id], dtype=np.float32).reshape(3, 3)
        cam_right = rot[:, 0]
        cam_up = rot[:, 1]
        cam_fwd = -rot[:, 2]

        fovy_deg = float(self._model.cam_fovy[self._cam_id])
        if fovy_deg <= 0.0:
            fovy_deg = float(self._config.fovy)
        tan_y = math.tan(math.radians(fovy_deg) * 0.5)
        tan_x = tan_y * (float(self._config.width) / max(float(self._config.height), 1.0))

        n_right = -cam_right + tan_x * cam_fwd
        n_left = cam_right + tan_x * cam_fwd
        inv_nx = 1.0 / math.hypot(1.0, tan_x)
        n_top = -cam_up + tan_y * cam_fwd
        n_bot = cam_up + tan_y * cam_fwd
        inv_ny = 1.0 / math.hypot(1.0, tan_y)

        delta = np.asarray(geom_xpos[self._glass_geom_ids], dtype=np.float32) - cam_pos
        in_view = unbounded | (
            ((delta @ cam_fwd) + rbound >= 0.0)
            & ((delta @ (n_right * inv_nx)) + rbound >= 0.0)
            & ((delta @ (n_left * inv_nx)) + rbound >= 0.0)
            & ((delta @ (n_top * inv_ny)) + rbound >= 0.0)
            & ((delta @ (n_bot * inv_ny)) + rbound >= 0.0)
        )
        return bool(np.any(in_view))

    def _render_glass_mask_on_scene(self) -> np.ndarray:
        self._renderer.enable_segmentation_rendering()
        try:
            seg = self._renderer.render()
            return self._seg_to_glass_mask(seg)
        finally:
            self._renderer.disable_segmentation_rendering()

    def _seg_to_glass_mask(self, seg: np.ndarray) -> np.ndarray:
        seg_arr = np.asarray(seg)
        mask = np.zeros((self._config.height, self._config.width), dtype=bool)
        if (
            not self._has_glass_geoms
            or seg_arr.ndim != 3
            or seg_arr.shape[:2] != (self._config.height, self._config.width)
            or seg_arr.shape[2] < 2
        ):
            return mask
        obj_ids = seg_arr[..., 0]
        valid = (
            (seg_arr[..., 1] == self._geom_obj_type)
            & (obj_ids >= self._min_glass_gid)
            & (obj_ids <= self._max_glass_gid)
        )
        if np.any(valid):
            mask[valid] = self._glass_geom_mask[obj_ids[valid]]
        return mask

    @staticmethod
    def _coerce_depth_meters(depth_raw: np.ndarray, near: float, far: float) -> np.ndarray:
        """Clamp metric depth returned by mujoco.Renderer.

        Renderer already reverses the OpenGL projection. A near-only frame is
        still metric; its value range cannot identify a normalized Z buffer.
        """
        depth = np.asarray(depth_raw, dtype=np.float32)
        depth_meters = np.nan_to_num(
            depth,
            nan=far,
            posinf=far,
            neginf=0.0,
        )
        return np.clip(depth_meters, 0.0, far).astype(np.float32)

    def get_rgb(self, data) -> np.ndarray:
        """Render RGB only, skip depth."""
        with self._render_lock:
            self._ensure_renderer()
            self._renderer.update_scene(data, camera=self._camera_name)
            return self._renderer.render().copy()

    def close(self) -> None:
        """Release renderer resources."""
        with self._render_lock:
            self._close_renderer()
            self._snapshot_data = None

    def _ensure_renderer(self) -> None:
        """Create the renderer in the calling thread.

        MuJoCo EGL contexts are thread-affine on Linux, so the offscreen renderer
        must be created in the same thread that later calls ``render()``.
        """
        thread_id = threading.get_ident()
        if self._renderer is not None and self._renderer_thread_id == thread_id:
            return

        self._close_renderer()
        self._renderer = self._mujoco.Renderer(
            self._model, self._config.height, self._config.width
        )
        self._renderer_thread_id = thread_id

    def _close_renderer(self) -> None:
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        self._renderer_thread_id = None

    @property
    def config(self) -> CameraConfig:
        return self._config

    @property
    def cam_id(self) -> int:
        return self._cam_id

    @property
    def has_glass_geoms(self) -> bool:
        return self._has_glass_geoms

    @property
    def glass_geom_mask(self) -> np.ndarray:
        return self._glass_geom_mask
