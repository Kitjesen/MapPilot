"""MuJoCo LiDAR wrapper.

Production validation requires product LiDAR backends:

* ``mujoco_lidar``: MuJoCo-LiDAR package wrapper, including
  Livox MID-360 scan-pattern support and optional CPU/Taichi/JAX/Warp backends.
* ``ray_caster_lidar``: native ``mujoco.sensor.ray_caster_lidar`` plugin.

Initialization fails when neither supported backend is available.
"""

from __future__ import annotations

import importlib.metadata
import math
import os
import weakref
from concurrent.futures import ThreadPoolExecutor
from concurrent.futures import wait as wait_futures
from pathlib import Path
from typing import Any

import numpy as np

from sim.compat.engine.core.sensor import LidarConfig

_PRODUCT_BACKENDS = {"mujoco_lidar", "ray_caster_lidar"}
ROBOT_COLLISION_GEOM_GROUP = 3
ROBOT_VISUAL_GEOM_GROUP = 5
_REPO_ROOT = Path(__file__).resolve().parents[4]
_REPO_SOURCE_ROOT = _REPO_ROOT / "src"
_MUJOCO_LIDAR_VERSION = "0.3.3"
# The MID-360 first-return pattern contains 200,000 angular samples per second.
_MID360_POINTS_PER_SECOND = 200_000
_BACKEND_ALIASES = {
    "": "auto",
    "auto": "auto",
    "mujoco-lidar": "mujoco_lidar",
    "mujoco_lidar": "mujoco_lidar",
    "mujoco_lidar_package": "mujoco_lidar",
    "mujoco-lidar-package": "mujoco_lidar",
    "ray_caster": "ray_caster_lidar",
    "ray-caster": "ray_caster_lidar",
    "ray_caster_lidar": "ray_caster_lidar",
    "ray-caster-lidar": "ray_caster_lidar",
    "plugin": "ray_caster_lidar",
}


def _load_official_mujoco_lidar_wrapper() -> type:
    """Load the pinned distribution without accepting a source-tree shadow."""

    try:
        installed_version = importlib.metadata.version("mujoco-lidar")
    except importlib.metadata.PackageNotFoundError as exc:
        raise RuntimeError("mujoco-lidar 0.3.3 is required; install the sim-mujoco extra") from exc
    if installed_version != _MUJOCO_LIDAR_VERSION:
        raise RuntimeError(f"unsupported mujoco-lidar version: {installed_version}; expected {_MUJOCO_LIDAR_VERSION}")

    import mujoco_lidar

    origin = Path(str(getattr(mujoco_lidar, "__file__", ""))).resolve()
    if origin == _REPO_SOURCE_ROOT or _REPO_SOURCE_ROOT in origin.parents:
        raise RuntimeError(
            "mujoco_lidar resolved inside LingTu src; install the pinned distribution instead of a source shadow"
        )
    return mujoco_lidar.MjLidarWrapper


_SELF_OCCLUSION_AABB_MARGIN_M = 1e-4
_SELF_OCCLUSION_CUTOFF_MARGIN_M = 1e-2
_SELF_OCCLUSION_THREAD_THRESHOLD = 2048
_SELF_OCCLUSION_MAX_WORKERS = 8


class MuJoCoLidar:
    """MuJoCo LiDAR sensor wrapper returning world-frame XYZI point clouds."""

    def __init__(self, model, data, config: LidarConfig) -> None:
        self._model = model
        self._data = data
        self._config = config
        self._rng = np.random.default_rng(0)
        self._ray_angles: np.ndarray | None = None
        self._body_id = 0
        self._exclude_body_id = 0
        self._mujoco_lidar: Any | None = None
        self._mujoco_lidar_impl = ""
        self._plugin_reader: Any | None = None
        self._backend = ""
        self._backend_error = ""
        self._self_geom_count = 0
        self._optical_robot_geoms = np.zeros(int(model.ngeom), dtype=bool)
        self._sensor_housing_geoms: tuple[int, ...] = ()
        self._self_shadowed_points = 0
        self._ray_pool: ThreadPoolExecutor | None = None
        self._ray_pool_finalizer: weakref.finalize | None = None
        self._cached_opt_geom_group: np.ndarray | None = None
        self._cached_opt_mask: np.ndarray | None = None
        self._cached_opt_ids: np.ndarray | None = None
        self._cached_opt_centers: np.ndarray | None = None
        self._cached_opt_halfs: np.ndarray | None = None
        self._cached_opt_aabb_ok: bool = False

        self._geomgroup = self._geomgroup_from_config(config)
        requested = self._normalize_backend(config.backend)
        init_errors: list[str] = []

        if requested == "auto":
            for candidate in ("mujoco_lidar", "ray_caster_lidar"):
                if self._try_init(candidate, init_errors):
                    break
        else:
            self._try_init(requested, init_errors)

        if not self._backend:
            detail = "; ".join(init_errors) or f"unsupported backend: {requested}"
            raise RuntimeError(f"MuJoCo LiDAR backend initialization failed: {detail}")

        print(
            "[MuJoCoLidar] Initialized: "
            f"backend={self._backend}, body={config.body_name}, "
            f"site={config.site_name}, sensor={config.sensor_name}"
        )

    @staticmethod
    def _normalize_backend(name: str | None) -> str:
        key = str(name or "auto").strip()
        return _BACKEND_ALIASES.get(key, _BACKEND_ALIASES.get(key.lower(), key.lower()))

    @staticmethod
    def _geomgroup_from_config(config: LidarConfig) -> np.ndarray:
        geomgroup = np.zeros(6, dtype=np.uint8)
        # Existing LingTu gates expect default scene geoms plus explicit env geoms.
        geomgroup[0] = 1
        geomgroup[1] = 1
        # Baked worlds keep their LiDAR/contact proxies hidden in group 4.
        geomgroup[4] = 1
        try:
            idx = int(config.geom_group)
        except (TypeError, ValueError):
            idx = 1
        if 0 <= idx < len(geomgroup):
            geomgroup[idx] = 1
        return geomgroup

    def _try_init(self, backend: str, init_errors: list[str]) -> bool:
        try:
            if backend == "mujoco_lidar":
                self._init_mujoco_lidar()
            elif backend == "ray_caster_lidar":
                self._init_ray_caster_plugin()
            else:
                raise ValueError(f"unsupported backend: {backend}")
        except Exception as exc:
            msg = f"{backend}: {type(exc).__name__}: {exc}"
            init_errors.append(msg)
            self._backend_error = msg
            return False
        self._backend = backend
        self._backend_error = ""
        return True

    def _resolve_body_id(self) -> int:
        import mujoco

        body_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, self._config.body_name)
        if body_id < 0:
            print(f'[MuJoCoLidar] body "{self._config.body_name}" not found, using world origin')
            return 0
        return int(body_id)

    def _resolve_exclude_body_id(
        self,
        config: LidarConfig | None = None,
    ) -> int:
        import mujoco

        resolved_config = config or self._config
        configured = str(getattr(resolved_config, "exclude_body_name", None) or "").strip()
        if not configured:
            return int(self._body_id)
        body_id = mujoco.mj_name2id(
            self._model,
            mujoco.mjtObj.mjOBJ_BODY,
            configured,
        )
        if body_id < 0:
            raise ValueError(f"MuJoCo LiDAR exclusion body not found: {configured}")
        return int(body_id)

    def _resolve_site_id(self) -> int:
        import mujoco

        site_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_SITE, self._config.site_name)
        if site_id < 0:
            raise ValueError(f"MuJoCo LiDAR site not found: {self._config.site_name}")
        return int(site_id)

    def _exclude_robot_geoms(self) -> tuple[tuple[int, int], ...]:
        """Keep environment returns separate from the robot's optical surfaces."""

        import mujoco

        root_body = int(self._exclude_body_id)
        if root_body <= 0:
            return ()

        self._optical_robot_geoms = np.zeros(int(self._model.ngeom), dtype=bool)
        site_id = self._resolve_site_id()
        sensor_body = int(self._model.site_bodyid[site_id])
        sensor_geoms = np.flatnonzero(self._model.geom_bodyid == sensor_body)
        self._sensor_housing_geoms = (
            tuple(int(geom) for geom in sensor_geoms)
            if sensor_body != root_body and len(sensor_geoms) == 1 else ()
        )
        if sensor_body == root_body:
            # Older models keep an alias site on the base at the fixed sensor
            # body's origin. Exclude that housing, never the entire base.
            colocated = []
            for body in range(1, int(self._model.nbody)):
                name = mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_BODY, body) or ""
                if not name.lower().startswith("lidar"):
                    continue
                if int(self._model.body_parentid[body]) != sensor_body or self._model.body_jntnum[body]:
                    continue
                if not np.allclose(self._model.body_pos[body], self._model.site_pos[site_id], atol=5e-6, rtol=0):
                    continue
                geoms = np.flatnonzero(self._model.geom_bodyid == body)
                if len(geoms) == 1 and not (
                    self._model.geom_contype[geoms[0]] or self._model.geom_conaffinity[geoms[0]]
                ):
                    colocated.append(int(geoms[0]))
            if len(colocated) == 1:
                self._sensor_housing_geoms = tuple(colocated)
        visual_mesh_bodies = {
            int(self._model.geom_bodyid[geom])
            for geom in range(int(self._model.ngeom))
            if int(self._model.geom_type[geom]) == int(mujoco.mjtGeom.mjGEOM_MESH)
            and not (self._model.geom_contype[geom] or self._model.geom_conaffinity[geom])
        }
        excluded = 0
        changed: list[tuple[int, int]] = []
        for geom_id in range(int(self._model.ngeom)):
            body_id = int(self._model.geom_bodyid[geom_id])
            while body_id > 0 and body_id != root_body:
                body_id = int(self._model.body_parentid[body_id])
            if body_id != root_body:
                continue
            previous_group = int(self._model.geom_group[geom_id])
            collidable = bool(
                int(self._model.geom_contype[geom_id])
                or int(self._model.geom_conaffinity[geom_id])
            )
            # Detailed meshes own optical shape; conservative contact proxies can
            # enclose the laser origin. Collision-only bodies still block rays.
            optical = geom_id not in self._sensor_housing_geoms and (
                not collidable or int(self._model.geom_bodyid[geom_id]) not in visual_mesh_bodies
            )
            self._optical_robot_geoms[geom_id] = optical
            target_group = ROBOT_VISUAL_GEOM_GROUP if optical else ROBOT_COLLISION_GEOM_GROUP
            if previous_group != target_group:
                changed.append((geom_id, previous_group))
            self._model.geom_group[geom_id] = target_group
            excluded += 1

        # The first pass gets environment returns; a second optical-surface pass
        # removes returns behind the robot before measurement noise is added.
        self._geomgroup[ROBOT_COLLISION_GEOM_GROUP] = 0
        self._geomgroup[ROBOT_VISUAL_GEOM_GROUP] = 0
        self._self_geom_count = excluded
        return tuple(changed)

    def _restore_robot_geom_groups(
        self,
        changed: tuple[tuple[int, int], ...],
    ) -> None:
        for geom_id, group in changed:
            self._model.geom_group[geom_id] = group
        self._self_geom_count = 0

    def _init_mujoco_lidar(self) -> None:
        """Initialize discoverse-dev/MuJoCo-LiDAR wrapper."""

        MjLidarWrapper = _load_official_mujoco_lidar_wrapper()
        self._resolve_site_id()
        self._body_id = self._resolve_body_id()
        self._exclude_body_id = self._resolve_exclude_body_id()
        self._ray_angles = self._load_configured_mid360_angles()
        impl = str(self._config.mujoco_lidar_backend or "cpu").strip().lower()
        self._mujoco_lidar_impl = impl
        changed = self._exclude_robot_geoms()
        try:
            wrapper = MjLidarWrapper(
                self._model,
                site_name=self._config.site_name,
                backend=impl,
                cutoff_dist=float(self._config.range_max),
                args={
                    "geomgroup": self._geomgroup,
                    "bodyexclude": self._exclude_body_id,
                },
            )
        except BaseException:
            self._restore_robot_geom_groups(changed or ())
            raise
        self._mujoco_lidar = wrapper

    def _init_ray_caster_plugin(self) -> None:
        """Initialize native mujoco.sensor.ray_caster_lidar plugin reader."""

        import mujoco

        sensor_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_SENSOR, self._config.sensor_name)
        if sensor_id < 0:
            raise ValueError(f"ray_caster_lidar sensor not found: {self._config.sensor_name}")
        if int(self._model.sensor_plugin[sensor_id]) < 0:
            raise RuntimeError(f"MuJoCo sensor {self._config.sensor_name!r} is not backed by a loaded plugin")
        self._body_id = self._resolve_body_id()
        self._exclude_body_id = self._resolve_exclude_body_id()
        self._exclude_robot_geoms()
        self._plugin_reader = read_plugin_lidar

    @staticmethod
    def _load_scan_mode_angles(path: str | None) -> np.ndarray | None:
        """Load Livox scan-mode angles as ``[theta, phi]`` radians.

        ``.npy`` files are expected to already contain the same two-column
        representation used by MuJoCo-LiDAR. Official Livox CSV files use
        ``Time/s,Azimuth/deg,Zenith/deg``; convert zenith to elevation phi.
        """

        if not path:
            return None
        scan_path = Path(path).expanduser()
        if not scan_path.exists():
            raise FileNotFoundError(f"MID-360 scan-mode file not found: {scan_path}")
        if scan_path.suffix.lower() == ".npy":
            angles = np.load(scan_path)
        else:
            csv_angles = np.loadtxt(
                scan_path,
                delimiter=",",
                skiprows=1,
                usecols=(1, 2),
                dtype=np.float32,
            )
            theta = np.deg2rad(csv_angles[:, 0])
            phi = np.deg2rad(90.0 - csv_angles[:, 1])
            angles = np.column_stack([theta, phi])
        angles = np.asarray(angles, dtype=np.float32)
        if angles.ndim != 2 or angles.shape[1] != 2:
            raise ValueError(f"MID-360 scan-mode file must contain Nx2 theta/phi angles: {scan_path}")
        if len(angles) == 0:
            raise ValueError(f"MID-360 scan-mode file is empty: {scan_path}")
        return angles

    def _load_configured_mid360_angles(self) -> np.ndarray:
        """Load a configured pattern and enforce the product pattern contract."""

        configured = str(self._config.mid360_npy_path or "").strip()
        require_product = bool(self._config.require_product_backend)
        if not configured:
            if require_product:
                raise RuntimeError("product MuJoCo LiDAR requires an explicit canonical MID-360 pattern")
            return self._load_package_mid360_angles()

        pattern_path = Path(configured).expanduser().resolve()
        angles = self._load_scan_mode_angles(str(pattern_path))
        assert angles is not None
        return angles

    @staticmethod
    def _load_package_mid360_angles() -> np.ndarray:
        """Load MuJoCo-LiDAR's packaged MID-360 scan pattern."""

        try:
            from mujoco_lidar.scan_gen import LivoxGenerator

            generator = LivoxGenerator("mid360")
            return np.asarray(generator.ray_angles, dtype=np.float32)
        except Exception as exc:
            raise RuntimeError(
                "MuJoCo-LiDAR backend requires a MID-360 scan pattern. "
                "Set LidarConfig.mid360_npy_path or install a package that ships "
                "mujoco_lidar.scan_gen.LivoxGenerator('mid360')."
            ) from exc

    def _next_pattern_angles(
        self, sample_count: int | None = None, *, scan_duration_s: float | None = None,
    ) -> tuple[np.ndarray, np.ndarray]:
        assert self._ray_angles is not None
        duration_s = 1.0 / self._config.fps if scan_duration_s is None else float(scan_duration_s)
        if not math.isfinite(duration_s) or duration_s <= 0.0:
            raise ValueError("MID-360 scan duration must be finite and positive")
        # The snapshot clock fixes the angular interval even when scans are
        # dropped. Reducing ray work samples this interval; it never slows it.
        end_s = float(self._data.time)
        start = round((end_s - duration_s) * _MID360_POINTS_PER_SECOND)
        end = round(end_s * _MID360_POINTS_PER_SECOND)
        span = max(1, end - start)
        samples = max(
            1,
            int(self._config.samples_per_frame if sample_count is None else sample_count),
        )
        samples = min(samples, span)
        n_angles = len(self._ray_angles)
        indices = (np.arange(samples, dtype=np.int64) * span // samples + start) % n_angles
        angles = self._ray_angles[indices]
        angle_noise = float(getattr(self._config, "angle_noise_std_rad", 0.0) or 0.0)
        if bool(getattr(self._config, "add_noise", False)) and angle_noise > 0.0:
            angles = angles.copy()
            angles += self._rng.normal(0.0, angle_noise, angles.shape).astype(np.float32)
            angles[:, 0] = np.mod(angles[:, 0], np.float32(2.0 * np.pi))
        return (
            angles[:, 0].astype(np.float32, copy=False),
            angles[:, 1].astype(np.float32, copy=False),
        )

    def scan(
        self, sample_count: int | None = None, *, scan_duration_s: float | None = None,
    ) -> np.ndarray:
        """Perform one LiDAR scan.

        Returns:
            (N, 4) float32 XYZI point cloud in world frame.
        """

        pts_xyz = self.scan_xyz(sample_count, scan_duration_s=scan_duration_s)
        if len(pts_xyz) == 0:
            return np.zeros((0, 4), dtype=np.float32)
        return self._points_with_return_model(pts_xyz)

    def _sensor_origin(self) -> np.ndarray:
        if self._mujoco_lidar is not None:
            return np.asarray(self._mujoco_lidar.sensor_position, dtype=np.float32)
        try:
            import mujoco

            site_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_SITE, self._config.site_name)
            if site_id >= 0:
                return np.asarray(self._data.site_xpos[site_id], dtype=np.float32)
        except Exception:
            pass
        try:
            return np.asarray(self._data.xpos[getattr(self, "_body_id", 0)], dtype=np.float32)
        except Exception:
            return np.zeros(3, dtype=np.float32)

    def _points_with_return_model(self, pts_xyz: np.ndarray) -> np.ndarray:
        pts = np.asarray(pts_xyz, dtype=np.float32)
        origin = self._sensor_origin()
        angle_noise = float(getattr(self._config, "angle_noise_std_rad", 0.0) or 0.0)
        if (
            getattr(self, "_backend", "") == "ray_caster_lidar"
            and bool(getattr(self._config, "add_noise", False))
            and angle_noise > 0.0
            and len(pts) > 0
        ):
            # The plugin owns ray generation and cannot accept our noisy angle
            # table. Apply the same angular measurement error to returned ray
            # vectors. This preserves range but cannot reproduce edge/occlusion
            # changes that a pre-raycast perturbation would cause.
            plugin_vectors = pts - origin
            plugin_ranges = np.linalg.norm(plugin_vectors, axis=1).astype(np.float32)
            nonzero = plugin_ranges > 1e-9
            if np.any(nonzero):
                angular_error = self._rng.normal(
                    0.0,
                    angle_noise,
                    (int(np.count_nonzero(nonzero)), 2),
                ).astype(np.float32)
                vectors = plugin_vectors[nonzero]
                radii = plugin_ranges[nonzero]
                theta = np.arctan2(vectors[:, 1], vectors[:, 0]) + angular_error[:, 0]
                phi = np.arcsin(np.clip(vectors[:, 2] / radii, -1.0, 1.0)) + angular_error[:, 1]
                phi = np.clip(phi, -0.5 * np.pi, 0.5 * np.pi)
                cos_phi = np.cos(phi)
                plugin_vectors[nonzero] = np.column_stack(
                    [
                        radii * cos_phi * np.cos(theta),
                        radii * cos_phi * np.sin(theta),
                        radii * np.sin(phi),
                    ]
                )
                pts = origin + plugin_vectors
        ray_vectors = pts - origin
        ranges = np.sqrt((ray_vectors * ray_vectors).sum(axis=1)).astype(np.float32, copy=False)
        origin_finite = bool(np.isfinite(origin).all())
        valid = (
            np.isfinite(ranges)
            & (ranges >= float(self._config.range_min))
            & (ranges <= float(self._config.range_max))
        )
        if not origin_finite:
            valid &= np.isfinite(pts).all(axis=1)
        dropout = float(getattr(self._config, "pixel_dropout_prob", 0.0) or 0.0)
        if dropout > 0.0:
            valid &= self._rng.random(len(pts)) >= min(max(dropout, 0.0), 1.0)
        max_dropout = float(getattr(self._config, "distance_dropout_prob_at_max", 0.0) or 0.0)
        if max_dropout > 0.0:
            span = max(float(self._config.range_max) - float(self._config.range_min), 1e-3)
            extra = np.clip((ranges - float(self._config.range_min)) / span, 0.0, 1.0)
            valid &= self._rng.random(len(pts)) >= extra * min(max(max_dropout, 0.0), 1.0)
        if not np.any(valid):
            return np.zeros((0, 4), dtype=np.float32)

        pts = pts[valid]
        ray_vectors = ray_vectors[valid]
        ranges = ranges[valid]
        range_noise = float(getattr(self._config, "noise_std", 0.0) or 0.0)
        if bool(getattr(self._config, "add_noise", False)) and range_noise > 0.0:
            near_std = getattr(self._config, "range_noise_near_std_m", None)
            far_std = getattr(self._config, "range_noise_far_std_m", None)
            if near_std is not None and far_std is not None:
                near_range = float(getattr(self._config, "range_noise_near_m", 0.2))
                far_range = max(
                    near_range + 1e-6,
                    float(getattr(self._config, "range_noise_far_m", 10.0)),
                )
                blend = np.clip(
                    (ranges - near_range) / (far_range - near_range),
                    0.0,
                    1.0,
                )
                range_sigmas = (float(near_std) + blend * (float(far_std) - float(near_std))).astype(np.float32)
            else:
                range_sigmas = np.full(len(ranges), range_noise, dtype=np.float32)
            measured_ranges = ranges + self._rng.normal(
                0.0,
                range_sigmas,
                len(ranges),
            ).astype(np.float32)
            measured_valid = (
                np.isfinite(measured_ranges)
                & (measured_ranges >= float(self._config.range_min))
                & (measured_ranges <= float(self._config.range_max))
            )
            if not np.any(measured_valid):
                return np.zeros((0, 4), dtype=np.float32)
            unit_rays = ray_vectors[measured_valid] / ranges[measured_valid, None]
            ranges = measured_ranges[measured_valid]
            pts = origin + unit_rays * ranges[:, None]

        scale = max(float(getattr(self._config, "intensity_range_scale_m", 25.0) or 25.0), 1e-3)
        intensity = float(getattr(self._config, "intensity_base", 180.0) or 180.0) / (1.0 + (ranges / scale) ** 2)
        noise = float(getattr(self._config, "intensity_noise_std", 0.0) or 0.0)
        if bool(getattr(self._config, "add_noise", False)) and noise > 0.0:
            intensity += self._rng.normal(0.0, noise, len(intensity)).astype(np.float32)
        intensity = np.clip(
            intensity,
            float(getattr(self._config, "intensity_min", 1.0) or 1.0),
            float(getattr(self._config, "intensity_max", 255.0) or 255.0),
        ).astype(np.float32, copy=False)
        out = np.empty((len(pts), 4), dtype=np.float32)
        out[:, :3] = pts
        out[:, 3] = intensity
        return out

    def scan_xyz(
        self, sample_count: int | None = None, *, scan_duration_s: float | None = None,
    ) -> np.ndarray:
        """Return XYZ-only point cloud in world frame."""

        if self._backend == "mujoco_lidar":
            return self._scan_mujoco_lidar(sample_count, scan_duration_s=scan_duration_s)
        if self._backend == "ray_caster_lidar":
            return self._scan_plugin()
        raise RuntimeError(f"unsupported active LiDAR backend: {self._backend}")

    def _scan_mujoco_lidar(
        self, sample_count: int | None = None, *, scan_duration_s: float | None = None,
    ) -> np.ndarray:
        if self._mujoco_lidar is None:
            return np.zeros((0, 3), dtype=np.float32)
        theta, phi = self._next_pattern_angles(sample_count, scan_duration_s=scan_duration_s)
        distances = np.asarray(
            self._mujoco_lidar.trace_rays(
                self._data,
                theta,
                phi,
                site_name=self._config.site_name,
            ),
            dtype=np.float32,
        )
        hit_local = self._mujoco_lidar.get_hit_points()
        if hit_local is None:
            return np.zeros((0, 3), dtype=np.float32)
        hit_local = np.asarray(hit_local, dtype=np.float32)
        if hit_local.ndim != 2 or hit_local.shape[1] != 3 or len(hit_local) == 0:
            return np.zeros((0, 3), dtype=np.float32)
        valid = (
            np.isfinite(hit_local).all(axis=1)
            & np.isfinite(distances)
            & (distances >= float(self._config.range_min))
            & (distances <= float(self._config.range_max))
        )
        if not np.any(valid):
            return np.zeros((0, 3), dtype=np.float32)
        rot = np.asarray(self._mujoco_lidar.sensor_rotation, dtype=np.float32)
        pos = np.asarray(self._mujoco_lidar.sensor_position, dtype=np.float32)
        pts = pos + hit_local[valid] @ rot.T
        return self._filter_self_occluded(pts.astype(np.float32, copy=False))

    def _get_ray_pool(self) -> ThreadPoolExecutor | None:
        pool = getattr(self, "_ray_pool", None)
        if pool is not None:
            return pool
        max_workers = min(_SELF_OCCLUSION_MAX_WORKERS, os.cpu_count() or 1)
        if max_workers <= 1:
            return None
        pool = ThreadPoolExecutor(
            max_workers=max_workers,
            thread_name_prefix="mujoco_lidar_occ",
        )
        self._ray_pool = pool
        self._ray_pool_finalizer = weakref.finalize(self, pool.shutdown, wait=False)
        return pool

    def close(self) -> None:
        """Release worker threads owned by self-occlusion filtering."""

        finalizer = getattr(self, "_ray_pool_finalizer", None)
        if finalizer is not None:
            finalizer.detach()
            self._ray_pool_finalizer = None
        pool = getattr(self, "_ray_pool", None)
        if pool is not None:
            self._ray_pool = None
            pool.shutdown(wait=True)

    def _resolve_optical_aabb_cache(self) -> tuple[np.ndarray, np.ndarray | None, np.ndarray | None]:
        """Cache optical self-occlusion geom indices and box parameters until masks change."""

        geom_group = self._model.geom_group
        opt_mask = self._optical_robot_geoms
        cached_group = getattr(self, "_cached_opt_geom_group", None)
        cached_mask = getattr(self, "_cached_opt_mask", None)
        cached_ids = getattr(self, "_cached_opt_ids", None)
        if (
            cached_ids is not None
            and cached_group is not None
            and cached_mask is not None
            and np.array_equal(geom_group, cached_group)
            and np.array_equal(opt_mask, cached_mask)
        ):
            return (
                cached_ids,
                self._cached_opt_centers if self._cached_opt_aabb_ok else None,
                self._cached_opt_halfs if self._cached_opt_aabb_ok else None,
            )

        clamped_groups = np.clip(geom_group, 0, 5)
        opt_ids = np.flatnonzero(opt_mask & (clamped_groups == ROBOT_VISUAL_GEOM_GROUP))
        aabb = self._model.geom_aabb[opt_ids]
        centers = np.ascontiguousarray(aabb[:, :3], dtype=np.float64)
        halfs = np.ascontiguousarray(aabb[:, 3:], dtype=np.float64)
        aabb_ok = bool(len(opt_ids) > 0 and np.all(np.isfinite(aabb)) and not np.any(halfs < 0.0))
        self._cached_opt_geom_group = geom_group.copy()
        self._cached_opt_mask = opt_mask.copy()
        self._cached_opt_ids = opt_ids
        self._cached_opt_centers = centers if aabb_ok else None
        self._cached_opt_halfs = halfs if aabb_ok else None
        self._cached_opt_aabb_ok = aabb_ok
        return opt_ids, self._cached_opt_centers, self._cached_opt_halfs

    def _optical_union_aabb(
        self, opt_ids: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray] | None:
        """Return world-space union AABB enclosing all eligible optical robot geoms."""

        if opt_ids is getattr(self, "_cached_opt_ids", None):
            if not getattr(self, "_cached_opt_aabb_ok", False):
                return None
            centers = self._cached_opt_centers
            halfs = self._cached_opt_halfs
            assert centers is not None and halfs is not None
        else:
            aabb = self._model.geom_aabb[opt_ids]
            centers = aabb[:, :3]
            halfs = aabb[:, 3:]
            if not np.all(np.isfinite(aabb)) or np.any(halfs < 0.0):
                return None
        xpos = self._data.geom_xpos[opt_ids]
        xmat = self._data.geom_xmat[opt_ids].reshape(-1, 3, 3)
        world_centers = xpos + np.matmul(xmat, centers[:, :, None])[:, :, 0]
        world_halfs = (
            np.matmul(np.abs(xmat), halfs[:, :, None])[:, :, 0] + _SELF_OCCLUSION_AABB_MARGIN_M
        )
        union_min = (world_centers - world_halfs).min(axis=0)
        union_max = (world_centers + world_halfs).max(axis=0)
        if not (np.all(np.isfinite(union_min)) and np.all(np.isfinite(union_max))):
            return None
        return union_min, union_max

    @staticmethod
    def _ray_aabb_candidates(
        origin: np.ndarray,
        dirs: np.ndarray,
        ranges: np.ndarray,
        box_min: np.ndarray,
        box_max: np.ndarray,
        cutoff: float,
    ) -> np.ndarray:
        """Vectorized ray-AABB slab test with safe parallel-ray and boundary tolerances."""

        with np.errstate(divide="ignore", invalid="ignore"):
            inv_d = 1.0 / dirs
            t0 = (box_min - origin) * inv_d
            t1 = (box_max - origin) * inv_d
        tmin = np.minimum(t0, t1)
        tmax = np.maximum(t0, t1)
        zero_d = dirs == 0.0
        if np.any(zero_d):
            inside = (origin >= box_min) & (origin <= box_max)
            tmin = np.where(zero_d, np.where(inside, -np.inf, np.inf), tmin)
            tmax = np.where(zero_d, np.where(inside, np.inf, -np.inf), tmax)
        t_enter = np.max(tmin, axis=1)
        t_exit = np.min(tmax, axis=1)
        t_limit = np.minimum(ranges + 1e-5, cutoff)
        return (t_exit >= -1e-6) & (t_enter <= t_exit + 1e-9) & (t_enter <= t_limit)

    def _filter_self_occluded(self, points: np.ndarray) -> np.ndarray:
        """Discard environment returns whose ray first meets the robot."""

        if not len(points) or not getattr(self, "_self_geom_count", 0):
            return points
        import mujoco

        origin = self._sensor_origin().astype(np.float64)
        vectors = np.asarray(points, dtype=np.float64) - origin
        ranges = np.sqrt((vectors * vectors).sum(axis=1))
        valid = np.isfinite(ranges) & (ranges > 1e-9)
        if not np.any(valid):
            return points[:0]
        if not np.all(valid):
            points = points[valid]
            ranges = ranges[valid]
            vectors = vectors[valid]
        vectors = np.ascontiguousarray(vectors / ranges[:, None])

        # Only geoms mapped into ROBOT_VISUAL_GEOM_GROUP (after MuJoCo's [0, 5] clamp)
        # and marked in _optical_robot_geoms can shadow a return.
        opt_ids, _, _ = self._resolve_optical_aabb_cache()
        if len(opt_ids) == 0:
            return points

        range_max = float(self._config.range_max)
        cutoff = range_max
        cand_idx: np.ndarray | None = None
        bounds = self._optical_union_aabb(opt_ids)
        if bounds is not None:
            union_min, union_max = bounds
            dx = max(abs(float(union_min[0] - origin[0])), abs(float(union_max[0] - origin[0])))
            dy = max(abs(float(union_min[1] - origin[1])), abs(float(union_max[1] - origin[1])))
            dz = max(abs(float(union_min[2] - origin[2])), abs(float(union_max[2] - origin[2])))
            max_corner_dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            if math.isfinite(max_corner_dist):
                cutoff = min(range_max, max_corner_dist + _SELF_OCCLUSION_CUTOFF_MARGIN_M)
            if not (
                float(union_min[0]) <= float(origin[0]) <= float(union_max[0])
                and float(union_min[1]) <= float(origin[1]) <= float(union_max[1])
                and float(union_min[2]) <= float(origin[2]) <= float(union_max[2])
            ):
                cand_idx = np.flatnonzero(
                    self._ray_aabb_candidates(
                        origin, vectors, ranges, union_min, union_max, cutoff
                    )
                )
                if len(cand_idx) == 0:
                    return points

        if cand_idx is None:
            cand_dirs = vectors
            cand_ranges = ranges
            n_cand = len(points)
        else:
            cand_dirs = np.ascontiguousarray(vectors[cand_idx])
            cand_ranges = ranges[cand_idx]
            n_cand = len(cand_idx)

        geom_ids = np.full(n_cand, -1, dtype=np.int32)
        distances = np.full(n_cand, -1.0, dtype=np.float64)
        optical_groups = getattr(self, "_cached_optical_groups", None)
        if optical_groups is None:
            optical_groups = np.zeros(6, dtype=np.uint8)
            optical_groups[ROBOT_VISUAL_GEOM_GROUP] = 1
            self._cached_optical_groups = optical_groups
        static_key = (id(self._model), id(opt_ids))
        if getattr(self, "_optical_static_key", None) != static_key:
            body_ids = getattr(self._model, "geom_bodyid", None)
            weld_ids = getattr(self._model, "body_weldid", None)
            # MuJoCo classifies any body welded to worldbody (no ancestor joint) as static in mj_multiRay.
            self._optical_static_flag = (
                True
                if (body_ids is None or weld_ids is None)
                else bool(np.any(weld_ids[body_ids[opt_ids]] == 0))
            )
            self._optical_static_key = static_key
        flg_static = self._optical_static_flag

        pool = self._get_ray_pool() if n_cand >= _SELF_OCCLUSION_THREAD_THRESHOLD else None
        if pool is not None:
            n_workers = getattr(pool, "_max_workers", _SELF_OCCLUSION_MAX_WORKERS)
            n_chunks = min(
                n_workers * 4,
                max(2, (n_cand + _SELF_OCCLUSION_THREAD_THRESHOLD - 1) // _SELF_OCCLUSION_THREAD_THRESHOLD),
            )
            model = self._model
            data = self._data

            def _cast_slice(start: int, end: int) -> None:
                mujoco.mj_multiRay(
                    model, data, origin, cand_dirs[start:end].ravel(), optical_groups,
                    flg_static, -1, geom_ids[start:end], distances[start:end], None, end - start, cutoff,
                )

            futures = [
                pool.submit(_cast_slice, (i * n_cand) // n_chunks, ((i + 1) * n_cand) // n_chunks)
                for i in range(n_chunks)
                if ((i + 1) * n_cand) // n_chunks > (i * n_cand) // n_chunks
            ]
            # Wait for every worker before returning or raising so no thread touches MjData after exit.
            wait_futures(futures)
            for fut in futures:
                fut.result()
        else:
            mujoco.mj_multiRay(
                self._model, self._data, origin, cand_dirs.ravel(), optical_groups,
                flg_static, -1, geom_ids, distances, None, n_cand, cutoff,
            )

        # Hits nearer than range_min still occlude; they must not expose the
        # environment behind a leg or a nearby mounting bracket.
        hits = geom_ids >= 0
        if not np.any(hits):
            return points
        robot_hits = np.zeros(n_cand, dtype=bool)
        robot_hits[hits] = self._optical_robot_geoms[geom_ids[hits]]
        cand_shadowed = robot_hits & (distances >= 0.0) & (distances <= cand_ranges + 1e-6)
        self._self_shadowed_points += int(np.count_nonzero(cand_shadowed))
        if cand_idx is None:
            return points[~cand_shadowed]
        shadowed = np.zeros(len(points), dtype=bool)
        shadowed[cand_idx] = cand_shadowed
        return points[~shadowed]

    def _scan_plugin(self) -> np.ndarray:
        if self._plugin_reader is None:
            return np.zeros((0, 3), dtype=np.float32)
        pts = self._plugin_reader(self._model, self._data, self._config.sensor_name)
        if pts is None or len(pts) == 0:
            return np.zeros((0, 3), dtype=np.float32)
        pts = np.asarray(pts, dtype=np.float32)
        valid = np.isfinite(pts).all(axis=1)
        return self._filter_self_occluded(pts[valid])

    def update_data(self, data) -> None:
        """Update MjData reference after simulation reset."""

        self._data = data

    @property
    def config(self) -> LidarConfig:
        return self._config

    @property
    def backend(self) -> str:
        return self._backend

    def backend_report(self) -> dict[str, Any]:
        """Return a JSON-ready LiDAR backend contract report."""

        return {
            "backend": self._backend,
            "product_backend": self._backend in _PRODUCT_BACKENDS,
            "product_lidar_backend_verified": self._backend in _PRODUCT_BACKENDS,
            "requested_backend": str(self._config.backend),
            "mujoco_lidar_backend": self._mujoco_lidar_impl,
            "require_product_backend": bool(self._config.require_product_backend),
            "site_name": str(self._config.site_name),
            "sensor_name": str(self._config.sensor_name),
            "body_name": str(self._config.body_name),
            "exclude_body_name": str(getattr(self._config, "exclude_body_name", None) or self._config.body_name),
            "pattern_path": str(self._config.mid360_npy_path or ""),
            "samples_per_frame": int(self._config.samples_per_frame),
            "range_min_m": float(self._config.range_min),
            "range_max_m": float(self._config.range_max),
            "noise_std_m": float(self._config.noise_std if self._config.add_noise else 0.0),
            "range_noise_model": (
                "radial_piecewise_gaussian"
                if self._config.add_noise
                and getattr(self._config, "range_noise_near_std_m", None) is not None
                and getattr(self._config, "range_noise_far_std_m", None) is not None
                else "radial_gaussian"
                if self._config.add_noise
                else "disabled"
            ),
            "range_noise_near_std_m": float(
                getattr(self._config, "range_noise_near_std_m", self._config.noise_std)
                if self._config.add_noise
                else 0.0
            ),
            "range_noise_far_std_m": float(
                getattr(self._config, "range_noise_far_std_m", self._config.noise_std)
                if self._config.add_noise
                else 0.0
            ),
            "angle_noise_std_rad": float(
                getattr(self._config, "angle_noise_std_rad", 0.0) if self._config.add_noise else 0.0
            ),
            "angle_noise_model": (
                "post_return_gaussian_approximation"
                if self._config.add_noise and self._backend == "ray_caster_lidar"
                else "pre_raycast_gaussian"
                if self._config.add_noise
                else "disabled"
            ),
            "pixel_dropout_prob": float(getattr(self._config, "pixel_dropout_prob", 0.0)),
            "distance_dropout_prob_at_max": float(getattr(self._config, "distance_dropout_prob_at_max", 0.0)),
            "intensity_model": "distance_proxy_not_material_calibrated",
            "multi_return_model": "single_return",
            "self_occlusion_mode": "optical_first_hit_filter" if self._self_geom_count else "backend_default",
            "self_occlusion_filter_backend": "mujoco_mj_multiRay_cpu",
            "self_occlusion_geometry": "visual_mesh_with_collision_only_body_fallback",
            "self_optical_geoms": int(np.count_nonzero(self._optical_robot_geoms)),
            "self_shadowed_returns": int(self._self_shadowed_points),
            "sensor_housing_excluded_geoms": list(self._sensor_housing_geoms),
            "self_geom_group": ROBOT_VISUAL_GEOM_GROUP,
            "self_collision_geom_group": ROBOT_COLLISION_GEOM_GROUP,
            "self_geoms": int(self._self_geom_count),
            "fields": ["x", "y", "z", "intensity"],
            "error": self._backend_error,
        }


def read_plugin_lidar(model: Any, data: Any, sensor_name: str = "lidar_mid360") -> np.ndarray | None:
    """Return valid world-frame XYZ points from a ray_caster_lidar plugin, or None."""

    import mujoco

    try:
        sensor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, sensor_name)
        if sensor_id < 0:
            return None
        plugin_id = model.sensor_plugin[sensor_id]
        if plugin_id < 0:
            return None
        state_idx = model.plugin_stateadr[plugin_id]
        count = int(data.plugin_state[state_idx]) * int(data.plugin_state[state_idx + 1])
        if count <= 0:
            return None
        address = model.sensor_adr[sensor_id]
        points = data.sensordata[address : address + count * 3].reshape(-1, 3).astype(np.float32)
        valid = np.any(points != 0, axis=1) & np.isfinite(points).all(axis=1)
        return points[valid]
    except Exception as exc:
        raise RuntimeError(f"invalid MuJoCo LiDAR state for {sensor_name!r}") from exc
