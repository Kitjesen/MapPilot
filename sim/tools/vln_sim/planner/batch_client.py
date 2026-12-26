"""Resident batch client for OctoPlanner3D (`octoplanner3d_headless --batch`)."""

from __future__ import annotations

import json
import math
import os
import shutil
import subprocess
from collections.abc import Sequence
from pathlib import Path
from typing import Any

import numpy as np
from sim.tools.vln_sim.contracts import PlannerOptions, PlanQuery, PlanTrajectory

_REPO_ROOT = Path(__file__).resolve().parents[4]
_BINARY_NAMES = ("octoplanner3d_headless.exe", "octoplanner3d_headless")


def _wrap_yaw(angle: float) -> float:
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped


def locate_planner_binary(binary_path: str | Path | None = None) -> Path:
    """Locate the compiled `octoplanner3d_headless` release binary."""
    if binary_path is not None:
        candidate = Path(binary_path)
        if candidate.is_file():
            return candidate.resolve()
        raise FileNotFoundError(f"octoplanner3d_headless binary not found: {candidate}")

    env_bin = os.environ.get("OCTOPLANNER3D_BIN", "").strip()
    if env_bin:
        candidate = Path(env_bin)
        if candidate.is_file():
            return candidate.resolve()
        raise FileNotFoundError(f"OCTOPLANNER3D_BIN does not exist: {candidate}")

    search_roots = (_REPO_ROOT, Path.cwd())
    rel_dirs = (
        Path("build/cargo-target/release"),
        Path("target/release"),
    )
    for root in search_roots:
        for rel in rel_dirs:
            for name in _BINARY_NAMES:
                candidate = root / rel / name
                if candidate.is_file():
                    return candidate.resolve()

    found = shutil.which("octoplanner3d_headless")
    if found:
        return Path(found).resolve()

    raise FileNotFoundError(
        "octoplanner3d_headless binary not found; build with "
        "`cargo build --release -p lingtu_mls_core --bin octoplanner3d_headless` "
        "or set OCTOPLANNER3D_BIN"
    )


def compute_tangent_yaws(
    waypoints_xyz: Sequence[Sequence[float]],
    *,
    default_yaw: float = 0.0,
) -> tuple[float, ...]:
    """Compute smooth per-waypoint yaws in (-pi, pi] aligned with forward path tangent."""
    n = len(waypoints_xyz)
    if n == 0:
        return ()
    fallback = _wrap_yaw(float(default_yaw))
    if n == 1:
        return (fallback,)

    pts = np.asarray(waypoints_xyz, dtype=np.float64)
    if pts.ndim != 2 or pts.shape[1] < 2:
        raise ValueError(f"waypoints_xyz must have shape (N, 3), got {pts.shape}")

    dx = np.diff(pts[:, 0])
    dy = np.diff(pts[:, 1])
    ds = np.hypot(dx, dy)
    valid = ds >= 1e-6
    if not np.any(valid):
        return tuple(fallback for _ in range(n))

    tx = np.zeros(n - 1, dtype=np.float64)
    ty = np.zeros(n - 1, dtype=np.float64)
    tx[valid] = dx[valid] / ds[valid]
    ty[valid] = dy[valid] / ds[valid]

    first_valid = int(np.flatnonzero(valid)[0])
    tx[:first_valid] = tx[first_valid]
    ty[:first_valid] = ty[first_valid]
    for i in range(first_valid + 1, n - 1):
        if not valid[i]:
            tx[i] = tx[i - 1]
            ty[i] = ty[i - 1]

    vx = np.empty(n, dtype=np.float64)
    vy = np.empty(n, dtype=np.float64)
    vx[0], vy[0] = tx[0], ty[0]
    vx[-1], vy[-1] = tx[-1], ty[-1]
    if n > 2:
        sx = tx[:-1] + tx[1:]
        sy = ty[:-1] + ty[1:]
        sn = np.hypot(sx, sy)
        use_avg = sn >= 1e-6
        vx[1:-1] = np.where(use_avg, sx, tx[1:])
        vy[1:-1] = np.where(use_avg, sy, ty[1:])

    unwrapped = np.unwrap(np.arctan2(vy, vx))
    if n >= 3:
        smooth = unwrapped.copy()
        smooth[1:-1] = 0.25 * unwrapped[:-2] + 0.5 * unwrapped[1:-1] + 0.25 * unwrapped[2:]
        unwrapped = smooth

    return tuple(_wrap_yaw(float(a)) for a in unwrapped)


def resample_path_10hz(
    waypoints_xyz: Sequence[Sequence[float]],
    yaws_rad: Sequence[float],
    *,
    speed_mps: float = 0.8,
    dt_s: float = 0.1,
) -> tuple[tuple[tuple[float, float, float, float], ...], tuple[float, ...]]:
    """Resample a 3D path uniformly in time, returning (poses_xyzyaw, wz_radps)."""
    if len(waypoints_xyz) != len(yaws_rad):
        raise ValueError("waypoints_xyz and yaws_rad must have equal length")
    if not math.isfinite(speed_mps) or speed_mps <= 0.0:
        raise ValueError(f"speed_mps must be finite and positive, got {speed_mps}")
    if not math.isfinite(dt_s) or dt_s <= 0.0:
        raise ValueError(f"dt_s must be finite and positive, got {dt_s}")

    n = len(waypoints_xyz)
    if n == 0:
        return ((), ())
    if n == 1:
        p = waypoints_xyz[0]
        pose = (float(p[0]), float(p[1]), float(p[2]), _wrap_yaw(float(yaws_rad[0])))
        return ((pose,), (0.0,))

    pts = np.asarray(waypoints_xyz, dtype=np.float64)
    yaws_unwrapped = np.unwrap(np.asarray(yaws_rad, dtype=np.float64))
    seg_len = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg_len)))
    total_len = float(s[-1])
    if total_len <= 1e-9:
        p = pts[0]
        pose = (float(p[0]), float(p[1]), float(p[2]), _wrap_yaw(float(yaws_unwrapped[0])))
        return ((pose,), (0.0,))

    keep = np.concatenate(([True], seg_len > 1e-9))
    s_u = s[keep]
    pts_u = pts[keep]
    yaws_u = yaws_unwrapped[keep]

    step_m = speed_mps * dt_s
    n_steps = max(1, int(math.ceil(total_len / step_m)))
    s_eval = np.linspace(0.0, total_len, n_steps + 1, dtype=np.float64)

    xs = np.interp(s_eval, s_u, pts_u[:, 0])
    ys = np.interp(s_eval, s_u, pts_u[:, 1])
    zs = np.interp(s_eval, s_u, pts_u[:, 2])
    yaws_eval = np.interp(s_eval, s_u, yaws_u)
    wz = np.gradient(yaws_eval, dt_s)

    poses = tuple(
        (float(x), float(y), float(z), _wrap_yaw(float(th)))
        for x, y, z, th in zip(xs, ys, zs, yaws_eval)
    )
    return poses, tuple(float(w) for w in wz)


def pick_block_center(
    traj: PlanTrajectory,
    *,
    frac_range: tuple[float, float] = (0.35, 0.65),
    rng: np.random.Generator | None = None,
) -> tuple[float, float, float, float]:
    """Pick a mid-route (x, y, z, tangent_yaw) point for adversarial obstacle placement."""
    if not traj.ok or len(traj.waypoints_xyz) < 2:
        raise ValueError("pick_block_center requires a valid trajectory with >= 2 waypoints")
    lo, hi = float(frac_range[0]), float(frac_range[1])
    if not (0.0 < lo <= hi < 1.0):
        raise ValueError(f"frac_range must satisfy 0 < lo <= hi < 1, got {frac_range}")

    pts = np.asarray(traj.waypoints_xyz, dtype=np.float64)
    seg_len = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    s = np.concatenate(([0.0], np.cumsum(seg_len)))
    total_len = float(s[-1])
    if total_len <= 1e-6:
        raise ValueError("trajectory arc length is zero")

    frac = float(rng.uniform(lo, hi)) if rng is not None else 0.5 * (lo + hi)
    target_s = frac * total_len
    idx = int(np.searchsorted(s, target_s, side="right")) - 1
    idx = max(0, min(idx, len(pts) - 2))
    if seg_len[idx] <= 1e-9:
        nonzero = np.flatnonzero(seg_len > 1e-9)
        idx = int(nonzero[np.argmin(np.abs(nonzero - idx))])

    t = (target_s - float(s[idx])) / float(seg_len[idx])
    t = max(0.0, min(1.0, t))
    p = pts[idx] + t * (pts[idx + 1] - pts[idx])

    dx = float(pts[idx + 1, 0] - pts[idx, 0])
    dy = float(pts[idx + 1, 1] - pts[idx, 1])
    if math.hypot(dx, dy) >= 1e-6:
        yaw = _wrap_yaw(math.atan2(dy, dx))
    elif len(traj.yaws_rad) == len(traj.waypoints_xyz):
        yaw = _wrap_yaw(float(traj.yaws_rad[idx]))
    else:
        yaw = compute_tangent_yaws(traj.waypoints_xyz)[idx]

    return (float(p[0]), float(p[1]), float(p[2]), yaw)


def _parse_response(query: PlanQuery, raw: dict[str, Any]) -> PlanTrajectory:
    ok = bool(raw.get("ok", False))
    reached_goal = bool(raw.get("reached_goal", False))
    raw_path = raw.get("path") or ()
    waypoints = tuple((float(p[0]), float(p[1]), float(p[2])) for p in raw_path)
    default_yaw = (
        query.start_yaw
        if query.start_yaw is not None
        else (query.goal_yaw if query.goal_yaw is not None else 0.0)
    )
    yaws = compute_tangent_yaws(waypoints, default_yaw=default_yaw) if waypoints else ()

    diag = raw.get("diagnostics") or {}
    elapsed_ms = float(diag.get("elapsed_ms", 0.0))
    raw_err = diag.get("goal_error_m")
    if raw_err is None or not math.isfinite(float(raw_err)) or float(raw_err) < 0.0:
        goal_err = float("inf")
    else:
        goal_err = float(raw_err)

    error = "" if ok else str(raw.get("error", "plan_failed"))
    return PlanTrajectory(
        query_id=str(raw.get("id", query.query_id)),
        ok=ok,
        reached_goal=reached_goal,
        waypoints_xyz=waypoints,
        yaws_rad=yaws,
        elapsed_ms=elapsed_ms,
        goal_error_m=goal_err,
        verified=bool(ok and reached_goal and len(waypoints) >= 1),
        error=error,
    )


class BatchOctoPlanner:
    """Persistent `octoplanner3d_headless --batch` process reusing one MLS surface graph."""

    def __init__(self, binary_path: str | Path | None = None) -> None:
        self.binary_path = locate_planner_binary(binary_path)
        self._proc: subprocess.Popen[str] | None = None

    def _ensure_started(self) -> subprocess.Popen[str]:
        if self._proc is not None and self._proc.poll() is None:
            return self._proc
        self._proc = subprocess.Popen(
            [str(self.binary_path), "--batch"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
        return self._proc

    def __enter__(self) -> BatchOctoPlanner:
        self._ensure_started()
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def close(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is None:
            return
        try:
            if proc.stdin is not None and not proc.stdin.closed:
                proc.stdin.close()
        except OSError:
            pass
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        finally:
            for stream in (proc.stdout, proc.stderr):
                if stream is not None and not stream.closed:
                    try:
                        stream.close()
                    except OSError:
                        pass

    def plan_batch(
        self,
        map_pcd: str | Path,
        queries: Sequence[PlanQuery],
        options: PlannerOptions | None = None,
        *,
        no_go_path: str | Path | None = None,
    ) -> list[PlanTrajectory]:
        """Run a batch of 3D planning queries against one PCD map."""
        if not queries:
            return []
        pcd = Path(map_pcd)
        if not pcd.is_file():
            raise FileNotFoundError(f"PCD map not found: {pcd}")

        opts = options if options is not None else PlannerOptions()
        opts_dict = opts.to_dict()
        map_str = pcd.resolve().as_posix()
        no_go_str = Path(no_go_path).resolve().as_posix() if no_go_path is not None else None

        proc = self._ensure_started()
        assert proc.stdin is not None and proc.stdout is not None

        results: list[PlanTrajectory] = []
        for query in queries:
            payload = query.to_dict()
            payload["map_path"] = map_str
            payload["options"] = opts_dict
            if no_go_str is not None:
                payload["no_go_path"] = no_go_str
            proc.stdin.write(json.dumps(payload, separators=(",", ":")) + "\n")
            proc.stdin.flush()
            resp_line = proc.stdout.readline()
            if not resp_line:
                stderr = proc.stderr.read() if proc.stderr is not None else ""
                code = proc.poll()
                raise RuntimeError(
                    f"octoplanner3d_headless --batch terminated unexpectedly (code={code}): {stderr}"
                )
            results.append(_parse_response(query, json.loads(resp_line)))
        return results


def plan_batch(
    map_pcd: str | Path,
    queries: Sequence[PlanQuery],
    options: PlannerOptions | None = None,
    *,
    binary_path: str | Path | None = None,
    no_go_path: str | Path | None = None,
) -> list[PlanTrajectory]:
    """Convenience one-shot batch planner wrapper."""
    with BatchOctoPlanner(binary_path=binary_path) as planner:
        return planner.plan_batch(map_pcd, queries, options, no_go_path=no_go_path)
