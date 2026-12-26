"""LightNav-0.5-compatible SE(2) Residual Vector Quantization (RVQ) action tokenizer.

Implements ``prior_se2_diff`` (plus ``se2_diff`` and ``ego_abs``) encoding/decoding,
Jacobian-weighted residual K-Means++ fitting in pure NumPy, and portable bundle
persistence (``manifest.json``, ``codebook_l*.npy``, ``jacobian_weights.npy``).
"""

from __future__ import annotations

import math
import re
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

import numpy as np
from sim.tools.vln_sim.contracts import (
    DEFAULT_HORIZON,
    DEFAULT_VIDEO_FPS,
    EmbodimentSpec,
    RVQManifest,
    read_json,
    write_json,
)

STOP_EPS_M = 5e-3
_ACT_TOKEN_RE = re.compile(r"<act_l(\d+)_(\d+)>")


def wrap_to_pi(angle: float | np.ndarray) -> float | np.ndarray:
    """Wrap angle(s) in radians to ``[-pi, pi]``."""
    if np.ndim(angle) == 0:
        val = float(angle)
        return math.atan2(math.sin(val), math.cos(val))
    arr = np.asarray(angle, dtype=np.float64)
    return np.arctan2(np.sin(arr), np.cos(arr))


def diff_from_abs(chunks: np.ndarray) -> np.ndarray:
    """Convert cumulative robot-local SE(2) waypoints ``(..., H, 3)`` to step differentials.

    Each input step ``t`` is ``(x_t, y_t, theta_t)`` relative to origin ``(0, 0, 0)``.
    Each output step ``t`` is ``T_{t-1}^{-1} T_t = (dx_t, dy_t, dtheta_t)`` in float64.
    """
    arr = np.asarray(chunks, dtype=np.float64)
    if arr.ndim < 2 or arr.shape[-1] != 3 or arr.shape[-2] < 1:
        raise ValueError(f"expected shape (..., H, 3) with H>=1, got {arr.shape}")

    lead = arr.shape[:-2]
    prev = np.zeros((*lead, 1, 3), dtype=np.float64)
    shifted = np.concatenate([prev, arr[..., :-1, :]], axis=-2)

    dx_w = arr[..., 0] - shifted[..., 0]
    dy_w = arr[..., 1] - shifted[..., 1]
    prev_th = shifted[..., 2]
    c = np.cos(prev_th)
    s = np.sin(prev_th)

    dx_rel = c * dx_w + s * dy_w
    dy_rel = -s * dx_w + c * dy_w
    dtheta = wrap_to_pi(arr[..., 2] - prev_th)
    return np.stack([dx_rel, dy_rel, dtheta], axis=-1)


def compose_to_abs(deltas: np.ndarray) -> np.ndarray:
    """Integrate SE(2) step differentials ``(..., H, 3)`` into cumulative local waypoints."""
    arr = np.asarray(deltas, dtype=np.float64)
    if arr.ndim < 2 or arr.shape[-1] != 3 or arr.shape[-2] < 1:
        raise ValueError(f"expected shape (..., H, 3) with H>=1, got {arr.shape}")

    lead = arr.shape[:-2]
    horizon = arr.shape[-2]
    out = np.empty_like(arr, dtype=np.float64)
    x = np.zeros(lead, dtype=np.float64)
    y = np.zeros(lead, dtype=np.float64)
    th = np.zeros(lead, dtype=np.float64)

    for t in range(horizon):
        c = np.cos(th)
        s = np.sin(th)
        dx = arr[..., t, 0]
        dy = arr[..., t, 1]
        x = x + c * dx - s * dy
        y = y + s * dx + c * dy
        th = wrap_to_pi(th + arr[..., t, 2])
        out[..., t, 0] = x
        out[..., t, 1] = y
        out[..., t, 2] = th
    return out


def compute_jacobian_weights(
    horizon: int = DEFAULT_HORIZON,
    dt_s: float = 1.0 / DEFAULT_VIDEO_FPS,
    *,
    v_ref_mps: float = 1.0,
    yaw_scale_m: float = 1.0,
) -> np.ndarray:
    """Compute SE(2) endpoint-sensitivity weights of shape ``(horizon * 3,)``.

    Early translation errors shift all ``H - t`` downstream poses; early yaw errors
    additionally rotate the remaining trajectory lever arm ``(k - t) * v_ref * dt_s``.
    Weights are normalized to unit mean so weighted L2 matches cumulative pose sensitivity.
    """
    if horizon < 1 or dt_s <= 0.0:
        raise ValueError(f"horizon must be >= 1 and dt_s > 0, got ({horizon}, {dt_s})")

    step_arc = float(v_ref_mps) * float(dt_s)
    yaw_scale2 = float(yaw_scale_m) ** 2
    weights = np.empty((horizon, 3), dtype=np.float64)

    for t in range(horizon):
        rem = float(horizon - t)
        w_xy = math.sqrt(rem)
        # Sum of (k - t)^2 for k = t+1 .. H-1.
        m = horizon - 1 - t
        lever_sum2 = (step_arc * step_arc) * (m * (m + 1) * (2 * m + 1) / 6.0)
        w_yaw = math.sqrt(yaw_scale2 * rem + lever_sum2)
        weights[t, 0] = w_xy
        weights[t, 1] = w_xy
        weights[t, 2] = w_yaw

    flat = weights.reshape(-1)
    return flat / float(np.mean(flat))


def format_rvq_tokens(codes: Sequence[int]) -> str:
    """Format integer RVQ codes as ``<act_l0_c0><act_l1_c1>...``."""
    return "".join(f"<act_l{lvl}_{int(code)}>" for lvl, code in enumerate(codes))


def parse_rvq_tokens(
    text: str,
    *,
    num_levels: int | None = None,
    levels: Sequence[int] | None = None,
) -> list[int] | None:
    """Parse ``<act_l0_*><act_l1_*>...`` tokens in strict level order."""
    matches = _ACT_TOKEN_RE.findall(text or "")
    expected = len(levels) if levels is not None else num_levels
    if not matches:
        return None
    if expected is not None and len(matches) < expected:
        return None

    # Match the first contiguous run starting at level 0.
    by_level: dict[int, int] = {}
    for lvl_s, code_s in matches:
        lvl, code = int(lvl_s), int(code_s)
        if lvl not in by_level:
            by_level[lvl] = code

    depth = expected if expected is not None else (max(by_level) + 1)
    codes: list[int] = []
    for lvl in range(depth):
        if lvl not in by_level:
            return None
        code = by_level[lvl]
        if levels is not None and not (0 <= code < int(levels[lvl])):
            return None
        codes.append(code)
    return codes


def _resolve_prior_scales(
    manifest: RVQManifest,
    prior: EmbodimentSpec | Mapping[str, Any] | Sequence[float] | None,
) -> np.ndarray:
    v_max = float(manifest.v_max_mps)
    w_max = float(manifest.w_max_radps)
    dt_s = float(manifest.dt_s)

    if isinstance(prior, EmbodimentSpec):
        v_max = float(prior.max_lin_vel_mps)
        w_max = float(prior.max_ang_vel_radps)
    elif isinstance(prior, Mapping):
        if "v_max_mps" in prior:
            v_max = float(prior["v_max_mps"])
        elif "max_lin_vel_mps" in prior:
            v_max = float(prior["max_lin_vel_mps"])
        if "w_max_radps" in prior:
            w_max = float(prior["w_max_radps"])
        elif "max_ang_vel_radps" in prior:
            w_max = float(prior["max_ang_vel_radps"])
        if "dt_s" in prior:
            dt_s = float(prior["dt_s"])
    elif isinstance(prior, (tuple, list)) and len(prior) >= 2:
        v_max = float(prior[0])
        w_max = float(prior[1])
        if len(prior) >= 3:
            dt_s = float(prior[2])

    if v_max <= 0.0 or w_max <= 0.0 or dt_s <= 0.0:
        raise ValueError(f"prior scales must be positive, got ({v_max}, {w_max}, {dt_s})")
    return np.array([v_max * dt_s, v_max * dt_s, w_max * dt_s], dtype=np.float64)


def _kmeans_pp_fit(
    data: np.ndarray,
    k: int,
    rng: np.random.Generator,
    max_iter: int,
) -> np.ndarray:
    """Pure NumPy K-Means++ with empty-cluster recovery and small-dataset safety."""
    n_samples, dim = data.shape
    if k <= 0:
        return np.zeros((0, dim), dtype=np.float64)
    if n_samples == 0:
        return np.zeros((k, dim), dtype=np.float64)

    k_fit = min(k, n_samples)
    centroids = np.empty((k_fit, dim), dtype=np.float64)

    # K-Means++ seeding.
    first_idx = int(rng.integers(0, n_samples))
    centroids[0] = data[first_idx]
    chosen = np.zeros(n_samples, dtype=bool)
    chosen[first_idx] = True

    diff0 = data - centroids[0]
    min_d2 = np.einsum("ij,ij->i", diff0, diff0)
    min_d2[first_idx] = 0.0

    for c_idx in range(1, k_fit):
        total = float(np.sum(min_d2))
        if total > 1e-18:
            probs = min_d2 / total
            next_idx = int(rng.choice(n_samples, p=probs))
        else:
            remaining = np.flatnonzero(~chosen)
            next_idx = int(remaining[0]) if remaining.size else int(rng.integers(0, n_samples))
        centroids[c_idx] = data[next_idx]
        chosen[next_idx] = True
        diff = data - centroids[c_idx]
        d2 = np.einsum("ij,ij->i", diff, diff)
        np.minimum(min_d2, d2, out=min_d2)
        min_d2[next_idx] = 0.0

    # Lloyd refinement with squared-distance BLAS kernel.
    x_norm2 = np.einsum("ij,ij->i", data, data)[:, None]
    prev_labels: np.ndarray | None = None
    for _ in range(max(1, int(max_iter))):
        c_norm2 = np.einsum("ij,ij->i", centroids, centroids)[None, :]
        dist2 = np.maximum(0.0, x_norm2 + c_norm2 - 2.0 * (data @ centroids.T))
        labels = np.argmin(dist2, axis=1)
        if prev_labels is not None and np.array_equal(labels, prev_labels):
            break
        prev_labels = labels

        counts = np.bincount(labels, minlength=k_fit)
        assigned_err = dist2[np.arange(n_samples), labels].copy()
        for c_idx in range(k_fit):
            if counts[c_idx] > 0:
                centroids[c_idx] = data[labels == c_idx].mean(axis=0)
            else:
                # Re-seed empty cluster to the highest-error sample to eliminate dead codes.
                worst = int(np.argmax(assigned_err))
                centroids[c_idx] = data[worst]
                assigned_err[worst] = -1.0

    if k_fit < k:
        pad_idx = np.arange(k - k_fit) % k_fit
        centroids = np.vstack([centroids, centroids[pad_idx]])
    return centroids


class RVQTokenizer:
    """Multi-level Jacobian-weighted RVQ tokenizer for SE(2) trajectory chunks."""

    def __init__(
        self,
        manifest: RVQManifest,
        codebooks: Sequence[np.ndarray],
        jacobian_weights: np.ndarray,
    ) -> None:
        feat_dim = manifest.horizon * 3
        if len(codebooks) != len(manifest.levels):
            raise ValueError("codebooks count must match manifest.levels")
        self.manifest = manifest
        self.codebooks: tuple[np.ndarray, ...] = tuple(
            np.asarray(cb, dtype=np.float64) for cb in codebooks
        )
        for lvl, (cb, k_lvl) in enumerate(zip(self.codebooks, manifest.levels)):
            if cb.shape != (k_lvl, feat_dim):
                raise ValueError(
                    f"codebook level {lvl} shape {cb.shape} != expected {(k_lvl, feat_dim)}"
                )
        w = np.asarray(jacobian_weights, dtype=np.float64).reshape(-1)
        if w.shape != (feat_dim,) or np.any(w <= 0.0):
            raise ValueError(f"jacobian_weights must have shape ({feat_dim},) and be positive")
        self.jacobian_weights = w

    def _to_features(
        self,
        waypoints_abs: np.ndarray,
        prior: EmbodimentSpec | Mapping[str, Any] | Sequence[float] | None,
    ) -> np.ndarray:
        arr = np.asarray(waypoints_abs, dtype=np.float64)
        if arr.shape != (self.manifest.horizon, 3):
            raise ValueError(
                f"expected waypoints shape {(self.manifest.horizon, 3)}, got {arr.shape}"
            )
        rep = self.manifest.representation
        if rep == "ego_abs":
            feat = arr
        elif rep == "se2_diff":
            feat = diff_from_abs(arr)
        else:  # prior_se2_diff
            scales = _resolve_prior_scales(self.manifest, prior)
            feat = diff_from_abs(arr) / scales[None, :]
        return feat.reshape(-1)

    def _from_features(
        self,
        feat: np.ndarray,
        prior: EmbodimentSpec | Mapping[str, Any] | Sequence[float] | None,
    ) -> np.ndarray:
        shaped = feat.reshape(self.manifest.horizon, 3)
        rep = self.manifest.representation
        if rep == "ego_abs":
            return shaped.copy()
        if rep == "se2_diff":
            return compose_to_abs(shaped)
        scales = _resolve_prior_scales(self.manifest, prior)
        return compose_to_abs(shaped * scales[None, :])

    def encode(
        self,
        waypoints_abs: np.ndarray,
        *,
        is_stop: bool = False,
        prior: EmbodimentSpec | Mapping[str, Any] | Sequence[float] | None = None,
    ) -> list[int]:
        """Quantize a ``(H, 3)`` cumulative SE(2) chunk to integer RVQ codes."""
        arr = np.asarray(waypoints_abs, dtype=np.float64)
        if arr.shape != (self.manifest.horizon, 3):
            raise ValueError(
                f"expected waypoints shape {(self.manifest.horizon, 3)}, got {arr.shape}"
            )
        if is_stop or float(np.max(np.abs(arr))) <= STOP_EPS_M:
            return list(self.manifest.stop_codes)

        residual = self._to_features(arr, prior)
        w = self.jacobian_weights
        codes: list[int] = []
        for cb in self.codebooks:
            diff_w = (cb - residual[None, :]) * w[None, :]
            idx = int(np.argmin(np.einsum("ij,ij->i", diff_w, diff_w)))
            codes.append(idx)
            residual = residual - cb[idx]
        return codes

    def decode(
        self,
        codes: Sequence[int],
        *,
        prior: EmbodimentSpec | Mapping[str, Any] | Sequence[float] | None = None,
    ) -> tuple[np.ndarray, bool]:
        """Decode RVQ codes to ``(waypoints_abs[H, 3], is_stop)``."""
        if len(codes) != len(self.codebooks):
            raise ValueError(f"expected {len(self.codebooks)} codes, got {len(codes)}")
        code_tuple = tuple(int(c) for c in codes)
        feat = np.zeros(self.manifest.horizon * 3, dtype=np.float64)
        for lvl, (code, cb) in enumerate(zip(code_tuple, self.codebooks)):
            if not (0 <= code < cb.shape[0]):
                raise ValueError(f"code {code} out of range [0, {cb.shape[0]}) at level {lvl}")
            feat += cb[code]

        waypoints_abs = self._from_features(feat, prior)
        is_stop = (code_tuple == self.manifest.stop_codes) or (
            float(np.max(np.abs(waypoints_abs))) <= STOP_EPS_M
        )
        return waypoints_abs, is_stop

    def format_tokens(self, codes: Sequence[int]) -> str:
        return format_rvq_tokens(codes)

    def parse_tokens(self, text: str) -> list[int] | None:
        return parse_rvq_tokens(text, levels=self.manifest.levels)

    def vocab_tokens(self) -> list[str]:
        tokens: list[str] = []
        for lvl, size in enumerate(self.manifest.levels):
            tokens.extend(f"<act_l{lvl}_{c}>" for c in range(size))
        return tokens

    def save(self, bundle_dir: Path) -> Path:
        """Persist LightNav-0.5 RVQ bundle (``manifest.json``, codebooks, weights)."""
        out_dir = Path(bundle_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        write_json(out_dir / "manifest.json", self.manifest.to_dict())
        for lvl, cb in enumerate(self.codebooks):
            np.save(out_dir / f"codebook_l{lvl}.npy", cb.astype(np.float32))
        np.save(out_dir / "jacobian_weights.npy", self.jacobian_weights.astype(np.float32))
        return out_dir

    @classmethod
    def load(cls, bundle_dir: Path) -> RVQTokenizer:
        """Load a saved LightNav-0.5 RVQ bundle."""
        in_dir = Path(bundle_dir)
        raw = read_json(in_dir / "manifest.json")
        manifest = RVQManifest.from_dict(raw)
        cb_files = raw.get("codebook_files") or [
            f"codebook_l{i}.npy" for i in range(len(manifest.levels))
        ]
        codebooks = [np.load(in_dir / fname) for fname in cb_files]
        weights_file = raw.get("jacobian_weights_file") or "jacobian_weights.npy"
        weights = np.load(in_dir / weights_file)
        return cls(manifest=manifest, codebooks=codebooks, jacobian_weights=weights)


def fit_rvq_bundle(
    chunks_abs: np.ndarray,
    *,
    levels: tuple[int, ...] = (256, 256, 256),
    v_max_mps: float = 1.50,
    w_max_radps: float = 2.00,
    dt_s: float = 1.0 / DEFAULT_VIDEO_FPS,
    representation: str = "prior_se2_diff",
    seed: int = 42,
    max_iter: int = 30,
) -> RVQTokenizer:
    """Fit a Jacobian-weighted multi-level RVQ tokenizer with reserved exact STOP codeword.

    Slot ``0`` of every codebook level is reserved as the exact zero residual so
    ``stop_codes = (0, 0, ...)`` decodes identically to zero motion while allowing
    non-stop trajectories with tiny higher-level residuals to pick zero refinement.
    """
    arr = np.asarray(chunks_abs, dtype=np.float64)
    if arr.ndim != 3 or arr.shape[0] < 1 or arr.shape[1] < 1 or arr.shape[2] != 3:
        raise ValueError(f"chunks_abs must have shape (N, H, 3), got {arr.shape}")
    if not levels or any(int(k) < 1 for k in levels):
        raise ValueError(f"levels must be positive integers, got {levels}")

    n_samples, horizon, _ = arr.shape
    feat_dim = horizon * 3
    levels_t = tuple(int(k) for k in levels)
    stop_codes = tuple(0 for _ in levels_t)
    manifest = RVQManifest(
        horizon=horizon,
        levels=levels_t,
        representation=representation,
        dt_s=dt_s,
        stop_codes=stop_codes,
        v_max_mps=v_max_mps,
        w_max_radps=w_max_radps,
    )

    if representation == "ego_abs":
        features = arr.reshape(n_samples, feat_dim)
    elif representation == "se2_diff":
        features = diff_from_abs(arr).reshape(n_samples, feat_dim)
    else:
        scales = _resolve_prior_scales(manifest, None)
        features = (diff_from_abs(arr) / scales[None, None, :]).reshape(n_samples, feat_dim)

    weights = compute_jacobian_weights(horizon=horizon, dt_s=dt_s)
    moving_mask = np.max(np.abs(arr), axis=(1, 2)) > STOP_EPS_M
    rng = np.random.default_rng(int(seed))

    residuals = features.copy()
    codebooks: list[np.ndarray] = []

    for lvl, k_lvl in enumerate(levels_t):
        zero_row = np.zeros((1, feat_dim), dtype=np.float64)
        k_learn = k_lvl - 1
        if k_learn > 0:
            if lvl == 0:
                fit_mask = moving_mask
            else:
                fit_mask = np.einsum("ij,ij->i", residuals, residuals) > 1e-12
            fit_data = residuals[fit_mask]
            if fit_data.shape[0] > 0:
                # Fit in Jacobian-weighted space, then unweight centroids to feature space.
                centroids_w = _kmeans_pp_fit(fit_data * weights[None, :], k_learn, rng, max_iter)
                centroids = centroids_w / weights[None, :]
            else:
                centroids = np.zeros((k_learn, feat_dim), dtype=np.float64)
            cb = np.vstack([zero_row, centroids])
        else:
            cb = zero_row
        codebooks.append(cb)

        # Assign every sample (including stops) to its nearest weighted codeword and update residuals.
        res_w = residuals * weights[None, :]
        cb_w = cb * weights[None, :]
        x_norm2 = np.einsum("ij,ij->i", res_w, res_w)[:, None]
        c_norm2 = np.einsum("ij,ij->i", cb_w, cb_w)[None, :]
        dist2 = np.maximum(0.0, x_norm2 + c_norm2 - 2.0 * (res_w @ cb_w.T))
        assign = np.argmin(dist2, axis=1)
        residuals = residuals - cb[assign]

    return RVQTokenizer(manifest=manifest, codebooks=codebooks, jacobian_weights=weights)
