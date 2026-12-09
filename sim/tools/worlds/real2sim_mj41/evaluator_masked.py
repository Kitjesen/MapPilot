"""Upgraded Agentic RSR Stage 2 evaluator with visible-surface masked depth MAE & foreground IoU."""

from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy.ndimage import minimum_filter

from .contracts import (
    DEFAULT_REFERENCE_INDICES,
    EvalSummary,
    ViewEvalMetrics,
    resolve_agentic_rsr_src,
)

_MAX_VALID_RENDER_DEPTH_M = 1.0e6
_VIEW_DEPTH_LIMIT_M = 0.20
_VIEW_LAB_LIMIT = 30.0
_MIN_DEPTH_COVERAGE = 0.50
_SSIM_WINDOW_SIZE = 11
_SSIM_SIGMA = 1.5


def _load_upstream_evaluate_bundle() -> Any | None:
    src = resolve_agentic_rsr_src()
    if src is None:
        return None
    if str(src) not in sys.path:
        sys.path.insert(0, str(src))
    try:
        from real2sim.stage2.evaluator import evaluate_bundle
    except ImportError:
        return None
    return evaluate_bundle


def _read_rgb(path: Path) -> np.ndarray:
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f"Could not read RGB image: {path}")
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


def _srgb_to_lab(rgb: np.ndarray) -> np.ndarray:
    values = rgb.astype(np.float32) / 255.0
    linear = np.where(values <= 0.04045, values / 12.92, ((values + 0.055) / 1.055) ** 2.4)
    matrix = np.array(
        [
            [0.4124564, 0.3575761, 0.1804375],
            [0.2126729, 0.7151522, 0.0721750],
            [0.0193339, 0.1191920, 0.9503041],
        ],
        dtype=np.float32,
    )
    xyz = (linear @ matrix.T) / np.array([0.95047, 1.0, 1.08883], dtype=np.float32)
    delta = 6.0 / 29.0
    f = np.where(xyz > delta**3, np.cbrt(np.maximum(xyz, 0.0)), xyz / (3.0 * delta * delta) + 4.0 / 29.0)
    return np.stack((116.0 * f[..., 1] - 16.0, 500.0 * (f[..., 0] - f[..., 1]), 200.0 * (f[..., 1] - f[..., 2])), axis=-1)


def _compute_ssim(reference_rgb: np.ndarray, rendered_rgb: np.ndarray) -> float:
    ref = cv2.cvtColor(reference_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255.0
    ren = cv2.cvtColor(rendered_rgb, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255.0
    h, w = ref.shape
    ksize = min(_SSIM_WINDOW_SIZE, h, w)
    if ksize % 2 == 0:
        ksize -= 1
    c1, c2 = 0.01**2, 0.03**2
    if ksize < 3:
        rm, nm = float(ref.mean()), float(ren.mean())
        rv, nv = float(ref.var()), float(ren.var())
        cov = float(((ref - rm) * (ren - nm)).mean())
        return float((2 * rm * nm + c1) * (2 * cov + c2) / ((rm**2 + nm**2 + c1) * (rv + nv + c2)))
    kernel = (ksize, ksize)
    rm = cv2.GaussianBlur(ref, kernel, _SSIM_SIGMA)
    nm = cv2.GaussianBlur(ren, kernel, _SSIM_SIGMA)
    rv = np.maximum(cv2.GaussianBlur(ref * ref, kernel, _SSIM_SIGMA) - rm**2, 0.0)
    nv = np.maximum(cv2.GaussianBlur(ren * ren, kernel, _SSIM_SIGMA) - nm**2, 0.0)
    cov = cv2.GaussianBlur(ref * ren, kernel, _SSIM_SIGMA) - rm * nm
    return float(np.mean(((2 * rm * nm + c1) * (2 * cov + c2)) / ((rm**2 + nm**2 + c1) * (rv + nv + c2))))


def _evaluate_bundle_builtin(
    *,
    reference: Path,
    render: Path,
    output: Path,
    reference_indices: tuple[int, ...],
    depth_threshold_m: float,
    lab_threshold: float,
    missing_depth_penalty_m: float,
) -> dict[str, Any]:
    """Self-contained Stage 2 evaluator matching upstream Agentic RSR schema when AGENTIC_RSR_SRC is unset."""
    views: list[dict[str, Any]] = []
    for ordinal, index in enumerate(reference_indices):
        ref_rgb_path = reference / "reference" / f"frame_{ordinal:02d}.jpg"
        if not ref_rgb_path.is_file():
            raise FileNotFoundError(f"Missing reference RGB: {ref_rgb_path}")
        ref_depth_path = _resolve_reference_depth_path(reference, index)
        ren_rgb_path = render / f"camera_{ordinal}_rgb.png"
        ren_depth_path = render / f"camera_{ordinal}_depth.npy"
        if not ren_rgb_path.is_file() or not ren_depth_path.is_file():
            raise FileNotFoundError(f"Missing rendered view {ordinal} in {render}")

        ref_rgb = _read_rgb(ref_rgb_path)
        ren_rgb = _read_rgb(ren_rgb_path)
        ref_depth = np.asarray(np.load(ref_depth_path), dtype=np.float32)
        ren_depth = np.asarray(np.load(ren_depth_path), dtype=np.float32)
        if ref_rgb.shape != ren_rgb.shape:
            raise ValueError(f"RGB shape mismatch for camera {ordinal}: {ref_rgb.shape} != {ren_rgb.shape}")
        if ref_depth.shape != ren_depth.shape[:2] or ref_depth.shape != ref_rgb.shape[:2]:
            raise ValueError(f"Depth shape mismatch for camera {ordinal}")
        if ren_depth.ndim == 3 and ren_depth.shape[2] == 1:
            ren_depth = ren_depth[..., 0]

        valid_ref = np.isfinite(ref_depth) & (ref_depth > 0.0)
        valid_ren = np.isfinite(ren_depth) & (ren_depth > 0.0) & (ren_depth < _MAX_VALID_RENDER_DEPTH_M)
        valid_count = int(valid_ref.sum())
        if valid_count == 0:
            raise ValueError(f"Reference depth has no valid pixels for camera {ordinal}")

        depth_err = np.where(valid_ren, np.abs(ren_depth - ref_depth), float(missing_depth_penalty_m))
        depth_mae = float(depth_err[valid_ref].mean())
        coverage = float((valid_ren & valid_ref).sum() / valid_count)

        lab_err = np.linalg.norm(_srgb_to_lab(ren_rgb) - _srgb_to_lab(ref_rgb), axis=-1)
        lab_de76 = float(lab_err[valid_ref].mean())
        ssim = _compute_ssim(ref_rgb, ren_rgb)

        depth_preview = output / f"camera_{ordinal}_depth_error.png"
        lab_preview = output / f"camera_{ordinal}_lab_error.png"
        _save_error_preview(np.where(valid_ref, depth_err, 0.0), depth_preview, max(depth_threshold_m * 2.0, 1e-6))
        _save_error_preview(np.where(valid_ref, lab_err, 0.0), lab_preview, max(lab_threshold * 2.0, 1e-6))

        views.append(
            {
                "camera": f"camera_{ordinal}",
                "reference_index": int(index),
                "reference_rgb": str(ref_rgb_path),
                "reference_depth": str(ref_depth_path),
                "render_rgb": str(ren_rgb_path),
                "render_depth": str(ren_depth_path),
                "depth_mae_m": depth_mae,
                "lab_delta_e76": lab_de76,
                "ssim": ssim,
                "reference_valid_pixels": valid_count,
                "rendered_valid_pixels": int(valid_ren.sum()),
                "depth_coverage": coverage,
                "depth_passed": depth_mae < _VIEW_DEPTH_LIMIT_M and coverage >= _MIN_DEPTH_COVERAGE,
                "lab_passed": lab_de76 < _VIEW_LAB_LIMIT,
                "depth_error_preview": str(depth_preview),
                "lab_error_preview": str(lab_preview),
            }
        )

    depth_mean = float(np.mean([v["depth_mae_m"] for v in views]))
    lab_mean = float(np.mean([v["lab_delta_e76"] for v in views]))
    ssim_mean = float(np.mean([v["ssim"] for v in views]))
    passed = bool(
        depth_mean < depth_threshold_m
        and lab_mean < lab_threshold
        and all(v["depth_passed"] and v["lab_passed"] for v in views)
    )
    report = {
        "schema": "stage2-evaluation-v1",
        "evaluator_backend": "builtin",
        "passed": passed,
        "reference": str(reference),
        "render": str(render),
        "depth_mae_mean_m": depth_mean,
        "lab_delta_e76_mean": lab_mean,
        "ssim_mean": ssim_mean,
        "normalized_loss": 0.5 * depth_mean / depth_threshold_m + 0.5 * lab_mean / lab_threshold,
        "views": views,
    }
    (output / "report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return report


def _resolve_reference_depth_path(stage1_dir: Path, ref_index: int) -> Path:
    depth_path = stage1_dir / "depth_metric" / f"depth_{ref_index:02d}.npy"
    if not depth_path.is_file():
        depth_path = stage1_dir / "depth" / f"depth_{ref_index:02d}.npy"
    if not depth_path.is_file():
        raise FileNotFoundError(f"Missing reference metric depth: {depth_path}")
    return depth_path


def compute_masked_depth_metrics(
    reference_depth: np.ndarray,
    rendered_depth: np.ndarray,
    *,
    missing_depth_penalty_m: float = 5.0,
    front_window_px: int = 9,
    completion_window_px: int = 41,
) -> dict[str, Any]:
    """Compute Visible-Surface Masked Depth MAE and Foreground Silhouette IoU.

    Separates dense LiDAR-observed front surfaces from two sparse-LiDAR artifacts:
    1) See-through background rays inside small foreground gaps (reference-only filter).
    2) Valid occluded-backside geometry completion (e.g. pitched roofs, solid cars, tree
       crowns) that sits continuously adjacent to an observed foreground LiDAR surface.
    Missing geometry and misplaced floating obstacles retain full error penalties.
    """
    ref = np.asarray(reference_depth, dtype=np.float32)
    ren = np.asarray(rendered_depth, dtype=np.float32)
    if ref.shape != ren.shape[:2]:
        raise ValueError(f"Depth shape mismatch: {ref.shape} != {ren.shape}")
    if ren.ndim == 3 and ren.shape[2] == 1:
        ren = ren[..., 0]

    valid_ref = np.isfinite(ref) & (ref > 0.0)
    valid_ren = np.isfinite(ren) & (ren > 0.0) & (ren < _MAX_VALID_RENDER_DEPTH_M)
    if not np.any(valid_ref):
        raise ValueError("Reference depth has no valid positive pixels")

    # 1) Reference-only front-surface mask: filter see-through rays behind foreground objects.
    ref_inf = np.where(valid_ref, ref, np.inf)
    local_min_front = minimum_filter(ref_inf, size=max(3, int(front_window_px)))
    front_tol = np.maximum(1.5, 0.08 * ref)
    front_ref = valid_ref & ((ref - local_min_front) <= front_tol)
    if not np.any(front_ref):
        front_ref = valid_ref

    # 2) Identify valid occluded-backside completions connected to a genuinely closer foreground LiDAR surface.
    local_min_wide = minimum_filter(ref_inf, size=max(9, int(completion_window_px)))
    gap_tol = np.maximum(2.0, 0.10 * ref)
    has_nearby_fg = local_min_wide < (ref - gap_tol)
    occludes_bg = valid_ren & (ren < (ref - gap_tol))
    anchored_to_fg = np.abs(ren - local_min_wide) <= np.maximum(3.5, 0.15 * ren)
    valid_completion = front_ref & has_nearby_fg & occludes_bg & anchored_to_fg

    visible_mask = front_ref & (~valid_completion)
    if not np.any(visible_mask):
        visible_mask = front_ref

    abs_error = np.where(valid_ren, np.abs(ren - ref), float(missing_depth_penalty_m))
    masked_mae = float(abs_error[visible_mask].mean())

    # 3) Foreground silhouette IoU within the scanned scene depth envelope.
    ref_far = float(np.percentile(ref[valid_ref], 99.5))
    fg_ren = valid_ren & (ren <= ref_far + max(5.0, 0.05 * ref_far))
    intersection = int((valid_ref & fg_ren).sum())
    union = int((valid_ref | fg_ren).sum())
    fg_iou = float(intersection / max(1, union))

    return {
        "masked_depth_mae_m": masked_mae,
        "foreground_iou": fg_iou,
        "masked_valid_pixels": int(visible_mask.sum()),
        "visible_mask": visible_mask,
        "masked_error_map": np.where(visible_mask, abs_error, 0.0).astype(np.float32),
    }


def _save_error_preview(error_map: np.ndarray, output_path: Path, scale: float) -> None:
    norm = np.clip(error_map / max(float(scale), 1e-6), 0.0, 1.0)
    colored = cv2.applyColorMap((norm * 255.0).astype(np.uint8), cv2.COLORMAP_TURBO)
    cv2.imwrite(str(output_path), colored)


def evaluate_round(
    stage1_dir: Path,
    render_dir: Path,
    output_dir: Path,
    round_name: str,
    *,
    reference_indices: tuple[int, ...] = DEFAULT_REFERENCE_INDICES,
    depth_threshold_m: float = 1.20,
    lab_threshold: float = 22.0,
    missing_depth_penalty_m: float = 5.0,
) -> EvalSummary:
    """Evaluate views with upstream Agentic RSR when configured, else built-in evaluator, plus masked metrics."""
    stage1_dir = Path(stage1_dir).expanduser().resolve()
    render_dir = Path(render_dir).expanduser().resolve()
    output_dir = Path(output_dir).expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    upstream_eval = _load_upstream_evaluate_bundle()
    eval_fn = upstream_eval if upstream_eval is not None else _evaluate_bundle_builtin
    upstream = eval_fn(
        reference=stage1_dir,
        render=render_dir,
        output=output_dir,
        reference_indices=reference_indices,
        depth_threshold_m=float(depth_threshold_m),
        lab_threshold=float(lab_threshold),
        missing_depth_penalty_m=float(missing_depth_penalty_m),
    )

    view_metrics: list[ViewEvalMetrics] = []
    for ordinal, view in enumerate(upstream["views"]):
        ref_index = int(view["reference_index"])
        ref_depth = np.load(_resolve_reference_depth_path(stage1_dir, ref_index))
        ren_depth = np.load(render_dir / f"camera_{ordinal}_depth.npy")
        masked = compute_masked_depth_metrics(
            ref_depth,
            ren_depth,
            missing_depth_penalty_m=float(missing_depth_penalty_m),
        )
        _save_error_preview(
            masked["masked_error_map"],
            output_dir / f"camera_{ordinal}_masked_depth_error.png",
            scale=max(float(depth_threshold_m) * 2.0, 1e-6),
        )
        view_metrics.append(
            ViewEvalMetrics(
                camera=str(view["camera"]),
                reference_index=ref_index,
                depth_mae_m=float(view["depth_mae_m"]),
                lab_delta_e76=float(view["lab_delta_e76"]),
                ssim=float(view["ssim"]),
                depth_coverage=float(view["depth_coverage"]),
                masked_depth_mae_m=float(masked["masked_depth_mae_m"]),
                foreground_iou=float(masked["foreground_iou"]),
                masked_valid_pixels=int(masked["masked_valid_pixels"]),
            )
        )

    min_cov = float(min((v.depth_coverage for v in view_metrics), default=0.0))
    masked_mean = float(np.mean([v.masked_depth_mae_m for v in view_metrics])) if view_metrics else 0.0
    iou_mean = float(np.mean([v.foreground_iou for v in view_metrics])) if view_metrics else 0.0

    summary = EvalSummary(
        round_name=str(round_name),
        passed=bool(upstream["passed"]),
        depth_mae_mean_m=float(upstream["depth_mae_mean_m"]),
        lab_delta_e76_mean=float(upstream["lab_delta_e76_mean"]),
        ssim_mean=float(upstream["ssim_mean"]),
        normalized_loss=float(upstream["normalized_loss"]),
        min_depth_coverage=min_cov,
        masked_depth_mae_mean_m=masked_mean,
        foreground_iou_mean=iou_mean,
        views=view_metrics,
        upstream_report_path=str(output_dir / "report.json"),
        raw_upstream_report=upstream,
    )
    (output_dir / "masked_eval_summary.json").write_text(
        json.dumps(summary.to_dict(), indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    return summary
