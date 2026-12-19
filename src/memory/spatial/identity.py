"""Object identity continuity across re-observations, occlusions, and relocations."""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn
from memory.spatial.episodic import SiteEvent

_rust_patch_mnn = load_vision_fn("patch_mnn_similarity", None)
_rust_patch_mnn_batch = load_vision_fn("patch_mnn_batch", None)
_rust_extract_crop_features = load_vision_fn("extract_crop_features", None)
_rust_extract_crop_appearances_batch = load_vision_fn("extract_crop_appearances_batch", None)


@dataclass(frozen=True, slots=True)
class AppearanceCue:
    """Visual and 3D metric descriptors observed at a site sighting."""

    lab_hist: np.ndarray | None = None
    patches: np.ndarray | None = None
    extent_m: tuple[float, float, float] | None = None
    colour_tag: str = ""


@dataclass(frozen=True, slots=True)
class IdentityVerdict:
    """Epistemic verdict comparing two site histories without overclaiming certainty."""

    state: str
    confidence: float
    is_proven: bool
    needs_disambiguation: bool
    distance_m: float
    patch_mnn_frac: float | None
    patch_mnn_sim: float | None
    color_sim: float | None
    extent_ratio: float | None
    reasons: tuple[str, ...]


def depth_foreground_mask(
    depth_crop: np.ndarray,
    spread_m: float = 0.70,
    margin_m: float = 0.60,
) -> np.ndarray:
    """Isolate foreground object pixels from background surfaces in a depth crop."""
    d = np.asarray(depth_crop, dtype=np.float32)
    if d.ndim != 2 or d.size == 0:
        raise ValueError("depth_crop must be a nonempty 2D array")
    h, w = d.shape
    y0, y1 = int(round(0.15 * h)), max(1, int(round(0.85 * h)))
    x0, x1 = int(round(0.15 * w)), max(1, int(round(0.85 * w)))
    fallback = np.zeros((h, w), dtype=bool)
    fallback[y0:y1, x0:x1] = True

    valid = np.isfinite(d) & (d >= 0.15) & (d <= 20.0)
    vals = d[valid]
    if vals.size < 5:
        return fallback

    p10, p15, p20, p75 = np.percentile(vals, [10.0, 15.0, 20.0, 75.0])
    if (p75 - p20) > spread_m:
        cutoff = float(p15) + float(margin_m)
    elif (p75 - p10) > spread_m:
        cutoff = float(p10) + float(margin_m)
    else:
        cutoff = float(p75) + float(margin_m)

    fg = valid & (d <= cutoff)
    if int(np.count_nonzero(fg)) < 9:
        return fallback
    return fg


def extract_crop_patches(
    crop_bgr: np.ndarray,
    fg_mask: np.ndarray | None = None,
    grid: int = 4,
) -> np.ndarray | None:
    """Extract normalized Lab + edge-orientation cell descriptors over textured crops."""
    img = np.asarray(crop_bgr, dtype=np.uint8)
    if img.ndim != 3 or img.shape[2] != 3 or img.size == 0 or grid < 1:
        return None
    h, w = img.shape[:2]
    if h < grid or w < grid:
        return None

    mask = np.asarray(fg_mask, dtype=bool) if fg_mask is not None else None
    if mask is not None and mask.shape != (h, w):
        raise ValueError("fg_mask shape must match crop_bgr")
    if not is_vision_core_disabled() and _rust_extract_crop_features is not None:
        _, patches = _rust_extract_crop_features(img, mask, int(grid), 16)
        return patches
    if mask is None or int(np.count_nonzero(mask)) < 16:
        y0, y1 = int(round(0.15 * h)), max(1, int(round(0.85 * h)))
        x0, x1 = int(round(0.15 * w)), max(1, int(round(0.85 * w)))
        mask = np.zeros((h, w), dtype=bool)
        mask[y0:y1, x0:x1] = True
    if int(np.count_nonzero(mask)) < 16:
        return None

    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    # Skip flat synthetic fills used in unit tests so argmax cannot collapse on uniform patches.
    if float(np.std(lab[mask], axis=0).max()) < 2.0:
        return None

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    gx = cv2.Sobel(gray, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(gray, cv2.CV_32F, 0, 1, ksize=3)
    mag = np.hypot(gx, gy)
    ang = np.degrees(np.arctan2(gy, gx)) % 180.0
    bins = (np.floor((ang + 22.5) / 45.0).astype(np.int32)) % 4

    ys, xs = np.nonzero(mask)
    by0, by1 = int(ys.min()), int(ys.max()) + 1
    bx0, bx1 = int(xs.min()), int(xs.max()) + 1
    if by1 - by0 < grid or bx1 - bx0 < grid:
        return None

    crop_mean = lab[mask].mean(axis=0)
    row_edges = np.linspace(by0, by1, grid + 1, dtype=int)
    col_edges = np.linspace(bx0, bx1, grid + 1, dtype=int)
    patches: list[np.ndarray] = []
    for r in range(grid):
        r0, r1 = int(row_edges[r]), int(row_edges[r + 1])
        if r1 <= r0:
            continue
        for c in range(grid):
            c0, c1 = int(col_edges[c]), int(col_edges[c + 1])
            if c1 <= c0:
                continue
            cm = mask[r0:r1, c0:c1]
            if int(np.count_nonzero(cm)) < 4:
                continue
            vals = lab[r0:r1, c0:c1][cm]
            cell_mean = vals.mean(axis=0)
            abs_lab = np.clip((cell_mean - 128.0) / 64.0, -2.0, 2.0).astype(np.float32)
            rel_lab = np.clip((cell_mean - crop_mean) / 32.0, -2.0, 2.0).astype(np.float32)
            oh = np.bincount(bins[r0:r1, c0:c1][cm], weights=mag[r0:r1, c0:c1][cm], minlength=4).astype(
                np.float32
            )
            oh_sum = float(oh.sum())
            if oh_sum > 1e-6:
                oh = oh / oh_sum
            edge_strength = min(1.0, oh_sum / (20.0 * float(vals.shape[0])))
            oh_centered = ((oh - 0.25) * 2.0 * edge_strength).astype(np.float32)
            feat = np.concatenate([abs_lab, rel_lab, oh_centered]).astype(np.float32, copy=False)
            norm = float(np.linalg.norm(feat))
            if norm > 1e-6:
                patches.append(feat / norm)
    if len(patches) < 4:
        return None
    return np.stack(patches, axis=0)


def extract_lab_hist(
    crop_bgr: np.ndarray,
    fg_mask: np.ndarray | None = None,
    bins: int = 16,
) -> np.ndarray:
    """Compute a normalized 3-channel Lab histogram over the object region."""
    img = np.asarray(crop_bgr, dtype=np.uint8)
    if img.ndim != 3 or img.shape[2] != 3 or img.size == 0:
        raise ValueError("crop_bgr must be a nonempty HxWx3 BGR array")
    h, w = img.shape[:2]
    if fg_mask is not None:
        mask = np.asarray(fg_mask, dtype=bool)
        if mask.shape != (h, w):
            raise ValueError("fg_mask shape must match crop_bgr")
    else:
        mask = None

    if not is_vision_core_disabled() and _rust_extract_crop_features is not None:
        hist, _ = _rust_extract_crop_features(img, mask, 0, int(bins))
        return hist

    if mask is None:
        mask = np.zeros((h, w), dtype=bool)

    if int(np.count_nonzero(mask)) < 4:
        y0, y1 = int(round(0.15 * h)), max(1, int(round(0.85 * h)))
        x0, x1 = int(round(0.15 * w)), max(1, int(round(0.85 * w)))
        mask = np.zeros((h, w), dtype=bool)
        mask[y0:y1, x0:x1] = True

    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
    parts: list[np.ndarray] = []
    for ch in range(3):
        hist, _ = np.histogram(lab[:, :, ch][mask], bins=bins, range=(0, 256))
        h_f = hist.astype(np.float32)
        s = float(h_f.sum())
        if s > 0.0:
            h_f = h_f / (3.0 * s)
        parts.append(h_f)
    out: np.ndarray = np.concatenate(parts).astype(np.float32, copy=False)
    total = float(out.sum())
    if total > 0.0:
        out = out / total
    return out


def extract_frame_appearances(
    bgr: np.ndarray,
    depth: np.ndarray | None,
    depth_scale: float,
    boxes: Sequence[tuple[int, int, int, int]],
    grid: int = 4,
    bins: int = 16,
) -> list[tuple[str, np.ndarray | None, np.ndarray | None]]:
    """Extract dominant colour tag, Lab histogram, and patches for frame boxes in one pass."""
    if not boxes:
        return []
    if not is_vision_core_disabled() and _rust_extract_crop_appearances_batch is not None:
        return _rust_extract_crop_appearances_batch(
            bgr,
            depth,
            float(depth_scale),
            [[int(b[0]), int(b[1]), int(b[2]), int(b[3])] for b in boxes],
            int(grid),
            int(bins),
        )
    out: list[tuple[str, np.ndarray | None, np.ndarray | None]] = []
    img_h, img_w = bgr.shape[:2]
    d_h = min(img_h, depth.shape[0]) if depth is not None else img_h
    d_w = min(img_w, depth.shape[1]) if depth is not None else img_w
    for box in boxes:
        x0, y0, right, bottom = int(box[0]), int(box[1]), int(box[2]), int(box[3])
        dx, dy = (right - x0) // 3, (bottom - y0) // 3
        crop = bgr[y0 + dy : bottom - dy, x0 + dx : right - dx]
        channels = np.median(crop[:: max(1, dy // 5), :: max(1, dx // 5)], axis=(0, 1))
        colour = ("blue", "green", "red")[int(channels.argmax())] if channels.max() * 2 > channels.sum() else ""
        cx0, cy0 = max(0, x0), max(0, y0)
        cx1, cy1 = min(d_w, right), min(d_h, bottom)
        if depth is not None and cx1 - cx0 >= 4 and cy1 - cy0 >= 4:
            box_crop = bgr[cy0:cy1, cx0:cx1]
            depth_crop = np.asarray(depth[cy0:cy1, cx0:cx1], dtype=np.float32) * float(depth_scale)
            fg_mask = depth_foreground_mask(depth_crop)
            hist = extract_lab_hist(box_crop, fg_mask=fg_mask, bins=bins)
            patches = extract_crop_patches(box_crop, fg_mask=fg_mask, grid=grid)
        else:
            hist = None
            patches = None
        out.append((colour, hist, patches))
    return out


def bhattacharyya_sim(h1: np.ndarray, h2: np.ndarray) -> float:
    """Return perceptual histogram overlap in [0.0, 1.0]."""
    a = np.asarray(h1, dtype=np.float64).ravel()
    b = np.asarray(h2, dtype=np.float64).ravel()
    if a.size == 0 or a.size != b.size:
        return 0.0
    sa, sb = float(a.sum()), float(b.sum())
    if sa <= 0.0 or sb <= 0.0:
        return 0.0
    pa = np.maximum(a / sa, 0.0)
    pb = np.maximum(b / sb, 0.0)
    return float(np.clip(np.sum(np.sqrt(pa * pb)), 0.0, 1.0))


def _py_patch_mnn_score(
    patches_a: np.ndarray,
    patches_b: np.ndarray,
    min_sim: float = 0.35,
) -> tuple[float, float, int]:
    a = np.asarray(patches_a, dtype=np.float32)
    b = np.asarray(patches_b, dtype=np.float32)
    if a.ndim != 2 or b.ndim != 2 or a.shape[0] == 0 or b.shape[0] == 0 or a.shape[1] == 0:
        return 0.0, 0.0, 0
    if a.shape[1] != b.shape[1]:
        raise ValueError(f"patch dimension mismatch: {a.shape[1]} vs {b.shape[1]}")

    na = np.linalg.norm(a, axis=1, keepdims=True)
    nb = np.linalg.norm(b, axis=1, keepdims=True)
    va = np.isfinite(a).all(axis=1) & (na[:, 0] > 1e-6)
    vb = np.isfinite(b).all(axis=1) & (nb[:, 0] > 1e-6)
    if not np.any(va) or not np.any(vb):
        return 0.0, 0.0, 0

    an = np.zeros_like(a)
    bn = np.zeros_like(b)
    an[va] = a[va] / na[va]
    bn[vb] = b[vb] / nb[vb]

    sims = np.clip(an @ bn.T, -1.0, 1.0)
    sims[~va, :] = -2.0
    sims[:, ~vb] = -2.0

    best_b = np.argmax(sims, axis=1)
    best_a = np.argmax(sims, axis=0)
    thr = float(min_sim) if math.isfinite(min_sim) else 0.0

    mnn_sims: list[float] = []
    for i in range(a.shape[0]):
        if not va[i]:
            continue
        j = int(best_b[i])
        if vb[j] and int(best_a[j]) == i and float(sims[i, j]) >= thr:
            mnn_sims.append(float(sims[i, j]))

    count = len(mnn_sims)
    denom = min(a.shape[0], b.shape[0])
    frac = float(count) / float(denom) if denom > 0 else 0.0
    mean_sim = float(sum(mnn_sims) / count) if count > 0 else 0.0
    return frac, mean_sim, count


def patch_mnn_score(
    patches_a: np.ndarray,
    patches_b: np.ndarray,
    min_sim: float = 0.35,
) -> tuple[float, float, int]:
    """Compute mutual-nearest-neighbor similarity across two patch sets."""
    a = np.asarray(patches_a, dtype=np.float32)
    b = np.asarray(patches_b, dtype=np.float32)
    if a.ndim != 2 or b.ndim != 2:
        raise ValueError("patches_a and patches_b must be 2D arrays")
    if a.shape[0] == 0 or b.shape[0] == 0 or a.shape[1] == 0:
        return 0.0, 0.0, 0
    if a.shape[1] != b.shape[1]:
        raise ValueError(f"patch dimension mismatch: {a.shape[1]} vs {b.shape[1]}")
    if not is_vision_core_disabled() and _rust_patch_mnn is not None:
        return _rust_patch_mnn(a, b, float(min_sim))
    return _py_patch_mnn_score(a, b, min_sim)


def patch_mnn_batch_score(
    query_patches: np.ndarray,
    gallery_patches: Sequence[np.ndarray],
    min_sim: float = 0.35,
) -> list[tuple[float, float, int]]:
    """Compute MNN patch similarity between one query patch set and a gallery batch."""
    q = np.asarray(query_patches, dtype=np.float32)
    if q.ndim != 2:
        raise ValueError("query_patches must be a 2D array")
    gallery = [np.asarray(g, dtype=np.float32) for g in gallery_patches]
    for g in gallery:
        if g.ndim != 2:
            raise ValueError("each gallery entry must be a 2D array")
        if g.shape[1] != q.shape[1]:
            raise ValueError(f"patch dimension mismatch: {q.shape[1]} vs {g.shape[1]}")
    if not gallery:
        return []
    if q.shape[0] == 0 or q.shape[1] == 0:
        return [(0.0, 0.0, 0) for _ in gallery]
    if not is_vision_core_disabled() and _rust_patch_mnn_batch is not None:
        return _rust_patch_mnn_batch(q, gallery, float(min_sim))
    return [_py_patch_mnn_score(q, g, min_sim) for g in gallery]


def best_gallery_patch_match(
    cues_a: Sequence[AppearanceCue],
    cues_b: Sequence[AppearanceCue],
) -> tuple[int | None, int | None, float | None, float | None]:
    """Return `(idx_a, idx_b, mnn_frac, mnn_sim)` for the best patch match across galleries."""
    pa_entries = [(i, c.patches) for i, c in enumerate(cues_a) if c.patches is not None and len(c.patches) > 0]
    pb_entries = [(i, c.patches) for i, c in enumerate(cues_b) if c.patches is not None and len(c.patches) > 0]
    if not pa_entries or not pb_entries:
        return None, None, None, None
    pb_mats = [pb for _, pb in pb_entries]
    best_ia, best_ib = pa_entries[-1][0], pb_entries[-1][0]
    best_frac, best_sim, best_count = 0.0, 0.0, 0
    for ia, pa in pa_entries:
        for (ib, _), (raw_frac, raw_sim, count) in zip(pb_entries, patch_mnn_batch_score(pa, pb_mats)):
            if count > 0 and (
                best_count == 0
                or (raw_frac * raw_sim, raw_frac, raw_sim) > (best_frac * best_sim, best_frac, best_sim)
            ):
                best_ia, best_ib = ia, ib
                best_frac, best_sim, best_count = raw_frac, raw_sim, count
    if best_count == 0:
        return best_ia, best_ib, 0.0, 0.0
    return best_ia, best_ib, round(best_frac, 4), round(best_sim, 4)


def extent_compatibility(
    ext_a: tuple[float, float, float],
    ext_b: tuple[float, float, float],
) -> float:
    """Return rotation-invariant sorted 3D extent compatibility in [0.0, 1.0]."""
    sa = sorted(max(0.03, abs(float(v))) for v in ext_a)
    sb = sorted(max(0.03, abs(float(v))) for v in ext_b)
    return float(min(min(x, y) / max(x, y) for x, y in zip(sa, sb)))


def _site_position(events: Sequence[SiteEvent]) -> tuple[float, float, float]:
    seen = [e for e in events if e.state == "seen"]
    src = seen if seen else events
    return src[-1].position if src else (0.0, 0.0, 0.0)


def assess_site_identity(
    events_a: Sequence[SiteEvent],
    events_b: Sequence[SiteEvent],
    cue_a: AppearanceCue | None = None,
    cue_b: AppearanceCue | None = None,
    distractor_sim: float | None = None,
    gallery_a: Sequence[AppearanceCue] = (),
    gallery_b: Sequence[AppearanceCue] = (),
) -> IdentityVerdict:
    """Classify identity continuity across two site histories without speculative merging."""
    if not events_a or not events_b:
        return IdentityVerdict(
            state="uncertain_lookalike",
            confidence=0.0,
            is_proven=False,
            needs_disambiguation=True,
            distance_m=0.0,
            patch_mnn_frac=None,
            patch_mnn_sim=None,
            color_sim=None,
            extent_ratio=None,
            reasons=("missing_site_events",),
        )

    ord_a = sorted(events_a, key=lambda e: (e.ts, e.sequence))
    ord_b = sorted(events_b, key=lambda e: (e.ts, e.sequence))
    seen_a = [e for e in ord_a if e.state == "seen"]
    seen_b = [e for e in ord_b if e.state == "seen"]
    first_a = seen_a[0] if seen_a else ord_a[0]
    first_b = seen_b[0] if seen_b else ord_b[0]

    dist_m = round(math.dist(_site_position(ord_a), _site_position(ord_b)), 3)

    cues_a = [c for c in (gallery_a or ([cue_a] if cue_a is not None else [])) if c is not None]
    cues_b = [c for c in (gallery_b or ([cue_b] if cue_b is not None else [])) if c is not None]

    ext_vals = [
        extent_compatibility(ca.extent_m, cb.extent_m)
        for ca in cues_a if ca.extent_m
        for cb in cues_b if cb.extent_m
    ]
    ext_ratio: float | None = round(max(ext_vals), 4) if ext_vals else None

    color_vals = [
        bhattacharyya_sim(ca.lab_hist, cb.lab_hist)
        for ca in cues_a if ca.lab_hist is not None
        for cb in cues_b if cb.lab_hist is not None
    ]
    color_sim: float | None = round(max(color_vals), 4) if color_vals else None

    _, _, mnn_frac, mnn_sim = best_gallery_patch_match(cues_a, cues_b)

    # Identify earlier and later sites by first sighting clock.
    if (first_a.ts, first_a.sequence) <= (first_b.ts, first_b.sequence):
        earlier_events, later_first = ord_a, first_b
    else:
        earlier_events, later_first = ord_b, first_a

    # Returning to a site, or seeing a compatible surface there, does not prove simultaneous presence.
    different_sites = first_a.site != first_b.site
    shared_seen = {e.snapshot_id for e in seen_a} & {e.snapshot_id for e in seen_b}
    later_clock = (later_first.ts, later_first.sequence)
    if different_sites and shared_seen:
        return IdentityVerdict(
            state="distinct_co_visible",
            confidence=1.0,
            is_proven=True,
            needs_disambiguation=False,
            distance_m=dist_m,
            patch_mnn_frac=mnn_frac,
            patch_mnn_sim=mnn_sim,
            color_sim=color_sim,
            extent_ratio=ext_ratio,
            reasons=("co_visible_same_frame",),
        )

    # Depth extents cover the exposed patch, which can change with viewpoint or occlusion.
    if ext_ratio is not None and ext_ratio < 0.55:
        return IdentityVerdict(
            state="distinct_geometry",
            confidence=round(min(1.0, max(0.75, 1.0 - 0.5 * ext_ratio)), 3),
            is_proven=False,
            needs_disambiguation=True,
            distance_m=dist_m,
            patch_mnn_frac=mnn_frac,
            patch_mnn_sim=mnn_sim,
            color_sim=color_sim,
            extent_ratio=ext_ratio,
            reasons=("extent_mismatch",),
        )

    # 3. Appearance mismatch (colour histogram, explicit colour tag, or low patch correspondence).
    tags_a = {c.colour_tag for c in cues_a if c.colour_tag}
    tags_b = {c.colour_tag for c in cues_b if c.colour_tag}
    # A single-word hue tag can flip across viewpoints on multi-colored objects;
    # only enforce tag mismatch when no strongly compatible Lab histogram exists.
    tag_mismatch = bool(
        tags_a and tags_b and not (tags_a & tags_b)
        and (color_sim is None or color_sim < 0.72)
    )
    color_mismatch = color_sim is not None and color_sim < 0.50
    patch_mismatch = mnn_frac is not None and mnn_sim is not None and (mnn_frac < 0.20 or mnn_sim < 0.45)
    if tag_mismatch or color_mismatch or patch_mismatch:
        app_reasons: list[str] = []
        if tag_mismatch:
            app_reasons.append("colour_tag_mismatch")
        if color_mismatch:
            app_reasons.append("lab_hist_mismatch")
        if patch_mismatch:
            app_reasons.append("patch_mnn_mismatch")
        conf = 0.85 if tag_mismatch or color_mismatch else round(min(0.95, 1.0 - 0.5 * (mnn_frac or 0.0)), 3)
        return IdentityVerdict(
            state="distinct_appearance",
            confidence=conf,
            is_proven=False,
            needs_disambiguation=True,
            distance_m=dist_m,
            patch_mnn_frac=mnn_frac,
            patch_mnn_sim=mnn_sim,
            color_sim=color_sim,
            extent_ratio=ext_ratio,
            reasons=tuple(app_reasons),
        )

    # 4. Relocation candidate only with prior clearance AND strong discriminative patch evidence.
    last_support = next((
        e for e in reversed(earlier_events)
        if (e.ts, e.sequence) <= later_clock and e.state in {"seen", "surface", "clear", "appearance_changed"}
    ), None)
    cleared_before = bool(
        different_sites and seen_a and seen_b and last_support and last_support.state == "clear"
        and not any(e.state == "seen" and (e.ts, e.sequence) > later_clock for e in earlier_events)
    )
    patch_strength = None
    patch_cov = None
    if mnn_frac is not None and mnn_sim is not None:
        patch_cov = mnn_frac * mnn_sim
        if mnn_frac >= 0.45 and mnn_sim >= 0.65:
            patch_strength = (mnn_sim + mnn_frac) / 2
    margin_ok = distractor_sim is None or (patch_cov is not None and (patch_cov - float(distractor_sim)) >= 0.08)
    color_ok = color_sim is None or color_sim >= 0.72

    if cleared_before and patch_strength is not None and margin_ok and color_ok:
        rel_reasons = ["old_site_cleared", "patch_mnn_match"]
        if ext_ratio is not None:
            rel_reasons.append("extent_compatible")
        if distractor_sim is not None:
            rel_reasons.append("unique_vs_distractor")
        else:
            rel_reasons.append("no_distractor_margin_check")
        conf = round(min(0.95, patch_strength), 3)
        return IdentityVerdict(
            state="relocated_candidate",
            confidence=conf,
            is_proven=False,
            needs_disambiguation=(distractor_sim is None),
            distance_m=dist_m,
            patch_mnn_frac=mnn_frac,
            patch_mnn_sim=mnn_sim,
            color_sim=color_sim,
            extent_ratio=ext_ratio,
            reasons=tuple(rel_reasons),
        )

    unc_reasons: list[str] = []
    if not cleared_before:
        unc_reasons.append("old_site_not_cleared")
    if patch_strength is None:
        unc_reasons.append("insufficient_patch_evidence")
    if not margin_ok:
        unc_reasons.append("ambiguous_vs_distractor")
    if not color_ok:
        unc_reasons.append("weak_color_agreement")
    base_conf = float(mnn_sim) if mnn_sim is not None else (float(color_sim) if color_sim is not None else 0.5)
    return IdentityVerdict(
        state="uncertain_lookalike",
        confidence=round(min(0.65, base_conf), 3),
        is_proven=False,
        needs_disambiguation=True,
        distance_m=dist_m,
        patch_mnn_frac=mnn_frac,
        patch_mnn_sim=mnn_sim,
        color_sim=color_sim,
        extent_ratio=ext_ratio,
        reasons=tuple(unc_reasons) if unc_reasons else ("insufficient_identity_evidence",),
    )


AZIMUTH_BINS = 6


def observer_azimuth(observer_xy: tuple[float, float], object_xy: tuple[float, float]) -> float:
    """Return observer azimuth around the object in radians `[-pi, pi]`."""
    return math.atan2(float(observer_xy[1]) - float(object_xy[1]), float(observer_xy[0]) - float(object_xy[0]))


def azimuth_bin(
    observer_xy: tuple[float, float],
    object_xy: tuple[float, float],
    n_bins: int = AZIMUTH_BINS,
) -> int:
    """Quantize observer-to-object azimuth into `[0, n_bins - 1]`."""
    az = observer_azimuth(observer_xy, object_xy)
    norm = (az + math.pi) / math.tau
    return int(norm * n_bins) % n_bins


def _bin_center(az_bin: int, n_bins: int = AZIMUTH_BINS) -> float:
    return -math.pi + (float(az_bin) + 0.5) * (math.tau / float(n_bins))


@dataclass(slots=True)
class ViewPrototype:
    """Azimuth-bucketed appearance prototype retained per site across restarts."""

    site: str
    az_bin: int
    label: str
    observer_az: float
    cue: AppearanceCue
    snapshot_id: str = ""
    updated_ts: float = 0.0

    def to_row(self) -> dict[str, Any]:
        hist_bytes = (
            np.asarray(self.cue.lab_hist, dtype=np.float16).ravel().tobytes()
            if self.cue.lab_hist is not None and self.cue.lab_hist.size
            else None
        )
        patch_rows = 0
        patch_cols = 0
        patch_bytes = None
        if self.cue.patches is not None and self.cue.patches.ndim == 2 and self.cue.patches.shape[0] > 0:
            p16 = np.asarray(self.cue.patches, dtype=np.float16)
            patch_rows, patch_cols = int(p16.shape[0]), int(p16.shape[1])
            patch_bytes = p16.tobytes()
        return {
            "site": self.site,
            "az_bin": int(self.az_bin),
            "label": self.label,
            "colour": self.cue.colour_tag,
            "observer_az": float(self.observer_az),
            "extent_m": list(self.cue.extent_m) if self.cue.extent_m is not None else None,
            "lab_hist": hist_bytes,
            "patches": patch_bytes,
            "patch_rows": patch_rows,
            "patch_cols": patch_cols,
            "snapshot_id": self.snapshot_id,
            "updated_ts": float(self.updated_ts),
        }

    @classmethod
    def from_row(cls, row: Mapping[str, Any]) -> ViewPrototype:
        raw_hist = row.get("lab_hist")
        lab_hist = (
            np.frombuffer(bytes(raw_hist), dtype=np.float16).astype(np.float32).copy()
            if raw_hist
            else None
        )
        raw_patches = row.get("patches")
        rows = int(row.get("patch_rows") or 0)
        cols = int(row.get("patch_cols") or 0)
        patches = (
            np.frombuffer(bytes(raw_patches), dtype=np.float16).astype(np.float32).reshape(rows, cols).copy()
            if raw_patches and rows > 0 and cols > 0
            else None
        )
        raw_ext = row.get("extent_m")
        ext = tuple(float(v) for v in raw_ext) if raw_ext and len(raw_ext) == 3 else None
        return cls(
            site=str(row["site"]),
            az_bin=int(row["az_bin"]),
            label=str(row.get("label") or ""),
            observer_az=float(row.get("observer_az", 0.0)),
            cue=AppearanceCue(
                lab_hist=lab_hist,
                patches=patches,
                extent_m=ext,
                colour_tag=str(row.get("colour") or ""),
            ),
            snapshot_id=str(row.get("snapshot_id") or ""),
            updated_ts=float(row.get("updated_ts", 0.0)),
        )


class SitePrototypeBank:
    """Stores up to `AZIMUTH_BINS` multi-view appearance prototypes per object site."""

    def __init__(self, n_bins: int = AZIMUTH_BINS) -> None:
        self._n_bins = max(4, int(n_bins))
        self._by_site: dict[str, dict[int, ViewPrototype]] = {}

    def clear(self) -> None:
        self._by_site.clear()

    def observe(
        self,
        site: str,
        label: str,
        observer_xy: tuple[float, float],
        object_xy: tuple[float, float],
        cue: AppearanceCue,
        *,
        snapshot_id: str = "",
        ts: float = 0.0,
    ) -> ViewPrototype | None:
        """Insert or refresh the azimuth bucket prototype when descriptors are present."""
        if not site or (cue.lab_hist is None and cue.patches is None):
            return None
        az = observer_azimuth(observer_xy, object_xy)
        b = azimuth_bin(observer_xy, object_xy, self._n_bins)
        buckets = self._by_site.setdefault(site, {})
        existing = buckets.get(b)
        new_rows = int(cue.patches.shape[0]) if (cue.patches is not None and cue.patches.ndim == 2) else 0
        if existing is not None:
            old_rows = (
                int(existing.cue.patches.shape[0])
                if (existing.cue.patches is not None and existing.cue.patches.ndim == 2)
                else 0
            )
            if new_rows < old_rows and float(ts) <= existing.updated_ts:
                return None
        proto = ViewPrototype(
            site=site,
            az_bin=b,
            label=str(label or ""),
            observer_az=az,
            cue=AppearanceCue(
                lab_hist=cue.lab_hist.copy() if cue.lab_hist is not None else None,
                patches=cue.patches.copy() if cue.patches is not None else None,
                extent_m=cue.extent_m,
                colour_tag=cue.colour_tag,
            ),
            snapshot_id=str(snapshot_id or ""),
            updated_ts=float(ts),
        )
        buckets[b] = proto
        return proto

    def cues_for(self, site: str) -> list[AppearanceCue]:
        buckets = self._by_site.get(site)
        if not buckets:
            return []
        return [buckets[k].cue for k in sorted(buckets)]

    def bins_for(self, site: str) -> list[int]:
        buckets = self._by_site.get(site)
        return sorted(buckets) if buckets else []

    def observed_azimuths(self, site: str) -> list[float]:
        buckets = self._by_site.get(site)
        if not buckets:
            return []
        return [buckets[k].observer_az for k in sorted(buckets)]

    def unobserved_azimuths(self, site: str) -> list[float]:
        """Return empty-bucket azimuth centers ordered furthest from observed angles."""
        observed = self.observed_azimuths(site)
        occupied = set(self._by_site.get(site, ()))
        empty_bins = [b for b in range(self._n_bins) if b not in occupied]
        if not empty_bins:
            return []
        centers = [_bin_center(b, self._n_bins) for b in empty_bins]
        if not observed:
            return centers

        def _min_sep(ang: float) -> float:
            return min(abs(math.atan2(math.sin(ang - o), math.cos(ang - o))) for o in observed)

        centers.sort(key=_min_sep, reverse=True)
        return centers

    def to_rows(self, site: str = "") -> list[dict[str, Any]]:
        if site:
            buckets = self._by_site.get(site, {})
            return [buckets[k].to_row() for k in sorted(buckets)]
        return [
            proto.to_row()
            for s in sorted(self._by_site)
            for proto in (self._by_site[s][k] for k in sorted(self._by_site[s]))
        ]

    def load_rows(self, rows: Iterable[Mapping[str, Any]]) -> None:
        for row in rows:
            proto = ViewPrototype.from_row(row)
            self._by_site.setdefault(proto.site, {})[proto.az_bin] = proto
