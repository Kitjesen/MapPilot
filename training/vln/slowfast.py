"""LightNav-0.5 5-tier SlowFast history sampler and Qwen3.5 unified VLN prompt/token codec."""

from __future__ import annotations

import re
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from sim.tools.vln_sim.contracts import (
    DEFAULT_VIDEO_FPS,
    POS_AXIS_BINS,
    VALID_APOS_STATES,
    EmbodimentSpec,
    PointingLabel,
)
from training.vln.rvq import format_rvq_tokens, parse_rvq_tokens

DEFAULT_POSXY_AXIS_BINS = 100
QWEN35_ASSISTANT_PREFIX = "<|im_start|>assistant\n<think>\n\n</think>\n\n"

_STRUCTURAL_TOKENS = ("<apos>", "<opos>", "<rotl>", "<rotr>", "<pstop>", "<pwait>", "<novis>")
_APOS_POS_RE = re.compile(r"<apos>\s*<pos_(\d+)>\s*<pos_(\d+)>")
_APOS_STATE_RE = re.compile(r"<apos>\s*<(rotl|rotr|pstop|pwait)>")
_OPOS_POS_RE = re.compile(r"<opos>\s*<pos_(\d+)>\s*<pos_(\d+)>")
_OPOS_NOVIS_RE = re.compile(r"<opos>\s*<novis>")

_DEFAULT_SYSTEM_PROMPT = (
    "You are an embodied visual-language navigation policy. "
    "Observe the chronological multi-rate video history, respect your robot kinematics, "
    "and output affordance pointing (<apos>), object pointing (<opos>), "
    "and 3-level RVQ trajectory tokens (<act_l0_*><act_l1_*><act_l2_*>)."
)


@dataclass(frozen=True)
class SlowFastSegment:
    """One chronological video segment with uniform spatial pool factor."""

    tier: str
    frame_indices: tuple[int, ...]
    pool_factor: int
    relative_timestamps_s: tuple[float, ...]


@dataclass(frozen=True)
class ParsedActionOutput:
    """Structured LightNav-0.5 dual-channel pointing and RVQ token output."""

    pointing: PointingLabel
    rvq_codes: list[int] | None
    apos_bins: tuple[int, int] | None = None
    opos_bins: tuple[int, int] | None = None
    raw_text: str = ""


def _sample_even_pairs(lo: int, hi: int, max_pairs: int) -> list[int]:
    """Sample up to ``max_pairs`` non-overlapping adjacent pairs ``(i, i+1)`` spanning ``[lo, hi]``."""
    if hi < lo or max_pairs <= 0:
        return []
    span = hi - lo + 1
    if span == 1:
        return [lo, lo]
    n_pairs = min(max_pairs, span // 2)
    if n_pairs == 1:
        return [lo, lo + 1]

    max_start = hi - 1
    starts = np.rint(np.linspace(lo, max_start, n_pairs)).astype(np.int64).tolist()
    # Enforce strictly non-overlapping pairs (gap >= 2) while staying inside [lo, max_start].
    for i in range(1, n_pairs):
        if starts[i] < starts[i - 1] + 2:
            starts[i] = starts[i - 1] + 2
    for i in range(n_pairs - 2, -1, -1):
        if starts[i] > starts[i + 1] - 2:
            starts[i] = starts[i + 1] - 2

    out: list[int] = []
    for s in starts:
        out.extend((s, s + 1))
    return out


def sample_slowfast_history(
    current_idx: int,
    *,
    dt_s: float = 1.0 / DEFAULT_VIDEO_FPS,
    timestamps_s: Sequence[float] | None = None,
) -> list[SlowFastSegment]:
    """Sample LightNav-0.5 5-tier SlowFast history for frame ``current_idx``.

    Tiers by frame age ``age = current_idx - i``:
      - ``current``: age 0..1, ``pool_factor=1``
      - ``fast``: age 2..33, ``pool_factor=2``
      - ``mid``: age 34..89, burst pairs every 6 frames, ``pool_factor=2``
      - ``long``: age 90+, up to 14 evenly-spaced pairs, ``pool_factor=4``
      - ``anchor``: frames 0..1, ``pool_factor=4`` (omitted when denser tiers already cover frame 0)

    All returned segments are ordered oldest-first with even frame counts (``>= 2``)
    for Qwen3-VL / Qwen3.5 3D temporal patch compatibility.
    """
    t = int(current_idx)
    if t < 0:
        raise ValueError(f"current_idx must be >= 0, got {current_idx}")
    if dt_s <= 0.0:
        raise ValueError(f"dt_s must be positive, got {dt_s}")
    if timestamps_s is not None and len(timestamps_s) <= t:
        raise ValueError(f"timestamps_s length {len(timestamps_s)} <= current_idx {t}")

    # 1. current (age 0..1, pool 1)
    current_frames = [0, 0] if t == 0 else [t - 1, t]

    # 2. fast (age 2..33, pool 2)
    fast_frames: list[int] = []
    if t >= 2:
        fast_lo = max(0, t - 33)
        fast_hi = t - 2
        fast_frames = list(range(fast_lo, fast_hi + 1))
        if len(fast_frames) % 2 == 1:
            # Pad oldest edge so frame 0 is preserved and segment length stays even.
            fast_frames = [fast_frames[0], *fast_frames]

    # 3. mid (age 34..89, burst stride 6 pairs, pool 2)
    mid_frames: list[int] = []
    if t >= 34:
        mid_lo = max(0, t - 89)
        mid_hi = t - 34
        pairs_rev: list[tuple[int, int]] = []
        end = mid_hi
        while end - 1 >= mid_lo:
            pairs_rev.append((end - 1, end))
            end -= 6
        if pairs_rev:
            for a, b in reversed(pairs_rev):
                mid_frames.extend((a, b))
        else:
            # Single remaining frame at exact boundary t == 34 (mid_lo == mid_hi == 0).
            mid_frames = [mid_lo, mid_lo]

    # 4. long (age 90+, span 14 pairs, pool 4) — leave frames 0..1 for anchor.
    long_frames: list[int] = []
    if t >= 90:
        long_lo = 2
        long_hi = t - 90
        if mid_frames:
            long_hi = min(long_hi, mid_frames[0] - 1)
        long_frames = _sample_even_pairs(long_lo, long_hi, max_pairs=14)

    # 5. anchor (frames 0..1, pool 4) — only when frame 0 is not already covered by a denser tier.
    dense_segments = [
        ("long", long_frames, 4),
        ("mid", mid_frames, 2),
        ("fast", fast_frames, 2),
        ("current", current_frames, 1),
    ]
    covered: set[int] = set()
    min_dense = t
    for _, frames, _ in dense_segments:
        if frames:
            covered.update(frames)
            min_dense = min(min_dense, frames[0])

    anchor_frames: list[int] = []
    if 0 not in covered:
        if t >= 1 and 1 not in covered and 1 < min_dense:
            anchor_frames = [0, 1]
        else:
            anchor_frames = [0, 0]

    raw_segments = [("anchor", anchor_frames, 4), *dense_segments]
    t_now = float(timestamps_s[t]) if timestamps_s is not None else t * float(dt_s)
    segments: list[SlowFastSegment] = []
    for tier, frames, pool_factor in raw_segments:
        if not frames:
            continue
        if timestamps_s is not None:
            rel_ts = tuple(round(float(timestamps_s[i]) - t_now, 4) for i in frames)
        else:
            rel_ts = tuple(round((i - t) * float(dt_s), 4) for i in frames)
        segments.append(
            SlowFastSegment(
                tier=tier,
                frame_indices=tuple(frames),
                pool_factor=pool_factor,
                relative_timestamps_s=rel_ts,
            )
        )
    return segments


def quantize_axis(coord_1000: int, *, axis_bins: int = DEFAULT_POSXY_AXIS_BINS) -> int:
    """Quantize a ``0..999`` image axis coordinate into ``0..axis_bins-1``."""
    if axis_bins <= 0 or axis_bins > POS_AXIS_BINS:
        raise ValueError(f"axis_bins must be in [1, {POS_AXIS_BINS}], got {axis_bins}")
    clamped = max(0, min(POS_AXIS_BINS - 1, int(coord_1000)))
    return min(axis_bins - 1, (clamped * axis_bins) // POS_AXIS_BINS)


def dequantize_axis(bin_idx: int, *, axis_bins: int = DEFAULT_POSXY_AXIS_BINS) -> int:
    """Map an axis bin ``0..axis_bins-1`` back to bin center in ``0..999``."""
    if axis_bins <= 0 or axis_bins > POS_AXIS_BINS:
        raise ValueError(f"axis_bins must be in [1, {POS_AXIS_BINS}], got {axis_bins}")
    clamped = max(0, min(axis_bins - 1, int(bin_idx)))
    center = int(round((clamped + 0.5) * (POS_AXIS_BINS / float(axis_bins))))
    return max(0, min(POS_AXIS_BINS - 1, center))


def build_special_tokens(
    *,
    posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
    levels: Sequence[int] = (256, 256, 256),
) -> list[str]:
    """Return ordered list of LightNav-0.5 vocabulary expansion tokens."""
    if posxy_axis_bins <= 0 or posxy_axis_bins > POS_AXIS_BINS:
        raise ValueError(f"invalid posxy_axis_bins: {posxy_axis_bins}")
    tokens = list(_STRUCTURAL_TOKENS)
    tokens.extend(f"<pos_{i}>" for i in range(posxy_axis_bins))
    for lvl, size in enumerate(levels):
        tokens.extend(f"<act_l{lvl}_{c}>" for c in range(int(size)))
    return tokens


def build_embodiment_sentence(embodiment: EmbodimentSpec) -> str:
    """Format the LightNav-0.5 kinematic embodiment conditioning sentence."""
    return (
        f"Your body: a {embodiment.base_type} robot, "
        f"radius {embodiment.radius_m:.2f} m, height {embodiment.height_m:.2f} m, "
        f"max linear velocity {embodiment.max_lin_vel_mps:.2f} m/s, "
        f"max angular velocity {embodiment.max_ang_vel_radps:.2f} rad/s. "
        "Trajectory tokens are normalized by these limits."
    )


def build_prompt(
    instruction: str,
    embodiment: EmbodimentSpec,
    segments: Sequence[SlowFastSegment],
    *,
    system_prompt: str = _DEFAULT_SYSTEM_PROMPT,
) -> str:
    """Build Qwen3.5 ChatML prompt with SlowFast video slots and skip-CoT assistant prefix."""
    seg_lines: list[str] = []
    for seg in segments:
        t0 = seg.relative_timestamps_s[0]
        t1 = seg.relative_timestamps_s[-1]
        seg_lines.append(
            f"[{seg.tier} pool={seg.pool_factor} n={len(seg.frame_indices)} t={t0:.1f}..{t1:.1f}s]"
            "<|vision_start|><|video_pad|><|vision_end|>"
        )
    history_block = "\n".join(seg_lines)
    embod_sentence = build_embodiment_sentence(embodiment)
    user_body = (
        f"{history_block}\n"
        f"{embod_sentence}\n"
        f"Instruction: {instruction.strip()}"
    ).lstrip("\n")

    return (
        f"<|im_start|>system\n{system_prompt}<|im_end|>\n"
        f"<|im_start|>user\n{user_body}<|im_end|>\n"
        f"{QWEN35_ASSISTANT_PREFIX}"
    )


def format_target_tokens(
    pointing: PointingLabel,
    rvq_codes: Sequence[int],
    *,
    posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
) -> str:
    """Format dual-channel pointing + RVQ action target token string."""
    if pointing.apos_state is not None:
        apos_str = f"<apos><{pointing.apos_state}>"
    elif pointing.apos_xy is not None:
        ax = quantize_axis(pointing.apos_xy[0], axis_bins=posxy_axis_bins)
        ay = quantize_axis(pointing.apos_xy[1], axis_bins=posxy_axis_bins)
        apos_str = f"<apos><pos_{ax}><pos_{ay}>"
    else:
        apos_str = "<apos><pstop>"

    if pointing.opos_visible and pointing.opos_xy is not None:
        ox = quantize_axis(pointing.opos_xy[0], axis_bins=posxy_axis_bins)
        oy = quantize_axis(pointing.opos_xy[1], axis_bins=posxy_axis_bins)
        opos_str = f"<opos><pos_{ox}><pos_{oy}>"
    else:
        opos_str = "<opos><novis>"

    act_str = format_rvq_tokens(rvq_codes)
    return f"{apos_str}{opos_str}{act_str}"


def parse_model_output(
    text: str,
    *,
    posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
    levels: Sequence[int] | None = None,
    num_levels: int = 3,
) -> ParsedActionOutput:
    """Parse generated assistant text back into ``PointingLabel`` and RVQ codes."""
    raw = str(text or "")
    # Strip optional skip-CoT or reasoning wrapper before token extraction.
    body = raw.split("</think>", 1)[-1]
    body = body.replace("<|im_end|>", "").strip()

    apos_xy: tuple[int, int] | None = None
    apos_state: str | None = None
    apos_bins: tuple[int, int] | None = None
    m_apos_pos = _APOS_POS_RE.search(body)
    if m_apos_pos:
        bx, by = int(m_apos_pos.group(1)), int(m_apos_pos.group(2))
        if 0 <= bx < posxy_axis_bins and 0 <= by < posxy_axis_bins:
            apos_bins = (bx, by)
            apos_xy = (
                dequantize_axis(bx, axis_bins=posxy_axis_bins),
                dequantize_axis(by, axis_bins=posxy_axis_bins),
            )
    else:
        m_apos_state = _APOS_STATE_RE.search(body)
        if m_apos_state and m_apos_state.group(1) in VALID_APOS_STATES:
            apos_state = m_apos_state.group(1)

    opos_xy: tuple[int, int] | None = None
    opos_visible = False
    opos_bins: tuple[int, int] | None = None
    m_opos_pos = _OPOS_POS_RE.search(body)
    if m_opos_pos:
        bx, by = int(m_opos_pos.group(1)), int(m_opos_pos.group(2))
        if 0 <= bx < posxy_axis_bins and 0 <= by < posxy_axis_bins:
            opos_bins = (bx, by)
            opos_xy = (
                dequantize_axis(bx, axis_bins=posxy_axis_bins),
                dequantize_axis(by, axis_bins=posxy_axis_bins),
            )
            opos_visible = True
    elif _OPOS_NOVIS_RE.search(body):
        opos_visible = False

    rvq_codes = parse_rvq_tokens(body, levels=levels, num_levels=num_levels)
    pointing = PointingLabel(
        apos_xy=apos_xy,
        apos_state=apos_state,
        opos_xy=opos_xy,
        opos_visible=opos_visible,
    )
    return ParsedActionOutput(
        pointing=pointing,
        rvq_codes=rvq_codes,
        apos_bins=apos_bins,
        opos_bins=opos_bins,
        raw_text=raw,
    )
