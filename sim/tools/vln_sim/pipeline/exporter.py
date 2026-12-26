"""OS-agnostic sharded tar exporter and visual QA contact sheet renderer."""

from __future__ import annotations

import io
import json
import math
import tarfile
from collections.abc import Sequence
from pathlib import Path, PurePosixPath
from typing import Any

import cv2
import numpy as np
from sim.tools.vln_sim.contracts import (
    POS_AXIS_BINS,
    VLNEpisodeRecord,
    VLNFrameSample,
)

DEFAULT_MAX_EPISODES_PER_SHARD = 100
DEFAULT_MAX_SHARD_BYTES = 512 * 1024 * 1024


def _posix_arcname(*parts: str) -> str:
    cleaned = [p.replace("\\", "/").strip("/") for p in parts if p]
    arc = PurePosixPath(*cleaned).as_posix()
    if "\\" in arc or arc.startswith("/") or ".." in PurePosixPath(arc).parts:
        raise ValueError(f"unsafe archive path: {arc!r}")
    return arc


def _make_tarinfo(arcname: str, size: int) -> tarfile.TarInfo:
    info = tarfile.TarInfo(name=arcname)
    info.size = int(size)
    info.mode = 0o644
    info.uid = 0
    info.gid = 0
    info.uname = ""
    info.gname = ""
    info.mtime = 0
    return info


def _resolve_frame_file(
    frames_root: Path | None,
    episode_id: str,
    relpath: str,
    fallback_name: str,
) -> Path:
    if frames_root is None:
        raise FileNotFoundError(f"frames_root is required to resolve {relpath!r}")
    candidates = (
        frames_root / episode_id / relpath,
        frames_root / relpath,
        frames_root / episode_id / fallback_name,
        frames_root / fallback_name,
    )
    for cand in candidates:
        if cand.is_file():
            return cand
    raise FileNotFoundError(
        f"missing frame asset for episode {episode_id!r}: tried {[str(c) for c in candidates]}"
    )


def compute_opos_visible_ratio(episode: VLNEpisodeRecord) -> float:
    """Return fraction of frames in an episode where opos_visible is True."""
    if not episode.frames:
        return 0.0
    visible = sum(1 for f in episode.frames if f.pointing.opos_visible)
    return float(visible) / float(len(episode.frames))


class ShardedDatasetExporter:
    """Stream VLN episodes into POSIX-safe sharded .tar archives + index.jsonl."""

    def __init__(
        self,
        out_dir: str | Path,
        *,
        max_episodes_per_shard: int = DEFAULT_MAX_EPISODES_PER_SHARD,
        max_shard_bytes: int = DEFAULT_MAX_SHARD_BYTES,
    ) -> None:
        if max_episodes_per_shard <= 0 or max_shard_bytes <= 0:
            raise ValueError("max_episodes_per_shard and max_shard_bytes must be positive")
        self.out_dir = Path(out_dir).resolve()
        self.shards_dir = self.out_dir / "shards"
        self.index_path = self.out_dir / "index.jsonl"
        self.max_episodes_per_shard = int(max_episodes_per_shard)
        self.max_shard_bytes = int(max_shard_bytes)

        self.shards_dir.mkdir(parents=True, exist_ok=True)
        self._shard_idx = -1
        self._tar: tarfile.TarFile | None = None
        self._shard_rel = ""
        self._shard_episodes = 0
        self._shard_bytes = 0
        self._shard_paths: list[str] = []
        self._index_records: list[dict[str, Any]] = []
        self._index_fh = self.index_path.open("w", encoding="utf-8", newline="\n")

    def __enter__(self) -> ShardedDatasetExporter:
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()

    def _rotate_if_needed(self) -> None:
        need_new = (
            self._tar is None
            or self._shard_episodes >= self.max_episodes_per_shard
            or self._shard_bytes >= self.max_shard_bytes
        )
        if not need_new:
            return
        if self._tar is not None:
            self._tar.close()
        self._shard_idx += 1
        shard_name = f"shard_{self._shard_idx:05d}.tar"
        self._shard_rel = f"shards/{shard_name}"
        shard_path = self.shards_dir / shard_name
        self._tar = tarfile.open(shard_path, mode="w", format=tarfile.PAX_FORMAT)
        self._shard_episodes = 0
        self._shard_bytes = 0
        self._shard_paths.append(self._shard_rel)

    def _write_file(self, src_path: Path, arcname: str) -> int:
        assert self._tar is not None
        size = src_path.stat().st_size
        info = _make_tarinfo(arcname, size)
        with src_path.open("rb") as fh:
            self._tar.addfile(info, fh)
        return size

    def add_episode(
        self,
        episode: VLNEpisodeRecord,
        *,
        frames_root: Path | None = None,
        rgb_files: Sequence[Path] | None = None,
        depth_files: Sequence[Path | None] | None = None,
    ) -> dict[str, Any]:
        """Write one episode + its frame images to the active shard and append to index.jsonl."""
        n_frames = len(episode.frames)
        if rgb_files is not None and len(rgb_files) != n_frames:
            raise ValueError(f"rgb_files length {len(rgb_files)} != frames {n_frames}")
        if depth_files is not None and len(depth_files) != n_frames:
            raise ValueError(f"depth_files length {len(depth_files)} != frames {n_frames}")

        # Resolve all source media before touching the tar archive so failures stay atomic.
        resolved_rgb: list[tuple[Path, str]] = []
        resolved_dep: list[tuple[Path, str]] = []
        for idx, frame in enumerate(episode.frames):
            rgb_src = (
                Path(rgb_files[idx])
                if rgb_files is not None
                else _resolve_frame_file(
                    frames_root,
                    episode.episode_id,
                    frame.rgb_relpath,
                    f"rgb_{frame.frame_idx:06d}.jpg",
                )
            )
            if not rgb_src.is_file():
                raise FileNotFoundError(f"RGB frame missing: {rgb_src}")
            resolved_rgb.append((rgb_src, _posix_arcname(episode.episode_id, frame.rgb_relpath)))

            if frame.depth_relpath is not None:
                dep_candidate = depth_files[idx] if depth_files is not None else None
                dep_src = (
                    Path(dep_candidate)
                    if dep_candidate is not None
                    else _resolve_frame_file(
                        frames_root,
                        episode.episode_id,
                        frame.depth_relpath,
                        f"depth_{frame.frame_idx:06d}.png",
                    )
                )
                if not dep_src.is_file():
                    raise FileNotFoundError(f"depth frame missing: {dep_src}")
                resolved_dep.append(
                    (dep_src, _posix_arcname(episode.episode_id, frame.depth_relpath))
                )

        self._rotate_if_needed()
        assert self._tar is not None

        ep_bytes = (
            json.dumps(episode.to_dict(), ensure_ascii=False, indent=2) + "\n"
        ).encode("utf-8")
        ep_arc = _posix_arcname(episode.episode_id, "episode.json")
        self._tar.addfile(_make_tarinfo(ep_arc, len(ep_bytes)), io.BytesIO(ep_bytes))
        written_bytes = len(ep_bytes)

        for src_path, arcname in resolved_rgb:
            written_bytes += self._write_file(src_path, arcname)
        for src_path, arcname in resolved_dep:
            written_bytes += self._write_file(src_path, arcname)

        self._shard_episodes += 1
        self._shard_bytes += written_bytes

        record: dict[str, Any] = {
            "episode_id": episode.episode_id,
            "shard": self._shard_rel,
            "world_id": episode.world_id,
            "seed": int(episode.seed),
            "task_type": episode.task_type,
            "num_frames": n_frames,
            "detour_applied": bool(episode.detour_applied),
            "opos_visible_ratio": round(compute_opos_visible_ratio(episode), 4),
            "instruction": episode.instruction,
            "instruction_zh": episode.instruction_zh,
        }
        self._index_fh.write(json.dumps(record, ensure_ascii=False) + "\n")
        self._index_fh.flush()
        self._index_records.append(record)
        return record

    @property
    def shards(self) -> tuple[str, ...]:
        return tuple(self._shard_paths)

    @property
    def records(self) -> tuple[dict[str, Any], ...]:
        return tuple(self._index_records)

    def close(self) -> None:
        if self._tar is not None:
            self._tar.close()
            self._tar = None
        if self._index_fh is not None and not self._index_fh.closed:
            self._index_fh.close()


def export_episodes_to_shards(
    episodes: Sequence[VLNEpisodeRecord],
    frames_root: Path,
    out_dir: str | Path,
    *,
    max_episodes_per_shard: int = DEFAULT_MAX_EPISODES_PER_SHARD,
    max_shard_bytes: int = DEFAULT_MAX_SHARD_BYTES,
) -> list[dict[str, Any]]:
    """Batch-export a list of episodes with images under frames_root into sharded tars."""
    with ShardedDatasetExporter(
        out_dir,
        max_episodes_per_shard=max_episodes_per_shard,
        max_shard_bytes=max_shard_bytes,
    ) as exporter:
        for ep in episodes:
            exporter.add_episode(ep, frames_root=frames_root)
        return list(exporter.records)


def read_episode_from_shard(shard_path: str | Path, episode_id: str) -> VLNEpisodeRecord:
    """Read and deserialize one VLNEpisodeRecord from a sharded .tar archive."""
    arc = _posix_arcname(episode_id, "episode.json")
    with tarfile.open(Path(shard_path), mode="r") as tf:
        fh = tf.extractfile(arc)
        if fh is None:
            raise KeyError(f"{arc!r} not found in {shard_path}")
        payload = json.loads(fh.read().decode("utf-8"))
    return VLNEpisodeRecord.from_dict(payload)


def _select_qa_indices(frames: Sequence[VLNFrameSample], max_tiles: int) -> list[int]:
    n = len(frames)
    k = max(1, min(int(max_tiles), n))
    if k == 1:
        return [0]
    idxs = sorted({int(round(i * (n - 1) / (k - 1))) for i in range(k)})
    # Ensure at least one opos_visible frame is shown when available in the episode.
    if not any(frames[i].pointing.opos_visible for i in idxs):
        vis_idxs = [i for i, f in enumerate(frames) if f.pointing.opos_visible]
        if vis_idxs and len(idxs) >= 3:
            target_idx = vis_idxs[len(vis_idxs) // 2]
            interior = idxs[1:-1]
            replace_pos = 1 + int(np.argmin([abs(i - target_idx) for i in interior]))
            idxs[replace_pos] = target_idx
            idxs = sorted(set(idxs))
    return idxs


def _norm1000_to_px(pt: tuple[int, int], width: int, height: int) -> tuple[int, int]:
    u = int(round(((float(pt[0]) + 0.5) / float(POS_AXIS_BINS)) * float(width)))
    v = int(round(((float(pt[1]) + 0.5) / float(POS_AXIS_BINS)) * float(height)))
    return max(0, min(width - 1, u)), max(0, min(height - 1, v))


def _ascii_snippet(text: str, max_chars: int) -> str:
    clean = "".join(ch if 32 <= ord(ch) < 127 else " " for ch in text).strip()
    if len(clean) <= max_chars:
        return clean
    return clean[: max(1, max_chars - 3)].rstrip() + "..."


def _draw_qa_tile(
    frame: VLNFrameSample,
    bgr: np.ndarray,
    tile_w: int,
    tile_h: int,
    caption_h: int,
) -> np.ndarray:
    img = (
        cv2.resize(bgr, (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        if (bgr.shape[1], bgr.shape[0]) != (tile_w, tile_h)
        else bgr.copy()
    )
    pt = frame.pointing

    # Green circle for apos_xy, or prominent state badge for rotl/rotr/pstop/pwait.
    if pt.apos_xy is not None:
        ax, ay = _norm1000_to_px(pt.apos_xy, tile_w, tile_h)
        cv2.circle(img, (ax, ay), 10, (30, 235, 45), 2, cv2.LINE_AA)
        cv2.circle(img, (ax, ay), 3, (30, 235, 45), -1, cv2.LINE_AA)
        apos_tag = f"({pt.apos_xy[0]},{pt.apos_xy[1]})"
    elif pt.apos_state is not None:
        badge = f"APOS:{pt.apos_state.upper()}"
        cv2.rectangle(img, (8, 8), (138, 34), (18, 24, 28), -1)
        cv2.rectangle(img, (8, 8), (138, 34), (40, 230, 60), 1)
        cv2.putText(
            img, badge, (14, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (60, 245, 90), 1, cv2.LINE_AA
        )
        apos_tag = pt.apos_state
    else:
        apos_tag = "none"

    # Red crosshair for opos_xy when visible after Z-buffer check.
    if pt.opos_visible and pt.opos_xy is not None:
        ox, oy = _norm1000_to_px(pt.opos_xy, tile_w, tile_h)
        arm = 13
        red = (35, 35, 245)
        cv2.line(img, (ox - arm, oy), (ox + arm, oy), red, 2, cv2.LINE_AA)
        cv2.line(img, (ox, oy - arm), (ox, oy + arm), red, 2, cv2.LINE_AA)
        cv2.circle(img, (ox, oy), 5, red, 1, cv2.LINE_AA)
        opos_tag = f"VIS({pt.opos_xy[0]},{pt.opos_xy[1]})"
    else:
        opos_tag = "HID"

    tile = np.full((tile_h + caption_h, tile_w, 3), 24, dtype=np.uint8)
    tile[:tile_h] = img
    stop_color = (60, 175, 255) if frame.is_stop else (220, 225, 230)
    caption = f"f={frame.frame_idx:03d} stop={int(frame.is_stop)} apos={apos_tag} opos={opos_tag}"
    cv2.putText(
        tile,
        _ascii_snippet(caption, max(24, tile_w // 7)),
        (6, tile_h + caption_h - 8),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        stop_color,
        1,
        cv2.LINE_AA,
    )
    return tile


def render_qa_contact_sheet(
    episode: VLNEpisodeRecord,
    frames_root: Path,
    out_png: Path,
    max_tiles: int = 8,
) -> Path:
    """Render a grid QA PNG overlaying green apos circle and red opos crosshair."""
    idxs = _select_qa_indices(episode.frames, max_tiles)
    loaded: list[tuple[VLNFrameSample, np.ndarray]] = []
    for idx in idxs:
        frame = episode.frames[idx]
        img_path = _resolve_frame_file(
            Path(frames_root),
            episode.episode_id,
            frame.rgb_relpath,
            f"rgb_{frame.frame_idx:06d}.jpg",
        )
        bgr = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError(f"failed to decode RGB image: {img_path}")
        loaded.append((frame, bgr))

    raw_h, raw_w = loaded[0][1].shape[:2]
    tile_w = min(480, int(raw_w))
    tile_h = max(120, int(round(raw_h * (float(tile_w) / float(raw_w)))))
    caption_h = 26
    header_h = 52
    pad = 6

    cols = min(4, len(loaded))
    rows = int(math.ceil(len(loaded) / float(cols)))
    cell_h = tile_h + caption_h
    canvas_w = cols * tile_w + (cols + 1) * pad
    canvas_h = header_h + rows * cell_h + (rows + 1) * pad
    canvas = np.full((canvas_h, canvas_w, 3), 16, dtype=np.uint8)

    opos_ratio = compute_opos_visible_ratio(episode)
    line1 = (
        f"{episode.episode_id} | {episode.world_id} | {episode.task_type} "
        f"| detour={int(episode.detour_applied)} | opos_vis={opos_ratio:.0%} "
        f"| GREEN=apos RED=opos"
    )
    line2 = f"Instr: {_ascii_snippet(episode.instruction, max(48, canvas_w // 8))}"
    cv2.putText(
        canvas,
        _ascii_snippet(line1, max(48, canvas_w // 8)),
        (10, 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.50,
        (235, 240, 245),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        line2,
        (10, 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.46,
        (165, 225, 175),
        1,
        cv2.LINE_AA,
    )

    for slot, (frame, bgr) in enumerate(loaded):
        r, c = divmod(slot, cols)
        y0 = header_h + pad + r * (cell_h + pad)
        x0 = pad + c * (tile_w + pad)
        tile = _draw_qa_tile(frame, bgr, tile_w, tile_h, caption_h)
        canvas[y0 : y0 + cell_h, x0 : x0 + tile_w] = tile

    out_path = Path(out_png)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(out_path), canvas):
        raise OSError(f"failed to write QA contact sheet: {out_path}")
    return out_path
