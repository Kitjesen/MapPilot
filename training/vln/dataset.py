"""Zero-torch shard reader and lazy PyTorch dataset for LingTu VLN tar shards.

Reads ``shards/*.tar`` + ``index.jsonl`` produced by ``sim.tools.vln_sim.pipeline.exporter``
and yields ``(prompt_text, target_text, segment_frame_paths, segment_pool_factors, metadata)``
tuples ready for Qwen3.5 / Qwen3-VL multimodal SFT collators.
"""

from __future__ import annotations

import io
import json
import posixpath
import shutil
import tarfile
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from sim.tools.vln_sim.contracts import VLNEpisodeRecord
from training.vln.rvq import RVQTokenizer
from training.vln.slowfast import (
    DEFAULT_POSXY_AXIS_BINS,
    build_prompt,
    format_target_tokens,
    sample_slowfast_history,
)

try:
    from torch.utils.data import Dataset as _TorchDatasetBase
except ImportError:
    _TorchDatasetBase = object


SampleTuple = tuple[str, str, list[list[str]], list[int], dict[str, Any]]

_SHARD_PATH_KEYS = ("shard_relpath", "shard_path", "shard", "tar_path", "tar_relpath")
_MEMBER_KEYS = ("record_member", "episode_member", "episode_json", "json_member", "member")


def _clean_member(name: str) -> str:
    return posixpath.normpath(name.replace("\\", "/")).lstrip("./")


def _resolve_root_and_index(dataset_dir: Path) -> tuple[Path, Path | None]:
    base = Path(dataset_dir)
    if (base / "index.jsonl").is_file():
        return base, base / "index.jsonl"
    if base.name == "shards" and (base.parent / "index.jsonl").is_file():
        return base.parent, base.parent / "index.jsonl"
    return (base.parent if base.name == "shards" else base), None


def _resolve_shard_file(root_dir: Path, raw_shard: str) -> tuple[Path, str]:
    rel_posix = _clean_member(raw_shard)
    direct = root_dir / rel_posix
    if direct.is_file():
        return direct, rel_posix
    under_shards = root_dir / "shards" / Path(rel_posix).name
    if under_shards.is_file():
        return under_shards, f"shards/{under_shards.name}"
    raise FileNotFoundError(f"shard tar not found for {raw_shard!r} under {root_dir}")


def _resolve_frame_member(
    episode_id: str,
    ep_prefix: str,
    rgb_relpath: str,
    member_set: set[str],
) -> str:
    rel = _clean_member(rgb_relpath)
    candidates: list[str] = []
    if ep_prefix and not rel.startswith(f"{ep_prefix}/"):
        candidates.append(f"{ep_prefix}/{rel}")
    candidates.append(rel)
    if episode_id and not rel.startswith(f"{episode_id}/"):
        candidates.append(f"{episode_id}/{rel}")
    for cand in candidates:
        if cand in member_set:
            return cand
    return candidates[0]


@dataclass(frozen=True)
class IndexedEpisode:
    """In-memory handle to one episode record inside a tar shard."""

    shard_relpath: str
    record_member: str
    record: VLNEpisodeRecord
    frame_members: tuple[str, ...]


class _TarPool:
    """Bounded cache of open read-only TarFile handles for fast random frame reads."""

    def __init__(self, max_open: int = 8) -> None:
        self._max_open = max(1, int(max_open))
        self._handles: dict[Path, tarfile.TarFile] = {}
        self._order: list[Path] = []

    def get(self, tar_path: Path) -> tarfile.TarFile:
        key = tar_path.resolve()
        tf = self._handles.get(key)
        if tf is not None:
            return tf
        while len(self._order) >= self._max_open:
            evict = self._order.pop(0)
            old = self._handles.pop(evict, None)
            if old is not None:
                old.close()
        tf = tarfile.open(key, mode="r")
        self._handles[key] = tf
        self._order.append(key)
        return tf

    def close(self) -> None:
        for tf in self._handles.values():
            tf.close()
        self._handles.clear()
        self._order.clear()


def read_frame_bytes(
    dataset_dir: Path,
    frame_ref: str,
    *,
    tar_pool: _TarPool | None = None,
) -> bytes:
    """Read raw JPEG/PNG bytes from a ``<shard.tar>::<member>`` or plain relative path."""
    root_dir, _ = _resolve_root_and_index(dataset_dir)
    if "::" in frame_ref:
        shard_rel, member_name = frame_ref.split("::", 1)
        tar_path, _ = _resolve_shard_file(root_dir, shard_rel)
        if tar_pool is not None:
            tf = tar_pool.get(tar_path)
            extracted = tf.extractfile(member_name)
            if extracted is None:
                raise FileNotFoundError(f"tar member {member_name!r} missing in {tar_path}")
            return extracted.read()
        with tarfile.open(tar_path, mode="r") as tf:
            extracted = tf.extractfile(member_name)
            if extracted is None:
                raise FileNotFoundError(f"tar member {member_name!r} missing in {tar_path}")
            return extracted.read()
    return (root_dir / frame_ref).read_bytes()


def read_frame_pil(dataset_dir: Path, frame_ref: str, *, tar_pool: _TarPool | None = None) -> Any:
    """Decode a tar-backed frame reference into a PIL RGB image."""
    from PIL import Image

    raw = read_frame_bytes(dataset_dir, frame_ref, tar_pool=tar_pool)
    with Image.open(io.BytesIO(raw)) as img:
        return img.convert("RGB")


def load_shard_episodes(dataset_dir: Path) -> list[IndexedEpisode]:
    """Load all ``VLNEpisodeRecord`` entries from ``index.jsonl`` + ``shards/*.tar``."""
    root_dir, index_path = _resolve_root_and_index(dataset_dir)
    shard_to_members: dict[Path, tuple[str, list[str | None]]] = {}

    if index_path is not None:
        for line_no, raw_line in enumerate(
            index_path.read_text(encoding="utf-8").splitlines(), start=1
        ):
            line = raw_line.strip()
            if not line:
                continue
            entry = json.loads(line)
            shard_val = next((entry.get(k) for k in _SHARD_PATH_KEYS if entry.get(k)), None)
            if not shard_val:
                raise ValueError(f"index.jsonl line {line_no} missing shard path key")
            tar_path, shard_rel = _resolve_shard_file(root_dir, str(shard_val))
            member_val = next((entry.get(k) for k in _MEMBER_KEYS if entry.get(k)), None)
            if member_val is None and entry.get("episode_id"):
                member_val = str(entry["episode_id"])
            bucket = shard_to_members.setdefault(tar_path, (shard_rel, []))
            bucket[1].append(None if member_val is None else _clean_member(str(member_val)))
    else:
        shards_dir = root_dir / "shards"
        search_dir = shards_dir if shards_dir.is_dir() else root_dir
        for tar_path in sorted(search_dir.glob("*.tar")):
            rel = tar_path.relative_to(root_dir).as_posix()
            shard_to_members[tar_path] = (rel, [])

    episodes: list[IndexedEpisode] = []
    for tar_path, (shard_rel, hints) in shard_to_members.items():
        with tarfile.open(tar_path, mode="r") as tf:
            all_names = [_clean_member(m.name) for m in tf.getmembers() if m.isfile()]
            member_set = set(all_names)
            raw_by_clean = {_clean_member(m.name): m for m in tf.getmembers() if m.isfile()}

            json_members: list[str] = []
            if hints:
                seen: set[str] = set()
                for hint in hints:
                    chosen: str | None = None
                    if hint and hint in member_set and hint.endswith(".json"):
                        chosen = hint
                    elif hint:
                        for cand in (f"{hint}/episode.json", f"{hint}.json"):
                            if cand in member_set:
                                chosen = cand
                                break
                    if chosen and chosen not in seen:
                        json_members.append(chosen)
                        seen.add(chosen)
            else:
                json_members = [
                    n for n in sorted(all_names) if n.endswith("/episode.json") or n.endswith(".json")
                ]

            for ep_member in json_members:
                extracted = tf.extractfile(raw_by_clean[ep_member])
                if extracted is None:
                    continue
                payload = json.loads(extracted.read().decode("utf-8"))
                if "frames" not in payload or "episode_id" not in payload:
                    continue
                record = VLNEpisodeRecord.from_dict(payload)
                ep_prefix = posixpath.dirname(ep_member)
                frame_members = tuple(
                    _resolve_frame_member(record.episode_id, ep_prefix, f.rgb_relpath, member_set)
                    for f in record.frames
                )
                episodes.append(
                    IndexedEpisode(
                        shard_relpath=shard_rel,
                        record_member=ep_member,
                        record=record,
                        frame_members=frame_members,
                    )
                )
    return episodes


class VLNShardDataset:
    """Pure-Python/NumPy map-style dataset over sharded VLN tar archives."""

    def __init__(
        self,
        dataset_dir: Path,
        rvq: RVQTokenizer,
        *,
        posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
        frame_stride: int = 1,
        prefer_zh: bool = False,
    ) -> None:
        if frame_stride < 1:
            raise ValueError(f"frame_stride must be >= 1, got {frame_stride}")
        self.dataset_dir, _ = _resolve_root_and_index(Path(dataset_dir))
        self.rvq = rvq
        self.posxy_axis_bins = int(posxy_axis_bins)
        self.frame_stride = int(frame_stride)
        self.prefer_zh = bool(prefer_zh)
        self.episodes: list[IndexedEpisode] = load_shard_episodes(self.dataset_dir)
        self._index: list[tuple[int, int]] = [
            (ep_idx, frame_idx)
            for ep_idx, ep in enumerate(self.episodes)
            for frame_idx in range(0, len(ep.record.frames), self.frame_stride)
        ]

    def __len__(self) -> int:
        return len(self._index)

    def __getitem__(self, idx: int) -> SampleTuple:
        ep_idx, f_idx = self._index[idx]
        ep = self.episodes[ep_idx]
        rec = ep.record
        frame = rec.frames[f_idx]

        timestamps = [f.timestamp_s for f in rec.frames]
        segments = sample_slowfast_history(f_idx, dt_s=rec.dt_s, timestamps_s=timestamps)

        instruction = rec.instruction_zh if (self.prefer_zh and rec.instruction_zh) else rec.instruction
        prompt_text = build_prompt(instruction, rec.embodiment, segments)

        waypoints = np.asarray(frame.se2_waypoints, dtype=np.float64)
        codes = self.rvq.encode(waypoints, is_stop=frame.is_stop, prior=rec.embodiment)
        target_text = format_target_tokens(
            frame.pointing, codes, posxy_axis_bins=self.posxy_axis_bins
        )

        seg_paths = [
            [f"{ep.shard_relpath}::{ep.frame_members[i]}" for i in seg.frame_indices]
            for seg in segments
        ]
        seg_pools = [seg.pool_factor for seg in segments]
        metadata: dict[str, Any] = {
            "episode_id": rec.episode_id,
            "world_id": rec.world_id,
            "seed": rec.seed,
            "task_type": rec.task_type,
            "frame_idx": frame.frame_idx,
            "timestamp_s": frame.timestamp_s,
            "is_stop": frame.is_stop,
            "rvq_codes": codes,
            "detour_applied": rec.detour_applied,
            "shard_relpath": ep.shard_relpath,
            "embodiment": rec.embodiment.to_dict(),
        }
        return prompt_text, target_text, seg_paths, seg_pools, metadata

    def __iter__(self) -> Iterator[SampleTuple]:
        for idx in range(len(self)):
            yield self[idx]

    def summary(self) -> dict[str, Any]:
        return {
            "dataset_dir": self.dataset_dir.as_posix(),
            "num_episodes": len(self.episodes),
            "num_samples": len(self),
            "frame_stride": self.frame_stride,
            "task_types": sorted({e.record.task_type for e in self.episodes}),
            "worlds": sorted({e.record.world_id for e in self.episodes}),
        }


def iter_vln_samples(
    dataset_dir: Path,
    rvq: RVQTokenizer,
    *,
    posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
    frame_stride: int = 1,
    prefer_zh: bool = False,
) -> Iterator[SampleTuple]:
    """Stream ``(prompt_text, target_text, segment_frame_paths, segment_pool_factors, metadata)``."""
    yield from VLNShardDataset(
        dataset_dir,
        rvq,
        posxy_axis_bins=posxy_axis_bins,
        frame_stride=frame_stride,
        prefer_zh=prefer_zh,
    )


class VLNTorchDataset(_TorchDatasetBase):
    """Map-style dataset for PyTorch ``DataLoader`` (torch imported lazily at module load)."""

    def __init__(
        self,
        dataset_dir: Path,
        rvq: RVQTokenizer,
        *,
        posxy_axis_bins: int = DEFAULT_POSXY_AXIS_BINS,
        frame_stride: int = 1,
        prefer_zh: bool = False,
        load_images: bool = False,
    ) -> None:
        self._inner = VLNShardDataset(
            dataset_dir,
            rvq,
            posxy_axis_bins=posxy_axis_bins,
            frame_stride=frame_stride,
            prefer_zh=prefer_zh,
        )
        self._load_images = bool(load_images)
        self._tar_pool = _TarPool(max_open=8)

    def __len__(self) -> int:
        return len(self._inner)

    def __getitem__(self, idx: int) -> SampleTuple | dict[str, Any]:
        prompt, target, seg_paths, seg_pools, meta = self._inner[idx]
        if not self._load_images:
            return prompt, target, seg_paths, seg_pools, meta
        seg_images = [
            [read_frame_pil(self._inner.dataset_dir, ref, tar_pool=self._tar_pool) for ref in seg]
            for seg in seg_paths
        ]
        return {
            "prompt_text": prompt,
            "target_text": target,
            "segment_images": seg_images,
            "segment_frame_paths": seg_paths,
            "segment_pool_factors": seg_pools,
            "metadata": meta,
        }

    def close(self) -> None:
        self._tar_pool.close()


def merge_shard_datasets(source_dirs: Sequence[Path], output_dir: Path) -> dict[str, Any]:
    """Merge multiple ``shards/*.tar`` + ``index.jsonl`` directories into one portable dataset."""
    out_root = Path(output_dir)
    out_shards = out_root / "shards"
    out_shards.mkdir(parents=True, exist_ok=True)

    merged_rows: list[dict[str, Any]] = []
    seen_episodes: set[str] = set()
    shard_counter = 0

    for src in source_dirs:
        src_root, idx_path = _resolve_root_and_index(Path(src))
        shard_map: dict[Path, str] = {}

        if idx_path is not None:
            raw_entries = [
                json.loads(line)
                for line in idx_path.read_text(encoding="utf-8").splitlines()
                if line.strip()
            ]
        else:
            src_shards = src_root / "shards"
            raw_entries = [
                {"shard_relpath": p.relative_to(src_root).as_posix()}
                for p in sorted((src_shards if src_shards.is_dir() else src_root).glob("*.tar"))
            ]

        for entry in raw_entries:
            ep_id = entry.get("episode_id")
            if ep_id is not None and str(ep_id) in seen_episodes:
                continue
            shard_val = next((entry.get(k) for k in _SHARD_PATH_KEYS if entry.get(k)), None)
            if not shard_val:
                continue
            tar_path, _ = _resolve_shard_file(src_root, str(shard_val))
            resolved = tar_path.resolve()
            if resolved not in shard_map:
                new_rel = f"shards/shard_{shard_counter:06d}.tar"
                shutil.copy2(resolved, out_root / new_rel)
                shard_map[resolved] = new_rel
                shard_counter += 1

            row = dict(entry)
            for k in _SHARD_PATH_KEYS:
                row.pop(k, None)
            row["shard"] = shard_map[resolved]
            merged_rows.append(row)
            if ep_id is not None:
                seen_episodes.add(str(ep_id))

    index_out = out_root / "index.jsonl"
    index_out.write_text(
        "".join(json.dumps(r, ensure_ascii=False) + "\n" for r in merged_rows),
        encoding="utf-8",
    )
    return {
        "output_dir": out_root.as_posix(),
        "num_shards": shard_counter,
        "num_index_entries": len(merged_rows),
    }
