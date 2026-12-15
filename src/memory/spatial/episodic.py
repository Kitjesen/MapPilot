"""
时空情节记忆（Spatiotemporal Episodic Memory）
参考：ReMEmbR (arXiv:2409.13682) + VLingNav VLingMem
轻量实现：numpy 向量相似度，无外部依赖

持久化：pass persist_path= to EpisodicMemory() to enable SQLite backend.
Records survive process restarts and are hydrated on startup.
"""
from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Iterator, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from runtime.encoder_protocol import EncoderProtocol
from runtime.msgs.numpy_compat import np

logger = logging.getLogger(__name__)


@dataclass(frozen=True, slots=True)
class SiteEvent:
    """One retained observation or review of a particular surface."""

    snapshot_id: str
    ts: float
    sequence: int
    site: str
    label: str
    colour: str
    position: tuple[float, float, float]
    state: str
    observed_ts: float
    observed_sequence: int
    visit: tuple[str, int, int, int] | None
    box: Sequence[int] | None
    observer: tuple[float, float, float] | None = None

    @classmethod
    def from_frame(cls, frame: dict[str, Any]) -> Iterator[SiteEvent]:
        visit = frame.get("visit")
        key = (frame["session_id"], frame["source_generation"], visit[0], visit[1]) if visit else None
        ts, seq = frame["ts"], frame["sequence"]
        observer = (frame["x"], frame["y"], frame["z"])
        for obj in frame["regions"]:
            yield cls(
                frame["snapshot_id"], ts, seq, obj["site"], obj["label"], obj["colour"],
                tuple(obj["position"]), "seen", ts, seq, key, obj["box"], observer,
            )
        for review in frame["reviews"]:
            yield cls(
                frame["snapshot_id"], ts, seq, review["site"], review["label"], review.get("colour", ""),
                tuple(review["object_position"]), review["state"],
                review["observed_ts"], review["observed_sequence"], key, review.get("box"), observer,
            )

    @classmethod
    def from_snapshot(cls, snap: Any) -> Iterator[SiteEvent]:
        """Yield SiteEvents directly from a ViewSnapshot without building metadata dicts."""
        visit = snap.visit
        key = (snap.session_id, snap.source_generation, visit[0], visit[1]) if visit else None
        ts, seq = snap.ts, snap.sequence
        sid = snap.snapshot_id
        observer = (snap.x, snap.y, snap.z)
        for obj in snap.regions:
            yield cls(
                sid, ts, seq, obj.site, obj.target.label, obj.colour,
                tuple(obj.target.position), "seen", ts, seq, key, obj.box, observer,
            )
        for review in snap.reviews:
            yield cls(
                sid, ts, seq, review["site"], review["label"], review.get("colour", ""),
                tuple(review["object_position"]), review["state"],
                review["observed_ts"], review["observed_sequence"], key, review.get("box"), observer,
            )


def in_time_range(clock: tuple[float, int], relative: str, pivot: tuple[float, int] | None) -> bool:
    """Use the capture sequence to order multiple frames in one clock tick."""
    if not relative or pivot is None:
        return True
    if relative == "before":
        return clock < pivot
    if relative == "through":
        return clock <= pivot
    return clock > pivot


def summarize_episode(events: list[SiteEvent]) -> tuple[dict[str, Any], list[SiteEvent]]:
    """Keep the ends of a sighting and the evidence that narrows a later change."""
    latest = events[-1]
    summary: dict[str, Any] = {
        "site": latest.site, "label": latest.label, "state": latest.state,
        "object_position": list(latest.position), "last_seen_ts": latest.observed_ts,
        "observed_sequence": latest.observed_sequence, "colour": latest.colour,
    }
    anchors: dict[str, SiteEvent] = {}
    seen = [e for e in events if e.state == "seen"]
    last = seen[-1] if seen else None
    if last:
        first = seen[0]
        summary.update(
            first_seen_ts=first.ts, first_snapshot_id=first.snapshot_id,
            snapshot_id=last.snapshot_id, colour=last.colour,
        )
        anchors[first.snapshot_id] = first
        arrivals = {e.visit: e for e in seen}
        for e in arrivals.values():
            anchors[e.snapshot_id] = e

        # Retain an interrupted sighting, without expanding every depth-only fluctuation.
        previous = None
        obstruction = None
        for event in events:
            if event.state == "blocked":
                obstruction = event
            elif event.state == "seen":
                if previous and obstruction:
                    # Recurrence at a site does not identify which object survived the blind interval.
                    summary["last_occlusion"] = {
                        "from_snapshot": previous.snapshot_id, "blocked_snapshot": obstruction.snapshot_id,
                        "to_snapshot": event.snapshot_id, "after_ts": previous.ts, "by_ts": event.ts,
                    }
                    for point in (previous, obstruction, event):
                        anchors[point.snapshot_id] = point
                previous, obstruction = event, None
    if latest.state != "seen":
        summary.update(review_ts=latest.ts, review_snapshot_id=latest.snapshot_id)
        anchors[latest.snapshot_id] = latest

    # A compatible depth surface can constrain clearance, but cannot establish colour.
    support = last
    if latest.state != "appearance_changed":
        surface = next((e for e in reversed(events) if e.state in {"surface", "seen"}), None)
        if surface and surface.state == "surface":
            support = surface
            summary.update(surface_ts=surface.ts, surface_snapshot_id=surface.snapshot_id)
            anchors[surface.snapshot_id] = surface

    if latest.state in {"clear", "appearance_changed"}:
        if support:
            summary["change_window"] = {
                "after_ts": support.ts, "by_ts": latest.ts, "support": support.state,
                "from_snapshot": support.snapshot_id, "to_snapshot": latest.snapshot_id,
            }
        # A gap explains why the change cannot be dated more precisely.
        gap = next((e for e in reversed(events[:-1]) if e.state not in {"seen", "surface"}), None)
        if gap and (support is None or gap.ts > support.ts):
            anchors[gap.snapshot_id] = gap
    summary["retained"] = {"detections": len(seen), "reviews": len(events) - len(seen), "key_frames": len(anchors)}
    return summary, sorted(anchors.values(), key=lambda e: (e.ts, e.sequence))


def compare_sites(
    evidence: list[dict[str, Any]], frames: list[list[SiteEvent]],
) -> dict[str, Any] | None:
    """Compare two measured locations without inferring a trajectory between them."""
    if len(evidence) != 2 or evidence[0]["label"] != evidence[1]["label"]:
        return None
    for frame in frames:
        if len(frame) == 2 and all(e.state == "seen" for e in frame):
            first, second = frame
            kind = "co_visible"
            break
    else:
        old, new = sorted(evidence, key=lambda row: row["last_seen_ts"])
        if (old["state"] != "clear" or "snapshot_id" not in old or "first_seen_ts" not in new
                or new["first_seen_ts"] < old["review_ts"]):
            return None
        seen = {(e.site, e.snapshot_id): e for frame in frames for e in frame if e.state == "seen"}
        before = seen.get((old["site"], old["snapshot_id"]))
        after = seen.get((new["site"], new["first_snapshot_id"]))
        if before is None or after is None:
            return None
        first, second = before, after
        kind = "seen_after_clear"
    return {
        "kind": kind,
        "distance_m": round(math.dist(first.position, second.position), 3),
        "sites": [first.site, second.site],
        "snapshots": [first.snapshot_id, second.snapshot_id],
    }


@dataclass
class MemoryRecord:
    timestamp: float          # Unix 时间戳
    position: np.ndarray      # shape (2,) 或 (3,), [x, y] 或 [x, y, z]
    description: str          # 自然语言描述
    labels: list[str]         # 可见标签列表
    room_type: str = ""       # 推测房间类型
    embedding: np.ndarray | None = None  # 文本嵌入（可选）
    sequence: int = 0
    map_id: str = ""
    content_epoch: int = 0


class EpisodicMemory:
    """
    时空情节记忆，支持：
    - 按文本语义检索（CLIP 嵌入，降级到关键词匹配）
    - 按空间位置检索
    - 按时间过滤
    - FIFO 淘汰策略（最多 MAX_RECORDS 条）
    """

    MAX_RECORDS = 500
    MIN_DISTANCE_M = 1.0   # 同一位置 1m 内不重复记录

    def __init__(
        self,
        clip_encoder: EncoderProtocol | None = None,
        persist_path: str | Path | None = None,
    ) -> None:
        self._records: list[MemoryRecord] = []
        self._clip = clip_encoder
        self._lock = threading.Lock()
        self._store: SqliteEpisodicStore | None = None
        # Last persisted record timestamp; used to keep timestamps strictly
        # increasing so rows never collide on the ts primary key even when the
        # platform clock is coarse (Windows ~15ms granularity).
        self._last_record_ts: float = 0.0
        self._writes_since_prune: int = 0

        if persist_path is not None:
            from memory.spatial.episodic_store import SqliteEpisodicStore
            self._store = SqliteEpisodicStore(persist_path)
            self._store.open()
            # Hydrate in-memory cache from persisted DB (up to MAX_RECORDS)
            with self._lock:
                self._records = self._store.load_recent(self.MAX_RECORDS)
            logger.info(
                "EpisodicMemory: loaded %d records from %s",
                len(self._records), persist_path,
            )

    # ---------- 写入 ----------

    def add(
        self,
        position: np.ndarray,
        labels: list[str],
        room_type: str = "",
        description: str | None = None,
        *,
        source_ts: float | None = None,
        sequence: int = 0,
        map_id: str = "",
        content_epoch: int = 0,
    ) -> None:
        """添加一条记忆记录"""
        pos = np.array(position, dtype=float)

        # 位置验证：拒绝 NaN/Inf 位置
        if not np.isfinite(pos[:2]).all():
            logger.debug("EpisodicMemory.add: rejected non-finite position %s", pos)
            return

        unique_labels = list(dict.fromkeys(labels))[:8]
        with self._lock:
            if self._records:
                last = self._records[-1]
                # A new sighting can occur while the observer stands still.
                new_labels = source_ts is not None and set(unique_labels).difference(last.labels)
                if (not new_labels and (map_id, content_epoch) == (last.map_id, last.content_epoch)
                        and np.linalg.norm(pos[:2] - last.position[:2]) < self.MIN_DISTANCE_M):
                    return

        # 生成描述（锁外，可能耗时）
        if description is None:
            label_str = "、".join(unique_labels) if unique_labels else "无可见对象"
            pos_str = f"({pos[0]:.1f}, {pos[1]:.1f})"
            room_str = f"（推测{room_type}）" if room_type else ""
            description = f"位置{pos_str}：{label_str}{room_str}"

        # 文本嵌入（锁外，CLIP 调用可能耗时）
        embedding = None
        if self._clip is not None:
            try:
                batch = self._clip.encode_text([description])
                if len(batch):
                    embedding = batch[0]
            except (ValueError, TypeError, AttributeError) as e:
                logger.debug("CLIP encode_text failed: %s", e)

        with self._lock:
            ts = time.time() if source_ts is None else source_ts
            if source_ts is None and ts <= self._last_record_ts:
                ts = self._last_record_ts + 1e-6
            self._last_record_ts = ts

        record = MemoryRecord(
            timestamp=ts,
            position=pos,
            description=description,
            labels=unique_labels,
            room_type=room_type,
            embedding=embedding,
            sequence=sequence, map_id=map_id, content_epoch=content_epoch,
        )

        with self._lock:
            self._records.append(record)
            # FIFO 淘汰
            if len(self._records) > self.MAX_RECORDS:
                self._records = self._records[-self.MAX_RECORDS:]

        # Persist outside the lock — SQLite write is independently thread-safe.
        # Coalesce SQLite pruning to every 16 writes at capacity instead of every insert.
        if self._store is not None:
            self._store.save(record)
            if len(self._records) >= self.MAX_RECORDS:
                self._writes_since_prune += 1
                if self._writes_since_prune >= 16:
                    self._writes_since_prune = 0
                    self._store.flush()
                    self._store.prune_oldest(self.MAX_RECORDS)

    # ---------- 检索 ----------

    def query_by_text(
        self,
        query: str,
        top_k: int = 3,
        max_age_sec: float | None = None,
    ) -> list[MemoryRecord]:
        """语义文本检索"""
        with self._lock:
            candidates = self._filter_by_age(max_age_sec)
        if not candidates:
            return []

        # CLIP 嵌入检索 — vectorized: pre-normalize q_emb, batch matmul for all embeddings
        if self._clip is not None:
            try:
                batch = self._clip.encode_text([query])
                if not len(batch):
                    raise ValueError("empty query embedding")
                q_emb = batch[0]
                q_norm = float(np.linalg.norm(q_emb))
                if q_norm < 1e-9:
                    raise ValueError("zero query embedding")
                q_unit = q_emb / q_norm

                # Split candidates into those with/without embeddings
                with_emb = [(i, r) for i, r in enumerate(candidates) if r.embedding is not None]
                scores = [0.0] * len(candidates)

                if with_emb:
                    idx, recs = zip(*with_emb)
                    mat = np.stack([r.embedding for r in recs])          # (K, D)
                    norms = np.linalg.norm(mat, axis=1, keepdims=True) + 1e-9
                    sims = (mat / norms) @ q_unit                        # (K,) — one matmul
                    for j, i in enumerate(idx):
                        scores[i] = float(sims[j])

                # Keyword fallback for records without embeddings
                for i, r in enumerate(candidates):
                    if r.embedding is None:
                        scores[i] = self._keyword_score(query, r)

                ranked = sorted(zip(scores, candidates), key=lambda x: -x[0])
                return [r for score, r in ranked[:top_k] if r.embedding is not None or score > 0]
            except (ValueError, TypeError, AttributeError) as e:
                logger.debug("CLIP embedding query failed, falling back to keywords: %s", e)

        # 降级：关键词匹配
        scored = [(self._keyword_score(query, r), r) for r in candidates]
        scored.sort(key=lambda x: -x[0])
        return [r for score, r in scored[:top_k] if score > 0]

    def query_near_position(
        self,
        position: np.ndarray,
        radius: float = 3.0,
        top_k: int = 5,
    ) -> list[MemoryRecord]:
        """空间范围检索 — vectorized: single np.linalg.norm call over (N,2) matrix."""
        pos = np.array(position, dtype=float)
        if not np.isfinite(pos[:2]).all():
            return []
        with self._lock:
            if not self._records:
                return []
            records_snap = list(self._records)
            positions = np.array([r.position[:2] for r in records_snap])  # (N, 2)

        dists = np.linalg.norm(positions - pos[:2], axis=1)  # one vectorized call
        in_radius = np.where(dists <= radius)[0]
        if len(in_radius) == 0:
            return []
        top_idx = in_radius[np.argsort(dists[in_radius])][:top_k]
        return [records_snap[i] for i in top_idx]

    # ---------- 格式化 ----------

    def format_for_llm(self, records: list[MemoryRecord]) -> str:
        """格式化为 LLM 可读字符串"""
        if not records:
            return "（无相关历史记忆）"
        lines = []
        now = time.time()
        for r in records:
            age_sec = now - r.timestamp
            if age_sec < 60:
                age_str = f"{int(age_sec)}秒前"
            elif age_sec < 3600:
                age_str = f"{int(age_sec/60)}分钟前"
            else:
                age_str = f"{int(age_sec/3600)}小时前"
            lines.append(f"- {age_str}：{r.description}")
        return "\n".join(lines)

    def get_summary(self) -> str:
        """返回近期记忆摘要（用于 Slow Path prompt）"""
        with self._lock:
            recent = self._records[-5:]
        if not recent:
            return ""
        summaries = [f"  {r.description}" for r in recent]
        return "【近期探索记忆】\n" + "\n".join(summaries)

    def recent_n(self, n: int = 10) -> list[MemoryRecord]:
        """Return the last *n* records (oldest first within the slice)."""
        if n <= 0:
            return []
        with self._lock:
            return list(self._records[-n:])

    def close(self) -> None:
        """Flush and close the SQLite store (no-op if no persist_path)."""
        if self._store is not None:
            if self._writes_since_prune > 0:
                self._store.flush()
                self._store.prune_oldest(self.MAX_RECORDS)
                self._writes_since_prune = 0
            self._store.close()
            self._store = None

    def __len__(self) -> int:
        with self._lock:
            return len(self._records)

    # ---------- 内部 ----------

    def _filter_by_age(self, max_age_sec: float | None) -> list[MemoryRecord]:
        if max_age_sec is None:
            return list(self._records)
        cutoff = time.time() - max_age_sec
        return [r for r in self._records if r.timestamp >= cutoff]

    def _keyword_score(self, query: str, record: MemoryRecord) -> float:
        query_words = set(query.lower().split())
        label_words = {label.lower() for label in record.labels}
        label_words.update(" ".join(record.labels).lower().replace("_", " ").split())
        desc_words = set(record.description.lower().split())
        all_words = label_words | desc_words
        if not all_words:
            return 0.0
        overlap = len(query_words & all_words)
        return overlap / (len(query_words) + 1e-9)
