"""Causal Bayesian surprise gate for robot episodic memory (Worth Remembering)."""

from __future__ import annotations

import json
import math
import uuid
from collections import OrderedDict
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import cv2

from runtime.msgs.numpy_compat import np


def frame_descriptor(bgr: np.ndarray, depth: np.ndarray | None = None) -> np.ndarray:
    """Extract a compact L2-normalized 32-dim appearance + depth descriptor on CPU."""
    if bgr is None or getattr(bgr, "size", 0) == 0:
        return np.zeros(32, dtype=np.float32)
    tiny = cv2.resize(bgr, (48, 36), interpolation=cv2.INTER_AREA)
    lab = cv2.cvtColor(tiny, cv2.COLOR_BGR2LAB).astype(np.float32)
    # Coarse 2x2 grid mean + std of Lab -> 24 dims.
    feats: list[float] = []
    for r0, r1 in ((0, 18), (18, 36)):
        for c0, c1 in ((0, 24), (24, 48)):
            patch = lab[r0:r1, c0:c1]
            feats.extend(float(v) / 255.0 for v in patch.mean(axis=(0, 1)))
            feats.extend(float(v) / 128.0 for v in patch.std(axis=(0, 1)))
    # Global grayscale edge density + optional depth quantiles -> 8 dims.
    gray = tiny[:, :, 1].astype(np.float32) / 255.0
    gx = np.abs(np.diff(gray, axis=1)).mean() if gray.shape[1] > 1 else 0.0
    gy = np.abs(np.diff(gray, axis=0)).mean() if gray.shape[0] > 1 else 0.0
    feats.extend((float(gx), float(gy), float(gray.mean()), float(gray.std())))
    if depth is not None and getattr(depth, "size", 0) > 0:
        d = np.asarray(depth, dtype=np.float32)
        valid = d[np.isfinite(d) & (d > 0.05) & (d < 12.0)]
        if valid.size > 0:
            q10, q50, q90 = np.percentile(valid, [10.0, 50.0, 90.0])
            inv_far = float(np.mean(valid > 4.0))
            feats.extend((float(q10) / 10.0, float(q50) / 10.0, float(q90) / 10.0, inv_far))
        else:
            feats.extend((0.0, 0.0, 0.0, 1.0))
    else:
        feats.extend((0.0, 0.0, 0.0, 0.0))
    vec = np.asarray(feats[:32], dtype=np.float32)
    nrm = float(np.linalg.norm(vec))
    return vec / nrm if nrm > 1e-8 else vec


@dataclass(frozen=True, slots=True)
class EpisodicEvent:
    """One surprise-gated episodic memory event grounded to place, pose, and snapshot."""

    event_id: str
    place_id: str
    room_label: str
    kind: str
    surprise_score: float
    summary: str
    x: float
    y: float
    z: float
    ts: float
    snapshot_id: str = ""
    labels_added: tuple[str, ...] = ()
    labels_removed: tuple[str, ...] = ()

    def to_dict(self) -> dict[str, Any]:
        return {
            "event_id": self.event_id,
            "place_id": self.place_id,
            "room_label": self.room_label,
            "kind": self.kind,
            "surprise_score": round(float(self.surprise_score), 3),
            "summary": self.summary,
            "x": round(float(self.x), 3),
            "y": round(float(self.y), 3),
            "z": round(float(self.z), 3),
            "ts": float(self.ts),
            "snapshot_id": self.snapshot_id,
            "labels_added": list(self.labels_added),
            "labels_removed": list(self.labels_removed),
        }

    def to_row(self) -> dict[str, Any]:
        return {
            "event_id": self.event_id,
            "place_id": self.place_id,
            "room_label": self.room_label,
            "kind": self.kind,
            "surprise_score": float(self.surprise_score),
            "summary": self.summary,
            "x": float(self.x),
            "y": float(self.y),
            "z": float(self.z),
            "ts": float(self.ts),
            "snapshot_id": self.snapshot_id,
            "labels_added": list(self.labels_added),
            "labels_removed": list(self.labels_removed),
        }

    @classmethod
    def from_row(cls, row: Mapping[str, Any]) -> EpisodicEvent:
        added = row.get("labels_added", row.get("labels_added_json", ()))
        removed = row.get("labels_removed", row.get("labels_removed_json", ()))
        if isinstance(added, str):
            added = json.loads(added)
        if isinstance(removed, str):
            removed = json.loads(removed)
        return cls(
            event_id=str(row["event_id"]),
            place_id=str(row.get("place_id") or ""),
            room_label=str(row.get("room_label") or "unknown"),
            kind=str(row.get("kind") or "scene_shift"),
            surprise_score=float(row.get("surprise_score", 0.0)),
            summary=str(row.get("summary") or ""),
            x=float(row.get("x", 0.0)),
            y=float(row.get("y", 0.0)),
            z=float(row.get("z", 0.0)),
            ts=float(row.get("ts", 0.0)),
            snapshot_id=str(row.get("snapshot_id") or ""),
            labels_added=tuple(str(x) for x in (added or ())),
            labels_removed=tuple(str(x) for x in (removed or ())),
        )


@dataclass(slots=True)
class _PlaceBaseline:
    mean: np.ndarray
    var: np.ndarray
    count: int
    label_probs: dict[str, float]
    last_event_ts: float = -1e18


class SurpriseEventGate:
    """Unsupervised causal Bayesian surprise detector across visual and semantic streams."""

    def __init__(
        self,
        *,
        surprise_threshold: float = 1.65,
        cooldown_s: float = 4.0,
        max_events: int = 256,
        max_baselines: int = 512,
        emit_first_visit: bool = False,
    ) -> None:
        self._threshold = max(0.3, float(surprise_threshold))
        self._cooldown_s = max(0.0, float(cooldown_s))
        self._max_events = max(16, int(max_events))
        self._max_baselines = max(16, int(max_baselines))
        self._emit_first_visit = bool(emit_first_visit)
        self._baselines: OrderedDict[str, _PlaceBaseline] = OrderedDict()
        self._events: list[EpisodicEvent] = []
        self._event_ts_by_place: dict[str, float] = {}
        self._score_history: list[float] = []
        self._last_feat: np.ndarray | None = None
        self._last_labels: set[str] = set()

    def clear(self) -> None:
        self._baselines.clear()
        self._events.clear()
        self._event_ts_by_place.clear()
        self._score_history.clear()
        self._last_feat = None
        self._last_labels.clear()

    def warm_baseline(
        self,
        place_id: str,
        room_label: str = "unknown",
        *,
        bgr: np.ndarray | None = None,
        depth: np.ndarray | None = None,
        embedding: np.ndarray | None = None,
        labels: Sequence[str] = (),
        visits: int = 1,
        last_event_ts: float | None = None,
    ) -> None:
        """Warm per-place baseline from persisted memory without emitting events."""
        pid = str(place_id or room_label or "global").strip() or "global"
        clean_labels = sorted({str(lbl).strip().lower() for lbl in labels if str(lbl).strip()})
        if embedding is not None:
            feat = np.asarray(embedding, dtype=np.float32).ravel()
            nrm = float(np.linalg.norm(feat))
            if nrm > 1e-8:
                feat = feat / nrm
            var = np.full_like(feat, 0.02, dtype=np.float32)
        elif bgr is not None:
            feat = frame_descriptor(bgr, depth)
            var = np.full_like(feat, 0.02, dtype=np.float32)
        else:
            # Empty placeholder lets first revisit latch visual feature while retaining semantic prior.
            feat = np.empty(0, dtype=np.float32)
            var = np.empty(0, dtype=np.float32)

        eff_last_ts = float(last_event_ts) if last_event_ts is not None else self._event_ts_by_place.get(pid, -1e18)
        prev = self._baselines.get(pid)
        if prev is not None:
            if feat.size > 0 and prev.mean.size == 0:
                prev.mean = feat.copy()
                prev.var = var.copy()
            for lbl in clean_labels:
                prev.label_probs.setdefault(lbl, 0.9)
            prev.count = max(prev.count, max(1, int(visits)))
            prev.last_event_ts = max(prev.last_event_ts, eff_last_ts)
            self._baselines.move_to_end(pid)
            return

        self._baselines[pid] = _PlaceBaseline(
            mean=feat.copy(),
            var=var.copy(),
            count=max(1, int(visits)),
            label_probs={lbl: 0.9 for lbl in clean_labels},
            last_event_ts=eff_last_ts,
        )
        self._baselines.move_to_end(pid)
        while len(self._baselines) > self._max_baselines:
            self._baselines.popitem(last=False)

    def evaluate(
        self,
        place_id: str,
        room_label: str,
        *,
        bgr: np.ndarray | None = None,
        depth: np.ndarray | None = None,
        embedding: np.ndarray | None = None,
        labels: Sequence[str] = (),
        xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
        ts: float = 0.0,
        snapshot_id: str = "",
    ) -> tuple[float, EpisodicEvent | None]:
        """Compute causal surprise before updating baseline; emit event when threshold is exceeded."""
        pid = str(place_id or room_label or "global").strip() or "global"
        room = str(room_label or "unknown").strip().lower() or "unknown"
        eff_ts = float(ts)
        clean_labels = sorted({str(lbl).strip().lower() for lbl in labels if str(lbl).strip()})

        if embedding is not None:
            feat = np.asarray(embedding, dtype=np.float32).ravel()
            nrm = float(np.linalg.norm(feat))
            if nrm > 1e-8:
                feat = feat / nrm
        elif bgr is not None:
            feat = frame_descriptor(bgr, depth)
        else:
            feat = np.zeros(32, dtype=np.float32)

        base = self._baselines.get(pid)
        if base is None:
            self._baselines[pid] = _PlaceBaseline(
                mean=feat.copy(),
                var=np.full_like(feat, 0.02, dtype=np.float32),
                count=1,
                label_probs={lbl: 1.0 for lbl in clean_labels},
                last_event_ts=self._event_ts_by_place.get(pid, -1e18),
            )
            self._baselines.move_to_end(pid)
            while len(self._baselines) > self._max_baselines:
                self._baselines.popitem(last=False)
            ev_out: EpisodicEvent | None = None
            score_out = 0.0
            if self._emit_first_visit:
                score_out = self._threshold
                ev_out = self._record_event(
                    pid, room, "first_visit", self._threshold,
                    f"首次记录 {room}（{', '.join(clean_labels[:3]) or '无明显标签'}）",
                    xyz, eff_ts, snapshot_id, tuple(clean_labels[:4]), (),
                )
            elif self._last_feat is not None:
                nrm_last = float(np.linalg.norm(self._last_feat))
                nrm_cur = float(np.linalg.norm(feat))
                cos_sim = float(np.dot(feat, self._last_feat) / (nrm_cur * nrm_last + 1e-8))
                cos_surprise = max(0.0, 1.0 - cos_sim) * 4.5
                cur_set = set(clean_labels)
                added_tr = tuple(lbl for lbl in clean_labels if lbl not in self._last_labels)
                removed_tr = tuple(sorted(lbl for lbl in self._last_labels if lbl not in cur_set))
                raw_tr = cos_surprise + 1.15 * len(added_tr) + 0.65 * len(removed_tr)
                self._score_history.append(raw_tr)
                del self._score_history[:-64]
                score_out = round(raw_tr, 4)
                if raw_tr >= self._threshold:
                    self._baselines[pid].last_event_ts = eff_ts
                    ev_out = self._record_event(
                        pid, room, "scene_transition", raw_tr,
                        f"进入新区域 {room}（{', '.join((added_tr or tuple(clean_labels))[:3]) or '场景变化'}）",
                        xyz, eff_ts, snapshot_id, added_tr[:4], removed_tr[:4],
                    )
            self._last_feat = feat.copy()
            self._last_labels = set(clean_labels)
            return score_out, ev_out

        self._baselines.move_to_end(pid)

        # Match feature dim if caller switches descriptor provider cleanly.
        if base.mean.shape != feat.shape:
            base.mean = feat.copy()
            base.var = np.full_like(feat, 0.02, dtype=np.float32)

        diff = feat - base.mean
        prior_var = np.maximum(base.var, 1e-3)
        # Diagonal Gaussian KL(q || p) with obs_var = 0.015 regularized for cosine unit scale.
        obs_var = 0.015
        kl_per_dim = 0.5 * ((obs_var + diff * diff) / prior_var - 1.0 + np.log(prior_var / obs_var))
        latent_surprise = float(np.clip(np.mean(kl_per_dim), 0.0, 8.0))
        cos_sim = float(np.dot(feat, base.mean) / (float(np.linalg.norm(feat)) * float(np.linalg.norm(base.mean)) + 1e-8))
        cos_surprise = max(0.0, 1.0 - cos_sim) * 4.5

        added = tuple(lbl for lbl in clean_labels if base.label_probs.get(lbl, 0.0) < 0.25)
        cur_set = set(clean_labels)
        removed = tuple(lbl for lbl, p in base.label_probs.items() if p >= 0.55 and lbl not in cur_set)
        sem_surprise = 1.15 * len(added) + 0.90 * len(removed)

        raw_score = 0.55 * latent_surprise + 0.45 * cos_surprise + sem_surprise
        self._score_history.append(raw_score)
        del self._score_history[:-64]

        # Damp baseline adaptation during high-surprise frames so one anomaly does not erase memory.
        alpha = max(0.08, 1.0 / min(base.count + 1, 12))
        eff_alpha = alpha * 0.20 if raw_score >= self._threshold else alpha
        base.mean = (1.0 - eff_alpha) * base.mean + eff_alpha * feat
        base.var = np.clip((1.0 - eff_alpha) * base.var + eff_alpha * (diff * diff), 1e-3, 0.5)
        base.count += 1
        all_lbls = set(base.label_probs) | cur_set
        for lbl in all_lbls:
            obs = 1.0 if lbl in cur_set else 0.0
            base.label_probs[lbl] = (1.0 - eff_alpha) * base.label_probs.get(lbl, 0.0) + eff_alpha * obs
            if base.label_probs[lbl] < 0.02 and lbl not in cur_set:
                base.label_probs.pop(lbl, None)

        if raw_score < self._threshold or (eff_ts - base.last_event_ts) < self._cooldown_s:
            self._last_feat = feat.copy()
            self._last_labels = set(clean_labels)
            return round(raw_score, 4), None

        base.last_event_ts = eff_ts
        if added and not removed:
            kind = "object_appeared"
            summary = f"{room} 新出现 {', '.join(added[:3])}"
        elif removed and not added:
            kind = "object_missing"
            summary = f"{room} 原先的 {', '.join(removed[:3])} 未再出现"
        elif added and removed:
            kind = "anomaly"
            summary = f"{room} 发生变化：新增 {', '.join(added[:2])}，减少 {', '.join(removed[:2])}"
        else:
            kind = "scene_shift"
            summary = f"{room} 画面结构明显变化（惊奇度 {raw_score:.2f}）"

        ev = self._record_event(
            pid, room, kind, raw_score, summary, xyz, eff_ts, snapshot_id, added[:4], removed[:4],
        )
        self._last_feat = feat.copy()
        self._last_labels = set(clean_labels)
        return round(raw_score, 4), ev

    def _record_event(
        self,
        place_id: str,
        room_label: str,
        kind: str,
        score: float,
        summary: str,
        xyz: tuple[float, float, float],
        ts: float,
        snapshot_id: str,
        added: tuple[str, ...],
        removed: tuple[str, ...],
    ) -> EpisodicEvent:
        ev = EpisodicEvent(
            event_id=f"ev-{uuid.uuid4().hex[:10]}",
            place_id=place_id,
            room_label=room_label,
            kind=kind,
            surprise_score=float(score),
            summary=summary,
            x=float(xyz[0]),
            y=float(xyz[1]),
            z=float(xyz[2]),
            ts=float(ts),
            snapshot_id=str(snapshot_id or ""),
            labels_added=added,
            labels_removed=removed,
        )
        self._events.append(ev)
        if len(self._events) > self._max_events:
            del self._events[: -self._max_events]
        return ev

    def query_events(
        self,
        *,
        place_id: str = "",
        room_label: str = "",
        since: float | None = None,
        as_of: float | None = None,
        min_surprise: float = 0.0,
        limit: int = 12,
    ) -> list[EpisodicEvent]:
        pid_f = str(place_id or "").strip()
        room_f = str(room_label or "").strip().lower()
        out: list[EpisodicEvent] = []
        for ev in reversed(self._events):
            if pid_f and ev.place_id != pid_f:
                continue
            if room_f and room_f != "unknown" and ev.room_label != room_f:
                continue
            if since is not None and ev.ts < float(since):
                continue
            if as_of is not None and ev.ts > float(as_of):
                continue
            if ev.surprise_score < float(min_surprise):
                continue
            out.append(ev)
            if len(out) >= max(1, int(limit)):
                break
        return out

    def to_rows(self) -> list[dict[str, Any]]:
        return [ev.to_row() for ev in self._events]

    def load_rows(self, rows: Sequence[Mapping[str, Any]]) -> None:
        self._events.clear()
        self._event_ts_by_place.clear()
        for row in rows:
            try:
                ev = EpisodicEvent.from_row(row)
                self._events.append(ev)
                prev_ts = self._event_ts_by_place.get(ev.place_id, -1e18)
                if ev.ts > prev_ts:
                    self._event_ts_by_place[ev.place_id] = ev.ts
            except (KeyError, TypeError, ValueError, json.JSONDecodeError):
                continue
        for pid, ev_ts in self._event_ts_by_place.items():
            base = self._baselines.get(pid)
            if base is not None:
                base.last_event_ts = max(base.last_event_ts, ev_ts)
        self._events.sort(key=lambda e: e.ts)
        if len(self._events) > self._max_events:
            del self._events[: -self._max_events]
