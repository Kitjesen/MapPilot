"""TemporalMemoryModule — Time-indexed scene memory for temporal queries.

Records what was seen, where, and when. Enables natural language queries
like "what did you see 5 minutes ago?" or "when did you last see a person?".

Layer: L3 (Memory/Perception)
Inputs:  synchronized observation, or scene_graph and odometry in standalone compositions
Outputs: memory_context (str), temporal_summary (dict)
"""

from __future__ import annotations

import json
import logging
import os
import queue
import re
import threading
import time
from collections import deque
from dataclasses import dataclass
from itertools import groupby, islice
from typing import TYPE_CHECKING, Any

from memory.modules._odometry import OdomTrackingMixin
from memory.storage.temporal_store import TemporalStore
from runtime.module import Module, skill
from runtime.msgs.nav import Odometry
from runtime.msgs.numpy_compat import np
from runtime.msgs.semantic import Detection3D, SceneGraph, SemanticObservation
from runtime.registry import register
from runtime.stream import In, Out

if TYPE_CHECKING:
    from memory.modules.vector import VectorMemoryModule

logger = logging.getLogger(__name__)


# ---------------------------------------------------------------------------
# Data structures
# ---------------------------------------------------------------------------

@dataclass
class TemporalRecord:
    """A single time-indexed scene observation."""

    timestamp: float
    position: tuple  # (x, y, z)
    objects: list[dict[str, Any]]  # [{label, confidence, x, y, z}, ...]
    room: str = ""
    sequence: int = 0
    map_id: str = ""
    content_epoch: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {
            "timestamp": self.timestamp,
            "position": list(self.position),
            "objects": self.objects,
            "room": self.room,
            "sequence": self.sequence,
            "map_id": self.map_id,
            "content_epoch": self.content_epoch,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> TemporalRecord:
        pos = d.get("position", [0.0, 0.0, 0.0])
        return cls(
            timestamp=float(d.get("timestamp", 0.0)),
            position=(float(pos[0]), float(pos[1]), float(pos[2])),
            objects=d.get("objects", []),
            room=d.get("room", ""),
            sequence=d.get("sequence", 0),
            map_id=d.get("map_id", ""),
            content_epoch=d.get("content_epoch", 0),
        )


# ---------------------------------------------------------------------------
# Module
# ---------------------------------------------------------------------------

@register("memory", "temporal", description="Temporal scene memory with time-indexed observations")
class TemporalMemoryModule(OdomTrackingMixin, Module, layer=3):
    """Time-indexed scene memory module.

    Maintains a circular buffer of scene observations indexed by time.
    Exposes @skill methods for natural language temporal queries and
    publishes formatted context strings for LLM prompts.

    Config:
        max_records (int):              Circular buffer capacity. Default 1000.
        summary_interval (float):       Seconds between summary regeneration. Default 30.0.
        min_observation_interval (float): Minimum seconds between stored records
                                          (de-duplicate near-identical frames). Default 1.0.
        save_dir (str):                 If set, append records to a JSONL file and
                                        load existing records on start. Default "".
    """

    # -- Ports -----------------------------------------------------------------
    observation: In[SemanticObservation]
    scene_graph: In[SceneGraph]
    odometry: In[Odometry]

    memory_context: Out[str]
    temporal_summary: Out[dict]

    # -- Init ------------------------------------------------------------------

    def __init__(
        self,
        max_records: int = 1000,
        summary_interval: float = 30.0,
        min_observation_interval: float = 1.0,
        save_dir: str = "",
        **kw: Any,
    ) -> None:
        super().__init__(**kw)
        self._max_records = max_records
        self._summary_interval = summary_interval
        self._min_observation_interval = min_observation_interval
        self._save_dir = save_dir

        self._buffer: deque[TemporalRecord] = deque(maxlen=max_records)
        self._lock = threading.Lock()

        self._last_record_ts: float = 0.0
        self._last_summary_ts: float = 0.0

        self._summary_cache: str = ""
        self._summary_timer: threading.Timer | None = None

        self._jsonl_path: str = ""
        self.store = TemporalStore(os.path.join(save_dir, "temporal_memory.db")) if save_dir else None

        # Async SQLite write queue — prevents high-freq perception callbacks
        # from blocking on disk I/O.  Background thread drains the queue.
        self._write_queue: queue.Queue = queue.Queue(maxsize=2000)
        self._write_thread: threading.Thread | None = None
        self._index_thread: threading.Thread | None = None
        self._index_ready = threading.Event()
        self._index_context: tuple[str, int, VectorMemoryModule] | None = None
        self._region_jobs: dict[tuple[int, str], float] = {}
        self._region_errors: set[tuple[int, str]] = set()

    # -- Lifecycle -------------------------------------------------------------

    def setup(self) -> None:
        self.observation.subscribe(self._on_observation)
        self.odometry.subscribe(self._on_odom)
        self.scene_graph.subscribe(self._on_scene_graph)

        if self._save_dir:
            os.makedirs(self._save_dir, exist_ok=True)
            self._jsonl_path = os.path.join(self._save_dir, "temporal_memory.jsonl")
            self._load_from_disk()

    def start(self) -> None:
        super().start()
        self._stopped = False
        self._schedule_summary()
        if self.store is not None:
            self._write_thread = threading.Thread(
                target=self._write_worker, daemon=True, name="TemporalStore-writer"
            )
            self._write_thread.start()

    def stop(self) -> None:
        self._stopped = True
        if self._summary_timer is not None:
            self._summary_timer.cancel()
            self._summary_timer = None
        if self._write_thread is not None:
            # Closing SQLite while the writer is still draining can lose the final photos and receipts.
            self._write_queue.put(None)
            self._write_thread.join()
            self._write_thread = None
        if self._index_thread is not None:
            self._index_ready.set()
            self._index_thread.join()
            self._index_thread = None
        if self.store is not None:
            self.store.close()
        super().stop()

    def save_view(
        self, number: int, map_id: str, epoch: int, meta: dict[str, Any], thumbnail: np.ndarray,
        crops: dict[str, np.ndarray] | None = None,
    ) -> None:
        """Use the existing writer for sparse visual evidence, including negative observations."""
        if self.store is None:
            return
        try:
            self._write_queue.put_nowait(dict(
                number=number, map_id=map_id, epoch=epoch, meta=meta,
                thumbnail=thumbnail, capacity=self._max_records, crops=crops,
            ))
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping camera view %s", number)

    def save_attempt(self, attempt: dict[str, Any]) -> None:
        try:
            self._write_queue.put_nowait({"attempt": attempt, "capacity": self._max_records})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping search update %s", attempt["attempt_id"])

    def save_places(self, map_id: str, epoch: int, places: list[dict[str, Any]]) -> None:
        """Queue persisted semantic place updates asynchronously."""
        if self.store is None or not places:
            return
        try:
            self._write_queue.put_nowait({"places": {"map_id": map_id, "epoch": epoch, "places": places}})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping place updates")

    def save_relations(self, map_id: str, epoch: int, relations: list[dict[str, Any]]) -> None:
        """Queue persisted spatial relation updates asynchronously."""
        if self.store is None or not relations:
            return
        try:
            self._write_queue.put_nowait({"relations": {"map_id": map_id, "epoch": epoch, "relations": relations}})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping relation updates")

    def save_prototypes(self, map_id: str, epoch: int, prototypes: list[dict[str, Any]]) -> None:
        """Queue persisted multi-view appearance prototype updates asynchronously."""
        if self.store is None or not prototypes:
            return
        try:
            self._write_queue.put_nowait({"prototypes": {"map_id": map_id, "epoch": epoch, "prototypes": prototypes}})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping prototype updates")

    def save_zone_observations(self, map_id: str, epoch: int, rows: list[dict[str, Any]]) -> None:
        """Queue persisted ECROM zone-concept observation updates asynchronously."""
        if self.store is None or not rows:
            return
        try:
            self._write_queue.put_nowait({"zone_obs": {"map_id": map_id, "epoch": epoch, "rows": rows}})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping zone observation updates")

    def save_episodic_events(self, map_id: str, epoch: int, events: list[dict[str, Any]]) -> None:
        """Queue persisted surprise-gated episodic event updates asynchronously."""
        if self.store is None or not events:
            return
        try:
            self._write_queue.put_nowait({"episodic_events": {"map_id": map_id, "epoch": epoch, "events": events}})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping episodic event updates")

    def save_affordance_node(self, map_id: str, epoch: int, node: dict[str, Any]) -> None:
        """Queue one persisted interaction-graph affordance node update asynchronously."""
        if self.store is None or not node:
            return
        try:
            self._write_queue.put_nowait({"affordance": {"map_id": map_id, "epoch": epoch, "node": node}})
        except queue.Full:
            logger.warning("TemporalStore queue full, dropping affordance update")

    def _write_worker(self) -> None:
        """Background thread: drain the write queue into SQLite."""
        if self.store is None:
            return
        pending = iter(self._write_queue.get, None)
        for first in pending:
            # Take only work already queued. A receipt or entity write ends the photo transaction.
            batch = [first, *islice(pending, min(15, self._write_queue.qsize()))]
            for photos, group in groupby(batch, key=lambda row: "thumbnail" in row):
                rows = list(group)
                if photos and len(rows) > 1:
                    try:
                        self.store.save_views(rows, self._max_records)
                        self._index_ready.set()
                        continue
                    except Exception as exc:
                        logger.warning("Retrying camera views individually after batch failure: %s", exc)
                for item in rows:
                    try:
                        if "attempt" in item:
                            self.store.save_attempt(**item)
                        elif "places" in item:
                            self.store.save_places(**item["places"])
                        elif "relations" in item:
                            self.store.save_relations(**item["relations"])
                        elif "prototypes" in item:
                            self.store.save_prototypes(**item["prototypes"])
                        elif "zone_obs" in item:
                            self.store.save_zone_observations(**item["zone_obs"])
                        elif "episodic_events" in item:
                            self.store.save_episodic_events(**item["episodic_events"])
                        elif "affordance" in item:
                            self.store.save_affordance_node(**item["affordance"])
                        elif photos:
                            self.store.save_view(**item)
                            self._index_ready.set()
                        else:
                            self.store.insert(**item)
                    except Exception as exc:
                        logger.warning("TemporalStore async write failed: %s", exc)

    def index_history(self, map_id: str, epoch: int, vectors: VectorMemoryModule) -> None:
        """Index retained photos in the background, including incomplete work after a restart."""
        with self._lock:
            self._index_context = map_id, epoch, vectors
            self._region_jobs.clear()
            self._region_errors.clear()
        if self._index_thread is None:
            self._index_thread = threading.Thread(target=self._index_worker, daemon=True, name="VisualMemory-index")
            self._index_thread.start()
        self._index_ready.set()

    def request_regions(self, map_id: str, epoch: int, missing: dict[tuple[int, str], float]) -> str:
        """Coalesce overlapping searches. Only an explicit region query requests crop inference."""
        with self._lock:
            if self._index_context is None or self._index_context[:2] != (map_id, epoch):
                return ""
            if self._region_errors.intersection(missing):
                self._region_errors.difference_update(missing)
                return "failed"
            self._region_jobs.update(missing)
        self._index_ready.set()
        return "indexing"

    def _index_regions(self, store: TemporalStore, context: tuple[str, int, VectorMemoryModule]) -> None:
        map_id, epoch, vectors = context
        while self._region_jobs and not self._stopped:
            with self._lock:
                if context != self._index_context:
                    return
                jobs = dict(islice(self._region_jobs.items(), vectors.REGION_BATCH))
            try:
                samples = {}
                for (number, site), ts in jobs.items():
                    jpeg = store.region_jpeg(map_id, epoch, number, site)
                    if jpeg:
                        samples[number, site] = ts, jpeg
                features = vectors.region_features(samples)
                if features:
                    store.cache_regions(vectors.image_model, features)
            except Exception as exc:
                logger.warning("Region indexing failed for %s: %s", map_id, exc)
                features = {}
            with self._lock:
                if context != self._index_context:
                    return
                for key in jobs:
                    self._region_jobs.pop(key)
                self._region_errors.update(jobs.keys() - features.keys())

    def _index_worker(self) -> None:
        # Model inference must not hold up the camera callback or the SQLite writer.
        store = self.store
        if store is None:
            return
        while True:
            self._index_ready.wait()
            self._index_ready.clear()
            if self._stopped:
                return
            context = self._index_context
            if context is None:
                continue
            map_id, epoch, vectors = context
            model = vectors.image_model
            try:
                self._index_regions(store, context)
                for number, ts, _, bgr in store.image_index(map_id, epoch, model, missing_only=True):
                    if self._region_jobs:
                        self._index_regions(store, context)
                    if self._stopped or context != self._index_context:
                        break
                    feature = vectors.image_feature(f"snap_{number:02d}", ts, bgr)
                    if feature is not None:
                        store.cache_images(model, {number: feature})
            except Exception as exc:
                logger.warning("Image indexing failed for %s: %s", map_id, exc)

    # -- Port callbacks --------------------------------------------------------

    def _on_observation(self, obs: SemanticObservation) -> None:
        pose = obs.robot_pose
        if pose is None or obs.status not in {"positive", "negative"}:
            return
        self._record_frame(obs.source_ts, (pose.x, pose.y, pose.z), obs.detections,
                           sequence=obs.sequence, map_id=obs.map_id, content_epoch=obs.content_epoch)

    def _on_scene_graph(self, sg: SceneGraph) -> None:
        if self.observation.latest is not None:
            return
        odom = self._last_odom
        pos = (float(odom.x), float(odom.y), float(odom.z)) if odom else (0.0, 0.0, 0.0)
        self._record_frame(sg.ts, pos, tuple(sg.objects), map_id=sg.map_id, content_epoch=sg.content_epoch)

    def _record_frame(
        self, now: float, pos: tuple[float, float, float], detections: tuple[Detection3D, ...],
        *, sequence: int = 0, map_id: str, content_epoch: int,
    ) -> None:
        if now - self._last_record_ts < self._min_observation_interval:
            return
        located = [(obj, obj.position) for obj in detections if obj.label and obj.position is not None]
        objects = [
            {
                "label": obj.label,
                "confidence": round(float(obj.confidence), 3),
                "x": round(float(point.x), 3),
                "y": round(float(point.y), 3),
                "z": round(float(point.z), 3),
            }
            for obj, point in located
        ]

        record = TemporalRecord(
            timestamp=now,
            position=pos,
            objects=objects,
            sequence=sequence, map_id=map_id, content_epoch=content_epoch,
        )

        with self._lock:
            self._buffer.append(record)
            self._last_record_ts = now

        if self._jsonl_path:
            self._append_to_disk(record)

        # Enqueue per-entity SQLite writes (non-blocking; background thread drains)
        if self.store is not None:
            robot_x, robot_y = float(pos[0]), float(pos[1])
            for obj, (detection, _) in zip(objects, located):
                item: dict[str, Any] = dict(
                    label=obj["label"],
                    confidence=obj["confidence"],
                    pos_x=obj["x"],
                    pos_y=obj["y"],
                    robot_x=robot_x,
                    robot_y=robot_y,
                    ts=now,
                    embedding=detection.clip_feature,
                )
                try:
                    self._write_queue.put_nowait(item)
                except queue.Full:
                    logger.debug("TemporalStore write queue full, dropping observation")

        # Publish incremental context
        context = self._format_record(record)
        self.memory_context.publish(context)

    # -- Summary scheduling ----------------------------------------------------

    def _schedule_summary(self) -> None:
        self._summary_timer = threading.Timer(
            self._summary_interval, self._run_summary_tick
        )
        self._summary_timer.daemon = True
        self._summary_timer.start()

    def _run_summary_tick(self) -> None:
        if getattr(self, "_stopped", False):
            return
        self._update_summary()
        if not getattr(self, "_stopped", False):
            self._schedule_summary()

    def _update_summary(self) -> None:
        """Regenerate and publish the rolling summary of recent observations."""
        now = time.time()
        summary_text = self.get_timeline(minutes=5)

        with self._lock:
            self._summary_cache = summary_text
            self._last_summary_ts = now

        object_counts: dict[str, int] = {}
        with self._lock:
            records = list(self._buffer)
        for rec in records:
            for obj in rec.objects:
                lbl = obj["label"]
                object_counts[lbl] = object_counts.get(lbl, 0) + 1

        summary_dict = {
            "total_records": len(records),
            "time_range_seconds": (now - records[0].timestamp) if records else 0.0,
            "object_counts": object_counts,
            "timeline_text": summary_text,
            "updated_at": now,
        }
        self.temporal_summary.publish(summary_dict)

    def health(self) -> dict[str, Any]:
        info = super().port_summary()
        with self._lock:
            info["buffer_size"] = len(self._buffer)
        info["timer_active"] = self._summary_timer is not None and self._summary_timer.is_alive()
        return info

    # -- Query methods ---------------------------------------------------------

    def query_by_time(self, start_t: float, end_t: float) -> list[TemporalRecord]:
        """Return all records whose timestamp falls within [start_t, end_t]."""
        with self._lock:
            return [r for r in self._buffer if start_t <= r.timestamp <= end_t]

    def query_by_label(self, label: str) -> list[TemporalRecord]:
        """Return all records that contain at least one object with the given label."""
        label_lower = label.lower()
        with self._lock:
            return [
                r for r in self._buffer
                if any(o["label"].lower() == label_lower for o in r.objects)
            ]

    def query_last_seen(self, label: str) -> TemporalRecord | None:
        """Return the most recent record containing an object with the given label."""
        label_lower = label.lower()
        with self._lock:
            records = list(self._buffer)
        for rec in reversed(records):
            if any(o["label"].lower() == label_lower for o in rec.objects):
                return rec
        return None

    def get_timeline(self, minutes: float = 5) -> str:
        """Return a human-readable timeline of the last N minutes."""
        cutoff = time.time() - minutes * 60.0
        with self._lock:
            recent = [r for r in self._buffer if r.timestamp >= cutoff]

        if not recent:
            return f"No observations in the last {minutes:.0f} minutes."

        lines = [f"Timeline — last {minutes:.0f} min ({len(recent)} observations):"]
        for rec in recent:
            age_s = time.time() - rec.timestamp
            age_str = _format_age(age_s)
            labels = list({o["label"] for o in rec.objects})
            obj_str = ", ".join(labels) if labels else "nothing detected"
            pos = rec.position
            lines.append(
                f"  [{age_str}] at ({pos[0]:.1f}, {pos[1]:.1f}) — {obj_str}"
            )
        return "\n".join(lines)

    # -- @skill methods --------------------------------------------------------

    @skill
    def query_temporal(self, question: str) -> str:
        """Answer a natural language question about temporal scene memory.

        Supports patterns like:
          - "what did you see 5 minutes ago?"
          - "when did you last see a person?"
          - "what was visible 10 minutes ago?"
        """
        question_lower = question.lower()

        # Pattern: "last seen <label>" or "when did you last see <label>"
        m = re.search(r"last\s+see(?:n)?\s+(\w+)", question_lower)
        if m:
            history: str = self.get_entity_history(m.group(1))
            return history

        # Pattern: "X minutes ago"
        m = re.search(r"(\d+(?:\.\d+)?)\s+minutes?\s+ago", question_lower)
        if m:
            minutes_ago = float(m.group(1))
            now = time.time()
            window_start = now - (minutes_ago + 1) * 60.0
            window_end = now - (minutes_ago - 1) * 60.0
            records = self.query_by_time(window_start, window_end)
            if not records:
                return f"No observations found around {minutes_ago:.0f} minutes ago."
            labels = list({o["label"] for rec in records for o in rec.objects})
            label_str = ", ".join(labels) if labels else "nothing detected"
            return (
                f"Around {minutes_ago:.0f} minutes ago I saw: {label_str}."
            )

        # Pattern: "last N minutes" / "past N minutes"
        m = re.search(r"(?:last|past)\s+(\d+(?:\.\d+)?)\s+minutes?", question_lower)
        if m:
            return self.get_timeline(minutes=float(m.group(1)))

        # Fallback: return the last 5-minute timeline
        return self.get_timeline(minutes=5)

    @skill
    def get_entity_history(self, label: str) -> str:
        """Return a formatted summary of all sightings of a specific object label."""
        records = self.query_by_label(label)
        if not records:
            return f"I have not seen any '{label}' in my memory."

        last = records[-1]
        age_str = _format_age(time.time() - last.timestamp)
        pos = last.position
        locations = ", ".join(
            f"({obj['x']:.1f}, {obj['y']:.1f}, {obj['z']:.1f})"
            for obj in last.objects if obj["label"].lower() == label.lower()
        )

        lines = [
            f"'{label}' sighted {len(records)} time(s).",
            f"Last seen {age_str} at {locations} from ({pos[0]:.1f}, {pos[1]:.1f}, {pos[2]:.1f}).",
        ]
        if len(records) > 1:
            first = records[0]
            span_s = last.timestamp - first.timestamp
            lines.append(f"Observation span: {_format_age(span_s)}.")

        return " ".join(lines)

    # -- Persistence -----------------------------------------------------------

    def _append_to_disk(self, record: TemporalRecord) -> None:
        try:
            with open(self._jsonl_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(record.to_dict()) + "\n")
        except OSError as exc:
            logger.warning("TemporalMemory: failed to write record: %s", exc)

    def _load_from_disk(self) -> None:
        if not os.path.exists(self._jsonl_path):
            return
        loaded = 0
        try:
            with open(self._jsonl_path, encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        d = json.loads(line)
                        rec = TemporalRecord.from_dict(d)
                        self._buffer.append(rec)
                        loaded += 1
                    except (json.JSONDecodeError, KeyError, ValueError):
                        pass
        except OSError as exc:
            logger.warning("TemporalMemory: failed to load records: %s", exc)
            return
        logger.info("TemporalMemory: loaded %d records from %s", loaded, self._jsonl_path)

    # -- Helpers ---------------------------------------------------------------

    @staticmethod
    def _format_record(record: TemporalRecord) -> str:
        """Format a single record as a one-line LLM context string."""
        age_str = _format_age(time.time() - record.timestamp)
        labels = list({o["label"] for o in record.objects})
        obj_str = ", ".join(labels) if labels else "nothing"
        pos = record.position
        return (
            f"[{age_str}] at ({pos[0]:.1f}, {pos[1]:.1f}): {obj_str}"
        )


# ---------------------------------------------------------------------------
# Utility
# ---------------------------------------------------------------------------

def _format_age(seconds: float) -> str:
    """Convert elapsed seconds to a human-readable string."""
    seconds = max(0.0, seconds)
    if seconds < 60:
        return f"{seconds:.0f}s ago"
    minutes = seconds / 60.0
    if minutes < 60:
        return f"{minutes:.1f}min ago"
    hours = minutes / 60.0
    return f"{hours:.1f}h ago"
