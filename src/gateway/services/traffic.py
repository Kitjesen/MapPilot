"""Traffic policy helpers for Gateway realtime channels."""

from __future__ import annotations

import asyncio
import json
import math
import time
import weakref
from collections import deque
from collections.abc import Mapping
from typing import Any

DEFAULT_SSE_QUEUE_MAXSIZE = 128
DEFAULT_CLOUD_QUEUE_MAXSIZE = 2
SSE_EVENT_SCHEMA_VERSION = 1
SSE_RETRY_MS = 3000
DEFAULT_SSE_RASTER_MIN_INTERVAL_S = 1.0
SSE_EVENT_TYPES = (
    "snapshot",
    "ping",
    "odometry",
    "joint_state",
    "robot_status",
    "slam_status",
    "map_cloud",
    "map_scene",
    "scene_graph",
    "visual_servo_status",
    "safety",
    "navigation_status",
    "inspection_task_event",
    "lease",
    "command_ack",
    "eval",
    "dialogue",
    "gnss_fusion",
    "slam_diag",
    "slam_drift",
    "session",
    "exploring",
    "global_path",
    "local_path",
    "native_traversability",
    "agent_message",
    "agent_turn",
    "agent_approval",
    "agent_thought",
)
SSE_DIAGNOSTIC_EVENT_TYPES = (
    "gnss_fusion",
    "slam_diag",
    "slam_drift",
)
DROP_OLDEST_POLICY = "drop_oldest"
SSE_LATEST_STATE_TYPES = frozenset({
    "odometry", "joint_state", "robot_status", "slam_status", "map_cloud", "map_scene",
    "scene_graph", "visual_servo_status", "safety", "navigation_status",
    "lease", "gnss_fusion", "slam_diag", "slam_drift", "exploring",
    "global_path", "local_path",
    "native_traversability",
})

RECOMMENDED_CLIENT_RATES_HZ: dict[str, float] = {
    "bootstrap": 0.0,
    "state": 1.0,
    "session": 1.0,
    "health": 0.2,
    "path": 2.0,
    "scene_graph": 1.0,
}


class BroadcastEvent(dict):
    """Dict event payload with lazy cached JSON serialization across subscribers."""

    __slots__ = ("_cached_json", "_cached_sse")

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        super().__init__(*args, **kwargs)
        self._cached_json: str | None = None
        self._cached_sse: str | None = None

    def _invalidate(self) -> None:
        self._cached_json = None
        self._cached_sse = None

    def __setitem__(self, key: Any, value: Any) -> None:
        self._invalidate()
        super().__setitem__(key, value)

    def __delitem__(self, key: Any) -> None:
        self._invalidate()
        super().__delitem__(key)

    def pop(self, *args: Any) -> Any:
        self._invalidate()
        return super().pop(*args)

    def update(self, *args: Any, **kwargs: Any) -> None:
        self._invalidate()
        super().update(*args, **kwargs)

    def clear(self) -> None:
        self._invalidate()
        super().clear()

    def json_text(self) -> str:
        cached = self._cached_json
        if cached is None:
            cached = json.dumps(self, separators=(",", ":"))
            self._cached_json = cached
        return cached


class LatestStateQueue(asyncio.Queue):
    """asyncio.Queue subclass with O(1) latest-state coalescing and eviction."""

    def _init(self, maxsize: int) -> None:
        # CPython asyncio.Queue.qsize() / empty() read self._queue directly.
        self._queue: dict[int, Any] = {}
        self._state_keys: dict[str, int] = {}
        self._seq: int = 0

    def _put(self, item: Any) -> None:
        seq = self._seq
        self._seq = seq + 1
        self._queue[seq] = item
        if isinstance(item, Mapping):
            etype = item.get("type")
            if etype in SSE_LATEST_STATE_TYPES:
                self._state_keys.pop(etype, None)
                self._state_keys[etype] = seq

    def _get(self) -> Any:
        key = next(iter(self._queue))
        item = self._queue.pop(key)
        if isinstance(item, Mapping):
            etype = item.get("type")
            if etype in SSE_LATEST_STATE_TYPES and self._state_keys.get(etype) == key:
                del self._state_keys[etype]
        return item

    def put_latest(self, item: Any) -> bool:
        """O(1) equivalent of put_latest() for LatestStateQueue."""
        maxsize = self.maxsize
        if maxsize <= 0:
            # Unbounded queue: never drops on capacity; still coalesce state if needed.
            if isinstance(item, Mapping):
                etype = item.get("type")
                if etype in SSE_LATEST_STATE_TYPES:
                    old_key = self._state_keys.pop(etype, None)
                    if old_key is not None:
                        self._queue.pop(old_key, None)
                        self._put(item)
                        return True
            self.put_nowait(item)
            return False

        if not isinstance(item, Mapping):
            if len(self._queue) >= maxsize:
                self._get()
                self._put(item)
                return True
            self.put_nowait(item)
            return False

        etype = item.get("type")
        is_state = etype in SSE_LATEST_STATE_TYPES
        if is_state:
            old_key = self._state_keys.pop(etype, None)
            if old_key is not None:
                self._queue.pop(old_key, None)
                self._put(item)
                return True

        if len(self._queue) >= maxsize:
            if self._state_keys:
                oldest_type = next(iter(self._state_keys))
                oldest_key = self._state_keys.pop(oldest_type)
                self._queue.pop(oldest_key, None)
                self._put(item)
                return True
            if is_state:
                return True
            self._get()
            self._put(item)
            return True

        self.put_nowait(item)
        return False


class _PlainQueueTracker:
    __slots__ = ("last_len", "last_tail", "state_slots")

    def __init__(self) -> None:
        # FIFO-ordered map of state event_type -> (queued_obj, hinted_deque_index)
        self.state_slots: dict[str, tuple[Any, int]] = {}
        self.last_tail: Any = None
        self.last_len: int = -1

    def resync(self, dq: deque[Any]) -> None:
        slots: dict[str, tuple[Any, int]] = {}
        for idx, queued in enumerate(dq):
            if isinstance(queued, Mapping):
                etype = queued.get("type")
                if etype in SSE_LATEST_STATE_TYPES:
                    slots.pop(etype, None)
                    slots[etype] = (queued, idx)
        self.state_slots = slots

    def find_and_remove(self, dq: deque[Any], etype: str) -> bool:
        entry = self.state_slots.pop(etype, None)
        if entry is None:
            return False
        obj, hint = entry
        n = len(dq)
        if n == 0:
            return False
        start = hint if hint < n else n - 1
        for idx in range(start, -1, -1):
            if dq[idx] is obj:
                del dq[idx]
                return True
        return False


_PLAIN_QUEUE_TRACKERS: weakref.WeakKeyDictionary[asyncio.Queue, _PlainQueueTracker] = (
    weakref.WeakKeyDictionary()
)


def put_latest(queue: asyncio.Queue, item: Any) -> bool:
    """Keep current state and give one-shot events priority under pressure."""
    if isinstance(queue, LatestStateQueue):
        return queue.put_latest(item)

    if not isinstance(item, Mapping):
        if queue.full():
            queue.get_nowait()
            queue.put_nowait(item)
            return True
        queue.put_nowait(item)
        return False

    dq = getattr(queue, "_queue", None)
    maxsize = queue.maxsize
    if isinstance(dq, deque) and maxsize > 0:
        tracker = _PLAIN_QUEUE_TRACKERS.get(queue)
        if tracker is None:
            tracker = _PlainQueueTracker()
            _PLAIN_QUEUE_TRACKERS[queue] = tracker
            if dq:
                tracker.resync(dq)
        elif not dq:
            tracker.state_slots.clear()
        elif dq[-1] is not tracker.last_tail or len(dq) > tracker.last_len:
            tracker.resync(dq)

        etype = item.get("type")
        is_state = etype in SSE_LATEST_STATE_TYPES

        if is_state and etype in tracker.state_slots:
            if tracker.find_and_remove(dq, etype):
                dq.append(item)
                tracker.state_slots[etype] = (item, len(dq) - 1)
                tracker.last_tail = item
                tracker.last_len = len(dq)
                return True

        if len(dq) >= maxsize:
            evicted = False
            while tracker.state_slots:
                oldest_type = next(iter(tracker.state_slots))
                if tracker.find_and_remove(dq, oldest_type):
                    evicted = True
                    break
            if evicted:
                dq.append(item)
                if is_state:
                    tracker.state_slots[etype] = (item, len(dq) - 1)
                tracker.last_tail = item
                tracker.last_len = len(dq)
                return True
            if is_state:
                tracker.last_tail = dq[-1] if dq else None
                tracker.last_len = len(dq)
                return True
            dq.popleft()
            dq.append(item)
            tracker.last_tail = item
            tracker.last_len = len(dq)
            return True

        queue.put_nowait(item)
        if is_state:
            tracker.state_slots[etype] = (item, len(dq) - 1)
        tracker.last_tail = item
        tracker.last_len = len(dq)
        return False

    if item.get("type") not in SSE_LATEST_STATE_TYPES and not queue.full():
        queue.put_nowait(item)
        return False

    items: list[Any] = []
    while not queue.empty():
        items.append(queue.get_nowait())
    dropped = put_bounded(items, item, maxsize)
    for queued in items:
        queue.put_nowait(queued)
    return dropped


def put_bounded(items: list[Any], item: Any, capacity: int) -> bool:
    """Apply the SSE policy before or after an event-loop handoff."""
    event_type = item.get("type") if isinstance(item, Mapping) else None
    is_state = event_type in SSE_LATEST_STATE_TYPES
    if is_state:
        for index, queued in enumerate(items):
            if isinstance(queued, Mapping) and queued.get("type") == event_type:
                del items[index]
                items.append(item)
                return True
    if len(items) >= capacity:
        state_index = next(
            (index for index, queued in enumerate(items)
             if isinstance(queued, Mapping) and queued.get("type") in SSE_LATEST_STATE_TYPES),
            None,
        )
        if is_state and state_index is None:
            return True
        del items[state_index if state_index is not None else 0]
        items.append(item)
        return True
    items.append(item)
    return False


def prepare_sse_delivery(event: Mapping[str, Any], *, now: float | None = None) -> dict[str, Any] | None:
    """Refresh display sample age at dequeue, without rebasing its source clock."""
    if event.get("type") != "joint_state":
        return event if isinstance(event, BroadcastEvent) else dict(event)
    stamp = event.get("stamp")
    if not isinstance(stamp, (float, int)) or not math.isfinite(stamp) or stamp <= 0:
        return None
    age_s = (time.time() if now is None else now) - stamp
    if age_s > 2.0 or age_s < -1.0:
        return None
    return {**event, "source_age_s": max(0.0, age_s)}


def normalize_sse_event(
    event: Any,
    *,
    event_id: int | None = None,
    now: float | None = None,
) -> dict[str, Any]:
    """Return the stable SSE event envelope used by App/Web clients."""
    payload = dict(event) if isinstance(event, Mapping) else {"data": event}
    if not isinstance(payload.get("type"), str) or not payload.get("type"):
        payload["type"] = "event"
    payload.setdefault("schema_version", SSE_EVENT_SCHEMA_VERSION)
    payload.setdefault("ts", time.time() if now is None else now)
    if event_id is not None:
        payload["event_id"] = int(event_id)
    return payload


def format_sse_message(
    event: Mapping[str, Any],
    *,
    event_id: int | None = None,
    retry_ms: int | None = None,
) -> str:
    """Format a Server-Sent Event without a named event type.

    Browser EventSource delivers unnamed events through ``onmessage``. Keeping
    the event type inside JSON preserves the existing web hook behavior while
    still giving clients ``Last-Event-ID`` support.
    """
    if isinstance(event, BroadcastEvent) and event_id is None and retry_ms is None:
        cached_sse = event._cached_sse
        if cached_sse is not None:
            return cached_sse
        resolved_id: int | None = None
        raw_id = event.get("event_id")
        if raw_id is not None:
            try:
                resolved_id = int(raw_id)
            except (TypeError, ValueError):
                resolved_id = None
        prefix = f"id: {resolved_id}\n" if resolved_id is not None else ""
        formatted = f"{prefix}data: {event.json_text()}\n\n"
        event._cached_sse = formatted
        return formatted

    parts: list[str] = []
    if retry_ms is not None:
        parts.append(f"retry: {int(retry_ms)}")
    resolved_id = event_id
    if resolved_id is None and event.get("event_id") is not None:
        try:
            resolved_id = int(event["event_id"])
        except (TypeError, ValueError):
            resolved_id = None
    if resolved_id is not None:
        parts.append(f"id: {resolved_id}")
    if isinstance(event, BroadcastEvent):
        data_json = event.json_text()
    elif type(event) is dict:
        data_json = json.dumps(event, separators=(",", ":"))
    else:
        data_json = json.dumps(dict(event), separators=(",", ":"))
    parts.append(f"data: {data_json}")
    return "\n".join(parts) + "\n\n"


def snapshot(gw: Any) -> dict[str, Any]:
    """Return one consistent traffic snapshot across SSE and binary streams."""
    from gateway.services.sse import handoff_stats

    with gw._sse_lock:
        queue_depths = [queue.qsize() for queue in gw._sse_queues]
        handoff_depths = [handoff_stats(queue)[0] for queue in gw._sse_queues]
        sse = {
            "clients": len(gw._sse_queues),
            "queue_maxsize": gw._sse_queue_maxsize,
            "queue_depths": queue_depths,
            "handoff_depths": handoff_depths,
            "max_depth_seen": gw._sse_max_depth_seen,
            "latest_event_id": gw._sse_event_seq,
            "published_events": gw._sse_published_events,
            "dropped_events": gw._sse_dropped_events,
            "suppressed_events": dict(gw._sse_suppressed_events),
            "raster_min_interval_s": gw._sse_raster_min_interval_s,
            "drop_policy": DROP_OLDEST_POLICY,
        }
    realtime = gw._cloud_viewer.traffic_snapshot()
    return {
        "sse": sse,
        "cloud": realtime["cloud"],
        "scan": realtime["scan"],
        "recommended_client_rates_hz": dict(RECOMMENDED_CLIENT_RATES_HZ),
    }
