"""lingtu.runtime.stream — Typed data-flow ports and pluggable transport layer.

Inspired by the dimos Stream/Transport pattern, simplified for LingTu:

- Transport (Protocol) — inter-process / cross-node communication abstraction
- LocalTransport       — in-process zero-copy bus (testing & single-process)
- Out[T]               — output port, publishes messages
- In[T]                — input port, receives messages

Design principles:
  1. Zero external dependencies (pure Python typing + threading)
  2. Decoupled from the msgs layer — T can be any type
  3. Transport is optional — Out/In work in pure local-callback mode

Transport and LocalTransport are now defined in runtime.transport.local and
re-exported here for backward compatibility.
"""

from __future__ import annotations

import logging
import threading
import time
from collections.abc import Callable
from typing import (
    Any,
    Generic,
    TypeVar,
    cast,
)

from .transport.local import Transport  # canonical location

logger = logging.getLogger(__name__)

T = TypeVar("T")
_NO_PENDING = object()


# ---------------------------------------------------------------------------
# Out[T] — typed output port
# ---------------------------------------------------------------------------

class Out(Generic[T]):
    """Typed output port.

    Two message delivery paths:
      1. Local callback chain — registered via _add_callback(), called by publish()
      2. External transports — bound via _bind_transport(), additionally sent by publish()

    Counters: msg_count (total published), last_ts (last publish timestamp).
    """

    __slots__ = (
        "_callbacks",
        "_last_error_log_mono",
        "_last_mono",
        "_last_ts",
        "_lock",
        "_msg_count",
        "_msg_type",
        "_name",
        "_publish_errors",
        "_rate_hz",
        "_rate_window_count",
        "_rate_window_start",
        "_transport",
        "_transport_bindings",
        "_transport_topic",
        "owner",
    )

    def __init__(self, msg_type: type, name: str, owner: Any = None) -> None:
        self._name = name
        self._msg_type = msg_type
        self.owner = owner
        self._callbacks: tuple[Callable[[T], None], ...] = ()
        self._transport: Transport | None = None
        self._transport_topic: str | None = None
        self._transport_bindings: tuple[tuple[Transport, str], ...] = ()
        self._msg_count: int = 0
        self._last_ts: float = 0.0
        self._last_mono: float | None = None
        self._lock = threading.Lock()
        # Rate estimation (2-second sliding window)
        self._rate_window_start: float | None = None
        self._rate_window_count: int = 0
        self._rate_hz: float = 0.0
        # Error counting + rate-limited logging (at most once per 5 seconds)
        self._publish_errors: int = 0
        self._last_error_log_mono: float | None = None

    # -- core API ------------------------------------------------------------------

    def publish(self, msg: T) -> None:
        """Publish a message to all local subscribers and external transport."""
        wall = time.time()
        mono = time.monotonic()
        with self._lock:
            self._msg_count += 1
            self._last_ts = wall
            self._last_mono = mono
            # Rate estimation: reset window every 2 seconds
            rws = self._rate_window_start
            if rws is None:
                self._rate_window_start = mono
            else:
                rwc = self._rate_window_count + 1
                elapsed = mono - rws
                if elapsed >= 2.0:
                    self._rate_hz = rwc / elapsed
                    self._rate_window_start = mono
                    self._rate_window_count = 0
                else:
                    self._rate_window_count = rwc
            cbs = self._callbacks
            transport_bindings = self._transport_bindings
        for cb in cbs:
            try:
                cb(msg)
            except Exception:
                err_mono = time.monotonic()
                with self._lock:
                    self._publish_errors += 1
                    if (
                        self._last_error_log_mono is None
                        or err_mono - self._last_error_log_mono >= 5.0
                    ):
                        self._last_error_log_mono = err_mono
                        logger.exception(
                            "Out[%s] callback error (total errors: %d)",
                            self._name, self._publish_errors,
                        )
        # External transports
        if transport_bindings:
            for transport, topic in transport_bindings:
                try:
                    transport.publish(topic, msg)
                except Exception:
                    err_mono = time.monotonic()
                    with self._lock:
                        self._publish_errors += 1
                        if (
                            self._last_error_log_mono is None
                            or err_mono - self._last_error_log_mono >= 5.0
                        ):
                            self._last_error_log_mono = err_mono
                            logger.exception(
                                "Out[%s] transport publish error (total errors: %d)",
                                self._name, self._publish_errors,
                            )

    # -- public API ----------------------------------------------------------------

    def subscribe(self, cb: Callable[[T], Any]) -> Callable[[], None]:
        """Subscribe to this output. Returns an unsubscribe callable.

        Compatible with dimos Out.subscribe() API.
        """
        self._add_callback(cb)
        def unsubscribe() -> None:
            self._remove_callback(cb)
        return unsubscribe

    # -- wiring API (called by HostBuilder) -----------------------------------------

    def _add_callback(self, cb: Callable[[T], None]) -> None:
        """Register a local callback (for Out→In direct wiring)."""
        with self._lock:
            self._callbacks = (*self._callbacks, cb)

    def _remove_callback(self, cb: Callable[[T], None]) -> None:
        """Remove a local callback."""
        with self._lock:
            if cb in self._callbacks:
                idx = self._callbacks.index(cb)
                self._callbacks = self._callbacks[:idx] + self._callbacks[idx + 1 :]

    def _bind_transport(self, transport: Transport, topic: str | None = None) -> None:
        """Bind an external transport layer. topic defaults to the port name."""
        topic_name = topic or self._name
        with self._lock:
            for existing_transport, existing_topic in self._transport_bindings:
                if existing_transport is transport and existing_topic == topic_name:
                    self._transport = transport
                    self._transport_topic = topic_name
                    return
            self._transport_bindings = (*self._transport_bindings, (transport, topic_name))
            self._transport = transport
            self._transport_topic = topic_name

    def _clear_callbacks(self) -> None:
        """Remove all callbacks and transport binding. Called on Module.stop()."""
        with self._lock:
            self._callbacks = ()
            self._transport_bindings = ()
            self._transport = None
            self._transport_topic = None

    # -- properties ----------------------------------------------------------------

    @property
    def name(self) -> str:
        """Port name."""
        return self._name

    @property
    def msg_type(self) -> type:
        """Message type of this port."""
        return self._msg_type

    @property
    def msg_count(self) -> int:
        """Total number of messages published."""
        return self._msg_count

    @property
    def last_ts(self) -> float:
        """Timestamp of last publish (Unix epoch)."""
        return self._last_ts

    @property
    def rate_hz(self) -> float:
        """Estimated publish rate in Hz (2-second window)."""
        return self._rate_hz

    @property
    def publish_errors(self) -> int:
        """Number of callback/transport errors during publish."""
        return self._publish_errors

    @property
    def callback_count(self) -> int:
        """Number of registered local callbacks."""
        with self._lock:
            return len(self._callbacks)

    @property
    def stale_ms(self) -> float:
        """Milliseconds since last publish. -1 if never published."""
        if self._last_mono is None:
            return -1.0
        return max(0.0, (time.monotonic() - self._last_mono) * 1000.0)

    def __repr__(self) -> str:
        if not self._transport_bindings:
            transport_str = ""
        elif len(self._transport_bindings) == 1:
            transport_str = f", transport={self._transport_topic}"
        else:
            transport_str = f", transports={len(self._transport_bindings)}"
        rate_str = f", {self._rate_hz:.1f}Hz" if self._rate_hz > 0 else ""
        return f"Out('{self._name}', {self._msg_type.__name__}, n={self._msg_count}{rate_str}{transport_str})"


# ---------------------------------------------------------------------------
# In[T] — typed input port
# ---------------------------------------------------------------------------

class In(Generic[T]):
    """Typed input port.

    Receives messages via _deliver() (called by Out callbacks or Transport).
    Supports two delivery policies:

    - "all" (default): every message triggers the callback immediately.
    - "latest": only the most recent message is kept. If the callback is
      still running, new messages update ``latest`` in a single pending
      mailbox without re-entering the callback. This prevents slow consumers
      from being overwhelmed while ensuring the newest pending state is
      eventually delivered.

    Set the policy after construction via ``set_policy("latest")``.
    """

    _LATENCY_WINDOW = 256  # circular buffer size for percentile computation

    __slots__ = (
        "_buffer",
        "_buffer_size",
        "_callback",
        "_callback_errors",
        "_deliver_count",
        "_deliver_lock",
        "_drop_count",
        "_executor",
        "_in_callback",
        "_last_deliver_mono",
        "_last_mono",
        "_last_ts",
        "_latency_idx",
        "_latency_ring",
        "_latest",
        "_latest_active",
        "_lock",
        "_max_callback_ms",
        "_msg_count",
        "_msg_type",
        "_name",
        "_pending_latest",
        "_policy",
        "_rate_hz",
        "_rate_window_count",
        "_rate_window_start",
        "_sample_counter",
        "_sample_n",
        "_throttle_interval",
        "_total_callback_ms",
        "owner",
    )

    def __init__(self, msg_type: type, name: str, owner: Any = None) -> None:
        self._name = name
        self._msg_type = msg_type
        self.owner = owner
        self._callback: Callable[[T], None] | None = None
        self._msg_count: int = 0
        self._last_ts: float = 0.0
        self._last_mono: float | None = None
        self._latest: T | None = None
        self._lock = threading.Lock()
        self._policy: str = "all"
        self._in_callback: bool = False
        self._deliver_lock = threading.Lock()
        self._latest_active: bool = False
        self._pending_latest: T | object = _NO_PENDING
        self._executor: Any = None  # ThreadPoolExecutor for "async" policy
        self._drop_count: int = 0
        # Throttle state
        self._throttle_interval: float = 0.0
        self._last_deliver_mono: float | None = None
        # Sample state
        self._sample_n: int = 1
        self._sample_counter: int = 0
        # Buffer state
        self._buffer_size: int = 1
        self._buffer: list = []
        # Rate + latency stats
        self._rate_window_start: float | None = None
        self._rate_window_count: int = 0
        self._rate_hz: float = 0.0
        self._deliver_count: int = 0  # messages actually delivered to callback
        self._callback_errors: int = 0
        self._max_callback_ms: float = 0.0
        self._total_callback_ms: float = 0.0
        # Circular buffer for recent callback latencies (percentile computation)
        self._latency_ring: list[float] = []
        self._latency_idx: int = 0

    # -- Core API ----------------------------------------------------------------

    def subscribe(self, cb: Callable[[T], None]) -> None:
        """Register message callback. Raises RuntimeError if already subscribed."""
        if self._callback is not None:
            raise RuntimeError(
                f"In[{self._name}] already subscribed. "
                f"Each input port accepts exactly one subscriber."
            )
        self._callback = cb

    def _clear_subscriber(self) -> None:
        """Remove callback. Called on Module.stop() to break reference cycles."""
        with self._deliver_lock:
            self._callback = None
            self._pending_latest = _NO_PENDING

    def set_policy(self, policy: str, **kwargs) -> None:
        """Set delivery policy with optional parameters.

        Policies:
            "all"      — deliver every message (default)
            "latest"   — coalesce busy input to one newest pending message
            "throttle" — max N messages/sec (interval=seconds between delivers)
            "sample"   — deliver every Nth message (n=skip count)
            "buffer"   — collect N messages, deliver as batch list (size=batch size)
            "async"    — deliver on a single-worker background executor

        Usage in Module.setup()::

            self.image.set_policy("latest")               # drop old frames
            self.imu.set_policy("throttle", interval=0.1) # max 10Hz
            self.lidar.set_policy("sample", n=5)          # every 5th scan
            self.detections.set_policy("buffer", size=10)  # batch of 10
        """
        valid = ("all", "latest", "throttle", "sample", "buffer", "async")
        if policy not in valid:
            raise ValueError(f"Unknown policy '{policy}', expected one of {valid}")
        self._policy = policy
        if policy == "async":
            import concurrent.futures
            if self._executor is None:
                self._executor = concurrent.futures.ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix=f"in-{self._name}"
                )
        if policy == "throttle":
            self._throttle_interval = kwargs.get("interval", 0.1)
        elif policy == "sample":
            self._sample_n = max(1, kwargs.get("n", 2))
            self._sample_counter = 0
        elif policy == "buffer":
            self._buffer_size = max(1, kwargs.get("size", 10))
            self._buffer = []

    def _invoke_callback(
        self,
        callback: Callable[[Any], None],
        payload: Any,
        *,
        error_label: str = "callback error",
        track_in_callback: bool = True,
        increment_deliver: bool = True,
        t0: float | None = None,
    ) -> None:
        if increment_deliver:
            with self._lock:
                self._deliver_count += 1
        if track_in_callback:
            self._in_callback = True
        start_mono = time.monotonic() if t0 is None else t0
        try:
            callback(payload)
        except Exception:
            with self._lock:
                self._callback_errors += 1
            logger.exception("In[%s] %s", self._name, error_label)
        finally:
            dt_ms = (time.monotonic() - start_mono) * 1000.0
            if dt_ms < 0.0:
                dt_ms = 0.0
            with self._lock:
                self._total_callback_ms += dt_ms
                if dt_ms > self._max_callback_ms:
                    self._max_callback_ms = dt_ms
                ring = self._latency_ring
                if len(ring) < 256:
                    ring.append(dt_ms)
                else:
                    ring[self._latency_idx & 255] = dt_ms
                self._latency_idx += 1
            if track_in_callback:
                self._in_callback = False

    def _deliver(self, msg: T) -> None:
        """Deliver a message (called by Out callback or Transport)."""
        wall = time.time()
        mono = time.monotonic()
        cb = self._callback
        policy = self._policy
        lock = self._lock
        with lock:
            self._msg_count += 1
            self._last_ts = wall
            self._last_mono = mono
            self._latest = msg

            # Rate estimation (2-second sliding window)
            rws = self._rate_window_start
            if rws is None:
                self._rate_window_start = mono
            else:
                rwc = self._rate_window_count + 1
                elapsed = mono - rws
                if elapsed >= 2.0:
                    self._rate_hz = rwc / elapsed
                    self._rate_window_start = mono
                    self._rate_window_count = 0
                else:
                    self._rate_window_count = rwc

            if cb is None:
                return
            if policy == "all":
                self._deliver_count += 1
            elif policy == "throttle":
                if (
                    self._last_deliver_mono is not None
                    and mono - self._last_deliver_mono < self._throttle_interval
                ):
                    self._drop_count += 1
                    return
                self._last_deliver_mono = mono
                self._deliver_count += 1

        if policy in ("all", "throttle"):
            self._in_callback = True
            try:
                cb(msg)
            except Exception:
                with lock:
                    self._callback_errors += 1
                logger.exception("In[%s] callback error", self._name)
            finally:
                dt_ms = (time.monotonic() - mono) * 1000.0
                if dt_ms < 0.0:
                    dt_ms = 0.0
                with lock:
                    self._total_callback_ms += dt_ms
                    if dt_ms > self._max_callback_ms:
                        self._max_callback_ms = dt_ms
                    ring = self._latency_ring
                    if len(ring) < 256:
                        ring.append(dt_ms)
                    else:
                        ring[self._latency_idx & 255] = dt_ms
                    self._latency_idx += 1
                self._in_callback = False
            return

        # -- Policy: async (fire-and-forget on thread pool) --
        if policy == "async":
            with lock:
                self._deliver_count += 1
            self._executor.submit(cb, msg)
            return

        # -- Policy: latest (single-callback drainer + newest pending mailbox) --
        if policy == "latest":
            queued = False
            replaced = False
            with self._deliver_lock:
                callback = self._callback
                if callback is None:
                    return
                if self._latest_active:
                    replaced = self._pending_latest is not _NO_PENDING
                    self._pending_latest = msg
                    queued = True
                else:
                    self._latest_active = True
                    current = msg

            if queued:
                if replaced:
                    with lock:
                        self._drop_count += 1
                return

            try:
                while True:
                    self._invoke_callback(callback, current, track_in_callback=False)

                    with self._deliver_lock:
                        if self._callback is not callback:
                            self._pending_latest = _NO_PENDING
                            self._latest_active = False
                            return
                        pending = self._pending_latest
                        if pending is _NO_PENDING:
                            self._latest_active = False
                            return
                        self._pending_latest = _NO_PENDING
                        current = cast(T, pending)
            except BaseException:
                # Never leave the mailbox permanently active on process-level
                # exceptions such as KeyboardInterrupt or SystemExit.
                with self._deliver_lock:
                    self._latest_active = False
                    self._pending_latest = _NO_PENDING
                raise

        # -- Policy: sample (every Nth) --
        if policy == "sample":
            with lock:
                self._sample_counter += 1
                if self._sample_counter < self._sample_n:
                    self._drop_count += 1
                    return
                self._sample_counter = 0

        # -- Policy: buffer (collect batch) --
        if policy == "buffer":
            with lock:
                self._buffer.append(msg)
                if len(self._buffer) < self._buffer_size:
                    return
                batch = list(self._buffer)
                self._buffer.clear()
                self._deliver_count += 1
            self._invoke_callback(
                cb,
                batch,
                error_label="buffer callback error",
                increment_deliver=False,
            )
            return

        # -- Policy: sample -> deliver single --
        self._invoke_callback(cb, msg)

    # -- properties ----------------------------------------------------------------

    @property
    def name(self) -> str:
        """Port name."""
        return self._name

    @property
    def msg_type(self) -> type:
        """Message type of this port."""
        return self._msg_type

    @property
    def msg_count(self) -> int:
        """Total number of messages received."""
        return self._msg_count

    @property
    def last_ts(self) -> float:
        """Timestamp of last message (Unix epoch)."""
        return self._last_ts

    @property
    def latest(self) -> T | None:
        """Most recent message, or None if nothing received yet."""
        return self._latest

    @property
    def connected(self) -> bool:
        """True if a callback has been registered."""
        return self._callback is not None

    @property
    def policy(self) -> str:
        """Delivery policy — see set_policy() for supported values."""
        return self._policy

    @property
    def drop_count(self) -> int:
        """Number of messages dropped due to backpressure (latest policy)."""
        return self._drop_count

    @property
    def rate_hz(self) -> float:
        """Estimated receive rate in Hz (2-second window)."""
        return self._rate_hz

    @property
    def deliver_count(self) -> int:
        """Number of messages actually delivered to callback."""
        return self._deliver_count

    @property
    def callback_errors(self) -> int:
        """Number of exceptions raised by callback."""
        return self._callback_errors

    @property
    def max_callback_ms(self) -> float:
        """Maximum callback execution time in milliseconds."""
        return self._max_callback_ms

    @property
    def avg_callback_ms(self) -> float:
        """Average callback execution time in milliseconds."""
        if self._deliver_count == 0:
            return 0.0
        return self._total_callback_ms / self._deliver_count

    @property
    def stale_ms(self) -> float:
        """Milliseconds since last message. -1 if never received."""
        if self._last_mono is None:
            return -1.0
        return max(0.0, (time.monotonic() - self._last_mono) * 1000.0)

    # -- latency percentile tracking -------------------------------------------

    def _record_latency(self, ms: float) -> None:
        """Append to rolling circular buffer (hot path — no allocation after warmup)."""
        ring = self._latency_ring
        if len(ring) < self._LATENCY_WINDOW:
            ring.append(ms)
        else:
            ring[self._latency_idx % self._LATENCY_WINDOW] = ms
        self._latency_idx += 1

    def latency_percentiles(self) -> dict:
        """Return p50/p95/p99/max from the last _LATENCY_WINDOW callbacks.

        Returns empty dict if no data yet. Sorts a copy of the buffer
        on-demand (called via health(), not on the hot path).
        """
        ring = self._latency_ring
        n = len(ring)
        if n == 0:
            return {}
        s = sorted(ring)
        return {
            "p50_ms": round(s[n * 50 // 100], 2),
            "p95_ms": round(s[min(n - 1, n * 95 // 100)], 2),
            "p99_ms": round(s[min(n - 1, n * 99 // 100)], 2),
            "max_ms": round(s[-1], 2),
            "samples": n,
        }

    def __repr__(self) -> str:
        status = "connected" if self._callback else "idle"
        policy_str = f", policy={self._policy}" if self._policy != "all" else ""
        drop_str = f", dropped={self._drop_count}" if self._drop_count else ""
        rate_str = f", {self._rate_hz:.1f}Hz" if self._rate_hz > 0 else ""
        return (
            f"In('{self._name}', {self._msg_type.__name__}, n={self._msg_count}, "
            f"{status}{policy_str}{drop_str}{rate_str})"
        )
