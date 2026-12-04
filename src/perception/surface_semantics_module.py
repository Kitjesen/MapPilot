"""Thin Host/Zenoh RPC bridge to the native Rust ``surfaced`` perception daemon."""

from __future__ import annotations

from collections.abc import Callable, Iterable, Mapping
import threading
from typing import Any

from runtime.module import Module
from runtime.registry import register
from runtime.stream import Out
from transport.zenoh_client import (
    ZenohBusError,
    ZenohBusUnavailableError,
    ZenohQuerier,
    ZenohSession,
)

DEFAULT_SURFACE_QUERY_TOPIC = "rt/perception/surface_semantics/query"


def _normalize_label_list(value: Any, field_name: str) -> list[str]:
    if value is None:
        return []
    if isinstance(value, str):
        cleaned = value.strip()
        return [cleaned] if cleaned else []
    if not isinstance(value, Iterable) or isinstance(value, (bytes, bytearray, Mapping)):
        raise ValueError(f"{field_name} must be an iterable of strings")
    out: list[str] = []
    for item in value:
        if not isinstance(item, str):
            raise ValueError(f"{field_name} entries must be strings")
        cleaned = item.strip()
        if cleaned:
            out.append(cleaned)
    return out


def _normalize_labels_dict(labels: Any) -> dict[str, dict[str, Any]] | None:
    if labels is None:
        return None
    if not isinstance(labels, Mapping):
        raise ValueError("labels must be a mapping of surface label to rule dictionary")
    cleaned: dict[str, dict[str, Any]] = {}
    for raw_key, raw_rule in labels.items():
        if not isinstance(raw_key, str):
            raise ValueError("labels keys must be strings")
        key = raw_key.strip().lower()
        if not key:
            continue
        if not isinstance(raw_rule, Mapping):
            raise ValueError(f"labels['{key}'] rule must be a mapping")
        cleaned[key] = dict(raw_rule)
    return cleaned


@register(
    "perception",
    "surface_semantics",
    description="Thin Zenoh RPC bridge to native surfaced terrain semantics daemon",
)
class SurfaceSemanticsModule(Module, layer=3):
    """Forwards Host/Agent surface-semantics queries and preferences to ``surfaced``."""

    surface_status: Out[dict]

    def __init__(
        self,
        *,
        domain_id: int = 0,
        query_topic: str = DEFAULT_SURFACE_QUERY_TOPIC,
        query_timeout_s: float = 2.0,
        query_fn: Callable[[dict[str, Any]], dict[str, Any] | None] | None = None,
        **config: Any,
    ) -> None:
        super().__init__(**config)
        self._domain_id = int(domain_id)
        self._query_topic = str(query_topic or DEFAULT_SURFACE_QUERY_TOPIC).strip()
        if not self._query_topic:
            self._query_topic = DEFAULT_SURFACE_QUERY_TOPIC
        self._query_timeout_s = max(0.2, float(query_timeout_s))
        self._query_fn = query_fn

        self._lock = threading.Lock()
        self._session: ZenohSession | None = None
        self._querier: ZenohQuerier | None = None
        self._last_available = False
        self._last_error = ""
        self._last_status: dict[str, Any] = {}

    def _close_transport_locked(self) -> None:
        if self._querier is not None:
            try:
                self._querier.close()
            except Exception:
                pass
            self._querier = None
        if self._session is not None:
            try:
                self._session.close()
            except Exception:
                pass
            self._session = None

    def _ensure_querier_locked(self) -> ZenohQuerier:
        if self._querier is not None:
            return self._querier
        session = ZenohSession(self._domain_id)
        try:
            querier = session.declare_querier(
                self._query_topic,
                timeout_ms=int(self._query_timeout_s * 1000),
            )
        except Exception:
            session.close()
            raise
        self._session = session
        self._querier = querier
        return querier

    def _unavailable(self, detail: str = "") -> dict[str, Any]:
        return {
            "ok": False,
            "available": False,
            "runtime": "rust",
            "error": "surfaced_unavailable",
            "detail": detail,
            "query_topic": self._query_topic,
        }

    def _request(self, payload: dict[str, Any]) -> dict[str, Any]:
        reply: dict[str, Any] | None
        try:
            with self._lock:
                if self._query_fn is not None:
                    reply = self._query_fn(dict(payload))
                else:
                    querier = self._ensure_querier_locked()
                    reply = querier.get_json(payload)
        except (ZenohBusUnavailableError, ZenohBusError, OSError) as exc:
            with self._lock:
                self._close_transport_locked()
                self._last_available = False
                self._last_error = str(exc) or "surfaced_unavailable"
            return self._unavailable(self._last_error)

        if reply is None:
            with self._lock:
                self._last_available = False
                self._last_error = "no reply from surfaced"
            return self._unavailable("no reply from surfaced")

        if not isinstance(reply, dict):
            with self._lock:
                self._last_available = False
                self._last_error = "invalid reply payload"
            return self._unavailable("invalid reply payload")

        ok = bool(reply.get("ok"))
        with self._lock:
            self._last_available = ok
            self._last_error = "" if ok else str(reply.get("error", ""))
            if ok:
                self._last_status = dict(reply)
        if ok:
            self.surface_status.publish(dict(reply))
        return reply

    def get_surface_semantics(self) -> dict[str, Any]:
        """Fetch live surface classifications, rules, and perception status."""
        return self._request({"op": "get_status"})

    def set_surface_preferences(
        self,
        *,
        avoid: Iterable[str] = (),
        prefer: Iterable[str] = (),
        allow: Iterable[str] = (),
        labels: Mapping[str, Mapping[str, Any]] | None = None,
        instruction: str | None = None,
        reset: bool = False,
    ) -> dict[str, Any]:
        """Validate preference overrides and forward them to ``surfaced``."""
        if instruction is not None and not isinstance(instruction, str):
            raise ValueError("instruction must be a string or None")

        payload: dict[str, Any] = {
            "op": "set_preferences",
            "avoid": _normalize_label_list(avoid, "avoid"),
            "prefer": _normalize_label_list(prefer, "prefer"),
            "allow": _normalize_label_list(allow, "allow"),
            "reset": bool(reset),
        }
        cleaned_labels = _normalize_labels_dict(labels)
        if cleaned_labels is not None:
            payload["labels"] = cleaned_labels
        if instruction is not None:
            payload["instruction"] = instruction.strip()
        return self._request(payload)

    def stop(self) -> None:
        with self._lock:
            self._close_transport_locked()
        super().stop()

    def health(self) -> dict[str, Any]:
        """Return the latest non-blocking RPC reachability snapshot."""
        with self._lock:
            return {
                "runtime": "rust",
                "query_topic": self._query_topic,
                "available": self._last_available,
                "last_error": self._last_error,
            }
