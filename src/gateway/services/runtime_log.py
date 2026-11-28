"""Structured backend runtime event log with in-memory ring buffer and JSONL persistence."""

from __future__ import annotations

import json
import os
import pathlib
import threading
import time
import uuid
from collections import deque
from typing import Any

MAX_MEMORY_ENTRIES = 500
MAX_FILE_LINES = 2000
VALID_LEVELS = frozenset({"info", "ok", "warn", "error"})
VALID_CATEGORIES = frozenset({"nav", "mode", "task", "safety", "asset", "system"})

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[3]


class RuntimeLogStore:
    """Thread-safe ring buffer backed by an append-only JSONL file."""

    def __init__(self, path: pathlib.Path | None = None, max_entries: int = MAX_MEMORY_ENTRIES) -> None:
        self._lock = threading.Lock()
        self._max_entries = max(50, max_entries)
        self._entries: deque[dict[str, Any]] = deque(maxlen=self._max_entries)
        self._path = path or self._default_path()
        self._load_existing()

    @staticmethod
    def _default_path() -> pathlib.Path:
        override = os.environ.get("LINGTU_RUNTIME_LOG_PATH", "").strip()
        if override:
            return pathlib.Path(override)
        repo_logs = _REPO_ROOT / "logs"
        if (repo_logs.exists() and os.access(repo_logs, os.W_OK)) or (
            not repo_logs.exists() and os.access(_REPO_ROOT, os.W_OK)
        ):
            return repo_logs / "runtime_events.jsonl"
        return pathlib.Path.home() / "logs" / "runtime_events.jsonl"

    def _load_existing(self) -> None:
        if not self._path.is_file():
            return
        try:
            lines = self._path.read_text(encoding="utf-8", errors="ignore").splitlines()
            for raw in lines[-self._max_entries :]:
                if not raw.strip():
                    continue
                item = json.loads(raw)
                if isinstance(item, dict) and isinstance(item.get("message"), str):
                    self._entries.append(item)
        except Exception:
            pass

    def _append_disk(self, entry: dict[str, Any]) -> None:
        try:
            self._path.parent.mkdir(parents=True, exist_ok=True)
            line = json.dumps(entry, ensure_ascii=False, separators=(",", ":")) + "\n"
            with self._path.open("a", encoding="utf-8") as fh:
                fh.write(line)
            if self._path.stat().st_size > 1_048_576:
                tail = self._path.read_text(encoding="utf-8", errors="ignore").splitlines()[-MAX_FILE_LINES:]
                self._path.write_text("\n".join(tail) + "\n", encoding="utf-8")
        except OSError:
            pass

    def record(
        self,
        message: str,
        *,
        level: str = "info",
        category: str = "system",
        detail: str = "",
        source: str = "gateway",
    ) -> dict[str, Any]:
        clean_msg = str(message or "").strip()
        if not clean_msg:
            return {}
        norm_level = level if level in VALID_LEVELS else "info"
        norm_cat = category if category in VALID_CATEGORIES else "system"
        entry = {
            "id": f"log-{uuid.uuid4().hex[:10]}",
            "ts": time.time(),
            "level": norm_level,
            "category": norm_cat,
            "message": clean_msg[:240],
            "detail": str(detail or "").strip()[:160],
            "source": str(source or "gateway")[:32],
        }
        with self._lock:
            self._entries.append(entry)
            self._append_disk(entry)
        return entry

    def query(self, *, level: str | None = None, category: str | None = None, limit: int = 120) -> list[dict[str, Any]]:
        bounded = max(1, min(self._max_entries, int(limit)))
        with self._lock:
            items = list(self._entries)
        items.reverse()
        if level and level in VALID_LEVELS:
            items = [x for x in items if x.get("level") == level]
        if category and category in VALID_CATEGORIES:
            items = [x for x in items if x.get("category") == category]
        return items[:bounded]

    def export_jsonl(self) -> bytes:
        with self._lock:
            lines = [json.dumps(item, ensure_ascii=False) for item in self._entries]
        return ("\n".join(lines) + ("\n" if lines else "")).encode("utf-8")

    def clear(self) -> None:
        with self._lock:
            self._entries.clear()
            try:
                if self._path.exists():
                    self._path.write_text("", encoding="utf-8")
            except OSError:
                pass


_STORE_LOCK = threading.Lock()
_DEFAULT_STORE: RuntimeLogStore | None = None


def get_runtime_log_store() -> RuntimeLogStore:
    global _DEFAULT_STORE
    with _STORE_LOCK:
        if _DEFAULT_STORE is None:
            _DEFAULT_STORE = RuntimeLogStore()
        return _DEFAULT_STORE


def record_runtime_log(
    message: str,
    *,
    level: str = "info",
    category: str = "system",
    detail: str = "",
    source: str = "gateway",
) -> dict[str, Any]:
    return get_runtime_log_store().record(
        message,
        level=level,
        category=category,
        detail=detail,
        source=source,
    )
