"""Canonical localization-status values shared by runtime adapters."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Protocol

DEGENERACY_LEVELS = frozenset({"NONE", "MILD", "SEVERE", "CRITICAL", "UNKNOWN"})


@dataclass(frozen=True)
class RelocalizationResult:
    """Structured result for saved-map or global relocalization commands."""

    success: bool
    message: str
    quality: float | None = None
    stdout: str = ""
    stderr: str = ""
    returncode: int | None = None
    timed_out: bool = False
    details: Mapping[str, Any] = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        return self.success


class RelocalizationService(Protocol):
    """Backend-neutral localization commands used by navigation and Gateway."""

    def trigger_global_relocalize(
        self,
        *,
        timeout_s: float = 45.0,
    ) -> RelocalizationResult:
        ...

    def query_global_relocalize_status(
        self,
        *,
        timeout_s: float = 5.0,
    ) -> RelocalizationResult:
        ...

    def relocalize_saved_map(
        self,
        map_id: str,
        x: float,
        y: float,
        yaw: float,
        *,
        z: float = 0.0,
        timeout_s: float = 30.0,
    ) -> RelocalizationResult:
        ...

    def track_against_map(
        self,
        *,
        timeout_s: float = 10.0,
    ) -> RelocalizationResult:
        ...


class Localization:
    """Stable localization API over an optional runtime backend.

    Module discovery and transport selection happen during product assembly.
    Consumers keep this object and never reach into the selected module or DDS
    adapter directly.
    """

    def __init__(self, backend: RelocalizationService | None = None) -> None:
        self._backend = backend

    @property
    def backend(self) -> RelocalizationService | None:
        return self._backend

    @property
    def available(self) -> bool:
        return self._backend is not None

    def bind(self, backend: RelocalizationService | None) -> None:
        self._backend = backend

    @staticmethod
    def _unavailable(command: str) -> RelocalizationResult:
        return RelocalizationResult(
            success=False,
            message="relocalization service unavailable",
            details={"code": "unavailable", "command": command},
        )

    def trigger_global_relocalize(self, *, timeout_s: float = 45.0) -> RelocalizationResult:
        if self._backend is None:
            return self._unavailable("global_relocalize")
        return self._backend.trigger_global_relocalize(timeout_s=timeout_s)

    def query_global_relocalize_status(self, *, timeout_s: float = 5.0) -> RelocalizationResult:
        if self._backend is None:
            return self._unavailable("relocalization_status")
        query = getattr(self._backend, "query_global_relocalize_status", None)
        if not callable(query):
            return RelocalizationResult(
                success=False,
                message="relocalization status is not supported by the active backend",
                details={"code": "unsupported", "command": "relocalization_status"},
            )
        return query(timeout_s=timeout_s)

    def relocalize_saved_map(
        self,
        map_id: str,
        x: float,
        y: float,
        yaw: float,
        *,
        z: float = 0.0,
        timeout_s: float = 30.0,
    ) -> RelocalizationResult:
        if self._backend is None:
            return self._unavailable("relocalize_saved_map")
        return self._backend.relocalize_saved_map(
            map_id,
            x,
            y,
            yaw,
            z=z,
            timeout_s=timeout_s,
        )

    def start_map_tracking(self, *, timeout_s: float = 10.0) -> RelocalizationResult:
        """Start low-rate correction against the Product-selected map."""
        if self._backend is None:
            return self._unavailable("start_map_tracking")
        track = getattr(self._backend, "track_against_map", None)
        if not callable(track):
            return RelocalizationResult(
                success=False,
                message="saved-map tracking is not supported by the active backend",
                details={"code": "unsupported", "command": "start_map_tracking"},
            )
        return track(timeout_s=timeout_s)


def degeneracy_level(status: Mapping[str, Any]) -> str:
    """Translate native diagnostics into the public degeneracy enum."""

    raw = status.get("ltlio_degeneracy")
    if isinstance(raw, Mapping) and raw.get("available") is False:
        return "UNKNOWN"
    existing = str(status.get("degeneracy") or "").strip().upper()
    if existing in DEGENERACY_LEVELS:
        return existing

    diagnostics = raw if isinstance(raw, Mapping) else status
    detected_value = diagnostics.get("detected", diagnostics.get("degeneracy_detected"))
    count_value = diagnostics.get("degenerate_dof_count")
    try:
        dof_count = None if count_value is None else max(0, int(count_value))
    except (TypeError, ValueError):
        dof_count = None

    if detected_value is None and dof_count is None:
        return "UNKNOWN"
    detected = bool(detected_value) if detected_value is not None else bool(dof_count)
    if not detected:
        return "NONE"
    if dof_count == 1:
        return "MILD"
    if dof_count is not None and dof_count >= 6:
        return "CRITICAL"
    return "SEVERE"
