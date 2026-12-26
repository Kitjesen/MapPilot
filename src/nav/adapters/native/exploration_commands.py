"""Exploration-session commands over the process-wide native command client."""

from __future__ import annotations

import math
import os
import re
from typing import Any

from nav.adapters.native.abi import (
    NativeCommandClientError,
    _SessionView,
    _session_view,
)

ExplorationCommandClientError = NativeCommandClientError

DIRECTED_TARGET_MAX_ABS_COORDINATE_M = 1_000_000.0
DIRECTED_TARGET_MAX_TTL_S = 3_600.0
_EXPLORATION_RUN_ID_PATTERN = re.compile(r"^[0-7][0-9A-HJKMNP-TV-Z]{25}$")


def normalize_exploration_identity(
    exploration_run_id: Any,
    product_session_id: Any,
) -> tuple[str, str]:
    """Validate caller-owned run and Product-session identities."""

    run_id = str(exploration_run_id or "")
    if not _EXPLORATION_RUN_ID_PATTERN.fullmatch(run_id):
        raise ValueError("exploration_run_id must be a canonical uppercase 26-character ULID")
    session_id = str(product_session_id or "").strip()
    if not session_id:
        raise ValueError("exploration product_session_id is required")
    return run_id, session_id


def _finite_directed_target_value(value: Any, label: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"directed target {label} must be a finite number") from exc
    if not math.isfinite(number):
        raise ValueError(f"directed target {label} must be a finite number")
    return number


def normalize_directed_target(x: Any, y: Any, ttl_s: Any) -> tuple[float, float, float]:
    """Validate a map-frame target before it crosses the native C ABI."""

    target_x = _finite_directed_target_value(x, "x")
    target_y = _finite_directed_target_value(y, "y")
    target_ttl_s = _finite_directed_target_value(ttl_s, "ttl_s")
    for value, label in ((target_x, "x"), (target_y, "y")):
        if abs(value) > DIRECTED_TARGET_MAX_ABS_COORDINATE_M:
            raise ValueError(
                f"directed target {label} must be within +/-{DIRECTED_TARGET_MAX_ABS_COORDINATE_M:g} m"
            )
    if not 0.0 < target_ttl_s <= DIRECTED_TARGET_MAX_TTL_S:
        raise ValueError(f"directed target ttl_s must be in (0, {DIRECTED_TARGET_MAX_TTL_S:g}]")
    return target_x, target_y, target_ttl_s


class NativeExplorationCommandClient(_SessionView):
    """Narrow interface for the native exploration lifecycle FSM."""

    def __init__(
        self,
        library_path: str | os.PathLike[str],
        *,
        domain_id: int = 0,
        timeout_ms: int = 1000,
        library: Any | None = None,
    ) -> None:
        super().__init__(
            library_path, domain_id=domain_id, timeout_ms=timeout_ms, library=library,
        )

    def start(
        self,
        exploration_run_id: str,
        product_session_id: str,
        *,
        reason: str = "operator_start",
        request_id: str | None = None,
    ) -> dict[str, object]:
        return self._reason_command(
            "lingtu_nav_client_start_exploration",
            exploration_run_id, product_session_id,
            reason or "operator_start", request_id,
            timeout_ms=self._session.goal_timeout_ms,
        )

    def pause(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_pause",
        *,
        request_id: str | None = None,
    ) -> dict[str, object]:
        return self._reason_command(
            "lingtu_nav_client_pause_exploration",
            exploration_run_id, product_session_id, reason, request_id,
        )

    def resume(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_resume",
        *,
        request_id: str | None = None,
    ) -> dict[str, object]:
        return self._reason_command(
            "lingtu_nav_client_resume_exploration",
            exploration_run_id, product_session_id, reason, request_id,
        )

    def stop(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_stop",
        *,
        request_id: str | None = None,
    ) -> dict[str, object]:
        return self._reason_command(
            "lingtu_nav_client_stop_exploration",
            exploration_run_id, product_session_id, reason, request_id,
        )

    def set_directed_target(
        self,
        x: float,
        y: float,
        ttl_s: float,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_directed_explore",
        *,
        request_id: str | None = None,
    ) -> dict[str, object]:
        target_x, target_y, target_ttl_s = normalize_directed_target(x, y, ttl_s)
        run_id, session_id = normalize_exploration_identity(exploration_run_id, product_session_id)
        return self._command(
            "lingtu_nav_client_set_directed_exploration_target",
            run_id,
            request_id,
            str(request_id or "").encode("utf-8"),
            run_id.encode("utf-8"),
            target_x,
            target_y,
            target_ttl_s,
            session_id.encode("utf-8"),
            str(reason or "operator_directed_explore").encode("utf-8"),
            self._session.goal_timeout_ms,
        )

    def clear_directed_target(
        self,
        exploration_run_id: str,
        product_session_id: str,
        reason: str = "operator_clear_directed_explore",
        *,
        request_id: str | None = None,
    ) -> dict[str, object]:
        return self._reason_command(
            "lingtu_nav_client_clear_directed_exploration_target",
            exploration_run_id, product_session_id,
            reason or "operator_clear_directed_explore", request_id,
        )

    def configure_route(
        self,
        route: str,
        product_session_id: str,
        *,
        map_id: str = "",
        map_content_epoch: int = 0,
        map_frame: str = "map",
        occupancy_path: str = "",
        reason: str = "mode_switch",
        timeout_ms: int = 5000,
        request_id: str | None = None,
    ) -> dict[str, object]:
        session_id = str(product_session_id or "").strip()
        if not session_id:
            raise ValueError("exploration product_session_id is required")
        return self._session.configure_exploration_route(
            route=route, product_session_id=session_id, map_id=map_id,
            map_content_epoch=map_content_epoch, map_frame=map_frame,
            occupancy_path=occupancy_path, request_id=request_id or "",
            reason=reason, timeout_ms=timeout_ms,
        )

    def _reason_command(
        self,
        function_name: str,
        exploration_run_id: str,
        product_session_id: str,
        reason: str,
        request_id: str | None,
        *,
        timeout_ms: int | None = None,
    ) -> dict[str, object]:
        run_id, session_id = normalize_exploration_identity(exploration_run_id, product_session_id)
        return self._command(
            function_name,
            run_id,
            request_id,
            str(request_id or "").encode("utf-8"),
            run_id.encode("utf-8"),
            session_id.encode("utf-8"),
            str(reason).encode("utf-8"),
            self._session.cancel_timeout_ms if timeout_ms is None else timeout_ms,
        )

    def _command(
        self,
        function_name: str,
        exploration_run_id: str,
        request_id: str | None,
        *arguments: object,
    ) -> dict[str, object]:
        receipt = self._session.call_with_exploration_receipt(function_name, *arguments)
        if receipt.get("exploration_run_id") != exploration_run_id:
            raise NativeCommandClientError(
                "native exploration command returned the wrong exploration_run_id"
            )
        expected_request_id = str(request_id or "")
        if expected_request_id and receipt.get("request_id") != expected_request_id:
            raise NativeCommandClientError(
                "native exploration command returned the wrong request_id"
            )
        return receipt


def get_native_exploration_command_client(
    *, required: bool = False,
) -> NativeExplorationCommandClient | None:
    """Return the exploration view of the process-wide native command session."""

    return _session_view(NativeExplorationCommandClient, required=required)
