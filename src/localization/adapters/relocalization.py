"""Native saved-map relocalization adapter over liblingtu_nav_client."""

from __future__ import annotations

import os
import subprocess
from collections.abc import Mapping
from typing import Any

from localization.service import RelocalizationResult
from localization.slam_control import (
    explicit_slam_control_binary as _explicit_control_binary,
)
from localization.slam_control import (
    last_json_object as _last_json_line,
)
from localization.slam_control import (
    native_slam_client as _native_slam_client,
)
from localization.slam_control import (
    normalize_slam_action as _normalize_slam_action,
)
from runtime.registry import register

_TIMEOUT_MESSAGE = "等待定位响应超时，结果尚未确认；定位可能仍在运行，请查看定位状态后再操作。"


def _float_or_none(value: Any) -> float | None:
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if parsed == parsed else None


def _result_from_payload(payload: Mapping[str, Any]) -> RelocalizationResult:
    success = payload.get("success") is True
    quality = _float_or_none(payload.get("relocalization_quality", payload.get("quality")))
    message = str(
        payload.get("last_relocalization_message")
        or payload.get("message")
        or ("relocalized" if success else "native SLAM relocalization failed")
    )
    return RelocalizationResult(
        success=success,
        message=message,
        quality=quality,
        details=dict(payload),
    )


def _run_native_client(
    client: Any,
    subcommand: str,
    *,
    initial_pose: tuple[float, float, float, float] | None = None,
    timeout_s: float,
) -> RelocalizationResult:
    action = _normalize_slam_action(subcommand)
    timeout_ms = max(100, int(round(float(timeout_s) * 1000.0)))
    try:
        payload = client.slam_command(
            action,
            initial_pose=initial_pose,
            timeout_ms=timeout_ms,
        )
    except Exception as exc:
        detail = str(exc)
        lowered = detail.lower()
        if "timed out" in lowered or "timeout" in lowered:
            return RelocalizationResult(
                success=False,
                message=_TIMEOUT_MESSAGE,
                timed_out=True,
                details={"error": detail},
            )
        return RelocalizationResult(
            success=False,
            message=f"native SLAM relocalization failed: {detail}",
            details={"error": detail},
        )
    if not isinstance(payload, Mapping):
        return RelocalizationResult(
            success=False,
            message="native SLAM relocalization returned invalid payload",
        )
    return _result_from_payload(payload)


def _run_control(
    argv: list[str],
    *,
    timeout_s: float,
) -> RelocalizationResult:
    env = os.environ.copy()
    try:
        completed = subprocess.run(
            argv,
            capture_output=True,
            text=True,
            timeout=float(timeout_s) + 5.0,
            check=False,
            env=env,
        )
    except subprocess.TimeoutExpired as exc:
        return RelocalizationResult(
            success=False,
            message=f"等待定位结果超过 {float(timeout_s):g} 秒，结果尚未确认；定位可能仍在运行，请查看定位状态后再操作。",
            timed_out=True,
            stdout=exc.stdout or "",
            stderr=exc.stderr or "",
        )
    except OSError as exc:
        return RelocalizationResult(
            success=False,
            message=f"failed to run native SLAM relocalization control: {exc}",
        )

    payload = _last_json_line(completed.stdout)
    # slamctl exits with 4 when its DDS response deadline expires. This does
    # not cancel the native search and is not an algorithm rejection.
    timed_out = completed.returncode == 4
    success = completed.returncode == 0 and payload.get("success") is True
    quality = _float_or_none(payload.get("relocalization_quality", payload.get("quality")))
    message = str(
        payload.get("last_relocalization_message")
        or payload.get("message")
        or completed.stderr.strip()
        or completed.stdout.strip()
        or ("relocalized" if success else "native SLAM relocalization failed")
    )
    return RelocalizationResult(
        success=success,
        message=(_TIMEOUT_MESSAGE if timed_out else message),
        timed_out=timed_out,
        quality=quality,
        stdout=completed.stdout,
        stderr=completed.stderr,
        returncode=completed.returncode,
        details=payload,
    )


@register(
    "relocalization",
    "native_slam",
    description="Native saved-map relocalization over liblingtu_nav_client",
)
class NativeSlamRelocalizationService:
    """RelocalizationService backed by liblingtu_nav_client with explicit slamctl test fallback."""

    def __init__(
        self,
        *,
        nav_client: Any | None = None,
        slam_control_bin: str | None = None,
    ) -> None:
        self._nav_client = nav_client
        self._slam_control_bin = _explicit_control_binary(slam_control_bin) if slam_control_bin is not None else None

    def available(self) -> bool:
        if self._slam_control_bin is not None:
            return True
        try:
            if _native_slam_client(self._nav_client) is not None:
                return True
        except Exception:
            pass
        return _explicit_control_binary() is not None

    def _invoke(
        self,
        subcommand: str,
        *,
        initial_pose: tuple[float, float, float, float] | None = None,
        timeout_s: float,
    ) -> RelocalizationResult:
        if self._slam_control_bin is None:
            try:
                client = _native_slam_client(self._nav_client)
            except Exception as exc:
                return RelocalizationResult(
                    success=False,
                    message=f"native SLAM relocalization unavailable: {exc}",
                )
            if client is not None:
                return _run_native_client(
                    client,
                    subcommand,
                    initial_pose=initial_pose,
                    timeout_s=timeout_s,
                )

        binary = self._slam_control_bin or _explicit_control_binary()
        if not binary:
            return RelocalizationResult(
                success=False,
                message="native SLAM relocalization unavailable: LINGTU_NAV_CLIENT_LIB is not configured",
            )
        extra_args: list[str] = []
        if initial_pose is not None:
            x, y, z, yaw = initial_pose
            extra_args.extend(
                ["--x", f"{float(x):g}", "--y", f"{float(y):g}", "--z", f"{float(z):g}", "--yaw", f"{float(yaw):g}"]
            )
        domain_id = os.environ.get("LINGTU_DDS_DOMAIN_ID", "0").strip() or "0"
        return _run_control(
            [
                binary,
                subcommand,
                *extra_args,
                "--domain-id",
                domain_id,
                "--timeout-s",
                f"{float(timeout_s):g}",
            ],
            timeout_s=timeout_s,
        )

    def trigger_global_relocalize(
        self,
        *,
        timeout_s: float = 45.0,
    ) -> RelocalizationResult:
        return self._invoke("global-relocalize", timeout_s=timeout_s)

    def query_global_relocalize_status(
        self,
        *,
        timeout_s: float = 5.0,
    ) -> RelocalizationResult:
        return self._invoke("status", timeout_s=timeout_s)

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
        # ProductControl already loaded map_id into slamd; the native command
        # intentionally has no second map-selection argument.
        return self._invoke(
            "relocalize",
            initial_pose=(float(x), float(y), float(z), float(yaw)),
            timeout_s=timeout_s,
        )

    def track_against_map(
        self,
        *,
        timeout_s: float = 10.0,
    ) -> RelocalizationResult:
        return self._invoke("track-against-map", timeout_s=timeout_s)
