"""Typed operator-motion interface over the process-wide native DDS session."""

from __future__ import annotations

import ctypes
import os
from typing import Any

from nav.adapters.native.abi import (
    NativeCommandClientError,
    NativeCommandSession,
    _NativeOperatorMotionReceipt,
    get_native_command_session,
)
from runtime.msgs import OperatorMotionReceipt

OperatorMotionClientError = NativeCommandClientError


def _require_sequence(sequence: int) -> int:
    value = int(sequence)
    if value <= 0:
        raise ValueError("operator motion sequence must be positive")
    return value


def _require_deadman(deadman: bool) -> bool:
    if not isinstance(deadman, bool):
        raise TypeError("operator motion deadman must be a boolean")
    return deadman


def _require_manual_mode(manual_mode: bool) -> bool:
    if not isinstance(manual_mode, bool):
        raise TypeError("operator motion manual_mode must be a boolean")
    return manual_mode


def _decode_fixed_text(value: bytes | bytearray | memoryview) -> str:
    return bytes(value).split(b"\0", 1)[0].decode("utf-8", errors="replace")


def _receipt_from_native(native: _NativeOperatorMotionReceipt) -> OperatorMotionReceipt:
    if int(native.accepted) not in (0, 1):
        raise NativeCommandClientError(f"native operator motion receipt has invalid accepted={int(native.accepted)}")

    try:
        return OperatorMotionReceipt(
            accepted=bool(native.accepted),
            action=int(native.action),
            request_id=_decode_fixed_text(native.request_id),
            source_id=_decode_fixed_text(native.source_id),
            source_epoch=int(native.source_epoch),
            source_sequence=int(native.source_sequence),
            accepted_sequence=int(native.accepted_sequence),
            final_output_sequence=int(native.final_output_sequence),
            endpoint_timestamp_s=float(native.endpoint_timestamp_s),
            reason=_decode_fixed_text(native.reason),
        )
    except ValueError as exc:
        raise NativeCommandClientError(f"invalid native operator motion receipt: {exc}") from exc


class NativeOperatorMotionClient:
    """Narrow client for claim/sample/hold/release operator motion commands."""

    def __init__(
        self,
        library_path: str | os.PathLike[str],
        *,
        domain_id: int = 0,
        timeout_ms: int = 1000,
        teleop_timeout_ms: int | None = None,
        operator_motion_timeout_ms: int | None = None,
        library: Any | None = None,
    ) -> None:
        self._session = NativeCommandSession(
            library_path,
            domain_id=domain_id,
            timeout_ms=timeout_ms,
            teleop_timeout_ms=teleop_timeout_ms,
            operator_motion_timeout_ms=operator_motion_timeout_ms,
            library=library,
        )
        self._owns_session = True

    @classmethod
    def _from_session(cls, session: NativeCommandSession) -> NativeOperatorMotionClient:
        instance = cls.__new__(cls)
        instance._session = session
        instance._owns_session = False
        session.require_open()
        return instance

    def _call_receipt(
        self,
        function_name: str,
        *arguments: object,
    ) -> OperatorMotionReceipt:
        native = _NativeOperatorMotionReceipt()
        self._session.call(function_name, *arguments, ctypes.byref(native))
        return _receipt_from_native(native)

    def claim(
        self,
        source_id: str,
        source_epoch: int,
        sequence: int,
        *,
        lease_ttl_ms: int,
        request_id: str | None = None,
    ) -> OperatorMotionReceipt:
        """Claim motion authority for one operator source and wait for ACK."""

        return self._call_receipt(
            "lingtu_nav_client_operator_motion_claim",
            str(request_id or "").encode("utf-8"),
            str(source_id).encode("utf-8"),
            int(source_epoch),
            _require_sequence(sequence),
            int(lease_ttl_ms),
            self._session.operator_motion_timeout_ms,
        )

    def sample(
        self,
        source_id: str,
        source_epoch: int,
        sequence: int,
        vx: float,
        vy: float,
        wz: float,
        *,
        deadman: bool = True,
        manual_mode: bool = False,
        freshness_budget_ms: int = 350,
        request_id: str | None = None,
    ) -> bool:
        """Write one replaceable physical-velocity sample to DDS without an endpoint ACK."""

        checked_deadman = _require_deadman(deadman)
        checked_manual_mode = _require_manual_mode(manual_mode)
        self._session.call(
            "lingtu_nav_client_operator_motion_sample",
            str(request_id or "").encode("utf-8"),
            str(source_id).encode("utf-8"),
            int(source_epoch),
            _require_sequence(sequence),
            1 if checked_deadman else 0,
            1 if checked_manual_mode else 0,
            float(vx),
            float(vy),
            float(wz),
            int(freshness_budget_ms),
            self._session.operator_motion_timeout_ms,
        )
        return True

    def hold(
        self,
        source_id: str,
        source_epoch: int,
        sequence: int,
        *,
        reason: str = "operator_hold",
        request_id: str | None = None,
    ) -> OperatorMotionReceipt:
        """Ask the native endpoint to enter a zero-output barrier."""

        return self._call_receipt(
            "lingtu_nav_client_operator_motion_hold",
            str(request_id or "").encode("utf-8"),
            str(source_id).encode("utf-8"),
            int(source_epoch),
            _require_sequence(sequence),
            str(reason or "operator_hold").encode("utf-8"),
            self._session.operator_motion_timeout_ms,
        )

    def release(
        self,
        source_id: str,
        source_epoch: int,
        sequence: int,
        *,
        reason: str = "operator_release",
        request_id: str | None = None,
    ) -> OperatorMotionReceipt:
        """Release this operator source after the native zero barrier."""

        return self._call_receipt(
            "lingtu_nav_client_operator_motion_release",
            str(request_id or "").encode("utf-8"),
            str(source_id).encode("utf-8"),
            int(source_epoch),
            _require_sequence(sequence),
            str(reason or "operator_release").encode("utf-8"),
            self._session.operator_motion_timeout_ms,
        )

    def status(self, max_age_ms: int = 250) -> dict[str, object] | None:
        """Read native authority without issuing a motion or lease command."""
        return self._session.read_operator_motion_status(max_age_ms)

    def close(self) -> None:
        """Close a directly owned session; factory views leave it shared."""

        if self._owns_session:
            self._session.close()


def get_native_operator_motion_client(
    *,
    required: bool = False,
) -> NativeOperatorMotionClient | None:
    """Return the operator-motion view of the process-wide native command session."""

    session = get_native_command_session(required=required)
    if session is None:
        return None
    return NativeOperatorMotionClient._from_session(session)
