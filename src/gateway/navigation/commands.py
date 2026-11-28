"""Gateway-side access to the assembled navigation command capability."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from runtime.msgs import NavigationCommandKind, NavigationCommandReceipt


class CommandBoundaryError(RuntimeError):
    """Raised when a required product command cannot reach its endpoint."""

    def __init__(self, message: str, *, receipt: Mapping[str, Any] | None = None) -> None:
        super().__init__(message)
        self.receipt = receipt


def _has_positive_mapping_ack(result: Any) -> bool:
    return isinstance(result, Mapping) and (result.get("accepted") is True or result.get("success") is True)


def navigation_commands(owner: Any) -> Any | None:
    commands = getattr(owner, "_nav_commands", None)
    if commands is not None:
        return commands
    modules = getattr(owner, "_all_modules", None)
    if isinstance(modules, dict):
        return modules.get("nav.commands")
    return None


def _goal_service_operation(owner: Any, method: str) -> Any | None:
    goals = getattr(owner, "_goals", None)
    if goals is None:
        modules = getattr(owner, "_all_modules", None)
        goals = modules.get("nav.goals") if isinstance(modules, dict) else None
    operation = getattr(goals, method, None)
    return operation if callable(operation) else None


def _call_goal_service(
    operation: Any,
    *args: Any,
    default_error: str = "invalid goal service response",
    check_native_ack: bool = False,
    **kwargs: Any,
) -> dict[str, Any]:
    try:
        result = operation(*args, **kwargs)
    except Exception as exc:
        raise CommandBoundaryError(str(exc)) from exc
    native_ack = result.get("native_ack") if check_native_ack and isinstance(result, Mapping) else None
    if not _has_positive_mapping_ack(result) or (
        isinstance(native_ack, Mapping) and native_ack.get("accepted") is False
    ):
        reason = result.get("message") if isinstance(result, Mapping) else default_error
        raise CommandBoundaryError(str(reason), receipt=result if isinstance(result, Mapping) else None)
    return dict(result)


def submit_goal(
    owner: Any,
    goal: Any,
    *,
    task_id: str | None = None,
    request_id: str | None = None,
    max_speed_mps: float | None = None,
    acceptance_radius_m: float | None = None,
    map_identity: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    operation = _goal_service_operation(owner, "submit_goal")
    if operation is None:
        raise CommandBoundaryError("goal service is unavailable")
    limits = {
        key: value
        for key, value in {
            "max_speed_mps": max_speed_mps,
            "acceptance_radius_m": acceptance_radius_m,
        }.items()
        if value is not None
    }
    operation_kwargs: dict[str, Any] = {
        "task_id": task_id,
        "request_id": request_id,
        "action": "goal",
        **limits,
    }
    if map_identity:
        operation_kwargs["map_identity"] = map_identity
    receipt = _call_goal_service(operation, goal, check_native_ack=True, **operation_kwargs)
    receipt["task_id"] = str(receipt.get("task_id") or task_id or "").strip()
    return receipt


def submit_cancel(
    owner: Any,
    reason: str,
    *,
    task_id: str | None = None,
    request_id: str | None = None,
) -> dict[str, Any] | bool:
    operation = _goal_service_operation(owner, "submit_cancel")
    if operation is None:
        return False
    receipt = _call_goal_service(operation, reason, task_id=task_id, request_id=request_id)
    receipt["task_id"] = str(receipt.get("task_id") or task_id or "").strip()
    return receipt


def _submit_task_control(
    owner: Any,
    reason: str,
    *,
    method: str,
    task_id: str,
    request_id: str,
) -> dict[str, Any] | bool:
    operation = _goal_service_operation(owner, method)
    if operation is None:
        return False
    return _call_goal_service(
        operation,
        reason,
        default_error=f"invalid {method} service response",
        task_id=task_id,
        request_id=request_id,
    )


def submit_speed_limit(
    owner: Any, max_speed_mps: float, *, task_id: str, request_id: str,
) -> dict[str, Any]:
    commands = navigation_commands(owner)
    operation = getattr(commands, "set_task_speed_limit", None)
    if not callable(operation):
        raise CommandBoundaryError("native task speed-limit capability is unavailable")
    try:
        receipt = operation(task_id=task_id, request_id=request_id, max_speed_mps=max_speed_mps)
    except Exception as exc:
        raise CommandBoundaryError(str(exc)) from exc
    if not isinstance(receipt, NavigationCommandReceipt):
        raise CommandBoundaryError("native task speed limit returned an invalid receipt")
    if (
        receipt.kind != int(NavigationCommandKind.TASK_SPEED_LIMIT)
        or receipt.task_id != task_id
        or receipt.request_id != request_id
    ):
        raise CommandBoundaryError("native task speed limit returned mismatched command identity")
    if not receipt.accepted:
        raise CommandBoundaryError(receipt.reason, receipt=receipt.to_dict())
    return {
        "accepted": True,
        "task_id": receipt.task_id,
        "request_id": request_id,
        "native_request_id": receipt.request_id,
        "native_ack": receipt.to_dict(),
    }


def submit_pause(
    owner: Any,
    reason: str,
    *,
    task_id: str,
    request_id: str,
) -> dict[str, Any] | bool:
    """Submit a task-specific pause request through nav.goals."""
    return _submit_task_control(
        owner,
        reason,
        method="submit_pause",
        task_id=task_id,
        request_id=request_id,
    )


def submit_resume(
    owner: Any,
    reason: str,
    *,
    task_id: str,
    request_id: str,
) -> dict[str, Any] | bool:
    """Submit a task-specific resume request through nav.goals."""
    return _submit_task_control(
        owner,
        reason,
        method="submit_resume",
        task_id=task_id,
        request_id=request_id,
    )


def invoke_navigation_command(
    owner: Any,
    method: str,
    *,
    required: bool,
    accept_receipt: bool = False,
    **kwargs: Any,
) -> dict[str, Any] | bool:
    commands = navigation_commands(owner)
    if commands is None:
        if required:
            raise CommandBoundaryError("native navigation command capability is unavailable")
        return False
    operation = getattr(commands, method, None)
    if not callable(operation):
        raise CommandBoundaryError(f"native navigation command capability does not implement {method}")
    try:
        result = operation(**kwargs)
    except Exception as exc:
        raise CommandBoundaryError(str(exc)) from exc
    if result is True:
        return True
    if accept_receipt and isinstance(result, Mapping):
        if result.get("accepted") is True:
            return dict(result)
        reason = str(result.get("reason") or "was rejected")
        raise CommandBoundaryError(
            f"native navigation command {method} was rejected: {reason}",
            receipt=dict(result),
        )
    if result is not True:
        outcome = "was rejected" if result is False else "returned an invalid acknowledgement"
        raise CommandBoundaryError(f"native navigation command {method} {outcome}")
    return True


__all__ = [
    "CommandBoundaryError",
    "invoke_navigation_command",
    "navigation_commands",
    "submit_cancel",
    "submit_goal",
    "submit_pause",
    "submit_resume",
    "submit_speed_limit",
]
