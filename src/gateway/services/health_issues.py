"""Classify navigation health facts by their effect on robot motion."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from enum import IntEnum
from typing import Any


class NavigationErrorCode(IntEnum):
    """Stable numeric codes for navigation health facts."""

    MOTION_UPDATE_SLOW = 21001
    MOTION_PROCESSING_FAILED = 21002
    CONTROL_CONSECUTIVE_DEADLINES = 21101
    CONTROL_DEADLINE_RATIO = 21102
    CONTROL_P95_UTILIZATION = 21103
    CONTROL_UNKNOWN = 21104
    INPUT_GATE_NOT_READY = 21201
    RESUME_REQUIRED = 21301
    ESTOP_LATCHED = 21401


class SystemErrorCode(IntEnum):
    """Stable numeric codes for power, thermal, driver, and runtime-sync health."""

    BATTERY_LOW = 22001
    BATTERY_CRITICAL = 22002
    MOTOR_TEMP_HIGH = 22101
    MOTOR_TEMP_CRITICAL = 22102
    DISK_SPACE_LOW = 23001
    DISK_SPACE_CRITICAL = 23002
    DRIVER_HW_ESTOP = 24001
    DRIVER_TILT_FAULT = 24002
    DRIVER_CRITICAL_FAULT = 24003
    RUNTIME_DRIFT_DETECTED = 25001
    RUNTIME_RECONCILE_FAILED = 25002


BATTERY_LOW_SOC_PCT = 25.0
BATTERY_CRITICAL_SOC_PCT = 12.0
MOTOR_TEMP_HIGH_C = 70.0
MOTOR_TEMP_CRITICAL_C = 85.0
DISK_LOW_FREE_BYTES = 10 * 1024 * 1024 * 1024
DISK_CRITICAL_FREE_BYTES = 6 * 1024 * 1024 * 1024
DISK_LOW_FREE_RATIO = 0.20
DISK_CRITICAL_FREE_RATIO = 0.15


@dataclass(frozen=True)
class ErrorDefinition:
    code: NavigationErrorCode | SystemErrorCode
    name: str
    category: str
    impact: str
    severity: str
    description: str
    operator_action: str


ERROR_DEFINITIONS = {
    item.code: item
    for item in (
        ErrorDefinition(
            NavigationErrorCode.MOTION_UPDATE_SLOW,
            "motion_update_over_period",
            "navigation.motion_worker",
            "diagnostic_only",
            "info",
            "The last asynchronous obstacle-worker update exceeded the control period.",
            "Inspect control-loop overrun and input freshness before changing motion policy.",
        ),
        ErrorDefinition(
            NavigationErrorCode.MOTION_PROCESSING_FAILED,
            "motion_processing_failed",
            "navigation.motion_worker",
            "motion_degrading",
            "warning",
            "An obstacle-worker frame failed and did not refresh the current snapshot.",
            "Check the worker detail and wait for a fresh collision snapshot.",
        ),
        ErrorDefinition(
            NavigationErrorCode.CONTROL_CONSECUTIVE_DEADLINES,
            "consecutive_deadline_misses",
            "navigation.control_loop",
            "motion_degrading",
            "warning",
            "The native control loop missed consecutive cycle deadlines.",
            "Inspect the retained timing history before supervised motion.",
        ),
        ErrorDefinition(
            NavigationErrorCode.CONTROL_DEADLINE_RATIO,
            "deadline_miss_ratio_high",
            "navigation.control_loop",
            "motion_degrading",
            "warning",
            "The rolling control-loop deadline-miss ratio exceeded its limit.",
            "Review P99 overrun and workload before motion acceptance.",
        ),
        ErrorDefinition(
            NavigationErrorCode.CONTROL_P95_UTILIZATION,
            "p95_utilization_high",
            "navigation.control_loop",
            "motion_degrading",
            "warning",
            "The rolling P95 control-loop work utilization exceeded its limit.",
            "Reduce control-thread work or inspect CPU contention.",
        ),
        ErrorDefinition(
            NavigationErrorCode.CONTROL_UNKNOWN,
            "control_loop_unhealthy",
            "navigation.control_loop",
            "motion_degrading",
            "warning",
            "The native control loop reports an unhealthy state without a known reason.",
            "Read the native timing history and status reason.",
        ),
        ErrorDefinition(
            NavigationErrorCode.INPUT_GATE_NOT_READY,
            "input_gate_not_ready",
            "navigation.input_gate",
            "motion_hold",
            "warning",
            "Required navigation input is missing, stale, future-dated, or invalid.",
            "Restore fresh odometry, TF, collision, localization, or terrain input.",
        ),
        ErrorDefinition(
            NavigationErrorCode.RESUME_REQUIRED,
            "resume_required",
            "navigation.control_authority",
            "motion_hold",
            "warning",
            "Operator takeover or resume confirmation is still active.",
            "Complete the existing resume transaction.",
        ),
        ErrorDefinition(
            NavigationErrorCode.ESTOP_LATCHED,
            "estop_latched",
            "navigation.control_authority",
            "motion_blocking",
            "error",
            "The software emergency stop is latched.",
            "Complete the estop release transaction before sending motion.",
        ),
        ErrorDefinition(
            SystemErrorCode.BATTERY_LOW,
            "battery_low",
            "power.battery",
            "mission_preempt",
            "warning",
            "Battery state of charge is below the return-to-dock threshold.",
            "Finish or pause the active task and return to the charging dock.",
        ),
        ErrorDefinition(
            SystemErrorCode.BATTERY_CRITICAL,
            "battery_critical",
            "power.battery",
            "motion_blocking",
            "error",
            "Battery state of charge is critically low.",
            "Stop motion safely and charge immediately.",
        ),
        ErrorDefinition(
            SystemErrorCode.MOTOR_TEMP_HIGH,
            "motor_temp_high",
            "thermal.motors",
            "motion_degrading",
            "warning",
            "Maximum motor temperature exceeded the thermal warning threshold.",
            "Reduce workload or pause for thermal recovery.",
        ),
        ErrorDefinition(
            SystemErrorCode.MOTOR_TEMP_CRITICAL,
            "motor_temp_critical",
            "thermal.motors",
            "motion_blocking",
            "error",
            "Maximum motor temperature exceeded the critical thermal limit.",
            "Stop and ground the robot for thermal cooldown.",
        ),
        ErrorDefinition(
            SystemErrorCode.DISK_SPACE_LOW,
            "disk_space_low",
            "storage.disk",
            "diagnostic_only",
            "warning",
            "Available storage on the recording/data volume dropped below the warning floor.",
            "Archive or prune old recordings before long unattended operation.",
        ),
        ErrorDefinition(
            SystemErrorCode.DISK_SPACE_CRITICAL,
            "disk_space_critical",
            "storage.disk",
            "motion_degrading",
            "error",
            "Available storage on the recording/data volume dropped below the critical floor.",
            "Free disk space immediately so recording, blackbox, and task journals do not fail.",
        ),
        ErrorDefinition(
            SystemErrorCode.DRIVER_HW_ESTOP,
            "driver_hw_estop",
            "driver.safety",
            "motion_blocking",
            "error",
            "Hardware emergency stop is active on the chassis.",
            "Release the physical E-STOP and verify robot posture before resuming.",
        ),
        ErrorDefinition(
            SystemErrorCode.DRIVER_TILT_FAULT,
            "driver_tilt_fault",
            "driver.posture",
            "motion_blocking",
            "error",
            "Robot roll/pitch exceeded the configured tilt safety limit.",
            "Verify surrounding clearance before executing posture recovery.",
        ),
        ErrorDefinition(
            SystemErrorCode.DRIVER_CRITICAL_FAULT,
            "driver_critical_fault",
            "driver.safety",
            "motion_blocking",
            "error",
            "The chassis driver reported a critical hardware fault.",
            "Inspect driver diagnostics and clear chassis faults before motion.",
        ),
        ErrorDefinition(
            SystemErrorCode.RUNTIME_DRIFT_DETECTED,
            "runtime_drift_detected",
            "runtime.reconciler",
            "motion_hold",
            "warning",
            "Observed daemon state drifted from the desired mode or restarted.",
            "Wait for automatic reconciliation or trigger /api/v1/mode/reconcile.",
        ),
        ErrorDefinition(
            SystemErrorCode.RUNTIME_RECONCILE_FAILED,
            "runtime_reconcile_failed",
            "runtime.reconciler",
            "motion_degrading",
            "error",
            "Automatic convergence after daemon drift failed.",
            "Inspect mode reconciler error and daemon logs before resuming autonomy.",
        ),
    )
}


def _number(value: Any) -> float | None:
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def _issue(
    definition: ErrorDefinition,
    source: str,
    reason: str,
    impact: str,
    severity: str,
    message: str,
    **details: Any,
) -> dict[str, Any]:
    return {
        "code": int(definition.code),
        "name": definition.name,
        "source": source or definition.category,
        "reason": reason,
        "impact": impact or definition.impact,
        "severity": severity or definition.severity,
        "message": message or definition.description,
        "operator_action": definition.operator_action,
        "active": True,
        **details,
    }


def navigation_health_issues(snapshot: Mapping[str, Any] | None) -> list[dict[str, Any]]:
    """Return stable issue codes without changing the native motion owner."""

    if not isinstance(snapshot, Mapping):
        return []
    issues: list[dict[str, Any]] = []
    loop = snapshot.get("control_loop_health")
    loop = loop if isinstance(loop, Mapping) else {}
    if loop.get("ready") is True and loop.get("healthy") is False:
        reason = str(loop.get("reason") or "unhealthy")
        definition = {
            "consecutive_deadline_misses": ERROR_DEFINITIONS[NavigationErrorCode.CONTROL_CONSECUTIVE_DEADLINES],
            "deadline_miss_ratio_high": ERROR_DEFINITIONS[NavigationErrorCode.CONTROL_DEADLINE_RATIO],
            "p95_utilization_high": ERROR_DEFINITIONS[NavigationErrorCode.CONTROL_P95_UTILIZATION],
        }.get(reason, ERROR_DEFINITIONS[NavigationErrorCode.CONTROL_UNKNOWN])
        issues.append(_issue(
            definition,
            "",
            reason,
            "",
            "",
            "控制循环出现超时或工作量过高，当前状态只产生诊断告警；输入门禁仍单独决定是否保持零速度。",
            period_ms=_number(loop.get("period_ms")),
            deadline_miss_ratio=_number(loop.get("deadline_miss_ratio")),
            p95_utilization=_number(loop.get("p95_utilization")),
        ))

    frame_gate = snapshot.get("frame_gate")
    frame_gate = frame_gate if isinstance(frame_gate, Mapping) else {}
    frame_error = str(frame_gate.get("motion_worker_error") or "")
    if frame_error:
        issues.append(_issue(
            ERROR_DEFINITIONS[NavigationErrorCode.MOTION_PROCESSING_FAILED],
            "",
            "motion_processing_failed",
            "",
            "",
            "障碍处理线程处理一帧失败，当前快照不会被刷新；若输入继续过期，输入门禁会保持零速度。",
            detail=frame_error,
        ))

    input_gate = snapshot.get("input_gate")
    input_gate = input_gate if isinstance(input_gate, Mapping) else {}
    if input_gate.get("ready") is False:
        reason = str(input_gate.get("reason") or "input_gate_not_ready")
        issues.append(_issue(
            ERROR_DEFINITIONS[NavigationErrorCode.INPUT_GATE_NOT_READY],
            "",
            reason,
            "",
            "",
            "导航输入门禁未就绪，最终运动输出会保持零速度，等待新鲜且有效的输入。",
        ))

    authority = snapshot.get("control_authority")
    authority = authority if isinstance(authority, Mapping) else {}
    if authority.get("estop_latched") is True:
        issues.append(_issue(
            ERROR_DEFINITIONS[NavigationErrorCode.ESTOP_LATCHED],
            "",
            "estop_latched",
            "",
            "",
            "软件急停已锁定，运动命令被阻止。",
        ))
    elif authority.get("resume_required") is True:
        issues.append(_issue(
            ERROR_DEFINITIONS[NavigationErrorCode.RESUME_REQUIRED],
            "",
            "resume_required",
            "",
            "",
            "当前控制权要求恢复确认，机器人保持停止，完成恢复后才会继续。",
        ))

    return issues


def navigation_health_advisories(snapshot: Mapping[str, Any] | None) -> list[dict[str, Any]]:
    """Return metrics that need attention without changing motion status."""

    if not isinstance(snapshot, Mapping):
        return []
    loop = snapshot.get("control_loop_health")
    loop = loop if isinstance(loop, Mapping) else {}
    timing = snapshot.get("timing_ms")
    timing = timing if isinstance(timing, Mapping) else {}
    period_ms = _number(loop.get("period_ms"))
    motion_update_ms = _number(timing.get("motion_update_last"))
    if period_ms is None or motion_update_ms is None or motion_update_ms <= period_ms:
        return []
    return [_issue(
        ERROR_DEFINITIONS[NavigationErrorCode.MOTION_UPDATE_SLOW],
        "",
        "motion_update_over_period",
        "",
        "",
        "异步障碍处理最近一次耗时超过控制周期，仅作为诊断提示；需要同时查看控制循环 overrun 和输入新鲜度。",
        duration_ms=motion_update_ms,
        period_ms=period_ms,
        worker_result="last_completed_snapshot",
    )]


def driver_health_issues(driver_snapshot: Mapping[str, Any] | None) -> list[dict[str, Any]]:
    """Classify power, thermal, posture, and hardware faults from driver_status.json."""

    if not isinstance(driver_snapshot, Mapping):
        return []
    issues: list[dict[str, Any]] = []
    telemetry = driver_snapshot.get("telemetry")
    telemetry = telemetry if isinstance(telemetry, Mapping) else {}
    health = driver_snapshot.get("health")
    health = health if isinstance(health, Mapping) else {}
    control = driver_snapshot.get("control")
    control = control if isinstance(control, Mapping) else {}

    soc = _number(telemetry.get("battery_soc_pct"))
    if soc is not None:
        if soc <= BATTERY_CRITICAL_SOC_PCT:
            issues.append(_issue(
                ERROR_DEFINITIONS[SystemErrorCode.BATTERY_CRITICAL],
                "",
                "battery_critical",
                "",
                "",
                "电量过低，禁止继续自主任务。",
                battery_soc_pct=soc,
            ))
        elif soc <= BATTERY_LOW_SOC_PCT:
            issues.append(_issue(
                ERROR_DEFINITIONS[SystemErrorCode.BATTERY_LOW],
                "",
                "battery_low",
                "",
                "",
                "电量偏低，建议返航充电。",
                battery_soc_pct=soc,
            ))

    temp_c = _number(telemetry.get("max_motor_temp_c"))
    if temp_c is not None:
        if temp_c >= MOTOR_TEMP_CRITICAL_C:
            issues.append(_issue(
                ERROR_DEFINITIONS[SystemErrorCode.MOTOR_TEMP_CRITICAL],
                "",
                "motor_temp_critical",
                "",
                "",
                "电机温度过高，需停机冷却。",
                max_motor_temp_c=temp_c,
            ))
        elif temp_c >= MOTOR_TEMP_HIGH_C:
            issues.append(_issue(
                ERROR_DEFINITIONS[SystemErrorCode.MOTOR_TEMP_HIGH],
                "",
                "motor_temp_high",
                "",
                "",
                "电机温度偏高，建议降载或暂停。",
                max_motor_temp_c=temp_c,
            ))

    if telemetry.get("hw_estop_active") is True:
        issues.append(_issue(
            ERROR_DEFINITIONS[SystemErrorCode.DRIVER_HW_ESTOP],
            "",
            "hw_estop_active",
            "",
            "",
            "底盘物理急停已触发。",
        ))

    health_reason = str(health.get("reason") or "").strip().lower()
    if health_reason == "tilt_limit_exceeded":
        issues.append(_issue(
            ERROR_DEFINITIONS[SystemErrorCode.DRIVER_TILT_FAULT],
            "",
            "tilt_limit_exceeded",
            "",
            "",
            "机身倾角超限。",
            roll_deg=_number(telemetry.get("roll_deg")),
            pitch_deg=_number(telemetry.get("pitch_deg")),
            fault_recoverable=telemetry.get("fault_recoverable"),
        ))
    elif control.get("critical_fault") is True or driver_snapshot.get("critical_fault") is True:
        issues.append(_issue(
            ERROR_DEFINITIONS[SystemErrorCode.DRIVER_CRITICAL_FAULT],
            "",
            health_reason or "critical_fault",
            "",
            "",
            "底盘上报严重故障。",
            fault_recoverable=telemetry.get("fault_recoverable"),
        ))

    return issues


def reconcile_health_issues(reconcile_snapshot: Mapping[str, Any] | None) -> list[dict[str, Any]]:
    """Classify desired-vs-observed daemon drift and reconciliation failures."""

    if not isinstance(reconcile_snapshot, Mapping):
        return []
    issues: list[dict[str, Any]] = []
    drifts = reconcile_snapshot.get("drifts")
    if isinstance(drifts, list) and drifts:
        issues.append(_issue(
            ERROR_DEFINITIONS[SystemErrorCode.RUNTIME_DRIFT_DETECTED],
            "",
            ",".join(str(d) for d in drifts),
            "",
            "",
            "运行进程状态与期望模式不一致。",
            drifts=list(drifts),
        ))
    err = str(reconcile_snapshot.get("last_reconcile_error") or "").strip()
    if err:
        issues.append(_issue(
            ERROR_DEFINITIONS[SystemErrorCode.RUNTIME_RECONCILE_FAILED],
            "",
            err,
            "",
            "",
            "自动状态收敛失败。",
            detail=err,
        ))
    return issues


def storage_health_issues(
    free_bytes: int | float | None,
    total_bytes: int | float | None,
    *,
    path: str = "",
) -> list[dict[str, Any]]:
    """Classify storage pressure using bounded absolute+ratio thresholds."""

    free = _number(free_bytes)
    total = _number(total_bytes)
    if free is None or total is None or total <= 0.0 or free < 0.0:
        return []
    # Cap fixed byte floors by disk ratio so small eMMC and large NVMe both get sensible alerts.
    crit_floor = min(float(DISK_CRITICAL_FREE_BYTES), total * DISK_CRITICAL_FREE_RATIO)
    low_floor = min(float(DISK_LOW_FREE_BYTES), total * DISK_LOW_FREE_RATIO)
    free_gib = round(free / (1024.0 ** 3), 2)
    total_gib = round(total / (1024.0 ** 3), 2)
    free_pct = round((free / total) * 100.0, 1)
    if free < crit_floor:
        return [
            _issue(
                ERROR_DEFINITIONS[SystemErrorCode.DISK_SPACE_CRITICAL],
                "",
                "disk_space_critical",
                "",
                "",
                "存储空间严重不足。",
                free_gib=free_gib,
                total_gib=total_gib,
                free_pct=free_pct,
                path=path,
            )
        ]
    if free < low_floor:
        return [
            _issue(
                ERROR_DEFINITIONS[SystemErrorCode.DISK_SPACE_LOW],
                "",
                "disk_space_low",
                "",
                "",
                "存储空间偏低。",
                free_gib=free_gib,
                total_gib=total_gib,
                free_pct=free_pct,
                path=path,
            )
        ]
    return []

