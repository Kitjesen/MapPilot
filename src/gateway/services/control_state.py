"""Unified control-authority projection across Brainstem, navd, and Gateway.

Computes a single effective_owner truth following the robot priority hierarchy:
  estop > yunzhuo_direct > yunzhuo_avoid > web_teleop > autonomy > idle
"""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from gateway.services.native_status import read_navigation_status
from gateway.services.stop import is_estop_active

VALID_EFFECTIVE_OWNERS = frozenset(
    {"estop", "yunzhuo_direct", "yunzhuo_avoid", "web_teleop", "autonomy", "idle"}
)


def _current_mode_info(gw: Any) -> tuple[str, bool]:
    ctrl = getattr(gw, "_mode_controller", None)
    if ctrl is None:
        return "teleop_avoid", True
    getter = getattr(ctrl, "current_mode", None)
    state = getter() if callable(getter) else getattr(ctrl, "state", None)
    if state is None:
        return "teleop_avoid", True
    mode = str(getattr(state, "mode", "") or "teleop_avoid").strip().lower()
    teleop_avoid = bool(getattr(state, "teleop_avoid", mode != "teleop"))
    return mode, teleop_avoid


def _bridge_snapshot(gw: Any) -> Mapping[str, Any]:
    bridge = getattr(gw, "_yunzhuo_avoid_bridge", None)
    getter = getattr(bridge, "snapshot", None) if bridge is not None else None
    if callable(getter):
        try:
            snap = getter()
            if isinstance(snap, Mapping):
                return snap
        except Exception:
            pass
    return {}


def _nav_status(gw: Any) -> Mapping[str, Any]:
    try:
        raw = read_navigation_status()
        if isinstance(raw, Mapping):
            return raw
    except Exception:
        pass
    state = getattr(gw, "_navigation_state", None)
    return state if isinstance(state, Mapping) else {}


def build_control_state(
    gw: Any,
    *,
    driver_info: Mapping[str, Any] | None = None,
    nav_status: Mapping[str, Any] | None = None,
) -> dict[str, Any]:
    """Return unified control ownership snapshot for HUD and API consumers."""
    mode, teleop_avoid = _current_mode_info(gw)
    bridge = _bridge_snapshot(gw)
    nav = nav_status if isinstance(nav_status, Mapping) else _nav_status(gw)
    driver = driver_info if isinstance(driver_info, Mapping) else {}

    has_bridge = bool(bridge)
    want_delegated = mode != "teleop" and teleop_avoid
    delegated = (
        bool(bridge.get("delegated"))
        if bridge.get("available")
        else (False if has_bridge else want_delegated)
    )
    delegation_degraded = bool(
        bridge.get("delegation_degraded")
        if "delegation_degraded" in bridge
        else (has_bridge and want_delegated and not delegated)
    )
    await_center_unlock = bool(bridge.get("await_center_unlock"))
    brainstem_owner = str(bridge.get("brainstem_owner") or driver.get("owner") or "none").strip().lower()
    stick_active = bool(bridge.get("stick_active"))
    bridge_claimed = bool(bridge.get("claimed"))

    authority = nav.get("control_authority")
    nav_source_id = (
        str(authority.get("active_source_id") or "").strip().lower()
        if isinstance(authority, Mapping)
        else ""
    )
    nav_cmd_source = str(nav.get("active_cmd_source") or "").strip().lower()

    estop = bool(is_estop_active(gw) or nav_cmd_source == "estop")
    cms_state = str(bridge.get("cms_state") or driver.get("fsm") or "").strip().lower()
    motors_enabled = bridge.get("motor_output_enabled")
    if motors_enabled is None and isinstance(driver.get("motors_enabled"), bool):
        motors_enabled = driver.get("motors_enabled")
    critical_fault = driver.get("critical_fault") is True
    motion_ready = (
        not estop
        and not critical_fault
        and (motors_enabled is not False)
        and (not cms_state or cms_state in {"standing", "walking"})
    )

    if estop:
        owner = "estop"
    elif brainstem_owner == "yunzhuo" or (not delegated and stick_active):
        owner = "yunzhuo_direct"
    elif bridge_claimed or nav_source_id.startswith("yunzhuo:"):
        owner = "yunzhuo_avoid"
    elif nav_cmd_source in {"teleop", "manual_hold"}:
        owner = "web_teleop"
    elif nav_cmd_source == "autonomy":
        owner = "autonomy"
    else:
        owner = "idle"

    result = {
        "effective_owner": owner,
        "delegated": delegated,
        "delegation_degraded": delegation_degraded,
        "await_center_unlock": await_center_unlock,
        "motion_ready": motion_ready,
        "mode": mode,
    }
    delegation_reason = str(bridge.get("delegation_reason") or "").strip()
    if delegation_degraded and delegation_reason:
        result["delegation_reason"] = delegation_reason
    active_profile = str(bridge.get("active_profile") or "").strip()
    if delegation_degraded and active_profile:
        result["active_profile"] = active_profile
    return result


__all__ = ["VALID_EFFECTIVE_OWNERS", "build_control_state"]
