"""Layered robot posture & motion-phase state gate for LingTu NavPilot."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Any


class RobotPosture(str, Enum):
    """Low-level physical posture / brake state owned by the driver layer."""

    DAMPING = "damping"
    SIT_IDLE = "sit_idle"
    STAND_IDLE = "stand_idle"
    WALKING = "walking"
    BRAKE_HOLD = "brake_hold"


class MotionPhase(str, Enum):
    """Read-only navigation phase fed back to the VLM in each observation."""

    IDLE = "idle"
    MOVING = "moving"
    WAITING = "waiting"
    GOAL_REACHED = "goal_reached"
    BLOCKED = "blocked"
    STOPPED = "stopped"


@dataclass(frozen=True, slots=True)
class RobotMotionState:
    """Capture-time locomotion & posture telemetry attached to an observation."""

    posture: RobotPosture = RobotPosture.STAND_IDLE
    motion_phase: MotionPhase = MotionPhase.IDLE
    speed_mps: float = 0.0
    pitch_deg: float = 0.0
    brake_locked: bool = False
    estop_active: bool = False
    autonomy_allowed: bool = True
    active_goal_dist_m: float | None = None
    blocked_reason: str = ""

    def summary_text(self) -> str:
        parts = [
            f"state={self.motion_phase.value.upper()}",
            f"posture={self.posture.value}",
            f"v={self.speed_mps:.2f}m/s",
        ]
        if self.estop_active:
            parts.append("estop=ACTIVE")
        if not self.autonomy_allowed:
            parts.append("autonomy=OFF")
        if self.brake_locked or self.posture is RobotPosture.BRAKE_HOLD:
            parts.append("brake=LOCKED")
        if abs(self.pitch_deg) >= 1.5:
            parts.append(f"pitch={self.pitch_deg:+.1f}deg")
        if self.active_goal_dist_m is not None:
            parts.append(f"goal_rem={self.active_goal_dist_m:.2f}m")
        if self.blocked_reason:
            parts.append(f"blocked={self.blocked_reason}")
        return " ".join(parts)

    def as_dict(self) -> dict[str, Any]:
        return {
            "posture": self.posture.value,
            "motion_phase": self.motion_phase.value,
            "speed_mps": round(float(self.speed_mps), 3),
            "pitch_deg": round(float(self.pitch_deg), 2),
            "brake_locked": bool(self.brake_locked),
            "estop_active": bool(self.estop_active),
            "autonomy_allowed": bool(self.autonomy_allowed),
            "active_goal_dist_m": (
                round(float(self.active_goal_dist_m), 3)
                if self.active_goal_dist_m is not None
                else None
            ),
            "blocked_reason": self.blocked_reason or None,
        }


@dataclass(frozen=True, slots=True)
class GateDecision:
    """Result of checking whether ``move_pixel`` may dispatch motion."""

    allowed: bool
    pre_action: str = "proceed"  # proceed | stand_up | release_brake | reject
    reason: str = ""


class MotionStateGate:
    """Safety gate bridging low-level posture/estop state and NavPilot physical actions."""

    def __init__(self, initial: RobotMotionState | None = None) -> None:
        self._state = initial if initial is not None else RobotMotionState()

    @property
    def state(self) -> RobotMotionState:
        return self._state

    def sync_observation(self, observed: RobotMotionState | None) -> None:
        """Update gate truth from driver-published observation telemetry."""
        if observed is not None:
            self._state = observed

    def check_move(self) -> GateDecision:
        if self._state.estop_active:
            return GateDecision(False, "reject", "estop_active")
        if not self._state.autonomy_allowed:
            return GateDecision(False, "reject", "autonomy_mode_disabled")
        p = self._state.posture
        if p is RobotPosture.DAMPING:
            return GateDecision(False, "reject", "robot_in_damping_state")
        if p is RobotPosture.SIT_IDLE:
            return GateDecision(True, "stand_up", "stand_up_required_from_sit_idle")
        if p is RobotPosture.BRAKE_HOLD or self._state.brake_locked:
            return GateDecision(True, "release_brake", "release_brake_hold_before_move")
        return GateDecision(True, "proceed", "")

    def mark_standing(self) -> None:
        self._state = RobotMotionState(
            posture=RobotPosture.STAND_IDLE,
            motion_phase=MotionPhase.IDLE,
            speed_mps=0.0,
            pitch_deg=self._state.pitch_deg,
            brake_locked=False,
            estop_active=self._state.estop_active,
            autonomy_allowed=self._state.autonomy_allowed,
        )

    def mark_moving(self, *, goal_dist_m: float | None = None) -> None:
        self._state = RobotMotionState(
            posture=RobotPosture.WALKING,
            motion_phase=MotionPhase.MOVING,
            speed_mps=self._state.speed_mps,
            pitch_deg=self._state.pitch_deg,
            brake_locked=False,
            estop_active=self._state.estop_active,
            autonomy_allowed=self._state.autonomy_allowed,
            active_goal_dist_m=goal_dist_m,
        )

    def mark_waiting(self, *, brake_locked: bool = True) -> None:
        self._state = RobotMotionState(
            posture=RobotPosture.BRAKE_HOLD if brake_locked else RobotPosture.STAND_IDLE,
            motion_phase=MotionPhase.WAITING,
            speed_mps=0.0,
            pitch_deg=self._state.pitch_deg,
            brake_locked=brake_locked,
            estop_active=self._state.estop_active,
            autonomy_allowed=self._state.autonomy_allowed,
        )

    def mark_stopped(self) -> None:
        self._state = RobotMotionState(
            posture=RobotPosture.STAND_IDLE,
            motion_phase=MotionPhase.STOPPED,
            speed_mps=0.0,
            pitch_deg=self._state.pitch_deg,
            brake_locked=False,
            estop_active=self._state.estop_active,
            autonomy_allowed=self._state.autonomy_allowed,
        )
