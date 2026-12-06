"""Follow goal rate/deadband policy and bounded in-place lost-target search."""

from __future__ import annotations

import math

from kernels.perception.vision_core.loader import load_vision_core
from runtime.msgs.numpy_compat import np


def _wrap_angle_py(angle: float) -> float:
    """Wrap angle in radians into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians into [-pi, pi] via Rust `lingtu_vision_core` when enabled."""
    mod = load_vision_core()
    fn = getattr(mod, "wrap_angle", None) if mod is not None else None
    if fn is not None:
        return float(fn(angle))
    return _wrap_angle_py(angle)


class FollowGoalPolicy:
    """Owns follow standoff calculation, deadband filtering, and rate limiting."""

    def __init__(
        self,
        *,
        goal_interval_s: float,
        deadband_m: float,
        yaw_deadband_rad: float,
    ) -> None:
        mod = load_vision_core()
        cls = getattr(mod, "FollowGoalPolicy", None) if mod is not None else None
        self._rs = (
            cls(
                goal_interval_s=float(goal_interval_s),
                deadband_m=float(deadband_m),
                yaw_deadband_rad=float(yaw_deadband_rad),
            )
            if cls is not None
            else None
        )
        self.goal_interval_s = float(goal_interval_s)
        self.deadband_m = float(deadband_m)
        self.yaw_deadband_rad = float(yaw_deadband_rad)
        self._last_position: tuple[float, float, float] | None = None
        self._last_yaw: float | None = None
        self._last_time: float = 0.0

    @property
    def last_position(self) -> tuple[float, float, float] | None:
        return self._rs.last_position if self._rs is not None else self._last_position

    @last_position.setter
    def last_position(self, value: tuple[float, float, float] | None) -> None:
        val = None if value is None else (float(value[0]), float(value[1]), float(value[2]))
        if self._rs is not None:
            self._rs.last_position = val
        else:
            self._last_position = val

    @property
    def last_yaw(self) -> float | None:
        return self._rs.last_yaw if self._rs is not None else self._last_yaw

    @last_yaw.setter
    def last_yaw(self, value: float | None) -> None:
        val = None if value is None else float(value)
        if self._rs is not None:
            self._rs.last_yaw = val
        else:
            self._last_yaw = val

    @property
    def last_time(self) -> float:
        return self._rs.last_time if self._rs is not None else self._last_time

    @last_time.setter
    def last_time(self, value: float) -> None:
        val = float(value)
        if self._rs is not None:
            self._rs.last_time = val
        else:
            self._last_time = val

    @staticmethod
    def standoff_position(
        robot_pose: tuple[float, float, float],
        robot_ground_z: float,
        target: tuple[float, float, float],
        distance: float,
    ) -> np.ndarray:
        """Compute map-frame standoff point keeping ``distance`` metres behind target."""
        mod = load_vision_core()
        cls = getattr(mod, "FollowGoalPolicy", None) if mod is not None else None
        if cls is not None:
            return cls.standoff_position(
                (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])),
                float(robot_ground_z),
                (float(target[0]), float(target[1]), float(target[2])),
                float(distance),
            )
        robot_x, robot_y, _ = robot_pose
        dx = target[0] - robot_x
        dy = target[1] - robot_y
        target_distance = math.hypot(dx, dy)
        if target_distance <= distance or target_distance < 1e-6:
            return np.array([robot_x, robot_y, robot_ground_z])
        travel = target_distance - distance
        return np.array(
            [
                robot_x + dx / target_distance * travel,
                robot_y + dy / target_distance * travel,
                robot_ground_z,
            ]
        )

    @staticmethod
    def resolve_yaw(
        robot_pose: tuple[float, float, float],
        position: tuple[float, float, float],
        yaw: float | None,
    ) -> float:
        """Use explicit yaw if provided, else point from robot toward position."""
        mod = load_vision_core()
        cls = getattr(mod, "FollowGoalPolicy", None) if mod is not None else None
        if cls is not None:
            return float(
                cls.resolve_yaw(
                    (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])),
                    (float(position[0]), float(position[1]), float(position[2])),
                    None if yaw is None else float(yaw),
                )
            )
        if yaw is not None:
            return float(yaw)
        rx, ry, _ = robot_pose
        return math.atan2(position[1] - ry, position[0] - rx)

    def should_publish(
        self,
        position: tuple[float, float, float],
        yaw: float,
        now_mono: float,
    ) -> bool:
        """Return whether a new goal passes interval and XY/yaw deadband checks."""
        if self._rs is not None:
            return bool(
                self._rs.should_publish(
                    (float(position[0]), float(position[1]), float(position[2])),
                    float(yaw),
                    float(now_mono),
                )
            )
        if self._last_time > 0.0 and now_mono - self._last_time < self.goal_interval_s:
            return False
        if self._last_position is not None:
            moved = math.hypot(
                position[0] - self._last_position[0],
                position[1] - self._last_position[1],
            )
            yaw_delta = (
                abs(_wrap_angle_py(yaw - self._last_yaw))
                if self._last_yaw is not None
                else math.inf
            )
            if moved < self.deadband_m and yaw_delta < self.yaw_deadband_rad:
                return False
        return True

    def record_published(
        self,
        position: tuple[float, float, float],
        yaw: float,
        now_mono: float,
    ) -> None:
        """Record a published goal pose and monotonic timestamp."""
        if self._rs is not None:
            self._rs.record_published(
                (float(position[0]), float(position[1]), float(position[2])),
                float(yaw),
                float(now_mono),
            )
            return
        self._last_position = position
        self._last_yaw = yaw
        self._last_time = now_mono

    def clear(self, *, keep_rate_limit: bool = False) -> None:
        """Clear cached goal target, optionally retaining rate-limit timing."""
        if self._rs is not None:
            self._rs.clear(keep_rate_limit=keep_rate_limit)
            return
        self._last_position = None
        self._last_yaw = None
        if not keep_rate_limit:
            self._last_time = 0.0


class LostTargetSearch:
    """Bounded in-place rotation search toward a lost target's exit side."""

    def __init__(
        self,
        *,
        enabled: bool,
        timeout_s: float,
        step_rad: float,
        max_angle_rad: float,
        step_dwell_s: float,
        yaw_tolerance_rad: float,
    ) -> None:
        mod = load_vision_core()
        cls = getattr(mod, "LostTargetSearch", None) if mod is not None else None
        self._rs = (
            cls(
                enabled=bool(enabled),
                timeout_s=float(timeout_s),
                step_rad=float(step_rad),
                max_angle_rad=float(max_angle_rad),
                step_dwell_s=float(step_dwell_s),
                yaw_tolerance_rad=float(yaw_tolerance_rad),
            )
            if cls is not None
            else None
        )
        self.enabled = bool(enabled)
        self.timeout_s = max(0.0, float(timeout_s))
        self.step_rad = float(step_rad)
        self.max_angle_rad = max(0.0, float(max_angle_rad))
        self.step_dwell_s = float(step_dwell_s)
        self.yaw_tolerance_rad = float(yaw_tolerance_rad)
        self._active = False
        self._completed = False
        self.started_at = 0.0
        self.step_started_at = 0.0
        self._step = 0
        self.anchor_yaw = 0.0
        self._goal_yaw: float | None = None
        self._last_bearing_rad: float | None = None
        self._exit_sign = 1

    @property
    def active(self) -> bool:
        return self._rs.active if self._rs is not None else self._active

    @active.setter
    def active(self, value: bool) -> None:
        val = bool(value)
        if self._rs is not None:
            self._rs.active = val
        else:
            self._active = val

    @property
    def completed(self) -> bool:
        return self._rs.completed if self._rs is not None else self._completed

    @property
    def exit_sign(self) -> int:
        return self._rs.exit_sign if self._rs is not None else self._exit_sign

    @property
    def step(self) -> int:
        return self._rs.step if self._rs is not None else self._step

    @property
    def goal_yaw(self) -> float | None:
        return self._rs.goal_yaw if self._rs is not None else self._goal_yaw

    @property
    def last_bearing_rad(self) -> float | None:
        return self._rs.last_bearing_rad if self._rs is not None else self._last_bearing_rad

    def clear_search(self) -> None:
        """Reset active sweep progress while preserving last known target bearing."""
        if self._rs is not None:
            self._rs.clear_search()
            return
        self._active = False
        self._completed = False
        self.started_at = 0.0
        self.step_started_at = 0.0
        self._step = 0
        self.anchor_yaw = 0.0
        self._goal_yaw = None

    def reset(self) -> None:
        """Reset sweep progress and historical bearing/exit direction."""
        if self._rs is not None:
            self._rs.reset()
            return
        self.clear_search()
        self._last_bearing_rad = None
        self._exit_sign = 1

    def record_visible(
        self,
        robot_pose: tuple[float, float, float],
        person_position: list[float] | None,
        velocity: list[float] | tuple[float, ...] | None,
        bbox: list[float] | tuple[float, ...] | None,
        image_width: float | None,
    ) -> None:
        """Remember the target's bearing and exit direction while visible."""
        if self._rs is not None:
            pos_arg = None if person_position is None else [float(v) for v in person_position]
            vel_arg = None if velocity is None else [float(v) for v in velocity]
            bbox_arg = None if bbox is None else [float(v) for v in bbox]
            self._rs.record_visible(
                (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])),
                pos_arg,
                vel_arg,
                bbox_arg,
                None if image_width is None else float(image_width),
            )
            return
        self.clear_search()
        if person_position is None or len(person_position) < 2:
            return
        rx, ry, ryaw = robot_pose
        bearing = math.atan2(
            float(person_position[1]) - ry,
            float(person_position[0]) - rx,
        )
        self._last_bearing_rad = bearing

        if isinstance(velocity, (list, tuple)) and len(velocity) >= 2:
            vx, vy = float(velocity[0]), float(velocity[1])
            lateral_v = -math.sin(ryaw) * vx + math.cos(ryaw) * vy
            if abs(lateral_v) >= 0.15:
                self._exit_sign = 1 if lateral_v > 0.0 else -1
                return

        if bbox is not None and len(bbox) >= 4 and image_width is not None and image_width > 1.0:
            center_x = 0.5 * (float(bbox[0]) + float(bbox[2]))
            if center_x < 0.45 * image_width:
                self._exit_sign = 1
                return
            if center_x > 0.55 * image_width:
                self._exit_sign = -1
                return

        rel = _wrap_angle_py(bearing - ryaw)
        if abs(rel) > 0.05:
            self._exit_sign = 1 if rel > 0.0 else -1

    def tick(
        self,
        now_mono: float,
        robot_pose: tuple[float, float, float],
        *,
        motion_ready: bool,
        has_active_goal: bool,
        paused: bool,
    ) -> tuple[str, float | None]:
        """Advance search state and return ('none'|'pause'|'exhausted'|'rotate', yaw)."""
        if self._rs is not None:
            act, yaw = self._rs.tick(
                float(now_mono),
                (float(robot_pose[0]), float(robot_pose[1]), float(robot_pose[2])),
                motion_ready=motion_ready,
                has_active_goal=has_active_goal,
                paused=paused,
            )
            return (str(act), None if yaw is None else float(yaw))
        if (
            not self.enabled
            or self._completed
            or self.timeout_s <= 0.0
            or self.max_angle_rad <= 0.0
            or not motion_ready
            or self._last_bearing_rad is None
        ):
            return ("none", None)

        if paused:
            if self._active:
                self._active = False
                return ("pause", None)
            return ("none", None)

        if not self._active:
            if has_active_goal:
                return ("none", None)
            self._active = True
            self.started_at = now_mono
            self.step_started_at = now_mono
            self.anchor_yaw = robot_pose[2]
            self._goal_yaw = None
            bearing_err = abs(_wrap_angle_py(self._last_bearing_rad - robot_pose[2]))
            self._step = 0 if bearing_err > math.radians(15.0) else 1

        if now_mono - self.started_at >= self.timeout_s:
            self._active = False
            self._completed = True
            return ("exhausted", None)

        ryaw = robot_pose[2]
        if self._goal_yaw is not None:
            yaw_err = abs(_wrap_angle_py(self._goal_yaw - ryaw))
            step_elapsed = now_mono - self.step_started_at
            if yaw_err <= self.yaw_tolerance_rad or step_elapsed >= self.step_dwell_s:
                self._step += 1
                self.step_started_at = now_mono
                self._goal_yaw = None

        if self._step == 0:
            target_yaw = self._last_bearing_rad
        else:
            offset = self._step * self.step_rad
            if offset > self.max_angle_rad + 1e-6:
                self._active = False
                self._completed = True
                return ("exhausted", None)
            target_yaw = _wrap_angle_py(self.anchor_yaw + self._exit_sign * offset)

        if self._goal_yaw is None:
            return ("rotate", target_yaw)
        return ("none", None)

    def record_goal_sent(self, target_yaw: float, now_mono: float) -> None:
        """Record that an in-place rotation goal was dispatched."""
        if self._rs is not None:
            self._rs.record_goal_sent(float(target_yaw), float(now_mono))
            return
        self._goal_yaw = target_yaw
        self.step_started_at = now_mono
