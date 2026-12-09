"""Zero-LLM runtime execution critic comparing robot motion against 3D scene anchors.

Adapted from the pinned MarsLab-Navigent/Navigent baseline:
  - eval/entrances.py (EntranceGraph: 3 active candidates, 1.25m merge, <85->110deg or away threshold)
  - eval/geometry.py (TargetAnchorCritic: 90->110deg behind or >0.35m receding anchor)
  - eval/critics.py (ExecutionContractCritic, NavigationCodeCritic: climb dz and loop detection)

Coordinate adaptation: Navigent uses Habitat Y-up discrete primitives (0.25m / 15deg);
LingTu uses the continuous map frame (+X forward at yaw=0, +Y left, +Z up) and delegates
all collision checks, path feasibility, and replanning exclusively to native navd.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _bearing_deg(rx: float, ry: float, ryaw: float, tx: float, ty: float) -> float:
    """Signed target bearing in robot frame [-180, 180] deg (0 ahead, +left, -right)."""
    return math.degrees(_wrap_angle(math.atan2(ty - ry, tx - rx) - ryaw))


def _climb_sign(instruction: str) -> int:
    lower = str(instruction or "").lower()
    if any(tok in lower for tok in ("go upstairs", "upstairs", "climb up", "walk up", "up the stairs", "上楼", "上楼梯")):
        return 1
    if any(tok in lower for tok in ("go downstairs", "downstairs", "climb down", "walk down", "down the stairs", "下楼", "下楼梯")):
        return -1
    return 0


@dataclass(frozen=True)
class CriticAlert:
    """Advisory geometric inconsistency detected during autonomous navigation."""

    kind: str
    reason: str
    entity_id: str = ""
    metrics: dict[str, float] = field(default_factory=dict)


@dataclass
class _AnchorTrack:
    entity_id: str
    label: str
    xyz: tuple[float, float, float]
    kind: str
    relevant: bool = True
    active: bool = True
    last_dist_xy: float | None = None
    last_bearing_deg: float | None = None
    away_m: float = 0.0
    alerted: bool = False


class ExecutionCritic:
    """Advisory geometric monitor for doorway overshoots, receding targets, climbs, and loops."""

    def __init__(
        self,
        *,
        min_step_m: float = 0.08,
        entrance_radius_m: float = 2.5,
        same_floor_dz_m: float = 1.5,
        target_recede_m: float = 0.35,
        entrance_away_relevant_m: float = 0.45,
        entrance_away_other_m: float = 0.70,
        loop_revisit_m: float = 1.4,
        loop_min_arc_m: float = 3.5,
    ) -> None:
        self._min_step_m = max(0.01, float(min_step_m))
        self._entrance_radius_m = max(0.5, float(entrance_radius_m))
        self._same_floor_dz_m = max(0.2, float(same_floor_dz_m))
        self._target_recede_m = max(0.05, float(target_recede_m))
        self._entrance_away_relevant_m = max(0.1, float(entrance_away_relevant_m))
        self._entrance_away_other_m = max(0.1, float(entrance_away_other_m))
        self._loop_revisit_m = max(0.2, float(loop_revisit_m))
        self._loop_min_arc_m = max(0.5, float(loop_min_arc_m))
        self._target: _AnchorTrack | None = None
        self._entrances: list[_AnchorTrack] = []
        self._anchor_pose: tuple[float, float, float, float] | None = None
        self._arc_pose: tuple[float, float, float] | None = None
        self._climb_pose: tuple[float, float, float] | None = None
        self._flat_climb_steps: int = 0
        self._climb_cooldown: int = 0
        self._walked_m: float = 0.0
        self._last_loop_alert_arc: float = -self._loop_min_arc_m
        self._breadcrumbs: list[tuple[float, float, float, float, int]] = []
        self._counts: dict[str, int] = {}

    def reset(self) -> None:
        """Clear all tracked anchors, pose history, and alert counters."""
        self._target = None
        self._entrances.clear()
        self._anchor_pose = None
        self._arc_pose = None
        self._climb_pose = None
        self._flat_climb_steps = 0
        self._climb_cooldown = 0
        self._walked_m = 0.0
        self._last_loop_alert_arc = -self._loop_min_arc_m
        self._breadcrumbs.clear()
        self._counts.clear()

    def bind_target(
        self,
        entity_id: str,
        label: str,
        xyz: tuple[float, float, float],
        robot_pose: tuple[float, float, float, float] | None = None,
    ) -> None:
        """Track a provisional object hypothesis against subsequent robot motion."""
        if len(xyz) < 3 or not all(math.isfinite(float(v)) for v in xyz[:3]):
            return
        pt = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        track = _AnchorTrack(
            entity_id=str(entity_id or "target"),
            label=str(label or "target"),
            xyz=pt,
            kind="target",
            relevant=True,
            active=True,
        )
        if robot_pose is not None and len(robot_pose) >= 4 and all(math.isfinite(float(v)) for v in robot_pose[:4]):
            rx, ry, _rz, ryaw = (float(v) for v in robot_pose[:4])
            track.last_dist_xy = math.hypot(pt[0] - rx, pt[1] - ry)
            track.last_bearing_deg = _bearing_deg(rx, ry, ryaw, pt[0], pt[1])
        self._target = track

    def clear_target(self) -> None:
        """Release the current provisional target track."""
        self._target = None

    def update_entrances(
        self,
        doorways: Sequence[tuple[str, tuple[float, float, float], bool]],
        robot_pose: tuple[float, float, float, float],
    ) -> None:
        """Merge observed doorways within 1.25m and keep up to 3 closest active candidates."""
        if len(robot_pose) < 4 or not all(math.isfinite(float(v)) for v in robot_pose[:4]):
            return
        rx, ry, rz, ryaw = (float(v) for v in robot_pose[:4])

        for entity_id, raw_xyz, relevant in doorways:
            if len(raw_xyz) < 3 or not all(math.isfinite(float(v)) for v in raw_xyz[:3]):
                continue
            pt = (float(raw_xyz[0]), float(raw_xyz[1]), float(raw_xyz[2]))
            matched: _AnchorTrack | None = None
            for existing in reversed(self._entrances):
                if (
                    math.hypot(existing.xyz[0] - pt[0], existing.xyz[1] - pt[1]) < 1.25
                    and abs(existing.xyz[2] - pt[2]) <= self._same_floor_dz_m
                ):
                    matched = existing
                    break
            if matched is not None:
                matched.xyz = pt
                matched.relevant = matched.relevant or bool(relevant)
                if matched.last_dist_xy is None:
                    matched.last_dist_xy = math.hypot(pt[0] - rx, pt[1] - ry)
                    matched.last_bearing_deg = _bearing_deg(rx, ry, ryaw, pt[0], pt[1])
            else:
                self._entrances.append(
                    _AnchorTrack(
                        entity_id=str(entity_id or f"doorway_{len(self._entrances)}"),
                        label="doorway",
                        xyz=pt,
                        kind="entrance",
                        relevant=bool(relevant),
                        active=False,
                        last_dist_xy=math.hypot(pt[0] - rx, pt[1] - ry),
                        last_bearing_deg=_bearing_deg(rx, ry, ryaw, pt[0], pt[1]),
                    )
                )

        if len(self._entrances) > 32:
            self._entrances.sort(
                key=lambda item: (
                    item.alerted,
                    math.hypot(item.xyz[0] - rx, item.xyz[1] - ry),
                )
            )
            del self._entrances[32:]

        for item in self._entrances:
            item.active = False
        same_floor = [
            item
            for item in self._entrances
            if abs(item.xyz[2] - rz) <= self._same_floor_dz_m
        ]
        same_floor.sort(
            key=lambda item: (
                item.alerted,
                math.hypot(item.xyz[0] - rx, item.xyz[1] - ry) > self._entrance_radius_m,
                not item.relevant,
                math.hypot(item.xyz[0] - rx, item.xyz[1] - ry),
            )
        )
        for item in same_floor[:3]:
            item.active = True

    def _emit(self, alerts: list[CriticAlert], kind: str, reason: str, entity_id: str = "", **metrics: float) -> None:
        self._counts[kind] = self._counts.get(kind, 0) + 1
        alerts.append(
            CriticAlert(
                kind=kind,
                reason=reason,
                entity_id=entity_id,
                metrics={k: round(float(v), 3) for k, v in metrics.items()},
            )
        )

    def _check_target(self, rx: float, ry: float, ryaw: float, alerts: list[CriticAlert]) -> None:
        track = self._target
        if track is None or track.alerted:
            return
        cur_d = math.hypot(track.xyz[0] - rx, track.xyz[1] - ry)
        cur_b = _bearing_deg(rx, ry, ryaw, track.xyz[0], track.xyz[1])
        if track.last_dist_xy is None or track.last_bearing_deg is None:
            track.last_dist_xy = cur_d
            track.last_bearing_deg = cur_b
            return
        prev_d, prev_b = track.last_dist_xy, track.last_bearing_deg
        delta_d = cur_d - prev_d
        track.away_m = max(0.0, track.away_m + delta_d)
        track.last_dist_xy = cur_d
        track.last_bearing_deg = cur_b

        if abs(prev_b) < 90.0 and abs(cur_b) > 110.0 and min(prev_d, cur_d) <= 4.0:
            track.alerted = True
            self._emit(
                alerts,
                "target_passed",
                f"provisional {track.label} shifted behind robot ({prev_b:+.0f}deg -> {cur_b:+.0f}deg)",
                track.entity_id,
                distance_m=cur_d,
                bearing_deg=cur_b,
            )
        elif delta_d > self._target_recede_m or track.away_m > self._target_recede_m:
            track.alerted = True
            self._emit(
                alerts,
                "target_receding",
                f"distance to provisional {track.label} increased by {track.away_m:.2f}m",
                track.entity_id,
                distance_m=cur_d,
                away_m=track.away_m,
            )

    def _check_entrances(self, rx: float, ry: float, rz: float, ryaw: float, alerts: list[CriticAlert]) -> None:
        for item in self._entrances:
            if not item.active or item.alerted or abs(item.xyz[2] - rz) > self._same_floor_dz_m:
                continue
            cur_d = math.hypot(item.xyz[0] - rx, item.xyz[1] - ry)
            cur_b = _bearing_deg(rx, ry, ryaw, item.xyz[0], item.xyz[1])
            if item.last_dist_xy is None or item.last_bearing_deg is None:
                item.last_dist_xy = cur_d
                item.last_bearing_deg = cur_b
                continue
            prev_d, prev_b = item.last_dist_xy, item.last_bearing_deg
            item.last_dist_xy = cur_d
            item.last_bearing_deg = cur_b
            if min(prev_d, cur_d) > self._entrance_radius_m:
                continue
            item.away_m = max(0.0, item.away_m + (cur_d - prev_d))
            passed = abs(prev_b) < 85.0 and abs(cur_b) > 110.0
            away_limit = self._entrance_away_relevant_m if item.relevant else self._entrance_away_other_m
            if passed or item.away_m >= away_limit:
                item.alerted = True
                self._emit(
                    alerts,
                    "entrance_passed",
                    f"nearby doorway at ({item.xyz[0]:.1f},{item.xyz[1]:.1f}) may have been bypassed",
                    item.entity_id,
                    distance_m=cur_d,
                    bearing_deg=cur_b,
                    away_m=item.away_m,
                )

    def _check_climb(self, rx: float, ry: float, rz: float, instruction: str, alerts: list[CriticAlert]) -> None:
        sign = _climb_sign(instruction)
        if sign == 0:
            self._climb_pose = None
            self._flat_climb_steps = 0
            self._climb_cooldown = 0
            return
        if self._climb_pose is None:
            self._climb_pose = (rx, ry, rz)
            return
        if math.hypot(rx - self._climb_pose[0], ry - self._climb_pose[1]) < 0.20:
            return
        dz = rz - self._climb_pose[2]
        self._climb_pose = (rx, ry, rz)
        if self._climb_cooldown > 0:
            self._climb_cooldown -= 1
        if sign * dz < -0.04:
            self._flat_climb_steps = 0
            if self._climb_cooldown == 0:
                self._climb_cooldown = 3
                direction = "ascending" if sign > 0 else "descending"
                self._emit(
                    alerts,
                    "climb_contradicted",
                    f"elevation delta {dz:+.2f}m opposes {direction} instruction",
                    dz_m=dz,
                )
        elif abs(dz) <= 0.03:
            self._flat_climb_steps += 1
            if self._flat_climb_steps >= 3:
                self._flat_climb_steps = 0
                self._emit(
                    alerts,
                    "climb_stalled",
                    "no vertical elevation progress across repeated stair advances",
                    dz_m=dz,
                )
        else:
            self._flat_climb_steps = 0

    def _check_loop(self, rx: float, ry: float, rz: float, progress_count: int, alerts: list[CriticAlert]) -> None:
        if self._arc_pose is None:
            self._arc_pose = (rx, ry, rz)
        else:
            step_arc = math.hypot(rx - self._arc_pose[0], ry - self._arc_pose[1])
            if step_arc >= 0.02:
                self._walked_m += step_arc
                self._arc_pose = (rx, ry, rz)

        prog = int(progress_count)
        for bx, by, bz, barc, bprog in self._breadcrumbs:
            if abs(rz - bz) > self._same_floor_dz_m:
                continue
            arc_since = self._walked_m - barc
            if arc_since < self._loop_min_arc_m:
                continue
            if math.hypot(rx - bx, ry - by) <= self._loop_revisit_m and prog <= bprog:
                if (self._walked_m - self._last_loop_alert_arc) >= self._loop_min_arc_m:
                    self._last_loop_alert_arc = self._walked_m
                    self._emit(
                        alerts,
                        "loop_suspected",
                        f"revisited area near ({bx:.1f},{by:.1f}) after {arc_since:.1f}m with unchanged landmarks",
                        arc_since_m=arc_since,
                    )
                break

        if not self._breadcrumbs or math.hypot(rx - self._breadcrumbs[-1][0], ry - self._breadcrumbs[-1][1]) >= 0.5:
            self._breadcrumbs.append((rx, ry, rz, self._walked_m, prog))
            del self._breadcrumbs[:-128]

    def step(
        self,
        robot_pose: tuple[float, float, float, float],
        *,
        instruction: str = "",
        progress_count: int = 0,
    ) -> list[CriticAlert]:
        """Evaluate execution consistency for one robot pose sample."""
        if len(robot_pose) < 4 or not all(math.isfinite(float(v)) for v in robot_pose[:4]):
            return []
        rx, ry, rz, ryaw = (float(v) for v in robot_pose[:4])
        alerts: list[CriticAlert] = []

        self._check_loop(rx, ry, rz, progress_count, alerts)
        self._check_climb(rx, ry, rz, instruction, alerts)

        if self._anchor_pose is None:
            self._anchor_pose = (rx, ry, rz, ryaw)
            if self._target is not None and self._target.last_dist_xy is None:
                self._target.last_dist_xy = math.hypot(self._target.xyz[0] - rx, self._target.xyz[1] - ry)
                self._target.last_bearing_deg = _bearing_deg(rx, ry, ryaw, self._target.xyz[0], self._target.xyz[1])
            for item in self._entrances:
                if item.active and item.last_dist_xy is None:
                    item.last_dist_xy = math.hypot(item.xyz[0] - rx, item.xyz[1] - ry)
                    item.last_bearing_deg = _bearing_deg(rx, ry, ryaw, item.xyz[0], item.xyz[1])
            return alerts

        if math.hypot(rx - self._anchor_pose[0], ry - self._anchor_pose[1]) >= self._min_step_m:
            self._anchor_pose = (rx, ry, rz, ryaw)
            self._check_target(rx, ry, ryaw, alerts)
            self._check_entrances(rx, ry, rz, ryaw, alerts)

        return alerts

    def stats(self) -> dict[str, int]:
        """Return cumulative alert counts by kind and active entrance track count."""
        return {
            **self._counts,
            "total_alerts": sum(self._counts.values()),
            "active_entrances": sum(1 for item in self._entrances if item.active),
        }
