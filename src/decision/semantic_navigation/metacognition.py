"""Metacognitive failure monitor and spatial taboo/rule distillation (MetaNav)."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True, slots=True)
class CorrectiveRule:
    """Reusable spatial taboo and recovery hint distilled from navigation friction."""

    rule_id: str
    kind: str
    reason: str
    center_xy: tuple[float, float]
    radius_m: float
    penalty: float
    created_ts: float
    expires_ts: float
    site: str = ""
    action_hint: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "rule_id": self.rule_id,
            "kind": self.kind,
            "reason": self.reason,
            "center_xy": [round(float(self.center_xy[0]), 3), round(float(self.center_xy[1]), 3)],
            "radius_m": round(float(self.radius_m), 2),
            "penalty": round(float(self.penalty), 3),
            "created_ts": float(self.created_ts),
            "expires_ts": float(self.expires_ts),
            "site": self.site,
            "action_hint": self.action_hint,
        }


@dataclass(frozen=True, slots=True)
class MetacognitiveDiagnosis:
    """Decision output for one monitoring step."""

    should_intervene: bool
    action: str  # "none" | "skip_waypoint" | "retarget_local" | "mark_taboo"
    reason: str
    rule: CorrectiveRule | None = None
    alternate_xy: tuple[float, float] | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "should_intervene": bool(self.should_intervene),
            "action": self.action,
            "reason": self.reason,
            "rule": self.rule.to_dict() if self.rule is not None else None,
            "alternate_xy": (
                [round(float(self.alternate_xy[0]), 3), round(float(self.alternate_xy[1]), 3)]
                if self.alternate_xy is not None
                else None
            ),
        }


class MetacognitiveMonitor:
    """Distill repeated stalls/critic alerts into taboo zones and recovery actions."""

    def __init__(
        self,
        *,
        taboo_radius_m: float = 1.6,
        taboo_ttl_s: float = 180.0,
        stall_window_s: float = 8.0,
        min_progress_m: float = 0.30,
        max_critic_strikes: int = 3,
    ) -> None:
        self._taboo_radius_m = max(0.5, float(taboo_radius_m))
        self._taboo_ttl_s = max(5.0, float(taboo_ttl_s))
        self._stall_window_s = max(1.0, float(stall_window_s))
        self._min_progress_m = max(0.05, float(min_progress_m))
        self._max_strikes = max(1, int(max_critic_strikes))
        self._rules: list[CorrectiveRule] = []
        self._seq = 0
        self.reset()

    def reset(self) -> None:
        self._rules.clear()
        self._seq = 0
        self._goal_xy: tuple[float, float] | None = None
        self._anchor_xy: tuple[float, float] | None = None
        self._last_progress_ts: float = 0.0
        self._strikes: int = 0
        self._last_intervention_ts: float = -1e18

    def _prune(self, now_ts: float | None) -> None:
        if now_ts is None:
            return
        t = float(now_ts)
        self._rules = [r for r in self._rules if r.expires_ts > t]

    def active_taboo_zones(self, *, now_ts: float | None = None) -> list[CorrectiveRule]:
        self._prune(now_ts)
        return list(self._rules)

    def penalty_at(self, x: float, y: float, *, now_ts: float | None = None) -> float:
        """Compute spatial taboo penalty in [-0.6, 0.0] from active failure regions."""
        self._prune(now_ts)
        if not self._rules:
            return 0.0
        total = 0.0
        px, py = float(x), float(y)
        for r in self._rules:
            d = math.hypot(px - r.center_xy[0], py - r.center_xy[1])
            if d < r.radius_m:
                falloff = 1.0 - (d / max(1e-6, r.radius_m))
                total += float(r.penalty) * falloff
        return float(max(-0.60, min(0.0, total)))

    def _add_rule(
        self,
        kind: str,
        reason: str,
        center_xy: tuple[float, float],
        *,
        ts: float,
        site: str,
        action_hint: str,
    ) -> CorrectiveRule | None:
        for existing in self._rules:
            if math.hypot(center_xy[0] - existing.center_xy[0], center_xy[1] - existing.center_xy[1]) <= 0.6 * existing.radius_m:
                return existing
        self._seq += 1
        rule = CorrectiveRule(
            rule_id=f"meta:{self._seq}",
            kind=kind,
            reason=reason,
            center_xy=(float(center_xy[0]), float(center_xy[1])),
            radius_m=self._taboo_radius_m,
            penalty=-0.42,
            created_ts=float(ts),
            expires_ts=float(ts) + self._taboo_ttl_s,
            site=str(site or ""),
            action_hint=action_hint,
        )
        self._rules.append(rule)
        return rule

    def _pick_alternate(
        self,
        scout_markers: Sequence[Mapping[str, Any]],
        *,
        now_ts: float,
    ) -> tuple[float, float] | None:
        best_xy: tuple[float, float] | None = None
        best_score = -1e9
        for marker in scout_markers:
            gxy = marker.get("goal_xy")
            if not (isinstance(gxy, Sequence) and len(gxy) >= 2):
                continue
            gx, gy = float(gxy[0]), float(gxy[1])
            clear_m = float(marker.get("clearance_m", 0.0) or 0.0)
            score = clear_m + 3.0 * self.penalty_at(gx, gy, now_ts=now_ts)
            if score > best_score and clear_m >= 1.1:
                best_score = score
                best_xy = (gx, gy)
        return best_xy

    def step(
        self,
        *,
        robot_xy: tuple[float, float],
        goal_xy: tuple[float, float] | None,
        ts: float,
        critic_alerts: Sequence[Any] = (),
        clearance_m: float | None = None,
        scout_markers: Sequence[Mapping[str, Any]] = (),
        site: str = "",
        failure_policy: str = "skip",
    ) -> MetacognitiveDiagnosis:
        """Monitor active navigation leg and emit taboo rules / skip or retarget advice."""
        now_ts = float(ts)
        self._prune(now_ts)
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        cur_goal = (float(goal_xy[0]), float(goal_xy[1])) if goal_xy is not None else None

        if cur_goal != self._goal_xy:
            if cur_goal is None or self._goal_xy is None or math.hypot(
                cur_goal[0] - self._goal_xy[0], cur_goal[1] - self._goal_xy[1]
            ) > 0.6:
                self._goal_xy = cur_goal
                self._anchor_xy = (rx, ry)
                self._last_progress_ts = now_ts
                self._strikes = 0

        if self._anchor_xy is None:
            self._anchor_xy = (rx, ry)
            self._last_progress_ts = now_ts
        elif math.hypot(rx - self._anchor_xy[0], ry - self._anchor_xy[1]) >= self._min_progress_m:
            self._anchor_xy = (rx, ry)
            self._last_progress_ts = now_ts
            self._strikes = max(0, self._strikes - 1)

        serious_kinds: list[str] = []
        for alert in critic_alerts:
            kind = str(getattr(alert, "kind", None) or (alert.get("kind") if isinstance(alert, Mapping) else "")).lower()
            if kind in {"stagnation", "target_receding", "doorway_block"}:
                serious_kinds.append(kind)
        if serious_kinds:
            self._strikes += 1

        dist_to_goal = math.hypot(cur_goal[0] - rx, cur_goal[1] - ry) if cur_goal is not None else 999.0
        stalled = (now_ts - self._last_progress_ts) >= self._stall_window_s and dist_to_goal > 1.25
        acute_block = clearance_m is not None and float(clearance_m) < 0.45 and (now_ts - self._last_progress_ts) >= 0.4 * self._stall_window_s
        too_many_strikes = self._strikes >= self._max_strikes

        if not (stalled or acute_block or too_many_strikes):
            return MetacognitiveDiagnosis(should_intervene=False, action="none", reason="nominal")

        if (now_ts - self._last_intervention_ts) < max(2.0, 0.4 * self._stall_window_s):
            return MetacognitiveDiagnosis(should_intervene=False, action="none", reason="cooldown")

        self._last_intervention_ts = now_ts
        self._strikes = 0
        self._last_progress_ts = now_ts

        if acute_block:
            rule_kind, reason = "blocked_approach", "acute_frontal_blockage"
        elif serious_kinds:
            rule_kind = "receding_retarget" if "target_receding" in serious_kinds else "stagnation_taboo"
            reason = serious_kinds[0]
        else:
            rule_kind, reason = "stagnation_taboo", "stagnation_timeout"

        taboo_xy = cur_goal if (cur_goal is not None and dist_to_goal <= 3.0) else (rx, ry)
        alt_xy = self._pick_alternate(scout_markers, now_ts=now_ts)
        if str(failure_policy).lower() == "skip" and (stalled or too_many_strikes):
            action = "skip_waypoint"
        elif alt_xy is not None:
            action = "retarget_local"
        else:
            action = "mark_taboo"

        rule = self._add_rule(
            rule_kind,
            reason,
            taboo_xy,
            ts=now_ts,
            site=site,
            action_hint=action,
        )
        return MetacognitiveDiagnosis(
            should_intervene=True,
            action=action,
            reason=reason,
            rule=rule,
            alternate_xy=alt_xy,
        )

    def stats(self, *, now_ts: float | None = None) -> dict[str, Any]:
        zones = self.active_taboo_zones(now_ts=now_ts)
        return {
            "active_taboo_count": len(zones),
            "strikes": int(self._strikes),
            "taboo_zones": [z.to_dict() for z in zones],
        }
