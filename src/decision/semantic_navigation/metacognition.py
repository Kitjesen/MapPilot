"""Metacognitive failure monitor and spatial taboo/rule distillation (MetaNav)."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, replace
from typing import Any

_NON_SPATIAL_REASONS = frozenset({
    "cancelled",
    "canceled",
    "superseded",
    "idle",
    "unowned",
    "invalid",
    "rejected",
    "unconfirmed",
    "target_unconfirmed",
    "navigation_unavailable",
    "static_map_missing",
    "no_active_guide",
    "no_waypoints",
    "waypoints_client_unavailable",
    "waypoints_status_error",
    "waypoints_status_empty",
    "destination_unanchored",
    "client_cancel",
    "guide_cancel",
    "user_interrupt",
    "preempted",
    "execution_grid_stale",
    "binding_mismatch",
    "estop_active",
    "geofence_corrupt",
    "segment_exceeds_max_waypoints",
    "cloud_stale",
    "cloud_missing",
    "tf_missing",
    "tf_stale",
    "waiting_for_odometry",
    "localization_health_missing",
    "localization_health_stale",
    "localization_not_tracking",
    "localization_unhealthy",
    "control_mode_not_autonomy",
    "waypoint_mission_not_active",
    "empty_waypoint_chunk",
})
_NON_SPATIAL_PREFIXES = (
    "invalid_",
    "superseded_",
    "unowned_",
    "rejected_",
    "unconfirmed_",
    "missing_",
    "unavailable_",
)
_NON_SPATIAL_SUFFIXES = (
    "_missing",
    "_unavailable",
    "_unowned",
    "_rejected",
    "_unconfirmed",
    "_cancelled",
    "_canceled",
    "_superseded",
    "_invalid",
)


def is_spatial_failure(reason: str) -> bool:
    """Return True unless `reason` indicates cancellation, missing precondition, or non-spatial rejection."""
    norm = str(reason or "").strip().lower().replace("-", "_").replace(" ", "_")
    if not norm:
        return True
    head = norm.split(":", 1)[0].strip()
    if head in _NON_SPATIAL_REASONS or norm in _NON_SPATIAL_REASONS:
        return False
    return not (head.startswith(_NON_SPATIAL_PREFIXES) or head.endswith(_NON_SPATIAL_SUFFIXES))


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
        self._rule_mono_exp: dict[str, float] = {}
        self._seq = 0
        self._lock = threading.RLock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self._rules.clear()
            self._rule_mono_exp.clear()
            self._seq = 0
            self._last_ts: float | None = None
            self._last_mono: float | None = None
            self.reset_trip()

    def reset_trip(self) -> None:
        """Reset transient trip progress and strike counters while preserving spatial taboo rules and clock anchors."""
        with self._lock:
            self._goal_xy: tuple[float, float] | None = None
            self._anchor_xy: tuple[float, float] | None = None
            self._last_progress_ts: float = 0.0
            self._strikes: int = 0
            self._last_intervention_ts: float = -1e18
            if hasattr(self, "_pose_ring"):
                self._pose_ring.clear()
            else:
                self._pose_ring: deque[tuple[float, float, float]] = deque(maxlen=32)
            self._last_osc_ts: float = -1e18

    def observe_pose(self, xy: tuple[float, float], *, ts: float) -> None:
        """Record a finite robot pose into the bounded oscillation ring."""
        try:
            x, y, t = float(xy[0]), float(xy[1]), float(ts)
        except (TypeError, ValueError, IndexError):
            return
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(t)):
            return
        with self._lock:
            self._prune(t)
            if self._pose_ring and t < self._pose_ring[-1][2] - 1.0:
                self._pose_ring.clear()
                self._last_osc_ts = -1e18
            if self._pose_ring:
                lx, ly, _ = self._pose_ring[-1]
                if math.hypot(x - lx, y - ly) < 0.08:
                    return
            self._pose_ring.append((x, y, t))

    def diagnose_oscillation(
        self,
        *,
        ts: float,
        window_s: float = 16.0,
        radius_m: float = 1.4,
        min_span_m: float = 2.0,
        min_reversals: int = 2,
    ) -> dict[str, Any] | None:
        """Detect repeated back-and-forth oscillation within recent poses."""
        try:
            t = float(ts)
            win = max(1.0, float(window_s))
            rad = max(0.25, float(radius_m))
            span = max(0.5, float(min_span_m))
            req_rev = max(1, int(min_reversals))
        except (TypeError, ValueError):
            return None
        if not (math.isfinite(t) and math.isfinite(win) and math.isfinite(rad) and math.isfinite(span)):
            return None
        with self._lock:
            self._prune(t)
            if t < self._last_osc_ts - 1.0:
                self._last_osc_ts = -1e18
            if (t - self._last_osc_ts) < max(2.0, 0.4 * win):
                return None
            pts = [(px, py) for px, py, pt in self._pose_ring if pt <= t + 0.5 and (t - pt) <= win]
            if len(pts) < 3:
                return None

            turn_thresh = min(0.7, 0.5 * rad)
            extrema: list[tuple[float, float]] = [pts[0]]
            anchor = pts[0]
            peak = pts[0]
            peak_d = 0.0
            trough: tuple[float, float] | None = None
            trough_d = 0.0

            for pt in pts[1:]:
                d_anchor = math.hypot(pt[0] - anchor[0], pt[1] - anchor[1])
                if trough is None:
                    if d_anchor >= peak_d:
                        peak, peak_d = pt, d_anchor
                    elif peak_d >= span and math.hypot(pt[0] - peak[0], pt[1] - peak[1]) >= turn_thresh:
                        trough = pt
                        trough_d = math.hypot(pt[0] - peak[0], pt[1] - peak[1])
                else:
                    d_peak = math.hypot(pt[0] - peak[0], pt[1] - peak[1])
                    if trough_d < span and d_anchor > peak_d:
                        trough = None
                        trough_d = 0.0
                        peak, peak_d = pt, d_anchor
                    elif d_peak >= trough_d:
                        trough, trough_d = pt, d_peak
                    elif trough_d >= span and math.hypot(pt[0] - trough[0], pt[1] - trough[1]) >= turn_thresh:
                        extrema.extend((peak, trough))
                        anchor = trough
                        peak = pt
                        peak_d = math.hypot(pt[0] - anchor[0], pt[1] - anchor[1])
                        trough = None
                        trough_d = 0.0

            if peak_d >= span:
                extrema.append(peak)
            if trough is not None and trough_d >= span:
                extrema.append(trough)

            reversals = 0
            osc_pts: list[tuple[float, float]] = []
            for idx in range(len(extrema) - 2):
                p0, p1, p2 = extrema[idx], extrema[idx + 1], extrema[idx + 2]
                vx1, vy1 = p1[0] - p0[0], p1[1] - p0[1]
                vx2, vy2 = p2[0] - p1[0], p2[1] - p1[1]
                l1 = math.hypot(vx1, vy1)
                l2 = math.hypot(vx2, vy2)
                if l1 < span or l2 < span:
                    continue
                cos_a = (vx1 * vx2 + vy1 * vy2) / max(1e-6, l1 * l2)
                ret_d = math.hypot(p2[0] - p0[0], p2[1] - p0[1])
                if cos_a <= -0.35 and ret_d <= rad:
                    reversals += 1
                    if not osc_pts:
                        osc_pts.append(p0)
                    osc_pts.extend((p1, p2))

            if reversals < req_rev:
                return None
            self._last_osc_ts = t
            cx = sum(p[0] for p in osc_pts) / len(osc_pts)
            cy = sum(p[1] for p in osc_pts) / len(osc_pts)
            return {
                "kind": "oscillation",
                "reason": "vln_oscillation_detected",
                "center_xy": [round(float(cx), 3), round(float(cy), 3)],
                "reversals": int(reversals),
                "ts": float(t),
            }

    def _prune(self, now_ts: float | None) -> None:
        mono_now = time.monotonic()
        if now_ts is not None:
            t = float(now_ts)
            if self._last_ts is not None and t < (self._last_ts - 1.0) and self._rules:
                prev_ts = self._last_ts
                self._rules = [
                    replace(r, expires_ts=t + max(0.0, min(self._taboo_ttl_s, r.expires_ts - prev_ts)))
                    for r in self._rules
                ]
            self._last_ts = t
            self._last_mono = mono_now
        elif self._last_ts is not None and self._last_mono is not None:
            t = self._last_ts + max(0.0, mono_now - self._last_mono)
        else:
            return
        kept: list[CorrectiveRule] = []
        for r in self._rules:
            mono_exp = self._rule_mono_exp.get(r.rule_id)
            if r.expires_ts > t and (mono_exp is None or mono_exp > mono_now):
                kept.append(r)
        self._rules = kept
        if self._rule_mono_exp:
            kept_ids = {r.rule_id for r in kept}
            self._rule_mono_exp = {rid: exp for rid, exp in self._rule_mono_exp.items() if rid in kept_ids}

    def active_taboo_zones(self, *, now_ts: float | None = None) -> list[CorrectiveRule]:
        with self._lock:
            self._prune(now_ts)
            return list(self._rules)

    def penalty_at(self, x: float, y: float, *, now_ts: float | None = None) -> float:
        """Compute spatial taboo penalty in [-0.6, 0.0] from active failure regions."""
        with self._lock:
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
        radius_m: float | None = None,
        ttl_s: float | None = None,
    ) -> CorrectiveRule | None:
        eff_radius = max(0.5, float(radius_m)) if radius_m is not None else self._taboo_radius_m
        eff_ttl = max(1.0, float(ttl_s)) if ttl_s is not None else self._taboo_ttl_s
        mono_now = time.monotonic()
        for idx, existing in enumerate(self._rules):
            if math.hypot(center_xy[0] - existing.center_xy[0], center_xy[1] - existing.center_xy[1]) <= 0.6 * existing.radius_m:
                refreshed = replace(existing, expires_ts=max(existing.expires_ts, float(ts) + eff_ttl))
                self._rules[idx] = refreshed
                self._rule_mono_exp[existing.rule_id] = max(
                    self._rule_mono_exp.get(existing.rule_id, mono_now),
                    mono_now + eff_ttl,
                )
                return refreshed
        self._seq += 1
        rule = CorrectiveRule(
            rule_id=f"meta:{self._seq}",
            kind=kind,
            reason=reason,
            center_xy=(float(center_xy[0]), float(center_xy[1])),
            radius_m=eff_radius,
            penalty=-0.42,
            created_ts=float(ts),
            expires_ts=float(ts) + eff_ttl,
            site=str(site or ""),
            action_hint=action_hint,
        )
        self._rules.append(rule)
        self._rule_mono_exp[rule.rule_id] = mono_now + eff_ttl
        return rule

    def add_taboo(
        self,
        center_xy: tuple[float, float],
        *,
        ts: float,
        kind: str = "manual_taboo",
        reason: str = "navigation_failure",
        site: str = "",
        action_hint: str = "mark_taboo",
    ) -> CorrectiveRule | None:
        """Record an explicit failure taboo center at `ts`."""
        with self._lock:
            now_ts = float(ts)
            self._prune(now_ts)
            return self._add_rule(
                kind,
                reason,
                (float(center_xy[0]), float(center_xy[1])),
                ts=now_ts,
                site=site,
                action_hint=action_hint,
            )

    def record_failure(
        self,
        xy: tuple[float, float],
        *,
        ts: float,
        reason: str = "nav_failed",
        site: str = "",
        radius_m: float | None = None,
        ttl_s: float | None = None,
    ) -> CorrectiveRule | None:
        """Record an explicit navigation failure at xy into spatial taboo memory."""
        with self._lock:
            now_ts = float(ts)
            self._prune(now_ts)
            return self._add_rule(
                "blocked_approach",
                str(reason or "nav_failed"),
                (float(xy[0]), float(xy[1])),
                ts=now_ts,
                site=site,
                action_hint="avoid_failed_spot",
                radius_m=radius_m,
                ttl_s=ttl_s,
            )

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
        with self._lock:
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

            progressed = False
            if self._anchor_xy is None:
                self._anchor_xy = (rx, ry)
                self._last_progress_ts = now_ts
            elif math.hypot(rx - self._anchor_xy[0], ry - self._anchor_xy[1]) >= self._min_progress_m:
                self._anchor_xy = (rx, ry)
                self._last_progress_ts = now_ts
                self._strikes = max(0, self._strikes - 1)
                progressed = True

            serious_kinds: list[str] = []
            for alert in critic_alerts:
                kind = str(getattr(alert, "kind", None) or (alert.get("kind") if isinstance(alert, Mapping) else "")).lower()
                if kind in {"stagnation", "target_receding", "doorway_block"}:
                    serious_kinds.append(kind)
            if serious_kinds:
                self._strikes += 1

            # Lift transient obstacle rules once the robot traverses through cleanly with open clearance.
            if progressed and not serious_kinds and clearance_m is not None and float(clearance_m) >= 1.8 and self._rules:
                self._rules = [
                    r for r in self._rules
                    if not (
                        r.kind in {"blocked_approach", "stagnation_taboo"}
                        and (now_ts - r.created_ts) >= 0.5
                        and math.hypot(rx - r.center_xy[0], ry - r.center_xy[1]) <= 0.65 * r.radius_m
                    )
                ]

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
            if str(failure_policy).lower() == "skip" and (stalled or too_many_strikes or (acute_block and alt_xy is None)):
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
        with self._lock:
            zones = self.active_taboo_zones(now_ts=now_ts)
            return {
                "active_taboo_count": len(zones),
                "strikes": int(self._strikes),
                "taboo_zones": [z.to_dict() for z in zones],
            }
