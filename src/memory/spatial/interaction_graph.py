"""State-conditioned interaction graph for selective channel, clutter, and container navigation.

Aligns MultINav-Agent's state-conditioned portal/container graph with INOVG's
selective detour-vs-push cost gating without bypassing native motion safety.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

_VALID_KINDS = ("channel", "movable_clutter", "container")
_VALID_STATES = (
    "open",
    "ajar",
    "closed",
    "blocked",
    "moved",
    "immovable",
    "checked_empty",
    "uncertain",
)
_INTERACTABLE_STATES = ("ajar", "closed", "blocked", "uncertain")
_VERIFIED_SOURCES = ("contact", "depth_verify")
_VERIFY_RESIDUAL_M = 0.8
_STALE_CONF_THRESH = 0.25

# Local half-life priors (seconds) calibrated for indoor dynamic environments.
_HALF_LIFE_S: dict[str, float] = {
    "moved": 60.0,
    "movable_clutter": 60.0,
    "open": 120.0,
    "ajar": 120.0,
    "closed": 120.0,
    "blocked": 120.0,
    "checked_empty": 600.0,
    "immovable": 86400.0,
    "uncertain": 120.0,
}

_TARGET_CONTAINER_AFFINITY: dict[str, dict[str, float]] = {
    "cup": {"fridge": 0.65, "cabinet": 0.9, "cupboard": 0.9, "pantry": 0.85, "drawer": 0.55},
    "mug": {"fridge": 0.65, "cabinet": 0.9, "cupboard": 0.9, "pantry": 0.85, "drawer": 0.55},
    "bottle": {"fridge": 0.9, "cabinet": 0.8, "cupboard": 0.8, "pantry": 0.85},
    "snack": {"fridge": 0.85, "cabinet": 0.9, "pantry": 0.9, "drawer": 0.6},
    "food": {"fridge": 0.9, "cabinet": 0.8, "pantry": 0.85},
    "tool": {"drawer": 0.9, "cabinet": 0.85, "desk_drawer": 0.9},
    "cable": {"drawer": 0.9, "cabinet": 0.8, "desk_drawer": 0.9},
    "pen": {"drawer": 0.9, "desk_drawer": 0.9, "cabinet": 0.65},
    "book": {"cabinet": 0.85, "drawer": 0.7, "desk_drawer": 0.7},
}


def _seg_point_dist(
    px: float,
    py: float,
    p0: tuple[float, float],
    p1: tuple[float, float],
) -> float:
    x0, y0 = float(p0[0]), float(p0[1])
    x1, y1 = float(p1[0]), float(p1[1])
    dx, dy = x1 - x0, y1 - y0
    denom = dx * dx + dy * dy
    if denom <= 1e-12:
        return math.hypot(px - x0, py - y0)
    t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / denom))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def _container_affinity(target_label: str, container_label: str) -> float:
    tgt = str(target_label or "").strip().lower()
    cnt = str(container_label or "").strip().lower()
    if not tgt or not cnt:
        return 0.45
    for key, weights in _TARGET_CONTAINER_AFFINITY.items():
        if key in tgt:
            for ckey, score in weights.items():
                if ckey in cnt:
                    return score
    return 0.45


def _half_life_for(state: str, kind: str) -> float:
    if state == "immovable":
        return _HALF_LIFE_S["immovable"]
    if state == "checked_empty":
        return _HALF_LIFE_S["checked_empty"]
    if state == "moved" or kind == "movable_clutter":
        return _HALF_LIFE_S["movable_clutter"]
    return _HALF_LIFE_S.get(state, 120.0)


@dataclass(slots=True)
class AffordanceNode:
    """One interactive channel, movable obstacle, or container node in the map."""

    node_id: str
    label: str
    kind: str
    position_xy: tuple[float, float]
    radius_m: float = 0.55
    state: str = "uncertain"
    confidence: float = 0.6
    interaction_cost_m: float = 4.5
    attempts: int = 0
    consecutive_failures: int = 0
    p_success: float = 0.65
    portal_verified: bool = False
    evidence_source: str = "visual"
    updated_ts: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "node_id": self.node_id,
            "label": self.label,
            "kind": self.kind,
            "position_xy": [round(float(self.position_xy[0]), 3), round(float(self.position_xy[1]), 3)],
            "radius_m": round(float(self.radius_m), 3),
            "state": self.state,
            "confidence": round(float(self.confidence), 3),
            "interaction_cost_m": round(float(self.interaction_cost_m), 3),
            "attempts": int(self.attempts),
            "consecutive_failures": int(self.consecutive_failures),
            "p_success": round(float(self.p_success), 3),
            "portal_verified": bool(self.portal_verified),
            "evidence_source": self.evidence_source,
            "updated_ts": round(float(self.updated_ts), 3),
        }

    @classmethod
    def from_dict(cls, raw: Mapping[str, Any]) -> AffordanceNode:
        pos = raw.get("position_xy") or (raw.get("x", 0.0), raw.get("y", 0.0))
        kind = str(raw.get("kind") or "movable_clutter")
        state = str(raw.get("state") or "uncertain")
        source = str(raw.get("evidence_source") or "visual")
        if source not in ("visual", "contact", "depth_verify"):
            source = "visual"
        eff_state = state if state in _VALID_STATES else "uncertain"
        return cls(
            node_id=str(raw["node_id"]),
            label=str(raw.get("label") or ""),
            kind=kind if kind in _VALID_KINDS else "movable_clutter",
            position_xy=(float(pos[0]), float(pos[1])),
            radius_m=max(0.1, float(raw.get("radius_m", 0.55))),
            state=eff_state,
            confidence=max(0.0, min(1.0, float(raw.get("confidence", 0.6)))),
            interaction_cost_m=max(0.0, float(raw.get("interaction_cost_m", 4.5))),
            attempts=max(0, int(raw.get("attempts", 0))),
            consecutive_failures=max(0, int(raw.get("consecutive_failures", 0))),
            p_success=(0.05 if eff_state == "immovable" else max(0.0, min(1.0, float(raw.get("p_success", 0.65))))),
            portal_verified=bool(raw.get("portal_verified", False)),
            evidence_source=source,
            updated_ts=float(raw.get("updated_ts", 0.0)),
        )


@dataclass(frozen=True, slots=True)
class InteractionAction:
    """High-level selective interaction decision emitted over the scene graph."""

    kind: str
    node_id: str
    label: str
    target_xy: tuple[float, float]
    expected_gain: float
    cost_m: float
    requires_human: bool
    reason: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "node_id": self.node_id,
            "label": self.label,
            "target_xy": [round(float(self.target_xy[0]), 3), round(float(self.target_xy[1]), 3)],
            "expected_gain": round(float(self.expected_gain), 3),
            "cost_m": round(float(self.cost_m), 3),
            "requires_human": bool(self.requires_human),
            "reason": self.reason,
        }


class InteractionGraph:
    """Persistent graph tracking affordance states, freshness decay, and conditional costs."""

    def __init__(self) -> None:
        self._nodes: dict[str, AffordanceNode] = {}

    def reset(self) -> None:
        self._nodes.clear()

    def nodes(self) -> list[AffordanceNode]:
        return list(self._nodes.values())

    def get_node(self, node_id: str) -> AffordanceNode | None:
        return self._nodes.get(str(node_id))

    @staticmethod
    def fresh_confidence(node: AffordanceNode, now_ts: float | None = None) -> float:
        """Compute exponentially decayed evidence confidence `q_i(t)` without mutating timestamps."""
        base_q = max(0.0, min(1.0, float(node.confidence)))
        if now_ts is None:
            return base_q
        age_s = max(0.0, float(now_ts) - float(node.updated_ts))
        half_life = _half_life_for(node.state, node.kind)
        return base_q * (2.0 ** (-age_s / half_life))

    def effective_state(self, node: AffordanceNode, now_ts: float | None = None) -> str:
        """Return decayed state, falling back to `uncertain` when stale."""
        if now_ts is not None and self.fresh_confidence(node, now_ts) < _STALE_CONF_THRESH:
            return "uncertain"
        return node.state

    def effective_p_success(
        self,
        node: AffordanceNode,
        now_ts: float | None = None,
        *,
        p_prior: float = 0.65,
    ) -> float:
        """Fuse empirical contact success rate `p_hat` with prior via freshness `q_i(t)`."""
        q = self.fresh_confidence(node, now_ts)
        return q * float(node.p_success) + (1.0 - q) * float(p_prior)

    def expected_push_cost(
        self,
        node: AffordanceNode,
        push_path_m: float,
        fail_path_m: float,
        *,
        now_ts: float | None = None,
        probe_cost_m: float = 0.8,
        push_cost_m: float = 1.2,
        abort_cost_m: float = 1.5,
        fall_risk_cost_m: float = 0.4,
        p_prior: float = 0.65,
    ) -> float:
        """Compute expected traversal cost `J_P` in equivalent meters (`C_probe` counted once)."""
        p_i = self.effective_p_success(node, now_ts, p_prior=p_prior)
        return (
            float(probe_cost_m)
            + p_i * (float(push_path_m) + float(push_cost_m))
            + (1.0 - p_i) * (float(fail_path_m) + float(abort_cost_m))
            + float(fall_risk_cost_m)
        )

    def upsert_node(
        self,
        node_id: str,
        label: str,
        kind: str,
        position_xy: tuple[float, float],
        *,
        state: str = "uncertain",
        radius_m: float = 0.55,
        interaction_cost_m: float = 4.5,
        confidence: float = 0.6,
        ts: float = 0.0,
        source: str = "visual",
    ) -> AffordanceNode:
        eff_kind = kind if kind in _VALID_KINDS else "movable_clutter"
        eff_state = state if state in _VALID_STATES else "uncertain"
        eff_src = source if source in ("visual", "contact", "depth_verify") else "visual"
        nid = str(node_id)
        existing = self._nodes.get(nid)
        if existing is not None:
            existing.label = str(label or existing.label)
            # Plain visual sightings must not overwrite non-expired contact/depth conclusions or pose.
            ref_ts = existing.updated_ts if (float(ts) == 0.0 and existing.updated_ts > 0.0) else float(ts)
            protected = (
                eff_src == "visual"
                and existing.evidence_source in _VERIFIED_SOURCES
                and self.fresh_confidence(existing, ref_ts) >= _STALE_CONF_THRESH
            )
            if not protected:
                existing.position_xy = (float(position_xy[0]), float(position_xy[1]))
                existing.radius_m = max(0.1, float(radius_m))
                existing.interaction_cost_m = max(0.0, float(interaction_cost_m))
                existing.kind = eff_kind
                existing.state = eff_state
                existing.confidence = max(0.0, min(1.0, float(confidence)))
                existing.evidence_source = eff_src
                existing.updated_ts = float(ts)
                if eff_state in ("ajar", "closed", "blocked", "uncertain", "immovable"):
                    existing.portal_verified = False
                if eff_state == "immovable":
                    existing.p_success = 0.05
            return existing
        node = AffordanceNode(
            node_id=nid,
            label=str(label or ""),
            kind=eff_kind,
            position_xy=(float(position_xy[0]), float(position_xy[1])),
            radius_m=max(0.1, float(radius_m)),
            state=eff_state,
            confidence=max(0.0, min(1.0, float(confidence))),
            interaction_cost_m=max(0.0, float(interaction_cost_m)),
            p_success=(0.05 if eff_state == "immovable" else 0.65),
            portal_verified=(eff_state == "open" and eff_src == "depth_verify"),
            evidence_source=eff_src,
            updated_ts=float(ts),
        )
        self._nodes[nid] = node
        return node

    def update_state(
        self,
        node_id: str,
        state: str,
        *,
        ts: float = 0.0,
        confidence: float | None = None,
        position_xy: tuple[float, float] | None = None,
        source: str | None = None,
    ) -> AffordanceNode | None:
        node = self._nodes.get(str(node_id))
        if node is None:
            return None
        if state in _VALID_STATES:
            node.state = state
            if state in ("ajar", "closed", "blocked", "uncertain", "immovable"):
                node.portal_verified = False
            if state == "immovable":
                node.p_success = 0.05
        if confidence is not None:
            node.confidence = max(0.0, min(1.0, float(confidence)))
        if position_xy is not None:
            node.position_xy = (float(position_xy[0]), float(position_xy[1]))
        if source in ("visual", "contact", "depth_verify"):
            node.evidence_source = str(source)
        node.updated_ts = float(ts)
        return node

    def load_rows(self, rows: Sequence[Mapping[str, Any]]) -> None:
        """Restore persisted affordance rows verbatim without refreshing timestamps."""
        for raw in rows:
            if isinstance(raw, Mapping) and "node_id" in raw:
                node = AffordanceNode.from_dict(raw)
                self._nodes[node.node_id] = node

    def node_near(
        self,
        x: float,
        y: float,
        *,
        kinds: Sequence[str] | None = None,
        pad_m: float = 0.15,
    ) -> AffordanceNode | None:
        best: AffordanceNode | None = None
        best_d = math.inf
        px, py = float(x), float(y)
        for node in self._nodes.values():
            if kinds is not None and node.kind not in kinds:
                continue
            dist = math.hypot(px - node.position_xy[0], py - node.position_xy[1])
            if dist <= node.radius_m + float(pad_m) and dist < best_d:
                best = node
                best_d = dist
        return best

    def is_interactable(self, x: float, y: float, *, now_ts: float | None = None) -> bool:
        """Return True iff an interactable channel or movable clutter sits near `(x, y)`."""
        node = self.node_near(x, y, kinds=("channel", "movable_clutter"))
        if node is None:
            return False
        return self.effective_state(node, now_ts) in _INTERACTABLE_STATES

    def edge_cost_penalty(
        self,
        p0_xy: tuple[float, float],
        p1_xy: tuple[float, float],
        *,
        now_ts: float | None = None,
    ) -> float:
        """Return conditional traversal penalty along segment `(p0_xy, p1_xy)`."""
        penalty = 0.0
        for node in self._nodes.values():
            if node.kind not in ("channel", "movable_clutter"):
                continue
            dist = _seg_point_dist(node.position_xy[0], node.position_xy[1], p0_xy, p1_xy)
            if dist > node.radius_m:
                continue
            eff_state = self.effective_state(node, now_ts)
            if eff_state in ("open", "moved"):
                # Keep a small verification residual until depth confirms clear passage.
                if not node.portal_verified:
                    penalty += _VERIFY_RESIDUAL_M
                continue
            if eff_state == "immovable":
                return math.inf
            penalty += node.interaction_cost_m
        return penalty

    def select_action(
        self,
        robot_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        *,
        free_path_m: float | None = None,
        interact_path_m: float | None = None,
        fail_path_m: float | None = None,
        interact_node_id: str = "",
        target_label: str = "",
        exposed_exhausted: bool = False,
        now_ts: float | None = None,
        use_expected_cost: bool = True,
        p_prior: float = 0.65,
        fail_penalty_m: float = 12.0,
    ) -> InteractionAction | None:
        """Choose between free detour, channel/clutter push, or human-assisted container reveal."""
        if exposed_exhausted:
            best_c: AffordanceNode | None = None
            best_score = -math.inf
            for node in self._nodes.values():
                if node.kind != "container":
                    continue
                if self.effective_state(node, now_ts) not in ("closed", "uncertain"):
                    continue
                dist = math.hypot(node.position_xy[0] - robot_xy[0], node.position_xy[1] - robot_xy[1])
                score = _container_affinity(target_label, node.label) - 0.06 * dist
                if score > best_score:
                    best_score = score
                    best_c = node
            if best_c is not None and best_score > 0.0:
                return InteractionAction(
                    kind="REVEAL_CONTAINER",
                    node_id=best_c.node_id,
                    label=best_c.label,
                    target_xy=best_c.position_xy,
                    expected_gain=max(0.05, min(1.0, best_score)),
                    cost_m=math.hypot(best_c.position_xy[0] - robot_xy[0], best_c.position_xy[1] - robot_xy[1]),
                    requires_human=True,
                    reason="exposed_surfaces_exhausted",
                )

        node: AffordanceNode | None = None
        if interact_node_id:
            cand = self._nodes.get(str(interact_node_id))
            if (
                cand is not None
                and cand.kind in ("channel", "movable_clutter")
                and self.effective_state(cand, now_ts) in _INTERACTABLE_STATES
            ):
                node = cand
        else:
            best_d = math.inf
            for cand in self._nodes.values():
                if cand.kind not in ("channel", "movable_clutter"):
                    continue
                if self.effective_state(cand, now_ts) not in _INTERACTABLE_STATES:
                    continue
                d_seg = _seg_point_dist(cand.position_xy[0], cand.position_xy[1], robot_xy, goal_xy)
                if d_seg <= cand.radius_m + 0.15 and d_seg < best_d:
                    best_d = d_seg
                    node = cand

        base_interact = (
            float(interact_path_m)
            if interact_path_m is not None
            else math.hypot(goal_xy[0] - robot_xy[0], goal_xy[1] - robot_xy[1])
        )
        has_detour = free_path_m is not None and math.isfinite(float(free_path_m))
        eff_free = float(free_path_m) if has_detour else math.inf
        if node is None:
            if has_detour:
                return InteractionAction(
                    kind="DETOUR_FREE",
                    node_id="",
                    label="",
                    target_xy=(float(goal_xy[0]), float(goal_xy[1])),
                    expected_gain=1.0,
                    cost_m=eff_free,
                    requires_human=False,
                    reason="free_detour_cheaper",
                )
            return None

        if use_expected_cost:
            eff_fail = (
                float(fail_path_m)
                if fail_path_m is not None
                else (eff_free if has_detour else base_interact + float(fail_penalty_m))
            )
            eff_cost = self.expected_push_cost(
                node,
                base_interact,
                eff_fail,
                now_ts=now_ts,
                p_prior=p_prior,
            )
        else:
            eff_cost = base_interact + node.interaction_cost_m

        # Tie strictly favors free detour to avoid unnecessary physical contact.
        if has_detour and eff_free <= eff_cost:
            return InteractionAction(
                kind="DETOUR_FREE",
                node_id="",
                label="",
                target_xy=(float(goal_xy[0]), float(goal_xy[1])),
                expected_gain=1.0,
                cost_m=eff_free,
                requires_human=False,
                reason="free_detour_cheaper",
            )

        act_kind = "UNLOCK_ROUTE" if node.kind == "channel" else "PUSH_CLUTTER"
        return InteractionAction(
            kind=act_kind,
            node_id=node.node_id,
            label=node.label,
            target_xy=node.position_xy,
            expected_gain=self.effective_p_success(node, now_ts, p_prior=p_prior),
            cost_m=eff_cost,
            requires_human=False,
            reason="interaction_unlocks_route" if node.kind == "channel" else "interaction_shorter_path",
        )

    def record_push_outcome(
        self,
        node_id: str,
        *,
        displaced_m: float = 0.0,
        opened_deg: float = 0.0,
        stalled: bool = False,
        contact_confirmed: bool = True,
        body_disp_m: float | None = None,
        ts: float = 0.0,
    ) -> AffordanceNode | None:
        """Update contact evidence, EMA `p_success`, and consecutive failure count."""
        node = self._nodes.get(str(node_id))
        if node is None:
            return None
        if not contact_confirmed:
            node.state = "uncertain"
            node.confidence = min(node.confidence, 0.45)
            node.evidence_source = "visual"
            node.portal_verified = False
            node.updated_ts = float(ts)
            return node
        node.attempts += 1
        node.updated_ts = float(ts)

        disp = max(0.0, float(displaced_m))
        ang = max(0.0, float(opened_deg))
        no_body_progress = body_disp_m is None or float(body_disp_m) < 0.03
        node.evidence_source = "contact"

        if ang >= 45.0:
            node.state = "open"
            node.confidence = 0.90
            node.consecutive_failures = 0
            node.p_success = min(0.95, 0.7 * node.p_success + 0.3)
            node.portal_verified = False
        elif disp >= 0.15:
            node.state = "moved"
            node.confidence = 0.88
            node.consecutive_failures = 0
            node.p_success = min(0.95, 0.7 * node.p_success + 0.3)
            node.portal_verified = False
        elif stalled and no_body_progress and disp < 0.03 and ang < 10.0:
            node.state = "immovable"
            node.confidence = 0.95
            node.consecutive_failures += 1
            node.p_success = 0.05
            node.portal_verified = False
        else:
            node.consecutive_failures += 1
            if node.consecutive_failures >= 2 and disp < 0.05 and ang < 15.0:
                node.state = "immovable"
                node.confidence = 0.88
                node.p_success = 0.05
            else:
                node.p_success = max(0.05, 0.65 * node.p_success)
                node.state = "blocked"
                node.confidence = max(node.confidence, 0.72)
            node.portal_verified = False
        return node

    def verify_portal_clear(
        self,
        node_id: str,
        depth: np.ndarray,
        K: np.ndarray,
        cam_to_world: np.ndarray,
        *,
        robot_z: float = 0.0,
        min_clear_m: float = 0.65,
        ts: float = 0.0,
    ) -> dict[str, Any]:
        """Confirm portal opening or clutter clearance via metric depth probes behind the node."""
        node = self._nodes.get(str(node_id))
        if node is None or depth is None or getattr(depth, "ndim", 0) < 2:
            return {
                "verified": False,
                "revoked": False,
                "state": node.state if node else "",
                "clearance_m": 0.0,
                "min_clearance_m": 0.0,
                "reason": "insufficient_probes",
            }
        k_arr = np.asarray(K, dtype=np.float64)
        T = np.asarray(cam_to_world, dtype=np.float64)
        if k_arr.shape != (3, 3) or T.shape != (4, 4):
            return {
                "verified": False,
                "revoked": False,
                "state": node.state,
                "clearance_m": 0.0,
                "min_clearance_m": 0.0,
                "reason": "insufficient_probes",
            }

        h, w = depth.shape[:2]
        fx, fy = float(k_arr[0, 0]), float(k_arr[1, 1])
        cx, cy = float(k_arr[0, 2]), float(k_arr[1, 2])
        nx, ny = node.position_xy
        cam_pos = T[:3, 3]
        rot = T[:3, :3]
        vx, vy = nx - float(cam_pos[0]), ny - float(cam_pos[1])
        vnorm = math.hypot(vx, vy)
        if vnorm < 1e-4:
            return {
                "verified": False,
                "revoked": False,
                "state": node.state,
                "clearance_m": 0.0,
                "min_clearance_m": 0.0,
                "reason": "insufficient_probes",
            }
        px_dir, py_dir = -vy / vnorm, vx / vnorm
        z_probe = float(robot_z) + 0.10

        excesses: list[float] = []
        for lat in (-0.22, 0.0, 0.22):
            pt_w = np.array([nx + lat * px_dir, ny + lat * py_dir, z_probe], dtype=np.float64)
            pt_c = (pt_w - cam_pos) @ rot
            z_c = float(pt_c[2])
            if z_c <= 0.20:
                continue
            u = int(round(fx * float(pt_c[0]) / z_c + cx))
            v = int(round(fy * float(pt_c[1]) / z_c + cy))
            if not (0 <= u < w and 0 <= v < h):
                continue
            patch = depth[max(0, v - 1) : min(h, v + 2), max(0, u - 1) : min(w, u + 2)]
            valid = patch[np.isfinite(patch) & (patch >= 0.12) & (patch <= 20.0)]
            if valid.size == 0:
                continue
            excesses.append(float(np.median(valid)) - z_c)

        if len(excesses) < 2:
            return {
                "verified": False,
                "revoked": False,
                "state": node.state,
                "clearance_m": 0.0,
                "min_clearance_m": 0.0,
                "reason": "insufficient_probes",
            }
        min_exc = min(excesses)
        med_exc = float(np.median(excesses))
        if min_exc >= float(min_clear_m):
            new_state = "open" if node.kind == "channel" else "moved"
            node.state = new_state
            node.portal_verified = True
            node.evidence_source = "depth_verify"
            node.confidence = 0.95
            node.consecutive_failures = 0
            node.p_success = min(0.95, 0.7 * node.p_success + 0.3)
            node.updated_ts = float(ts)
            return {
                "verified": True,
                "revoked": False,
                "state": new_state,
                "clearance_m": round(med_exc, 3),
                "min_clearance_m": round(min_exc, 3),
                "reason": "ok",
            }
        # Explicit blockage revokes prior portal verification so stale open state cannot persist.
        node.state = "closed" if node.kind == "channel" else "blocked"
        node.portal_verified = False
        node.evidence_source = "depth_verify"
        node.confidence = 0.90
        node.updated_ts = float(ts)
        return {
            "verified": False,
            "revoked": True,
            "state": node.state,
            "clearance_m": round(med_exc, 3),
            "min_clearance_m": round(min_exc, 3),
            "reason": "obstructed",
        }

    def summary_text(self, max_items: int = 6, *, now_ts: float | None = None) -> str:
        if not self._nodes:
            return ""
        items = sorted(self._nodes.values(), key=lambda n: n.updated_ts, reverse=True)[: max(1, int(max_items))]
        parts = [f"{n.node_id}({n.kind}:{self.effective_state(n, now_ts)})" for n in items]
        return "[INTERACTION_GRAPH] " + "; ".join(parts)

    def to_dict(self) -> dict[str, Any]:
        return {"nodes": [n.to_dict() for n in self._nodes.values()]}

    @classmethod
    def from_dict(cls, raw: Mapping[str, Any]) -> InteractionGraph:
        graph = cls()
        graph.load_rows(raw.get("nodes") or ())
        return graph
