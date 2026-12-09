"""Uniform-K snapshot selection and event-triggered multimodal route review."""

from __future__ import annotations

import json
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any, TypeVar

from decision.vision.vlm_scene import encode_image_b64
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.numpy_compat import np

T = TypeVar("T")

_VALID_DECISIONS = frozenset({"continue", "inspect_required", "backtrack", "execution_blocked"})

_ROUTE_REVIEW_SYSTEM_PROMPT = (
    "You are auditing a robot's recent navigation path after a stall, missed doorway, loop, or failure.\n"
    "Inspect ONLY the provided Uniform-K historical snapshots, optional top-down map, and live view.\n"
    "Output ONE strict JSON object (no Markdown) matching:\n"
    '{"decision":"continue|inspect_required|backtrack|execution_blocked",'
    '"evidence":"concise observed visual/geometric facts",'
    '"snapshot_ids":["snap_01"],'
    '"return_node_id":null,'
    '"next_check":"concrete next visual check or action",'
    '"prediction_errors":["why current path failed or missed expectation"],'
    '"stage_progress":"short phase summary"}\n'
    "Rules:\n"
    "- Cite ONLY snapshot_ids present in supplied_snapshot_ids (at least 1).\n"
    "- Use decision='backtrack' ONLY when returning to an earlier visited node_id from visited_nodes; "
    "set return_node_id to that integer node_id and include at least 1 explicit item in prediction_errors.\n"
    "- For continue, inspect_required, or execution_blocked, set return_node_id to null."
)


def select_uniform_history(
    items: Sequence[T],
    max_frames: int = 4,
    *,
    key_indices: Sequence[int] = (),
) -> list[T]:
    """Select up to ``max_frames`` chronological frames preserving start, latest, and key anchors."""

    n = len(items)
    budget = int(max_frames)
    if n == 0 or budget <= 0:
        return []
    if n <= budget:
        return list(items)
    if budget == 1:
        return [items[-1]]

    chosen: set[int] = {0, n - 1}
    for raw_idx in key_indices:
        if len(chosen) >= budget:
            break
        if isinstance(raw_idx, int) and not isinstance(raw_idx, bool) and 0 <= raw_idx < n:
            chosen.add(raw_idx)

    # Fill remaining budget along evenly spaced anchors across [0, n - 1].
    if len(chosen) < budget:
        grid = [round(k * (n - 1) / (budget - 1)) for k in range(budget)]
        for target in grid:
            if len(chosen) >= budget:
                break
            if target not in chosen:
                chosen.add(target)
                continue
            best = min(
                (i for i in range(n) if i not in chosen),
                key=lambda i: abs(i - target),
                default=None,
            )
            if best is not None:
                chosen.add(best)

    return [items[idx] for idx in sorted(chosen)]


@dataclass(frozen=True)
class RouteReviewVerdict:
    """Validated route-review decision returned by VLM or zero-LLM fallback."""

    decision: str
    evidence: str
    snapshot_ids: tuple[str, ...]
    return_node_id: int | None
    next_check: str
    prediction_errors: tuple[str, ...] = ()
    stage_progress: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "decision": self.decision,
            "evidence": self.evidence,
            "snapshot_ids": list(self.snapshot_ids),
            "return_node_id": self.return_node_id,
            "next_check": self.next_check,
            "prediction_errors": list(self.prediction_errors),
            "stage_progress": self.stage_progress,
        }


def _pose_tuple(robot_pose: PoseStamped | Sequence[float] | None) -> tuple[float, float, float, float]:
    if robot_pose is None:
        return 0.0, 0.0, 0.0, 0.0
    if isinstance(robot_pose, PoseStamped):
        return float(robot_pose.x), float(robot_pose.y), float(robot_pose.z), float(robot_pose.yaw)
    vals = tuple(float(v) for v in robot_pose[:4])
    if len(vals) == 4:
        return vals
    if len(vals) == 3:
        return vals[0], vals[1], vals[2], 0.0
    if len(vals) >= 2:
        return vals[0], vals[1], 0.0, 0.0
    return 0.0, 0.0, 0.0, 0.0


def route_review_messages(
    instruction: str,
    trigger: str,
    *,
    robot_pose: PoseStamped | Sequence[float] | None,
    displacement_m: float,
    delta_z_m: float,
    visited_nodes: Sequence[Mapping[str, Any]],
    snapshots: Sequence[Any],
    live_bgr: np.ndarray | None = None,
    topdown_bgr: np.ndarray | None = None,
    critic_notes: Sequence[str] = (),
    failure_count: int = 1,
) -> list[dict[str, Any]]:
    """Build multimodal messages for event-triggered route review."""

    rx, ry, rz, ryaw = _pose_tuple(robot_pose)
    content: list[dict[str, Any]] = []
    supplied_ids: list[str] = []

    for snap in snapshots:
        sid = str(getattr(snap, "snapshot_id", "") or "").strip()
        bgr = getattr(snap, "bgr", None)
        if not sid or bgr is None:
            continue
        b64 = encode_image_b64(bgr)
        if not b64:
            continue
        supplied_ids.append(sid)
        labels = ", ".join(str(lbl) for lbl in getattr(snap, "labels", ())[:4]) or "none"
        room = str(getattr(snap, "room", "unknown") or "unknown")
        sx = float(getattr(snap, "x", 0.0))
        sy = float(getattr(snap, "y", 0.0))
        content.append({
            "type": "text",
            "text": f"Snapshot {sid} (pose=({sx:.1f},{sy:.1f}), room={room}, labels={labels}):",
        })
        content.append({
            "type": "image_url",
            "image_url": {"url": f"data:image/jpeg;base64,{b64}", "detail": "low"},
        })

    if topdown_bgr is not None:
        td_b64 = encode_image_b64(topdown_bgr)
        if td_b64:
            content.append({"type": "text", "text": "Top-down map with visited junctions N0..Nk:"})
            content.append({
                "type": "image_url",
                "image_url": {"url": f"data:image/jpeg;base64,{td_b64}", "detail": "low"},
            })

    if live_bgr is not None:
        live_b64 = encode_image_b64(live_bgr)
        if live_b64:
            content.append({"type": "text", "text": "Current live view:"})
            content.append({
                "type": "image_url",
                "image_url": {"url": f"data:image/jpeg;base64,{live_b64}", "detail": "high"},
            })

    summary = {
        "instruction": str(instruction),
        "trigger": str(trigger),
        "failure_count": int(failure_count),
        "robot_pose": {
            "x": round(rx, 2),
            "y": round(ry, 2),
            "z": round(rz, 2),
            "yaw_deg": round(math.degrees(ryaw), 1),
        },
        "displacement_m": round(float(displacement_m), 2),
        "delta_z_m": round(float(delta_z_m), 2),
        "supplied_snapshot_ids": supplied_ids,
        "visited_nodes": list(visited_nodes)[:12],
        "critic_notes": [str(n) for n in list(critic_notes)[-4:] if str(n).strip()],
    }
    content.append({"type": "text", "text": json.dumps(summary, ensure_ascii=False)})
    return [
        {"role": "system", "content": _ROUTE_REVIEW_SYSTEM_PROMPT},
        {"role": "user", "content": content},
    ]


def _extract_json_object(raw_text: str) -> dict[str, Any] | None:
    text = str(raw_text or "").strip()
    if not text:
        return None
    fenced = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", text, re.DOTALL)
    candidate = fenced.group(1) if fenced else text
    try:
        parsed = json.loads(candidate)
        return parsed if isinstance(parsed, dict) else None
    except ValueError:
        pass
    match = re.search(r"\{.*\}", text, re.DOTALL)
    if not match:
        return None
    try:
        parsed = json.loads(match.group(0))
        return parsed if isinstance(parsed, dict) else None
    except ValueError:
        return None


def parse_route_review(
    raw_text: str,
    *,
    supplied_snapshot_ids: Sequence[str] = (),
    valid_node_ids: Sequence[int] = (),
) -> RouteReviewVerdict | None:
    """Parse and validate a structured route-review verdict against supplied context."""

    data = _extract_json_object(raw_text)
    if data is None:
        return None
    decision = str(data.get("decision") or "").strip().lower()
    if decision not in _VALID_DECISIONS:
        return None
    evidence = str(data.get("evidence") or "").strip()
    next_check = str(data.get("next_check") or "").strip()
    if not evidence or not next_check:
        return None

    raw_snaps = data.get("snapshot_ids")
    if not isinstance(raw_snaps, list):
        return None
    snap_ids = tuple(str(item).strip() for item in raw_snaps if str(item).strip())
    supplied = {str(s).strip() for s in supplied_snapshot_ids if str(s).strip()}
    if supplied:
        if not snap_ids or not set(snap_ids) <= supplied:
            return None

    raw_errors = data.get("prediction_errors", [])
    if not isinstance(raw_errors, list):
        return None
    pred_errors = tuple(str(item).strip() for item in raw_errors if str(item).strip())

    ret_node = data.get("return_node_id")
    valid_nodes = {int(nid) for nid in valid_node_ids}
    if decision == "backtrack":
        if type(ret_node) is not int or ret_node not in valid_nodes:
            return None
        if not pred_errors:
            return None
    elif ret_node is not None:
        return None

    return RouteReviewVerdict(
        decision=decision,
        evidence=evidence[:320],
        snapshot_ids=snap_ids,
        return_node_id=ret_node,
        next_check=next_check[:240],
        prediction_errors=pred_errors[:3],
        stage_progress=str(data.get("stage_progress") or "").strip()[:160],
    )


def fallback_route_review(
    trigger: str,
    *,
    failure_count: int,
    visited_nodes: Sequence[Mapping[str, Any]],
    current_node_id: int | None = None,
) -> RouteReviewVerdict:
    """Deterministic zero-LLM fallback decision over visited junction memory."""

    clean_trigger = str(trigger or "nav_failed").strip() or "nav_failed"
    if int(failure_count) >= 3:
        return RouteReviewVerdict(
            decision="execution_blocked",
            evidence=f"Repeated failures ({failure_count}) exhausted path recovery.",
            snapshot_ids=(),
            return_node_id=None,
            next_check="Report task blocked with last failure evidence.",
            prediction_errors=(clean_trigger,),
            stage_progress="blocked",
        )

    candidates = [
        (idx, n)
        for idx, n in enumerate(visited_nodes)
        if type(n.get("node_id")) is int and n.get("node_id") != current_node_id
    ]
    if clean_trigger in {
        "loop_suspected",
        "entrance_passed",
        "target_receding",
        "target_passed",
        "climb_stalled",
        "climb_contradicted",
        "nav_failed",
        "goal_failed",
    } and candidates:
        # Prefer junctions with fewest exhausted branches, breaking ties toward recent nodes.
        _, chosen = min(
            candidates,
            key=lambda item: (len(item[1].get("rejected_branches") or ()), -item[0]),
        )
        node_id = int(chosen["node_id"])
        snap_id = str(chosen.get("snapshot_id") or "").strip()
        return RouteReviewVerdict(
            decision="backtrack",
            evidence=f"Backtracking to node {node_id} after {clean_trigger}.",
            snapshot_ids=(snap_id,) if snap_id else (),
            return_node_id=node_id,
            next_check=f"Explore an untried branch from junction N{node_id}.",
            prediction_errors=(clean_trigger,),
            stage_progress="backtracking",
        )

    if int(failure_count) >= 2:
        return RouteReviewVerdict(
            decision="inspect_required",
            evidence=f"Second attempt interrupted by {clean_trigger}.",
            snapshot_ids=(),
            return_node_id=None,
            next_check="Inspect surroundings and alternate openings before retrying.",
            prediction_errors=(clean_trigger,),
            stage_progress="re-inspecting",
        )

    return RouteReviewVerdict(
        decision="continue",
        evidence=f"Initial {clean_trigger}; alternate frontier remains viable.",
        snapshot_ids=(),
        return_node_id=None,
        next_check="Retry alternate path toward target.",
        prediction_errors=(clean_trigger,),
        stage_progress="retrying",
    )


__all__ = [
    "RouteReviewVerdict",
    "fallback_route_review",
    "parse_route_review",
    "route_review_messages",
    "select_uniform_history",
]
