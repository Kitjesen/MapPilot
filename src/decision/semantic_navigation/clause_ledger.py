"""Multi-step route clause evidence ledger for grounded semantic navigation."""

from __future__ import annotations

import math
import re
from collections.abc import Collection, Sequence
from dataclasses import dataclass, field
from typing import Any

CLAUSE_STATES = ("pending", "seen", "reached", "passed", "contradicted")
_COMPLETED_STATES = frozenset({"reached", "passed"})

_CROSSING_TERMS = (
    "pass",
    "cross",
    "enter",
    "exit",
    "through",
    "door",
    "doorway",
    "hallway",
    "corridor",
    "room",
    "进",
    "出",
    "穿",
    "过",
    "门",
    "走廊",
    "房间",
)
_VERTICAL_TERMS = (
    "stair",
    "stairs",
    "upstairs",
    "downstairs",
    "floor",
    "step",
    "steps",
    "上楼",
    "下楼",
    "楼梯",
    "台阶",
    "楼层",
)

_CROSSING_MIN_XY_M = 0.35
_VERTICAL_MIN_DZ_M = 0.35
_MAX_CLAUSES = 8
_MAX_ALERTS = 32
_MAX_EVIDENCE_SNAPS = 8

_CLAUSE_SPLIT_RE = re.compile(
    r"(?:"
    r"[;；]+"
    r"|(?:[，,]\s*)?(?:\band\s+then\b|\bthen\b|\bafter\s+that\b|\bafterwards\b|\bnext\b(?!\s+to\b)|\bfinally\b|然后|接着|之后|随后|最后)"
    r"|(?:[，,]\s*)再(?=[去找到走看往进出上下穿])"
    r")",
    re.IGNORECASE,
)

_ACTION_VERB_SPLIT_RE = re.compile(
    r"(?:[，,]\s*(?:and\s+)?|\s+and\s+)(?=(?:"
    r"(?:walk|go|turn|enter|exit|cross|pass|follow|head|move|proceed|continue|stop|find|locate|look|check|wait|climb|descend|take)\b"
    r"|穿过|走过|经过|左转|右转|转弯|直走|进入|走出|沿着|前往|走到|上楼|下楼|停在|找到|寻找|查看"
    r"))",
    re.IGNORECASE,
)


def _valid_pose3(pose: Sequence[float] | None) -> tuple[float, float, float] | None:
    if pose is None or len(pose) < 3:
        return None
    try:
        vals = (float(pose[0]), float(pose[1]), float(pose[2]))
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    return vals


def _contains_term(text: str, terms: tuple[str, ...]) -> bool:
    lower = text.lower()
    for term in terms:
        if term.isascii():
            if re.search(rf"\b{re.escape(term)}\b", lower):
                return True
        elif term in lower:
            return True
    return False


def split_route_clauses(instruction: str) -> list[str]:
    """Split a navigation instruction on explicit sequential and VLN action-verb connectors."""
    text = str(instruction or "").strip()
    if not text:
        return []
    chunks = _CLAUSE_SPLIT_RE.split(text)
    cleaned: list[str] = []
    for raw in chunks:
        for sub in _ACTION_VERB_SPLIT_RE.split(raw):
            part = sub.strip(" \t\r\n,，。.!！;；:：")
            if len(part) >= 2:
                cleaned.append(part)
            if len(cleaned) >= _MAX_CLAUSES:
                return cleaned
    if not cleaned and len(text) >= 2:
        return [text]
    return cleaned


@dataclass
class ClauseEntry:
    """Verification state and physical evidence for one instruction clause."""

    clause_id: int
    text: str
    state: str = "pending"
    evidence_snapshots: list[str] = field(default_factory=list)
    anchor_pose: tuple[float, float, float] | None = None
    updated_pose: tuple[float, float, float] | None = None
    note: str = ""
    audit_issues: list[str] = field(default_factory=list)
    target: str = ""
    requires_visual: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "clause_id": self.clause_id,
            "text": self.text,
            "state": self.state,
            "evidence_snapshots": list(self.evidence_snapshots),
            "anchor_pose": [round(v, 3) for v in self.anchor_pose] if self.anchor_pose is not None else None,
            "updated_pose": [round(v, 3) for v in self.updated_pose] if self.updated_pose is not None else None,
            "note": self.note,
            "audit_issues": list(self.audit_issues),
        }


class ClauseLedger:
    """Grounded multi-step route clause ledger with deterministic sanity audits."""

    def __init__(
        self,
        instruction: str,
        clauses: Sequence[str] | None = None,
        start_pose: Sequence[float] | None = None,
    ) -> None:
        self.instruction = str(instruction or "").strip()
        raw_clauses = list(clauses) if clauses is not None else split_route_clauses(self.instruction)
        valid_start = _valid_pose3(start_pose)
        self.entries: list[ClauseEntry] = [
            ClauseEntry(
                clause_id=idx + 1,
                text=str(text).strip(),
                anchor_pose=valid_start,
            )
            for idx, text in enumerate(raw_clauses[:_MAX_CLAUSES])
            if str(text).strip()
        ]
        self.updates_count: int = 0
        self.audit_alerts: list[dict[str, Any]] = []

    @classmethod
    def from_instruction(
        cls,
        instruction: str,
        start_pose: Sequence[float] | None = None,
    ) -> ClauseLedger | None:
        """Create a ledger only when the instruction decomposes into 2+ clauses."""
        clauses = split_route_clauses(instruction)
        if len(clauses) < 2:
            return None
        return cls(instruction, clauses=clauses, start_pose=start_pose)

    def seed_pose(self, pose: Sequence[float] | None) -> None:
        """Populate initial anchor poses once a valid map pose arrives."""
        valid = _valid_pose3(pose)
        if valid is None:
            return
        for entry in self.entries:
            if entry.anchor_pose is None:
                entry.anchor_pose = valid

    def get_entry(self, clause_id: int) -> ClauseEntry | None:
        if isinstance(clause_id, bool):
            return None
        try:
            cid = int(clause_id)
        except (TypeError, ValueError):
            return None
        for entry in self.entries:
            if entry.clause_id == cid:
                return entry
        return None

    def active_clause(self) -> ClauseEntry | None:
        for entry in self.entries:
            if entry.state not in _COMPLETED_STATES:
                return entry
        return None

    def unverified_clauses(self) -> list[ClauseEntry]:
        return [entry for entry in self.entries if entry.state not in _COMPLETED_STATES]

    def has_contradiction(self) -> bool:
        return any(entry.state == "contradicted" for entry in self.entries)

    def all_completed(self) -> bool:
        return bool(self.entries) and all(entry.state in _COMPLETED_STATES for entry in self.entries)

    def record_arrival(self, *, visual: bool, robot_pose: Sequence[float] | None = None) -> None:
        """Advance a bound object step only from its execution receipt."""
        entry = self.active_clause()
        if entry is None or not entry.target or (entry.requires_visual and not visual):
            return
        self.update_clause(entry.clause_id, "reached", robot_pose=robot_pose, reached_target=entry.target)

    def update_clause(
        self,
        clause_id: int,
        state: str,
        *,
        robot_pose: Sequence[float] | None = None,
        snapshot_ids: Sequence[str] = (),
        available_snapshot_ids: Collection[str] | None = None,
        note: str = "",
        reached_target: str = "",
    ) -> dict[str, Any]:
        """Validate evidence and motion consistency before updating a clause state."""
        entry = self.get_entry(clause_id)
        if entry is None:
            return {"accepted": False, "reason": "clause_not_found", "clause_id": clause_id}

        norm_state = str(state or "").strip().lower()
        if norm_state not in CLAUSE_STATES:
            return {"accepted": False, "reason": "invalid_clause_state", "state": state}

        cited: list[str] = []
        seen_cited: set[str] = set()
        for raw_id in snapshot_ids or ():
            sid = str(raw_id or "").strip()
            if sid and sid not in seen_cited:
                seen_cited.add(sid)
                cited.append(sid)

        issues: list[str] = []
        warnings: list[str] = []

        if available_snapshot_ids is not None:
            avail = {str(s).strip() for s in available_snapshot_ids if str(s).strip()}
            if any(sid not in avail for sid in cited):
                issues.append("invalid_snapshot_ref")
            if norm_state in {"seen", "reached", "passed"} and avail and not cited:
                warnings.append("missing_visual_evidence")

        if norm_state in _COMPLETED_STATES:
            if entry.target and entry.state not in _COMPLETED_STATES and reached_target != entry.target:
                issues.append("target_receipt_required")
            if any(
                prev.clause_id < entry.clause_id and prev.state in {"pending", "contradicted"}
                for prev in self.entries
            ):
                issues.append("prior_clause_unverified")

        valid_pose = _valid_pose3(robot_pose)
        # A room or doorway can describe the object, without ordering a crossing.
        if (
            not entry.requires_visual and norm_state in _COMPLETED_STATES
            and entry.anchor_pose is not None and valid_pose is not None
        ):
            xy_dist = math.hypot(valid_pose[0] - entry.anchor_pose[0], valid_pose[1] - entry.anchor_pose[1])
            dz = abs(valid_pose[2] - entry.anchor_pose[2])
            if _contains_term(entry.text, _VERTICAL_TERMS) and dz < _VERTICAL_MIN_DZ_M:
                issues.append("insufficient_vertical_progress")
            if _contains_term(entry.text, _CROSSING_TERMS) and xy_dist < _CROSSING_MIN_XY_M:
                issues.append("insufficient_crossing_displacement")

        if issues:
            entry.audit_issues = list(issues)
            self.audit_alerts.append({
                "clause_id": entry.clause_id,
                "claimed_state": norm_state,
                "issues": list(issues),
            })
            del self.audit_alerts[:-_MAX_ALERTS]
            return {
                "accepted": False,
                "reason": issues[0],
                "clause_id": entry.clause_id,
                "issues": issues,
                "warnings": warnings,
                "clause": entry.to_dict(),
            }

        entry.state = norm_state
        for sid in cited:
            if sid not in entry.evidence_snapshots:
                entry.evidence_snapshots.append(sid)
        del entry.evidence_snapshots[:-_MAX_EVIDENCE_SNAPS]

        if valid_pose is not None:
            if entry.anchor_pose is None:
                entry.anchor_pose = valid_pose
            entry.updated_pose = valid_pose
        clean_note = str(note or "").strip()
        if clean_note:
            entry.note = clean_note[:160]
        entry.audit_issues = list(warnings)
        self.updates_count += 1

        if norm_state in _COMPLETED_STATES and valid_pose is not None:
            nxt = self.get_entry(entry.clause_id + 1)
            if nxt is not None and nxt.state == "pending":
                nxt.anchor_pose = valid_pose

        return {
            "accepted": True,
            "clause_id": entry.clause_id,
            "state": entry.state,
            "warnings": warnings,
            "all_completed": self.all_completed(),
            "clause": entry.to_dict(),
        }

    def compact_block(self, *, max_chars: int = 240) -> str:
        """Render a compact state-preserving ledger distinguishing done, contradicted, and untried clauses."""
        parts = [f"C{e.clause_id}:{e.text[:28]}[{e.state}]" for e in self.entries]
        return "; ".join(parts)[: max(64, int(max_chars))]

    def summary_line(self) -> str:
        """Return a compact one-line progress summary for the LLM prompt context."""
        total = len(self.entries)
        done_count = sum(1 for e in self.entries if e.state in _COMPLETED_STATES)
        active = self.active_clause()
        if active is None:
            return f"clauses={done_count}/{total} all_verified"[:180]
        snippet = active.text[:48]
        return f'clauses={done_count}/{total} active=C{active.clause_id}[{active.state}]("{snippet}")'[:180]

    def to_dict(self) -> dict[str, Any]:
        done_count = sum(1 for e in self.entries if e.state in _COMPLETED_STATES)
        return {
            "instruction": self.instruction,
            "total": len(self.entries),
            "completed": done_count,
            "all_completed": self.all_completed(),
            "updates_count": self.updates_count,
            "clauses": [entry.to_dict() for entry in self.entries],
            "audit_alerts": list(self.audit_alerts),
        }
