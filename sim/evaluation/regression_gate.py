"""Offline fixed-set regression gate for visual exploration and VLN runs."""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Mapping, Sequence


@dataclass(frozen=True)
class EpisodeOutcome:
    """Normalized per-episode benchmark outcome across LingTu sim runners."""

    task_id: str
    success: bool
    spl: float | None = None
    vlm_calls: int = 0
    critic_alerts: int = 0
    route_reviews: int = 0
    clause_alerts: int = 0
    steps: int = 0
    elapsed_s: float = 0.0

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class GateReport:
    """Structured paired baseline-vs-candidate admission report."""

    matched_tasks: list[str]
    missing_in_baseline: list[str]
    missing_in_candidate: list[str]
    baseline_sr: float
    candidate_sr: float
    baseline_spl: float | None
    candidate_spl: float | None
    baseline_avg_vlm_calls: float
    candidate_avg_vlm_calls: float
    baseline_critic_alerts: int
    candidate_critic_alerts: int
    baseline_route_reviews: int
    candidate_route_reviews: int
    baseline_clause_alerts: int
    candidate_clause_alerts: int
    repaired: list[str]
    regressions: list[str]
    net_gain: int
    admitted: bool
    reason: str

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    def format_summary(self) -> str:
        b_spl = f"{self.baseline_spl:.4f}" if self.baseline_spl is not None else "n/a"
        c_spl = f"{self.candidate_spl:.4f}" if self.candidate_spl is not None else "n/a"
        lines = [
            f"RegressionGate: {'ADMIT' if self.admitted else 'REJECT'} ({self.reason})",
            f"  matched_tasks : {len(self.matched_tasks)}",
            f"  SR            : {self.baseline_sr:.4f} -> {self.candidate_sr:.4f}",
            f"  SPL           : {b_spl} -> {c_spl}",
            f"  avg_vlm_calls : {self.baseline_avg_vlm_calls:.2f} -> {self.candidate_avg_vlm_calls:.2f}",
            f"  critic_alerts : {self.baseline_critic_alerts} -> {self.candidate_critic_alerts}",
            f"  route_reviews : {self.baseline_route_reviews} -> {self.candidate_route_reviews}",
            f"  clause_alerts : {self.baseline_clause_alerts} -> {self.candidate_clause_alerts}",
            f"  repaired ({len(self.repaired)})   : {', '.join(self.repaired) or '-'}",
            f"  regressions ({len(self.regressions)}): {', '.join(self.regressions) or '-'}",
        ]
        if self.missing_in_baseline:
            lines.append(f"  missing_base  : {', '.join(self.missing_in_baseline)}")
        if self.missing_in_candidate:
            lines.append(f"  missing_cand  : {', '.join(self.missing_in_candidate)}")
        return "\n".join(lines)


def _extract_success(row: Mapping[str, Any], task_id: str, success_key: str) -> bool:
    if success_key:
        if success_key not in row:
            raise KeyError(f"Missing success_key {success_key!r} for task {task_id!r}")
        return bool(row[success_key])
    for key in ("all_success_1_5m", "success_1_5m", "success", "found_verified"):
        if key in row and row[key] is not None:
            return bool(row[key])
    return str(row.get("agent_state") or "").strip().lower() == "done"


def _extract_spl(row: Mapping[str, Any]) -> float | None:
    for key in ("spl_1_5m", "spl_1_0m", "spl"):
        val = row.get(key)
        if val is not None:
            try:
                fval = float(val)
            except (TypeError, ValueError):
                continue
            if math.isfinite(fval):
                return fval
    return None


def _normalize_row(row: Mapping[str, Any], fallback_id: str, *, success_key: str = "") -> EpisodeOutcome | None:
    if row.get("skipped") is True:
        return None
    task_id = str(row.get("task_id") or row.get("episode") or row.get("id") or fallback_id).strip()
    if not task_id:
        raise ValueError("Episode row is missing task_id/episode identifier")

    ec = row.get("execution_critic")
    if isinstance(ec, Mapping) and ec.get("total_alerts") is not None:
        critic_alerts = int(ec["total_alerts"] or 0)
    elif isinstance(row.get("critic_alerts"), (int, float)):
        critic_alerts = int(row["critic_alerts"])
    elif isinstance(row.get("steps"), list):
        critic_alerts = sum(
            len(step.get("critic_alerts") or [])
            for step in row["steps"]
            if isinstance(step, Mapping)
        )
    else:
        critic_alerts = 0

    vs = row.get("visual_search")
    if row.get("route_reviews") is not None:
        route_reviews = int(row["route_reviews"] or 0)
    elif isinstance(vs, Mapping) and vs.get("route_reviews") is not None:
        route_reviews = int(vs["route_reviews"] or 0)
    else:
        route_reviews = 0

    cl = row.get("clause_ledger")
    if isinstance(cl, Mapping) and isinstance(cl.get("audit_alerts"), list):
        clause_alerts = len(cl["audit_alerts"])
    else:
        clause_alerts = int(row.get("clause_alerts") or 0)

    if row.get("physical_steps") is not None:
        steps = int(row["physical_steps"] or 0)
    elif isinstance(row.get("steps"), list):
        steps = len(row["steps"])
    else:
        steps = int(row.get("steps") or 0)

    return EpisodeOutcome(
        task_id=task_id,
        success=_extract_success(row, task_id, success_key),
        spl=_extract_spl(row),
        vlm_calls=int(row.get("vlm_calls") or 0),
        critic_alerts=critic_alerts,
        route_reviews=route_reviews,
        clause_alerts=clause_alerts,
        steps=steps,
        elapsed_s=float(row.get("elapsed_s") or 0.0),
    )


def _load_json_file(file_path: Path, *, success_key: str = "") -> list[EpisodeOutcome]:
    data = json.loads(file_path.read_text(encoding="utf-8"))
    fallback = file_path.parent.name if file_path.name == "rgbd-explore-report.json" else file_path.stem
    rows: Sequence[Any]
    if isinstance(data, Mapping) and isinstance(data.get("results"), list):
        rows = data["results"]
    elif isinstance(data, list):
        rows = data
    elif isinstance(data, Mapping):
        rows = [data]
    else:
        return []

    outcomes: list[EpisodeOutcome] = []
    for idx, raw in enumerate(rows):
        if not isinstance(raw, Mapping):
            continue
        item_fallback = f"{fallback}_{idx}" if len(rows) > 1 else fallback
        outcome = _normalize_row(raw, item_fallback, success_key=success_key)
        if outcome is not None:
            outcomes.append(outcome)
    return outcomes


def _load_jsonl_file(file_path: Path, *, success_key: str = "") -> list[EpisodeOutcome]:
    outcomes: list[EpisodeOutcome] = []
    for idx, line in enumerate(file_path.read_text(encoding="utf-8").splitlines()):
        stripped = line.strip()
        if not stripped:
            continue
        raw = json.loads(stripped)
        if not isinstance(raw, Mapping):
            continue
        outcome = _normalize_row(raw, f"{file_path.stem}_{idx}", success_key=success_key)
        if outcome is not None:
            outcomes.append(outcome)
    return outcomes


def load_outcomes(path: Path | str, *, success_key: str = "") -> dict[str, EpisodeOutcome]:
    """Load baseline/candidate episode outcomes from AI2-THOR or MuJoCo eval artifacts."""
    src = Path(path)
    if not src.exists():
        raise FileNotFoundError(f"Outcome path not found: {src}")

    items: list[EpisodeOutcome] = []
    if src.is_file():
        if src.suffix.lower() == ".jsonl":
            items = _load_jsonl_file(src, success_key=success_key)
        else:
            items = _load_json_file(src, success_key=success_key)
    else:
        summary_file = src / "summary.json"
        jsonl_file = src / "results.jsonl"
        if summary_file.is_file():
            items = _load_json_file(summary_file, success_key=success_key)
        elif jsonl_file.is_file():
            items = _load_jsonl_file(jsonl_file, success_key=success_key)
        else:
            worker_reports = sorted(src.rglob("rgbd-explore-report.json"))
            if worker_reports:
                for report_file in worker_reports:
                    items.extend(_load_json_file(report_file, success_key=success_key))
            else:
                for json_file in sorted(src.glob("*.json")):
                    items.extend(_load_json_file(json_file, success_key=success_key))

    return {item.task_id: item for item in items}


def load_task_set(path: Path | str) -> list[str]:
    """Load a fixed task_id manifest from JSON or newline-delimited text."""
    src = Path(path)
    text = src.read_text(encoding="utf-8").strip()
    raw_ids: list[str] = []
    if src.suffix.lower() == ".json" or text.startswith("[") or text.startswith("{"):
        data = json.loads(text)
        if isinstance(data, list):
            seq = data
        elif isinstance(data, Mapping):
            seq = data.get("task_ids") or data.get("tasks") or []
        else:
            seq = []
        for entry in seq:
            if isinstance(entry, Mapping):
                tid = str(entry.get("task_id") or entry.get("episode") or entry.get("id") or "").strip()
            else:
                tid = str(entry or "").strip()
            if tid:
                raw_ids.append(tid)
    else:
        for line in text.splitlines():
            stripped = line.strip()
            if stripped and not stripped.startswith("#"):
                raw_ids.append(stripped)

    deduped: list[str] = []
    seen: set[str] = set()
    for tid in raw_ids:
        if tid not in seen:
            seen.add(tid)
            deduped.append(tid)
    return deduped


def _mean_spl(rows: Sequence[EpisodeOutcome]) -> float | None:
    if not rows or any(row.spl is None for row in rows):
        return None
    return round(sum(float(row.spl) for row in rows) / len(rows), 4)


def evaluate_gate(
    baseline: Mapping[str, EpisodeOutcome],
    candidate: Mapping[str, EpisodeOutcome],
    *,
    task_ids: Sequence[str] | None = None,
    max_regressions: int | None = None,
    allow_tie: bool = False,
) -> GateReport:
    """Compare candidate vs baseline on matched fixed tasks and decide admission."""
    if task_ids is not None:
        ordered_req: list[str] = []
        seen: set[str] = set()
        for tid in task_ids:
            norm = str(tid).strip()
            if norm and norm not in seen:
                seen.add(norm)
                ordered_req.append(norm)
        missing_base = [tid for tid in ordered_req if tid not in baseline]
        missing_cand = [tid for tid in ordered_req if tid not in candidate]
        matched = [tid for tid in ordered_req if tid in baseline and tid in candidate]
    else:
        matched = sorted(set(baseline) & set(candidate))
        missing_base = sorted(set(candidate) - set(baseline))
        missing_cand = sorted(set(baseline) - set(candidate))

    b_rows = [baseline[tid] for tid in matched]
    c_rows = [candidate[tid] for tid in matched]
    n = len(matched)

    b_sr = round(sum(1 for r in b_rows if r.success) / n, 4) if n else 0.0
    c_sr = round(sum(1 for r in c_rows if r.success) / n, 4) if n else 0.0
    b_vlm = round(sum(r.vlm_calls for r in b_rows) / n, 2) if n else 0.0
    c_vlm = round(sum(r.vlm_calls for r in c_rows) / n, 2) if n else 0.0

    repaired = [tid for tid in matched if not baseline[tid].success and candidate[tid].success]
    regressions = [tid for tid in matched if baseline[tid].success and not candidate[tid].success]
    net_gain = len(repaired) - len(regressions)

    if task_ids is not None and (missing_base or missing_cand):
        admitted = False
        reason = "incomplete_task_set"
    elif n == 0:
        admitted = False
        reason = "no_matched_tasks"
    elif max_regressions is not None and len(regressions) > max_regressions:
        admitted = False
        reason = f"regressions_exceed_limit({len(regressions)}>{max_regressions})"
    elif net_gain > 0:
        admitted = True
        reason = f"net_gain_positive(+{net_gain})"
    elif allow_tie and net_gain == 0 and len(regressions) == 0:
        admitted = True
        reason = "tie_zero_regressions"
    else:
        admitted = False
        reason = f"no_net_gain(repaired={len(repaired)},regressions={len(regressions)})"

    return GateReport(
        matched_tasks=matched,
        missing_in_baseline=missing_base,
        missing_in_candidate=missing_cand,
        baseline_sr=b_sr,
        candidate_sr=c_sr,
        baseline_spl=_mean_spl(b_rows),
        candidate_spl=_mean_spl(c_rows),
        baseline_avg_vlm_calls=b_vlm,
        candidate_avg_vlm_calls=c_vlm,
        baseline_critic_alerts=sum(r.critic_alerts for r in b_rows),
        candidate_critic_alerts=sum(r.critic_alerts for r in c_rows),
        baseline_route_reviews=sum(r.route_reviews for r in b_rows),
        candidate_route_reviews=sum(r.route_reviews for r in c_rows),
        baseline_clause_alerts=sum(r.clause_alerts for r in b_rows),
        candidate_clause_alerts=sum(r.clause_alerts for r in c_rows),
        repaired=repaired,
        regressions=regressions,
        net_gain=net_gain,
        admitted=admitted,
        reason=reason,
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, required=True, help="Baseline eval dir/summary/jsonl/report")
    parser.add_argument("--candidate", type=Path, required=True, help="Candidate eval dir/summary/jsonl/report")
    parser.add_argument("--task-set", type=Path, default=None, help="Optional fixed task ID list (.json or .txt)")
    parser.add_argument("--success-key", default="", help="Override boolean success key in episode rows")
    parser.add_argument("--max-regressions", type=int, default=None, help="Fail if regressions exceed this count")
    parser.add_argument("--allow-tie", action="store_true", help="Admit zero-regression ties (net_gain == 0)")
    parser.add_argument("--json", action="store_true", help="Print JSON report to stdout")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report to file")
    args = parser.parse_args(argv)

    baseline = load_outcomes(args.baseline, success_key=args.success_key)
    candidate = load_outcomes(args.candidate, success_key=args.success_key)
    task_ids = load_task_set(args.task_set) if args.task_set is not None else None
    report = evaluate_gate(
        baseline,
        candidate,
        task_ids=task_ids,
        max_regressions=args.max_regressions,
        allow_tie=bool(args.allow_tie),
    )

    if args.json_out is not None:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")

    if args.json:
        print(json.dumps(report.to_dict(), indent=2, ensure_ascii=False))
    else:
        print(report.format_summary())
    return 0 if report.admitted else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
