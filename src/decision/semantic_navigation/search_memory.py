"""Choose the next evidence to consult. Only the existing task owner can execute a visit."""

from __future__ import annotations

from typing import Any

from decision.semantic_navigation.query import parse_object_query
from decision.semantic_navigation.scene_memory import OnlineSceneMemory


def search_brief(plan: dict[str, Any]) -> dict[str, Any]:
    """Keep the last difficulty distinct from the reason an operator ended the search."""
    brief = {"suggestion": plan["decision"]}
    if plan["attempts"]:
        previous = plan["attempts"][0]
        last = previous["events"][-1]
        brief["previous"] = {
            "run_id": previous["run_id"], "state": last["state"], "reason": last.get("reason", ""),
        }
        for event in reversed(previous["events"]):
            if event["state"] in {"preview_rejected", "rejected", "failed"} or event.get("verdict") == "mismatch":
                brief["last_issue"] = {
                    k: event[k] for k in ("state", "snapshot_id", "site", "reason", "verdict") if event.get(k)
                }
                break
    return brief


def prior_failures(
    attempts: list[dict[str, Any]], target: str, reference: dict[str, str] | None = None,
) -> tuple[set[str], set[tuple[str, str]]]:
    """A blocked route concerns a view. A visual rejection concerns one subject and one request."""
    failed: set[str] = set()
    mismatches: set[tuple[str, str]] = set()
    request = parse_object_query(f"find {target}")
    for attempt in reversed(attempts):
        original = parse_object_query(attempt["instruction"])
        same_request = request and original and request.label == original.label and attempt.get("reference") == reference
        views: dict[str, str] = {}
        for event in attempt["events"]:
            state = event["state"]
            if state == "reviewed" and same_request and event["verdict"] == "mismatch":
                mismatches.add((event["snapshot_id"], event["site"]))
            elif state == "preview_rejected":
                failed.add(event["snapshot_id"])
            elif state == "dispatched" and event["snapshot_id"]:
                views[event["task_id"]] = event["snapshot_id"]
            elif (photo := views.get(event.get("task_id", ""))):
                if state == "reached":
                    failed.discard(photo)
                elif state in {"failed", "rejected"}:
                    failed.add(photo)
    return failed, mismatches


def search_plan(
    memory: OnlineSceneMemory, target: str, *, run_id: str, sightings: list[dict[str, Any]],
    feedback: list[dict[str, Any]], companions: list[dict[str, Any]],
    occupancy: tuple[Any, float, float, float] | None = None,
    robot_pose: tuple[float, float, float] | None = None,
) -> dict[str, Any]:
    target = target.strip()
    if not target:
        return {"error": "target_required"}
    site = sightings[0]["site"] if sightings else ""
    snapshot_id = sightings[0]["snapshot_id"] if sightings else ""

    _, map_id, epoch = memory.map_context or ("", "", 0)
    attempts = memory.recall_attempts(target, run_id=run_id)
    locations = memory.location_history(target)
    report: dict[str, Any] = {
        "source": "search_plan", "map_id": map_id, "map_content_epoch": epoch, "target": target,
        "locations": locations[:8], "attempts": attempts, "confirmed": False,
    }

    def recommend(action: str, reason: str, tool: str, **arguments: Any) -> dict[str, Any]:
        if "candidates" in report:
            # The global visit ranking can otherwise hide every photo cited by a visual search.
            evidence = report.get("multi_view", report)
            focus = [arguments.get("site"), site]
            focus.extend(r["site"] for r in evidence.get("references", []))
            focus.extend(r["site"] for r in evidence["candidates"])
            by_site = {p["site"]: p for p in locations}
            report["locations"] = [by_site[k] for k in dict.fromkeys(focus) if k in by_site]
        if tool == "find_object" and site:
            arguments["reference"] = {"snapshot_id": snapshot_id, "site": site}
        report["decision"] = {
            "action": action, "reason": reason, "tool": tool, "arguments": arguments,
            "requires_authorization": tool == "find_object",
        }
        return report

    def review(place: dict[str, Any], reason: str) -> dict[str, Any]:
        args: dict[str, Any] = {"text": target, "snapshot_id": place["snapshot_id"]}
        if place["has_region"]:
            args.update(site=place["site"], detail=True)
        return recommend("review_photo", reason, "query_memory", **args)

    if sightings:
        report.update(sightings=sightings, feedback=feedback)
    if len(sightings) == 2:
        first, second = sightings
        verdict = memory.compare_sightings(first, second)
        report["identity"] = verdict
        relations = {note["relation"] for note in feedback}
        simultaneous = verdict["state"] == "distinct_co_visible"
        if len(relations) > 1 or (simultaneous and "same" in relations):
            reason = "operator_conflict" if len(relations) > 1 else "co_visible_conflict"
            question = "照片或已有说明和这次标注有冲突，你想保留哪一种判断？"
        elif simultaneous:
            return recommend(
                "show_co_visible_frame", "simultaneous_sightings", "query_memory", text=target,
                snapshot_id=snapshot_id,
            )
        elif "same" in relations:
            latest = max(sightings, key=lambda ref: (ref["ts"], ref["sequence"]))
            return recommend(
                "review_photo", "operator_same", "query_memory", text=target,
                site=latest["site"], snapshot_id=latest["snapshot_id"], detail=True,
            )
        elif "different" in relations:
            return recommend(
                "review_history", "operator_different", "query_memory", text=target,
                site=site, snapshot_id=snapshot_id, timeline=True,
            )
        else:
            reason = verdict["state"]
            question = f"{snapshot_id} 和 {second['snapshot_id']} 里选中的物品是同一件吗？"
        return recommend(
            "ask_user", reason, "ask_user", question=question,
            options=["是同一件", "是不同的两件", "还不能确定"],
        )

    reference = {"snapshot_id": snapshot_id, "site": site} if site else None
    failed, mismatches = prior_failures(attempts, target, reference)
    excluded: set[tuple[str, str]] = set()
    linked: set[tuple[str, str]] = set()
    if feedback:
        for entry in feedback:
            if "between" in entry:
                left, right = entry["between"]
                return recommend(
                    "ask_user", "operator_conflict", "ask_user",
                    question=f"{left['snapshot_id']} 和 {right['snapshot_id']} 都与原图关联，但也被标为不同物品。你想保留哪组判断？",
                )
            other = entry["other"]
            key = (other["snapshot_id"], other["site"])
            if entry["relation"] == "different":
                excluded.add(key)
            else:
                linked.add(key)
        if excluded:
            report["excluded"] = [{"snapshot_id": sid, "site": place} for sid, place in sorted(excluded)]
        if linked & excluded or any(sid == snapshot_id for sid, _ in linked) or len({s for s, _ in linked}) < len(linked):
            return recommend(
                "ask_user", "operator_conflict", "ask_user",
                question="关于这次目击的说明互相冲突，能再指出要找的是哪一只吗？",
            )

    rejected = excluded | mismatches
    prior_miss = next((
        p for p in locations if (p["snapshot_id"], p["site"]) in mismatches and (not site or p["site"] == site)
    ), None)
    present = [
        p for p in locations if p["state"] not in {"clear", "appearance_changed"}
        and (p["snapshot_id"], p["site"]) not in rejected
    ]
    available = [p for p in present if p["snapshot_id"] not in failed]
    if linked:
        linked_places = [
            p for p in available if (p["snapshot_id"], p["site"]) in linked
            and p["last_seen_ts"] >= sightings[0]["ts"]
        ]
        if linked_places:
            return review(max(linked_places, key=lambda p: p["last_seen_ts"]), "operator_same")
    if prior_miss and (site or prior_miss is locations[0]):
        if available:
            return review(available[0], "previous_mismatch")
        return recommend(
            "ask_user", "previous_mismatch", "ask_user",
            question="上次复核发现这件物品不符合要求。还有什么特征能帮助我区分？",
        )
    if not site:
        if available:
            best = available[0]
            if best is not present[0]:
                return review(best, "previous_view_failed")
            if best.get("support", {}).get("visits", 0) > max(1, best["visits"]):
                return review(best, "repeat_support")
            return review(best, "repeat_visits" if best["visits"] > 1 else "last_seen")
        if present:
            return recommend("inspect_alternate_view", "previous_view_failed", "find_object", target=target)
        if locations:
            return recommend("review_change", "site_changed", "query_memory", text=target, timeline=True)
        return recommend("review_history", "no_labelled_sighting", "query_memory", text=target)

    current = next((p for p in locations if p["site"] == site), None)
    if current is None:
        return {"error": "target_not_at_site"}
    if current["state"] in {"clear", "appearance_changed"}:
        extra = []
        for other in companions:
            photo = memory.get_snapshot(other["snapshot_id"])
            if photo and (photo.ts, photo.sequence, photo.session_id) == (other["ts"], other["sequence"], other["session_id"]):
                extra.append((photo, other["site"]))
        matches = memory.rank_regions(snapshot_id, site, companions=extra, allow_local_fallback=True)
        if "indexing" in matches:
            report["indexing"] = matches["indexing"]
            return recommend(
                "compare_photos", "indexing", "query_memory",
                text=target, similar_to=snapshot_id, site=site, relative="after",
            )
        if "candidates" in matches:
            candidates = matches["candidates"]
            report.update(candidates=candidates, image_model=matches["image_model"])
            if matches.get("ambiguous_margin") and len(companions) < 2:
                report["disambiguation_hint"] = {
                    "reason": "low_score_margin",
                    "score_margin": matches.get("score_margin", 0.0),
                    "suggested_action": "compare_top_candidates_or_add_reference",
                }
            eligible = {p["site"] for p in available}
            if multi := matches.get("multi_view"):
                report["multi_view"] = multi
                for candidate in multi["candidates"]:
                    photos = candidate["snapshot_ids"]
                    if candidate["site"] in eligible and not any((s, candidate["site"]) in rejected for s in photos):
                        for sid in photos:
                            if sid not in failed:
                                return review({**candidate, "snapshot_id": sid, "has_region": True}, "multi_view_candidate")
                return recommend(
                    "ask_user", "multi_view_inconclusive", "ask_user",
                    question="这些参照图还找不到合适的后续目击。你记得它还有什么容易认出的特征吗？",
                )
            for candidate in candidates:
                key = candidate["snapshot_id"], candidate["site"]
                if candidate["site"] in eligible and key not in rejected and candidate["snapshot_id"] not in failed:
                    return review({**candidate, "has_region": True}, "visual_candidate")
            if matches.get("next_after"):
                return recommend(
                    "compare_photos", "additional_candidates", "query_memory", text=target,
                    similar_to=snapshot_id, site=site, relative="after", after=matches["next_after"],
                )
        if available:
            return review(available[0], "site_changed")
        return recommend("review_change", "site_changed", "query_memory", text=target, timeline=True, site=site)
    if current["state"] in {"blocked", "partial", "unknown"}:
        viewpoint = memory.alternate_view(site, failed)
        if viewpoint:
            report["viewpoint"] = viewpoint
            return recommend(
                "inspect_alternate_view", current["state"], "find_object", target=target,
                snapshot_id=viewpoint["snapshot_id"],
            )
        if occupancy is not None and robot_pose is not None:
            grid, origin_x, _origin_y, res = occupancy
            nbv = memory.propose_memory_views(
                site,
                grid,
                float(origin_x),
                float(res),
                (float(robot_pose[0]), float(robot_pose[1])),
                robot_z=float(robot_pose[2]),
                max_views=3,
            )
            if nbv:
                report["proposed_views"] = nbv
        return recommend("inspect_alternate_view", current["state"], "find_object", target=target)
    if snapshot_id in failed:
        return recommend("inspect_alternate_view", "previous_view_failed", "find_object", target=target)
    if current["snapshot_id"] != snapshot_id:
        return review(current, "more_recent_sighting")
    return recommend("verify_on_site", "historical_only", "find_object", target=target, snapshot_id=snapshot_id)
