"""Stateless temporal relation assembly and site appearance identity helpers."""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import asdict
from typing import Any

from decision.semantic_navigation.evidence_store import (
    FrameObject,
    ViewSnapshot,
    _label_matches_query,
    _region_crop_bgr,
    _region_extent,
)
from memory.spatial.episodic import SiteEvent
from memory.spatial.identity import (
    AppearanceCue,
    assess_site_identity,
    best_gallery_patch_match,
    extract_crop_patches,
    extract_lab_hist,
    patch_mnn_score,
)
from memory.spatial.relations import LocatedEntity, TemporalRelationGraph


def apply_view_to_relations(graph: TemporalRelationGraph, view: ViewSnapshot) -> None:
    """Apply one synchronized snapshot and its visibility retractions to ``graph``."""
    endings = [
        (r["site"], r["state"])
        for r in view.reviews
        if r["state"] in {"clear", "appearance_changed"}
    ]
    if not endings and len(view.regions) < 2:
        return
    entities = [
        LocatedEntity(r.site, r.target.label, tuple(r.target.position), _region_extent(r))
        for r in view.regions
        if r.site
    ]
    if len(entities) >= 2:
        graph.observe_frame(entities, view.snapshot_id, view.ts, observer_yaw=view.yaw)
    for site, state in endings:
        graph.retract_site(site, ended_ts=view.ts, snapshot_id=view.snapshot_id, reason=f"site_{state}")


def build_relation_graph(
    views: Sequence[ViewSnapshot],
    *,
    spilled_frames: Iterable[Mapping[str, Any]] = (),
    persisted_rows: Iterable[Mapping[str, Any]] = (),
) -> TemporalRelationGraph:
    """Reconstruct temporal relation graph from persisted edges, spilled archive frames, and RAM views."""
    graph = TemporalRelationGraph()
    persisted_list = list(persisted_rows)
    covered_sids: set[str] = set()
    covered_until: float | None = None
    if persisted_list:
        graph.load_rows(persisted_list)
        for row in persisted_list:
            for sid in row.get("support_snapshots", ()) or ():
                covered_sids.add(str(sid))
            if end_sid := row.get("ended_by_snapshot"):
                covered_sids.add(str(end_sid))
            edge_end = max(float(row.get("last_ts", 0.0)), float(row.get("ended_ts") or 0.0))
            covered_until = edge_end if covered_until is None else max(covered_until, edge_end)

    def _is_covered(sid: str, ts: float) -> bool:
        return bool(sid in covered_sids or (covered_until is not None and float(ts) <= covered_until))

    by_id = {v.snapshot_id: v for v in views}
    spilled: list[tuple[float, int, str, float, list[LocatedEntity], list[tuple[str, str]]]] = []
    for frame in spilled_frames:
        sid = str(frame["snapshot_id"])
        ts = float(frame["ts"])
        if sid in by_id or _is_covered(sid, ts):
            continue
        endings = [
            (r["site"], r["state"])
            for r in frame["reviews"]
            if r["state"] in {"clear", "appearance_changed"}
        ]
        if not endings and len(frame["regions"]) < 2:
            continue
        entities = [
            LocatedEntity(
                r["site"],
                r["label"],
                tuple(r["position"]),
                _region_extent(FrameObject.from_region(r)),
            )
            for r in frame["regions"]
            if r["site"]
        ]
        spilled.append((ts, int(frame["sequence"]), sid, float(frame["yaw"]), entities, endings))

    pending_views = [v for v in views if not _is_covered(v.snapshot_id, v.ts)]
    if spilled:
        spilled.sort(key=lambda row: row[:2])
        si, vi = 0, 0
        while si < len(spilled) and vi < len(pending_views):
            s_row = spilled[si]
            v_row = pending_views[vi]
            if (s_row[0], s_row[1]) <= (v_row.ts, v_row.sequence):
                ts, _, sid, yaw, entities, endings = s_row
                if len(entities) >= 2:
                    graph.observe_frame(entities, sid, ts, observer_yaw=yaw)
                for site, state in endings:
                    graph.retract_site(site, ended_ts=ts, snapshot_id=sid, reason=f"site_{state}")
                si += 1
            else:
                apply_view_to_relations(graph, v_row)
                vi += 1
        for ts, _, sid, yaw, entities, endings in spilled[si:]:
            if len(entities) >= 2:
                graph.observe_frame(entities, sid, ts, observer_yaw=yaw)
            for site, state in endings:
                graph.retract_site(site, ended_ts=ts, snapshot_id=sid, reason=f"site_{state}")
        for v_row in pending_views[vi:]:
            apply_view_to_relations(graph, v_row)
    else:
        for view in pending_views:
            apply_view_to_relations(graph, view)
    return graph


def appearance_cue_from_event(
    event: SiteEvent,
    view_lookup: Callable[[str], ViewSnapshot | None],
) -> AppearanceCue:
    """Extract or reuse appearance descriptors for one historical sighting event."""
    view = view_lookup(event.snapshot_id)
    if view is None:
        return AppearanceCue(colour_tag=event.colour)
    obj = next((r for r in view.regions if r.site == event.site), None)
    if obj is None:
        return AppearanceCue(colour_tag=event.colour)
    lab_hist = obj.lab_hist
    patches = obj.patches
    if lab_hist is None or patches is None:
        crop = _region_crop_bgr(view, obj)
        if crop is not None:
            if lab_hist is None:
                lab_hist = extract_lab_hist(crop)
                obj.lab_hist = lab_hist
            if patches is None:
                patches = extract_crop_patches(crop)
                obj.patches = patches
    return AppearanceCue(
        lab_hist=lab_hist,
        patches=patches,
        extent_m=_region_extent(obj) if obj.surface is not None else None,
        colour_tag=obj.colour,
    )


def select_site_gallery(
    events: Sequence[SiteEvent],
    view_lookup: Callable[[str], ViewSnapshot | None],
    max_views: int = 4,
) -> list[tuple[SiteEvent, AppearanceCue]]:
    """Select angularly diverse observation frames to form a site appearance gallery."""
    seen = [e for e in events if e.state == "seen"]
    if not seen:
        return []
    if len(seen) <= max_views:
        chosen = seen
    else:
        chosen_idx = {0, len(seen) - 1}
        angles = [
            math.atan2(e.observer[1] - e.position[1], e.observer[0] - e.position[0])
            if e.observer is not None and (e.observer[0] != e.position[0] or e.observer[1] != e.position[1])
            else None
            for e in seen
        ]
        while len(chosen_idx) < max_views:
            best_idx = -1
            best_score = -1.0
            for i in range(1, len(seen) - 1):
                if i in chosen_idx:
                    continue
                ang_i = angles[i]
                if ang_i is not None and any(angles[j] is not None for j in chosen_idx):
                    ang_sep = min(
                        abs(math.atan2(math.sin(ang_i - angles[j]), math.cos(ang_i - angles[j])))
                        for j in chosen_idx
                        if angles[j] is not None
                    )
                else:
                    ang_sep = 0.0
                idx_sep = min(abs(i - j) for j in chosen_idx) / float(len(seen))
                score = ang_sep + 0.01 * idx_sep
                if score > best_score:
                    best_score = score
                    best_idx = i
            if best_idx < 0:
                break
            chosen_idx.add(best_idx)
        chosen = [seen[i] for i in sorted(chosen_idx)]
    return [(ev, appearance_cue_from_event(ev, view_lookup)) for ev in chosen]


def co_visible_distractor_sim(
    pairs: Sequence[tuple[SiteEvent | None, AppearanceCue | None]],
    exclude_sites: set[str],
    view_lookup: Callable[[str], ViewSnapshot | None],
) -> float | None:
    """Measure strongest co-visible distractor match in the same frame for ambiguity margin."""
    best: float | None = None
    for ev, query_cue in pairs:
        if ev is None or query_cue is None or query_cue.patches is None:
            continue
        view = view_lookup(ev.snapshot_id)
        if view is None:
            continue
        for reg in view.regions:
            if reg.site in exclude_sites or not _label_matches_query(reg.target.label, ev.label):
                continue
            other_patches = reg.patches
            if other_patches is None:
                other_crop = _region_crop_bgr(view, reg)
                other_patches = extract_crop_patches(other_crop) if other_crop is not None else None
                if other_patches is not None:
                    reg.patches = other_patches
            if other_patches is None:
                continue
            d_frac, d_sim, _ = patch_mnn_score(query_cue.patches, other_patches)
            d_cov = d_frac * d_sim
            best = d_cov if best is None else max(best, d_cov)
    return best


def assess_site_pair(
    site_a: str,
    site_b: str,
    events_a: list[SiteEvent],
    events_b: list[SiteEvent],
    view_lookup: Callable[[str], ViewSnapshot | None],
    *,
    cue_a: AppearanceCue | None = None,
    cue_b: AppearanceCue | None = None,
    distractor_sim: float | None = None,
    extra_cues_a: Sequence[AppearanceCue] = (),
    extra_cues_b: Sequence[AppearanceCue] = (),
    observed_bins_a: Sequence[int] = (),
    observed_bins_b: Sequence[int] = (),
) -> dict[str, Any]:
    """Compare two sites across multi-view appearance cues and return an epistemic verdict."""
    last_a = next((e for e in reversed(events_a) if e.state == "seen"), None)
    last_b = next((e for e in reversed(events_b) if e.state == "seen"), None)
    gal_a = (
        select_site_gallery(events_a, view_lookup)
        if cue_a is None
        else ([(last_a, cue_a)] if last_a is not None else [])
    )
    gal_b = (
        select_site_gallery(events_b, view_lookup)
        if cue_b is None
        else ([(last_b, cue_b)] if last_b is not None else [])
    )
    cues_a = [c for _, c in gal_a] + [c for c in extra_cues_a if c is not None]
    cues_b = [c for _, c in gal_b] + [c for c in extra_cues_b if c is not None]
    eff_cue_a = cue_a or (cues_a[-1] if cues_a else None)
    eff_cue_b = cue_b or (cues_b[-1] if cues_b else None)
    eff_distractor = distractor_sim
    if (
        eff_distractor is None
        and any(c.patches is not None for c in cues_a)
        and any(c.patches is not None for c in cues_b)
    ):
        idx_a, idx_b, _, _ = best_gallery_patch_match(cues_a, cues_b)
        if idx_a is not None and idx_b is not None and idx_a < len(gal_a) and idx_b < len(gal_b):
            ev_a, cue_match_a = gal_a[idx_a]
            ev_b, cue_match_b = gal_b[idx_b]
            eff_distractor = co_visible_distractor_sim(
                [(ev_a, cue_match_b), (ev_b, cue_match_a)],
                {site_a, site_b},
                view_lookup,
            )
    verdict = assess_site_identity(
        events_a,
        events_b,
        eff_cue_a,
        eff_cue_b,
        distractor_sim=eff_distractor,
        gallery_a=cues_a,
        gallery_b=cues_b,
    )
    seen_a = {e.snapshot_id for e in events_a if e.state == "seen"}
    seen_b = {e.snapshot_id for e in events_b if e.state == "seen"}
    shared = sorted(seen_a & seen_b)
    blocked_snaps = sorted(
        {e.snapshot_id for e in (*events_a, *events_b) if e.state in {"blocked", "partial"}}
    )
    if verdict.state == "distinct_co_visible":
        disambiguation: dict[str, Any] = {
            "action": "show_co_visible_frame",
            "requires_authorization": False,
            "co_visible_snapshot_id": shared[0] if shared else "",
        }
    elif verdict.state in {"distinct_geometry", "distinct_appearance"}:
        disambiguation = {
            "action": "compare_observations",
            "requires_authorization": False,
        }
    elif verdict.state == "relocated_candidate":
        disambiguation = {
            "action": "confirm_relocation_candidate",
            "requires_authorization": False,
        }
    elif blocked_snaps:
        disambiguation = {
            "action": "inspect_alternate_view",
            "requires_authorization": True,
            "blocked_snapshots": blocked_snaps,
        }
    elif verdict.needs_disambiguation and (
        len(observed_bins_a) < 4 or len(observed_bins_b) < 4
    ):
        disambiguation = {
            "action": "inspect_unseen_side",
            "requires_authorization": True,
            "observed_bins_a": list(observed_bins_a),
            "observed_bins_b": list(observed_bins_b),
            "blocked_snapshots": [],
        }
    else:
        disambiguation = {
            "action": "clarify_visually",
            "requires_authorization": False,
            "blocked_snapshots": [],
        }
    return {
        **asdict(verdict),
        "reasons": list(verdict.reasons),
        "disambiguation": disambiguation,
    }
