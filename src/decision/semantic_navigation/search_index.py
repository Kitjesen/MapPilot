"""Stateless retrieval, relation filtering, support statistics, and region ranking."""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping, Sequence
from typing import Any

from decision.semantic_navigation.active_viewpoints import MemorySiteHint, score_frontiers_with_memory
from decision.semantic_navigation.evidence_store import (
    _SUPPORT_LABELS,
    FrameObject,
    LandmarkNode,
    ViewSnapshot,
    _label_matches_query,
    _local_cue_similarity,
    _query_colour,
    _region_crop_bgr,
)
from decision.semantic_navigation.query import parse_relation_filter
from memory.spatial.episodic import SiteEvent, in_time_range, summarize_episode
from memory.spatial.identity import extract_crop_patches, extract_lab_hist
from memory.spatial.place_forest import _canonical_room, _room_terms
from memory.spatial.relations import TemporalRelationGraph
from runtime.msgs.numpy_compat import np


def relation_matched_sites(
    graph: TemporalRelationGraph,
    predicate: str,
    anchor: str,
    *,
    as_of: float | None = None,
    active_only: bool = False,
) -> set[str]:
    """Return subject sites satisfying `(predicate, anchor)` in ``graph``."""
    pred = str(predicate or "").strip().lower()
    anchor_q = str(anchor or "").strip()
    if not pred or not anchor_q:
        return set()
    rels = graph.query(predicate=pred, as_of=as_of, active_only=active_only)
    matched: set[str] = set()
    for rel in rels:
        if _label_matches_query(rel.object_label, anchor_q):
            matched.add(rel.subject_site)
        elif pred == "next_to" and _label_matches_query(rel.subject_label, anchor_q):
            matched.add(rel.object_site)
    if not matched and anchor_q in ("桌子", "桌"):
        for rel in rels:
            if rel.object_label.strip().lower() in _SUPPORT_LABELS:
                matched.add(rel.subject_site)
            elif pred == "next_to" and rel.subject_label.strip().lower() in _SUPPORT_LABELS:
                matched.add(rel.object_site)
    return matched


def compute_support_visit_stats(
    index: Mapping[str, list[SiteEvent]],
    graph: TemporalRelationGraph,
    target: str,
    *,
    as_of: float | None = None,
    since: float | None = None,
) -> dict[str, dict[str, Any]]:
    """Track how often support surfaces were observed vs confirmed holding ``target``."""
    obs_visits: dict[str, set[tuple[Any, ...]]] = {}
    snap_to_visit: dict[str, dict[str, tuple[Any, ...]]] = {}
    latest_support: dict[str, SiteEvent] = {}
    for site, events in index.items():
        for ev in events:
            if ev.state != "seen":
                continue
            if since is not None and ev.ts < since:
                continue
            if as_of is not None and ev.ts > as_of:
                continue
            if ev.label.strip().lower() not in _SUPPORT_LABELS:
                continue
            vkey: tuple[Any, ...] = (
                (ev.visit[0], ev.visit[2], ev.visit[3]) if ev.visit is not None else ("snap", ev.snapshot_id)
            )
            obs_visits.setdefault(site, set()).add(vkey)
            snap_to_visit.setdefault(site, {})[ev.snapshot_id] = vkey
            prev = latest_support.get(site)
            if prev is None or (ev.ts, ev.sequence) > (prev.ts, prev.sequence):
                latest_support[site] = ev
    if not obs_visits:
        return {}
    pos_visits: dict[str, set[tuple[Any, ...]]] = {}
    target_q = str(target or "").strip()
    for rel in graph.query(predicate="on", as_of=as_of):
        if rel.object_site not in obs_visits:
            continue
        if target_q and not _label_matches_query(rel.subject_label, target_q):
            continue
        ts_list = (
            rel._support_ts
            if len(rel._support_ts) == len(rel.support_snapshots)
            else (rel.last_ts,) * len(rel.support_snapshots)
        )
        for sid, sts in zip(rel.support_snapshots, ts_list):
            if since is not None and sts < since:
                continue
            if as_of is not None and sts > as_of:
                continue
            vkey = snap_to_visit[rel.object_site].get(sid, ("snap", sid))
            pos_visits.setdefault(rel.object_site, set()).add(vkey)
    out: dict[str, dict[str, Any]] = {}
    for site, seen_keys in obs_visits.items():
        obs = len(seen_keys)
        pos = len(pos_visits.get(site, ()))
        absent = max(0, obs - pos)
        ev = latest_support[site]
        out[site] = {
            "label": ev.label,
            "position": tuple(float(v) for v in ev.position),
            "observed_visits": obs,
            "positive_visits": pos,
            "absent_visits": absent,
            "presence_rate": round((pos + 1.0) / (obs + 3.0), 3),
            "last_observed_ts": float(ev.ts),
        }
    return out


def compute_location_history(
    target: str,
    grouped: Mapping[str, list[SiteEvent]],
    full_index: Mapping[str, list[SiteEvent]],
    graph: TemporalRelationGraph,
    *,
    as_of: float | None = None,
    room: str = "",
    place_at_fn: Callable[[float, float], str] | None = None,
) -> list[dict[str, Any]]:
    """Rank inspection leads by active state, room, colour, relation, and support presence rate."""
    if not grouped:
        return []
    subject, predicate, anchor = parse_relation_filter(target)
    q_colour = _query_colour(target)
    q_room = _canonical_room(room) if room else ""
    if not q_room or q_room == "unknown":
        t_rooms, _ = _room_terms(target)
        q_room = next(iter(sorted(t_rooms)), "")
    rel_sites = relation_matched_sites(graph, predicate, anchor, as_of=as_of) if (predicate and anchor) else set()
    surf_stats = compute_support_visit_stats(full_index, graph, subject, as_of=as_of)
    supports = {
        (rel.subject_site, sid): (rel.object_site, rel.object_label)
        for rel in graph.query(predicate="on", as_of=as_of)
        if rel.subject_site in grouped and rel.object_label.lower() in _SUPPORT_LABELS
        for sid in rel.support_snapshots
    }
    arrivals: dict[str, dict[tuple[str, int, int], tuple[float, int, str]]] = {}
    places: list[dict[str, Any]] = []
    for site, events in grouped.items():
        seen = [event for event in events if event.state == "seen"]
        if not seen:
            continue
        visits: dict[tuple[str, int, int], str] = {}
        for event in seen:
            if event.visit is None:
                continue
            visit = event.visit[0], event.visit[2], event.visit[3]
            visits[visit] = event.snapshot_id
            if support := supports.get((site, event.snapshot_id)):
                observations = arrivals.setdefault(support[0], {})
                sample = event.ts, event.sequence, event.snapshot_id
                if visit not in observations or sample > observations[visit]:
                    observations[visit] = sample
        last, latest = seen[-1], events[-1]
        place: dict[str, Any] = {
            "site": site,
            "label": last.label,
            "colour": last.colour,
            "has_region": last.box is not None,
            "object_position": list(last.position),
            "snapshot_id": last.snapshot_id,
            "last_seen_ts": last.ts,
            "state": latest.state,
            "detections": len(seen),
            "visits": len(visits),
            "sessions": len({key[0] for key in visits if key[0]}),
            "examples": list(visits.values())[-3:],
        }
        if predicate and anchor:
            place["relation_match"] = site in rel_sites
        if q_colour:
            place["colour_match"] = bool(last.colour and last.colour.lower() == q_colour)
        if q_room and q_room != "unknown":
            cand_room = _canonical_room(place_at_fn(last.position[0], last.position[1])) if place_at_fn else "unknown"
            place["room"] = cand_room
            place["room_match"] = cand_room == q_room
        if latest.state != "seen":
            place.update(review_snapshot_id=latest.snapshot_id, review_ts=latest.ts)
        places.append(place)
    examples = {
        surface: [sid for _, _, sid in sorted(seen_at.values())[-3:]]
        for surface, seen_at in arrivals.items()
    }
    for place in places:
        support = supports.get((place["site"], place["snapshot_id"]))
        if support and support[0] in arrivals:
            sup_dict: dict[str, Any] = {
                "site": support[0],
                "label": support[1],
                "visits": len(arrivals[support[0]]),
                "examples": examples[support[0]],
            }
            stats = surf_stats.get(support[0])
            if stats and stats["absent_visits"] > 0:
                sup_dict["observed_visits"] = stats["observed_visits"]
                sup_dict["absent_visits"] = stats["absent_visits"]
                sup_dict["presence_rate"] = stats["presence_rate"]
            place["support"] = sup_dict

    def _place_sort_key(row: dict[str, Any]) -> tuple[bool, bool, bool, bool, float, float]:
        sup = row.get("support", {})
        if "presence_rate" in sup:
            eff = float(sup["presence_rate"])
        else:
            cnt = max(int(row["visits"]), int(sup.get("visits", 0)))
            eff = (cnt + 1.0) / (cnt + 3.0)
        return (
            row["state"] not in {"clear", "appearance_changed"},
            bool(row.get("room_match", True)),
            bool(row.get("colour_match", True)),
            bool(row.get("relation_match", False)),
            eff,
            float(row["last_seen_ts"]),
        )

    places.sort(key=_place_sort_key, reverse=True)
    return places


_ROOM_ZH = {
    "kitchen": "茶水间",
    "office": "办公区",
    "living_room": "休息室",
    "bedroom": "卧室",
    "bathroom": "洗手间",
    "dining": "餐厅",
    "corridor": "走廊",
    "qc_lab": "实验室",
}


_OBJ_ZH = {
    "cup": "杯",
    "mug": "杯",
    "bottle": "瓶",
    "chair": "椅",
    "desk": "桌",
    "table": "桌",
    "box": "箱",
    "sofa": "沙发",
    "monitor": "显示器",
}


def _short_option(row: Mapping[str, Any]) -> str:
    room = _ROOM_ZH.get(str(row.get("room") or ""), str(row.get("room") or ""))
    sup = row.get("support", {})
    sup_lbl = str(sup.get("label") or "") if isinstance(sup, Mapping) else ""
    sup_zh = _OBJ_ZH.get(sup_lbl.lower(), sup_lbl)
    raw_lbl = str(row.get("label") or "物品")
    lbl_zh = _OBJ_ZH.get(raw_lbl.lower(), raw_lbl)
    colour = {"red": "红", "green": "绿", "blue": "蓝"}.get(str(row.get("colour") or "").lower(), "")
    parts = [p for p in (room, f"{sup_zh}上" if sup_zh else "", f"{colour}{lbl_zh}") if p]
    return " ".join(parts) if parts else str(row.get("site") or "候选")


def resolve_target_candidates(
    target: str,
    locations: Sequence[dict[str, Any]],
    *,
    room: str = "",
    place_at_fn: Callable[[float, float], str] | None = None,
    prototype_bins_fn: Callable[[str], int] | None = None,
    support_leads: Sequence[dict[str, Any]] = (),
    assess_pair_fn: Callable[[str, str], dict[str, Any]] | None = None,
) -> dict[str, Any]:
    """Score compound target constraints and flag ambiguity before launching motion."""
    subject, predicate, anchor = parse_relation_filter(target)
    q_colour = _query_colour(target)
    q_room = _canonical_room(room) if room else ""
    if not q_room or q_room == "unknown":
        t_rooms, _ = _room_terms(target)
        q_room = next(iter(sorted(t_rooms)), "")
    spec = {
        "raw": str(target or "").strip(),
        "label": subject,
        "colour": q_colour,
        "room": q_room if q_room != "unknown" else "",
        "relation": predicate,
        "anchor": anchor,
    }
    active = [row for row in locations if row.get("state") not in {"clear", "appearance_changed"}]
    cleared = [row for row in locations if row.get("state") in {"clear", "appearance_changed"}]

    if not active:
        if support_leads:
            return {
                "spec": spec,
                "status": "support_surface_lead",
                "clarity_score": 0.55,
                "best": None,
                "alternatives": [],
                "support_leads": list(support_leads),
                "cleared_count": len(cleared),
                "clarification": None,
                "nbv_recommended": False,
            }
        status = "refuted_clear" if cleared else "unseen"
        return {
            "spec": spec,
            "status": status,
            "clarity_score": 0.2 if cleared else 0.0,
            "best": None,
            "alternatives": [],
            "support_leads": [],
            "cleared_count": len(cleared),
            "clarification": None,
            "nbv_recommended": False,
        }

    scored: list[tuple[float, dict[str, Any]]] = []
    for row in active:
        item = dict(row)
        pos = item.get("object_position") or (0.0, 0.0, 0.0)
        if "room" not in item and place_at_fn is not None:
            item["room"] = _canonical_room(place_at_fn(float(pos[0]), float(pos[1])))
        bins = int(prototype_bins_fn(item["site"])) if prototype_bins_fn is not None else 0
        item["prototype_bins"] = bins
        matched: list[str] = []
        missing: list[str] = []
        base = 0.70 if item.get("state") == "seen" else 0.45
        if spec["room"]:
            ok = item.get("room_match", item.get("room") == spec["room"])
            (matched if ok else missing).append("room")
            base += 0.10 if ok else -0.35
        if spec["colour"]:
            ok = item.get("colour_match", str(item.get("colour") or "").lower() == spec["colour"])
            (matched if ok else missing).append("colour")
            base += 0.10 if ok else -0.35
        if spec["relation"] and spec["anchor"]:
            ok = bool(item.get("relation_match", False))
            (matched if ok else missing).append("relation")
            base += 0.10 if ok else -0.35
        if bins >= 2:
            base += 0.05
        score = round(max(0.0, min(1.0, base)), 3)
        item["matched_constraints"] = matched
        item["missing_constraints"] = missing
        item["clarity_score"] = score
        scored.append((score, item))

    scored.sort(key=lambda pair: (pair[0], float(pair[1].get("last_seen_ts", 0.0))), reverse=True)
    top_score, top = scored[0]
    top_pos = top.get("object_position") or (0.0, 0.0, 0.0)
    ties = [
        item for score, item in scored[1:]
        if (top_score - score) <= 0.08 and item.get("missing_constraints") == top.get("missing_constraints")
    ]

    alternatives: list[dict[str, Any]] = []
    for _, item in scored[1:4]:
        alt = dict(item)
        pos = alt.get("object_position") or (0.0, 0.0, 0.0)
        alt["distance_m"] = round(math.dist(top_pos, pos), 3)
        if assess_pair_fn is not None:
            try:
                verdict = assess_pair_fn(top["site"], alt["site"])
                alt["identity"] = verdict.get("state", "unknown")
            except Exception:
                pass
        alternatives.append(alt)

    if top["missing_constraints"]:
        return {
            "spec": spec,
            "status": "ambiguous",
            "clarity_score": round(min(0.50, top_score), 3),
            "best": top,
            "alternatives": alternatives,
            "support_leads": list(support_leads),
            "cleared_count": len(cleared),
            "clarification": {
                "question": "未找到完全符合条件的记录，去哪个候选位置确认？",
                "options": [_short_option(top), *(_short_option(a) for a in alternatives[:2])],
            },
            "nbv_recommended": True,
        }

    if ties:
        options = list(dict.fromkeys([_short_option(top), *(_short_option(a) for a in ties[:2])]))
        if len(options) < 2:
            options = [f"位置 1 ({top_pos[0]:.1f},{top_pos[1]:.1f})"] + [
                f"位置 {idx + 2} ({a['object_position'][0]:.1f},{a['object_position'][1]:.1f})"
                for idx, a in enumerate(ties[:2])
            ]
        return {
            "spec": spec,
            "status": "ambiguous",
            "clarity_score": round(min(0.55, top_score), 3),
            "best": top,
            "alternatives": alternatives,
            "support_leads": list(support_leads),
            "cleared_count": len(cleared),
            "clarification": {
                "question": "找到多处候选，去哪一处？",
                "options": options[:3],
            },
            "nbv_recommended": int(top.get("prototype_bins", 0)) < 2,
        }

    return {
        "spec": spec,
        "status": "resolved_exact",
        "clarity_score": round(min(1.0, max(0.85, top_score)), 3),
        "best": top,
        "alternatives": alternatives,
        "support_leads": [],
        "cleared_count": len(cleared),
        "clarification": None,
        "nbv_recommended": False,
    }


def rank_region_candidates(
    selected: ViewSnapshot,
    site: str,
    views: dict[str, ViewSnapshot],
    *,
    map_context: tuple[str, str, int] | None,
    history: Any | None,
    vectors: Any | None,
    region_photo_fn: Callable[[ViewSnapshot, str], tuple[dict[str, Any], bytes] | None],
    site_events_fn: Callable[..., dict[str, list[SiteEvent]]],
    companions: Sequence[tuple[ViewSnapshot, str]] = (),
    relative: str = "after",
    since: float | None = None,
    as_of: float | None = None,
    exclude_sites: Sequence[str] = (),
    after: str = "",
    jpeg: bytes | None = None,
    allow_local_fallback: bool = False,
) -> dict[str, Any]:
    """Rank indexed detections using CLIP embeddings fused with local Rust appearance cues."""
    _, map_id, epoch = map_context or ("", "", 0)
    result: dict[str, Any] = {}
    has_vectors = vectors is not None and bool(getattr(vectors, "image_model", ""))
    if not has_vectors and not allow_local_fallback:
        return {"error": "image_encoder_unavailable"}

    others = [o.site for o in selected.regions if o.site != site]
    excluded = {site, *others, *exclude_sites}
    obj_map: dict[tuple[int, str], tuple[ViewSnapshot, FrameObject]] = {
        (int(v.snapshot_id[5:]), o.site): (v, o)
        for v in views.values()
        for o in v.regions
        if o.box and v.frame_size
    }
    for view, place in companions:
        cand_obj = next((o for o in view.regions if o.site == place), None)
        if cand_obj is not None and cand_obj.box:
            obj_map.setdefault((int(view.snapshot_id[5:]), place), (view, cand_obj))
    index = {key: (pair[0].ts, pair[0].sequence) for key, pair in obj_map.items()}
    store = history.store if history is not None else None
    pivot = selected.ts, selected.sequence
    query_key = int(selected.snapshot_id[5:]), site
    extra = {(int(view.snapshot_id[5:]), place): view for view, place in companions}

    def best_views(
        scores: list[tuple[int, float]],
        skip: set[str],
        start: tuple[float, int] | None,
        score_keys: list[tuple[int, str]],
    ) -> dict[str, tuple[str, float]]:
        top: dict[str, tuple[str, float]] = {}
        for i, score in scores:
            number, place = score_keys[i]
            if place not in skip and (start is None or index[score_keys[i]] > start):
                top.setdefault(place, (f"snap_{number:02d}", score))
        return top

    if has_vectors:
        model = vectors.image_model
        features: dict[tuple[int, str], np.ndarray] = {}
        unindexed: set[tuple[int, str]] = set()
        if store is not None:
            start = min(selected.ts, since) if since is not None else None
            for number, place, ts, seq, feature in store.region_index(map_id, epoch, model, start, as_of):
                key = number, place
                index[key] = ts, seq
                if feature is None:
                    unindexed.add(key)
                else:
                    features[key] = feature
        keys = [
            key
            for key, clock in index.items()
            if key[1] not in excluded
            and (since is None or clock[0] >= since)
            and in_time_range(clock, relative, pivot)
        ]
        needed = list(dict.fromkeys([query_key, *extra, *keys])) if keys else []
        missing = {key: index[key][0] for key in needed if key in unindexed}
        if missing and history is not None:
            progress = history.request_regions(map_id, epoch, missing)
            if progress == "failed":
                return {"error": "image_encoder_unavailable"}
            if progress:
                return {"indexing": {"ready": sum(key in features for key in needed), "total": len(needed)}}
        samples = {}
        for key in needed:
            if key in features:
                continue
            number, place = key
            if key == query_key and jpeg is not None:
                samples[key] = selected.ts, jpeg
            elif key in unindexed and store is not None:
                data = store.region_jpeg(map_id, epoch, number, place)
                if data:
                    samples[key] = index[key][0], data
            else:
                source_view = extra.get(key) or views[f"snap_{number:02d}"]
                crop = region_photo_fn(source_view, place)
                if crop:
                    samples[key] = source_view.ts, crop[1]
        if samples:
            encoded = vectors.region_features(samples)
            if len(encoded) != len(samples):
                return {"error": "image_encoder_unavailable"}
            features.update(encoded)
            if store is not None:
                store.cache_regions(model, encoded)
        keys = [key for key in keys if key in features]
        matrix = np.stack([features[k] for k in keys]) if keys else None

        def ranked_scores(query: tuple[int, str]) -> list[tuple[int, float]]:
            if matrix is None:
                return []
            scores = vectors.image_scores(features[query], matrix)
            return sorted(scores, key=lambda pair: (pair[1], index[keys[pair[0]]]), reverse=True)

        original = ranked_scores(query_key)
        winners = best_views(original, set(), None, keys)
    else:
        model = "local_appearance_rust"
        keys = [
            key
            for key, clock in index.items()
            if key[1] not in excluded
            and (since is None or clock[0] >= since)
            and in_time_range(clock, relative, pivot)
        ]

        def _ensure_local_cues(k: tuple[int, str]) -> FrameObject | None:
            pair = obj_map.get(k)
            if pair is None:
                return None
            v, o = pair
            if o.lab_hist is None or o.patches is None:
                crop = _region_crop_bgr(v, o)
                if crop is not None and crop.size:
                    if o.lab_hist is None:
                        o.lab_hist = extract_lab_hist(crop)
                    if o.patches is None:
                        o.patches = extract_crop_patches(crop)
            if o.lab_hist is None and (o.patches is None or not o.patches.size):
                return None
            return o

        ref_local = _ensure_local_cues(query_key)
        if ref_local is None:
            return {"error": "image_encoder_unavailable"}

        def ranked_scores(query: tuple[int, str]) -> list[tuple[int, float]]:
            q_obj = _ensure_local_cues(query)
            if q_obj is None:
                return []
            out_scores: list[tuple[int, float]] = []
            for idx_k, k in enumerate(keys):
                c_obj = _ensure_local_cues(k)
                if c_obj is None:
                    continue
                sim = _local_cue_similarity(q_obj, c_obj)
                if sim is not None:
                    out_scores.append((idx_k, sim))
            out_scores.sort(key=lambda pair: (pair[1], index[keys[pair[0]]]), reverse=True)
            return out_scores

        original = ranked_scores(query_key)
        if not original:
            return {"error": "image_encoder_unavailable"}
        winners = best_views(original, set(), None, keys)

    if companions:
        skipped = {obj.site for view, _ in companions for obj in view.regions}
        start_at = max((view.ts, view.sequence) for view, _ in companions)
        per_view = [best_views(original, skipped, start_at, keys)]
        per_view.extend(best_views(ranked_scores(k), skipped, start_at, keys) for k in extra)
        totals = {
            p: sum(matches[p][1] for matches in per_view)
            for p in per_view[0]
            if all(p in m for m in per_view)
        }
        order = sorted(totals, key=totals.__getitem__, reverse=True)
        result["multi_view"] = {
            "references": [
                {"snapshot_id": view.snapshot_id, "site": place}
                for view, place in [(selected, site), *companions]
            ],
            "candidates": [
                {
                    "site": p,
                    "snapshot_ids": [matches[p][0] for matches in per_view],
                    "scores": [round(matches[p][1], 5) for matches in per_view],
                    "image_score": round(totals[p] / len(per_view), 5),
                }
                for p in order[:3]
            ],
        }

    sites = list(winners)
    app_scores: dict[str, float] = {}
    eff_scores: dict[str, float] = {p: float(winners[p][1]) for p in sites}
    if has_vectors and sites and (ref_pair := obj_map.get(query_key)) is not None:
        ref_obj = ref_pair[1]
        if ref_obj.lab_hist is not None or ref_obj.patches is not None:
            for place in sites[:12]:
                win_sid, clip_score = winners[place]
                cand_pair = obj_map.get((int(win_sid[5:]), place))
                if cand_pair is None:
                    continue
                local_sim = _local_cue_similarity(ref_obj, cand_pair[1])
                if local_sim is not None:
                    app_scores[place] = local_sim
                    eff_scores[place] = 0.75 * float(clip_score) + 0.25 * float(local_sim)
            if app_scores:
                sites = sorted(sites, key=eff_scores.__getitem__, reverse=True)

    result.update(image_model=model, total_sites=len(sites), co_visible=others)
    if len(sites) >= 2:
        margin = round(max(0.0, float(eff_scores[sites[0]]) - float(eff_scores[sites[1]])), 5)
        result["score_margin"] = margin
        result["ambiguous_margin"] = margin <= 0.03
    if after:
        if after not in winners:
            return {"error": "site_unavailable"}
        sites = sites[sites.index(after) + 1:]
    if len(sites) > 3:
        result["next_after"] = sites[2]
    page = sites[:3]
    grouped = site_events_fn(
        sites={site, *page}, views=views, since=since, as_of=as_of, relative=relative, pivot=pivot,
    )
    result["events"] = grouped
    candidates_out: list[dict[str, Any]] = []
    for p in page:
        row: dict[str, Any] = {
            "site": p,
            "snapshot_id": winners[p][0],
            "image_score": round(winners[p][1], 5),
            "state": grouped[p][-1].state,
        }
        if p in app_scores:
            row["appearance_score"] = app_scores[p]
        candidates_out.append(row)
    result["candidates"] = candidates_out
    return result


def rank_memory_frontiers(
    frontiers: Sequence[dict[str, Any]],
    subject: str,
    grouped: Mapping[str, list[SiteEvent]],
    full_index: Mapping[str, list[SiteEvent]],
    graph: TemporalRelationGraph,
    nodes: Sequence[LandmarkNode],
    *,
    now_ts: float | None = None,
    anchors: Sequence[tuple[float, float]] = (),
    room_priors: Sequence[float] = (),
    search_since_ts: float | None = None,
    taboo_penalties: Sequence[float] = (),
    freshness_bonuses: Sequence[float] = (),
    doorway_exit_bonuses: Sequence[float] = (),
    unvisited_bonuses: Sequence[float] = (),
) -> list[dict[str, Any]]:
    """Build memory hints, support priors, and score candidate frontiers uniformly."""
    hints: list[MemorySiteHint] = []
    latest_ts = max((e.ts for evs in grouped.values() for e in evs), default=0.0)
    ref_ts = float(now_ts) if now_ts is not None else float(latest_ts)
    for site, events in grouped.items():
        summary, _ = summarize_episode(events)
        blocked_poses = tuple(
            e.observer[:2]
            for e in events
            if e.state in {"blocked", "partial"} and e.observer is not None
        )
        hints.append(
            MemorySiteHint(
                site=site,
                label=str(summary.get("label", events[-1].label)),
                position=events[-1].position,
                state=str(summary.get("state", "unknown")),
                age_s=max(0.0, ref_ts - float(summary.get("last_seen_ts", events[-1].ts))),
                blocked_observer_poses=blocked_poses,
            )
        )

    absent_sites: set[str] = set()
    absent_supports: list[tuple[float, float]] = []
    if search_since_ts is not None:
        surf_stats = compute_support_visit_stats(full_index, graph, subject, since=float(search_since_ts))
        for s_site, st in surf_stats.items():
            if st["observed_visits"] > 0 and st["positive_visits"] == 0:
                absent_sites.add(s_site)
                absent_supports.append((float(st["position"][0]), float(st["position"][1])))

    on_rels = [
        rel
        for rel in graph.query(predicate="on", active_only=False)
        if _label_matches_query(rel.subject_label, subject)
    ]
    cleared_supports = {rel.object_site for rel in on_rels if rel.status != "active"} | absent_sites
    active_support_sites = {rel.object_site for rel in on_rels if rel.status == "active"} - absent_sites
    support_positions: list[tuple[float, float]] = []
    seen_xy: set[tuple[float, float]] = set()
    for node in nodes:
        if node.label.strip().lower() not in _SUPPORT_LABELS:
            continue
        if node.site and node.site in cleared_supports and node.site not in active_support_sites:
            continue
        xy = (float(node.x), float(node.y))
        if xy not in seen_xy:
            seen_xy.add(xy)
            support_positions.append(xy)

    return score_frontiers_with_memory(
        frontiers,
        hints,
        "",
        support_positions=support_positions,
        anchor_positions=anchors,
        absent_support_positions=absent_supports,
        room_priors=room_priors,
        taboo_penalties=taboo_penalties,
        freshness_bonuses=freshness_bonuses,
        doorway_exit_bonuses=doorway_exit_bonuses,
        unvisited_bonuses=unvisited_bonuses,
    )
