"""Temporal scene relational memory with viewpoint-tagged directional edges and cascade retraction."""

from __future__ import annotations

import math
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from kernels.perception.vision_core.loader import is_vision_core_disabled, load_vision_fn

_rust_extract_frame_relations = load_vision_fn("extract_frame_relations_3d", None)
_PREDICATE_NAMES = ("on", "under", "next_to", "left_of", "right_of")


@dataclass(frozen=True, slots=True)
class LocatedEntity:
    """Observed 3D object instance in one synchronized camera frame."""

    site: str
    label: str
    position: tuple[float, float, float]
    extent_m: tuple[float, float, float]


@dataclass(slots=True)
class TemporalRelation:
    """One grounded spatial relation over an interval, retaining end evidence on clearance."""

    subject_site: str
    subject_label: str
    predicate: str
    object_site: str
    object_label: str
    first_ts: float
    last_ts: float
    support_snapshots: list[str] = field(default_factory=list)
    distance_m: float = 0.0
    viewpoint_yaw: float | None = None
    status: str = "active"
    ended_ts: float | None = None
    ended_by_snapshot: str = ""
    end_reason: str = ""
    _support_ts: list[float] = field(default_factory=list, repr=False, compare=False)

    def as_of(self, ts: float | None) -> TemporalRelation:
        """Return a snapshot view of this relation truncated to `ts`."""
        ended_at = self.ended_ts
        if ts is None:
            eff_status = self.status
            eff_ended_ts = ended_at
            eff_ended_snap = self.ended_by_snapshot
            eff_reason = self.end_reason
            snaps = list(self.support_snapshots)
            support_ts = list(self._support_ts)
            eff_last = self.last_ts
        else:
            cutoff = float(ts)
            if ended_at is not None and ended_at <= cutoff:
                eff_status = "ended"
                eff_ended_ts = ended_at
                eff_ended_snap = self.ended_by_snapshot
                eff_reason = self.end_reason
            else:
                eff_status = "active"
                eff_ended_ts = None
                eff_ended_snap = ""
                eff_reason = ""
            if len(self._support_ts) == len(self.support_snapshots) and self._support_ts:
                kept = [(s, t) for s, t in zip(self.support_snapshots, self._support_ts) if t <= cutoff]
                snaps = [s for s, _ in kept]
                support_ts = [t for _, t in kept]
                eff_last = max(support_ts, default=min(self.first_ts, cutoff))
            else:
                snaps = list(self.support_snapshots)
                support_ts = list(self._support_ts)
                eff_last = min(self.last_ts, cutoff)
        return TemporalRelation(
            subject_site=self.subject_site,
            subject_label=self.subject_label,
            predicate=self.predicate,
            object_site=self.object_site,
            object_label=self.object_label,
            first_ts=self.first_ts,
            last_ts=eff_last,
            support_snapshots=snaps,
            distance_m=self.distance_m,
            viewpoint_yaw=self.viewpoint_yaw,
            status=eff_status,
            ended_ts=eff_ended_ts,
            ended_by_snapshot=eff_ended_snap,
            end_reason=eff_reason,
            _support_ts=support_ts,
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "subject_site": self.subject_site,
            "subject_label": self.subject_label,
            "predicate": self.predicate,
            "object_site": self.object_site,
            "object_label": self.object_label,
            "first_ts": self.first_ts,
            "last_ts": self.last_ts,
            "support_snapshots": list(self.support_snapshots),
            "distance_m": self.distance_m,
            "viewpoint_yaw": self.viewpoint_yaw,
            "status": self.status,
            "ended_ts": self.ended_ts,
            "ended_by_snapshot": self.ended_by_snapshot,
            "end_reason": self.end_reason,
        }

    @classmethod
    def from_dict(cls, raw: dict[str, Any]) -> TemporalRelation:
        return cls(
            subject_site=str(raw["subject_site"]),
            subject_label=str(raw["subject_label"]),
            predicate=str(raw["predicate"]),
            object_site=str(raw["object_site"]),
            object_label=str(raw["object_label"]),
            first_ts=float(raw["first_ts"]),
            last_ts=float(raw["last_ts"]),
            support_snapshots=[str(s) for s in raw.get("support_snapshots", ())],
            distance_m=float(raw.get("distance_m", 0.0)),
            viewpoint_yaw=(None if raw.get("viewpoint_yaw") is None else float(raw["viewpoint_yaw"])),
            status=str(raw.get("status", "active")),
            ended_ts=(None if raw.get("ended_ts") is None else float(raw["ended_ts"])),
            ended_by_snapshot=str(raw.get("ended_by_snapshot", "")),
            end_reason=str(raw.get("end_reason", "")),
        )


def _xy_footprint(e: LocatedEntity) -> tuple[float, float, float, float]:
    hx = 0.5 * abs(float(e.extent_m[0]))
    hy = 0.5 * abs(float(e.extent_m[1]))
    return e.position[0] - hx, e.position[0] + hx, e.position[1] - hy, e.position[1] + hy


def _z_bounds(e: LocatedEntity) -> tuple[float, float]:
    hz = 0.5 * abs(float(e.extent_m[2]))
    return e.position[2] - hz, e.position[2] + hz


def _is_on(subj: LocatedEntity, obj: LocatedEntity, contact_tol_m: float) -> bool:
    area_s = max(1e-6, abs(subj.extent_m[0] * subj.extent_m[1]))
    area_o = max(1e-6, abs(obj.extent_m[0] * obj.extent_m[1]))
    if area_s >= area_o:
        return False
    in_x = abs(subj.position[0] - obj.position[0]) <= 0.5 * abs(obj.extent_m[0]) + 0.06
    in_y = abs(subj.position[1] - obj.position[1]) <= 0.5 * abs(obj.extent_m[1]) + 0.06
    if not (in_x and in_y):
        return False
    sz_min, _ = _z_bounds(subj)
    _, oz_max = _z_bounds(obj)
    return subj.position[2] > obj.position[2] and abs(sz_min - oz_max) <= contact_tol_m


def _is_under(subj: LocatedEntity, obj: LocatedEntity, contact_tol_m: float) -> bool:
    if _is_on(obj, subj, contact_tol_m):
        return False
    ax0, ax1, ay0, ay1 = _xy_footprint(subj)
    bx0, bx1, by0, by1 = _xy_footprint(obj)
    if min(ax1, bx1) <= max(ax0, bx0) or min(ay1, by1) <= max(ay0, by0):
        return False
    _, sz_max = _z_bounds(subj)
    oz_min, _ = _z_bounds(obj)
    return sz_max <= oz_min + contact_tol_m and (oz_min - sz_max) <= 0.60


def _horiz_gap_m(a: LocatedEntity, b: LocatedEntity) -> float:
    gx = max(0.0, abs(a.position[0] - b.position[0]) - 0.5 * (abs(a.extent_m[0]) + abs(b.extent_m[0])))
    gy = max(0.0, abs(a.position[1] - b.position[1]) - 0.5 * (abs(a.extent_m[1]) + abs(b.extent_m[1])))
    return math.hypot(gx, gy)


def extract_frame_relations(
    entities: Sequence[LocatedEntity],
    snapshot_id: str,
    ts: float,
    observer_yaw: float | None = None,
    near_m: float = 0.55,
    contact_tol_m: float = 0.08,
) -> list[TemporalRelation]:
    """Extract support and adjacency relations from entities co-visible in one snapshot."""
    rels: list[TemporalRelation] = []
    n = len(entities)
    if n < 2:
        return rels

    snaps = [snapshot_id] if snapshot_id else []
    support_ts = [float(ts)] if snapshot_id else []
    if not is_vision_core_disabled() and _rust_extract_frame_relations is not None:
        positions = np.array([e.position for e in entities], dtype=np.float64)
        extents = np.array([e.extent_m for e in entities], dtype=np.float64)
        sites = [e.site for e in entities]
        labels = [e.label for e in entities]
        raw = _rust_extract_frame_relations(
            positions,
            extents,
            sites,
            labels,
            None if observer_yaw is None else float(observer_yaw),
            float(near_m),
            float(contact_tol_m),
        )
        yaw_r = None if observer_yaw is None else round(float(observer_yaw), 4)
        for si, pred_code, oi, dist in raw:
            a, b = entities[si], entities[oi]
            pred = _PREDICATE_NAMES[pred_code]
            rels.append(
                TemporalRelation(
                    a.site,
                    a.label,
                    pred,
                    b.site,
                    b.label,
                    ts,
                    ts,
                    list(snaps),
                    dist,
                    viewpoint_yaw=yaw_r if pred_code >= 3 else None,
                    _support_ts=list(support_ts),
                )
            )
        return rels

    for i in range(n):
        for j in range(i + 1, n):
            a, b = entities[i], entities[j]
            if a.site == b.site:
                continue
            dist = round(math.dist(a.position, b.position), 3)

            on_ab = _is_on(a, b, contact_tol_m)
            on_ba = _is_on(b, a, contact_tol_m)
            under_ab = _is_under(a, b, contact_tol_m)
            under_ba = _is_under(b, a, contact_tol_m)

            if on_ab:
                rels.append(TemporalRelation(a.site, a.label, "on", b.site, b.label, ts, ts, list(snaps), dist, _support_ts=list(support_ts)))
            if on_ba:
                rels.append(TemporalRelation(b.site, b.label, "on", a.site, a.label, ts, ts, list(snaps), dist, _support_ts=list(support_ts)))
            if under_ab:
                rels.append(TemporalRelation(a.site, a.label, "under", b.site, b.label, ts, ts, list(snaps), dist, _support_ts=list(support_ts)))
            if under_ba:
                rels.append(TemporalRelation(b.site, b.label, "under", a.site, a.label, ts, ts, list(snaps), dist, _support_ts=list(support_ts)))

            if not (on_ab or on_ba or under_ab or under_ba):
                gap = _horiz_gap_m(a, b)
                az0, az1 = _z_bounds(a)
                bz0, bz1 = _z_bounds(b)
                z_overlap = min(az1, bz1) - max(az0, bz0)
                if gap <= near_m and z_overlap >= -0.20:
                    first, second = (a, b) if (a.site, a.label) <= (b.site, b.label) else (b, a)
                    rels.append(
                        TemporalRelation(
                            first.site, first.label, "next_to", second.site, second.label,
                            ts, ts, list(snaps), dist, _support_ts=list(support_ts),
                        )
                    )

                if observer_yaw is not None and math.hypot(a.position[0] - b.position[0], a.position[1] - b.position[1]) <= 1.0:
                    # Map frame: yaw=0 points +X, observer left unit vector is (-sin(yaw), cos(yaw)).
                    left_ux, left_uy = -math.sin(float(observer_yaw)), math.cos(float(observer_yaw))
                    lat = (a.position[0] - b.position[0]) * left_ux + (a.position[1] - b.position[1]) * left_uy
                    if abs(lat) >= 0.08:
                        pred = "left_of" if lat > 0.0 else "right_of"
                        rels.append(
                            TemporalRelation(
                                a.site, a.label, pred, b.site, b.label,
                                ts, ts, list(snaps), dist, viewpoint_yaw=round(float(observer_yaw), 4),
                                _support_ts=list(support_ts),
                            )
                        )
    return rels


def _edge_key(rel: TemporalRelation) -> tuple[str, str, str, int | None]:
    yaw_bucket = None if rel.viewpoint_yaw is None else round(math.degrees(rel.viewpoint_yaw) / 20.0)
    return (rel.subject_site, rel.predicate, rel.object_site, yaw_bucket)


class TemporalRelationGraph:
    """Lifecycle graph of grounded object relations supporting point-in-time historical queries."""

    def __init__(self) -> None:
        self._edges: dict[tuple[str, str, str, int | None], list[TemporalRelation]] = {}
        self._by_site: dict[str, list[TemporalRelation]] = {}
        self._by_pred: dict[str, list[TemporalRelation]] = {}

    def _index_relation(self, rel: TemporalRelation) -> None:
        self._by_site.setdefault(rel.subject_site, []).append(rel)
        if rel.object_site != rel.subject_site:
            self._by_site.setdefault(rel.object_site, []).append(rel)
        self._by_pred.setdefault(rel.predicate.lower(), []).append(rel)

    def observe_frame(
        self,
        entities: Sequence[LocatedEntity],
        snapshot_id: str,
        ts: float,
        observer_yaw: float | None = None,
        near_m: float = 0.55,
        contact_tol_m: float = 0.08,
    ) -> list[TemporalRelation]:
        """Extract co-visible relations from one snapshot and upsert active edges."""
        frame_rels = extract_frame_relations(
            entities,
            snapshot_id=snapshot_id,
            ts=ts,
            observer_yaw=observer_yaw,
            near_m=near_m,
            contact_tol_m=contact_tol_m,
        )
        for rel in frame_rels:
            key = _edge_key(rel)
            bucket = self._edges.setdefault(key, [])
            active = next((r for r in reversed(bucket) if r.status == "active"), None)
            if active is not None:
                active.last_ts = max(active.last_ts, rel.last_ts)
                active.distance_m = rel.distance_m
                if rel.viewpoint_yaw is not None:
                    active.viewpoint_yaw = rel.viewpoint_yaw
                if snapshot_id and snapshot_id not in active.support_snapshots:
                    active.support_snapshots.append(snapshot_id)
                    active._support_ts.append(float(ts))
            else:
                bucket.append(rel)
                self._index_relation(rel)
        return frame_rels

    def retract_site(
        self,
        site: str,
        ended_ts: float,
        snapshot_id: str = "",
        reason: str = "site_clear",
    ) -> int:
        """Retract every active relation involving a cleared/missing site while keeping history."""
        retracted = 0
        for rel in self._by_site.get(site, ()):
            if rel.status == "active":
                rel.status = "ended"
                rel.ended_ts = float(ended_ts)
                rel.ended_by_snapshot = snapshot_id
                rel.end_reason = reason
                retracted += 1
        return retracted

    def query(
        self,
        *,
        site: str | None = None,
        label: str | None = None,
        predicate: str | None = None,
        as_of: float | None = None,
        active_only: bool = False,
    ) -> list[TemporalRelation]:
        """Query grounded relations, optionally sliced at historical timestamp `as_of`."""
        q_lbl = label.strip().lower() if label else ""
        pred_f = predicate.strip().lower() if predicate else ""
        matched: list[TemporalRelation] = []
        if site and pred_f:
            site_list = self._by_site.get(site, ())
            pred_list = self._by_pred.get(pred_f, ())
            candidates = site_list if len(site_list) <= len(pred_list) else pred_list
        elif site:
            candidates = self._by_site.get(site, ())
        elif pred_f:
            candidates = self._by_pred.get(pred_f, ())
        else:
            candidates = (rel for bucket in self._edges.values() for rel in bucket)
        for rel in candidates:
            if as_of is not None and rel.first_ts > float(as_of):
                continue
            if site and rel.subject_site != site and rel.object_site != site:
                continue
            if q_lbl and q_lbl not in rel.subject_label.lower() and q_lbl not in rel.object_label.lower():
                continue
            if pred_f and rel.predicate.lower() != pred_f:
                continue
            view = rel.as_of(as_of)
            if active_only and view.status != "active":
                continue
            matched.append(view)
        matched.sort(key=lambda r: (r.first_ts, r.subject_site, r.predicate, r.object_site))
        return matched

    def to_dict(self) -> dict[str, Any]:
        return {
            "edges": [rel.to_dict() for bucket in self._edges.values() for rel in bucket],
        }

    def export_rows(self) -> list[dict[str, Any]]:
        """Serialize edges as flat rows suitable for SQLite persistence."""
        rows: list[dict[str, Any]] = []
        for (subj, pred, obj, yaw_bucket), bucket in self._edges.items():
            yb = "*" if yaw_bucket is None else str(yaw_bucket)
            ekey = f"{subj}|{pred}|{obj}|{yb}"
            for rel in bucket:
                rows.append({
                    "edge_key": ekey,
                    "subject_site": rel.subject_site,
                    "subject_label": rel.subject_label,
                    "predicate": rel.predicate,
                    "object_site": rel.object_site,
                    "object_label": rel.object_label,
                    "first_ts": float(rel.first_ts),
                    "last_ts": float(rel.last_ts),
                    "distance_m": float(rel.distance_m),
                    "viewpoint_yaw": rel.viewpoint_yaw,
                    "status": rel.status,
                    "ended_ts": rel.ended_ts,
                    "ended_by_snapshot": rel.ended_by_snapshot,
                    "end_reason": rel.end_reason,
                    "support_snapshots": list(rel.support_snapshots),
                    "support_ts": list(rel._support_ts),
                })
        return rows

    def load_rows(self, rows: Iterable[Mapping[str, Any]]) -> None:
        """Load persisted relation rows into the graph while preserving historical slices."""
        import json

        for raw in rows:
            snaps = raw.get("support_snapshots", raw.get("support_snapshots_json", ()))
            if isinstance(snaps, str):
                snaps = json.loads(snaps)
            sup_ts = raw.get("support_ts", raw.get("support_ts_json", ()))
            if isinstance(sup_ts, str):
                sup_ts = json.loads(sup_ts)
            rel = TemporalRelation(
                subject_site=str(raw["subject_site"]),
                subject_label=str(raw["subject_label"]),
                predicate=str(raw["predicate"]),
                object_site=str(raw["object_site"]),
                object_label=str(raw["object_label"]),
                first_ts=float(raw["first_ts"]),
                last_ts=float(raw["last_ts"]),
                support_snapshots=[str(s) for s in (snaps or ())],
                distance_m=float(raw.get("distance_m", 0.0)),
                viewpoint_yaw=(None if raw.get("viewpoint_yaw") is None else float(raw["viewpoint_yaw"])),
                status=str(raw.get("status", "active")),
                ended_ts=(None if raw.get("ended_ts") is None else float(raw["ended_ts"])),
                ended_by_snapshot=str(raw.get("ended_by_snapshot") or ""),
                end_reason=str(raw.get("end_reason") or ""),
                _support_ts=[float(t) for t in (sup_ts or ())],
            )
            key = _edge_key(rel)
            bucket = self._edges.setdefault(key, [])
            existing = next((r for r in bucket if abs(r.first_ts - rel.first_ts) < 1e-6), None)
            if existing is None:
                bucket.append(rel)
                self._index_relation(rel)
            else:
                existing.last_ts = max(existing.last_ts, rel.last_ts)
                existing.status = rel.status
                existing.ended_ts = rel.ended_ts
                existing.ended_by_snapshot = rel.ended_by_snapshot
                existing.end_reason = rel.end_reason
                for sid, sts in zip(rel.support_snapshots, rel._support_ts or [rel.last_ts] * len(rel.support_snapshots)):
                    if sid not in existing.support_snapshots:
                        existing.support_snapshots.append(sid)
                        existing._support_ts.append(sts)

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> TemporalRelationGraph:
        graph = cls()
        for raw in data.get("edges", ()):
            rel = TemporalRelation.from_dict(raw)
            graph._edges.setdefault(_edge_key(rel), []).append(rel)
            graph._index_relation(rel)
        return graph
