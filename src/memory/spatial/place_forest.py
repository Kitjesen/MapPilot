"""Hierarchical place forest (Embodied-RAG style) persisted per map and epoch."""

from __future__ import annotations

import json
import math
import re
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

_ROOM_SYNONYMS: dict[str, tuple[str, ...]] = {
    "kitchen": (
        "kitchen", "pantry", "cafe_pantry", "cafe pantry", "cafe",
        "厨房", "茶水间", "咖啡茶水间", "咖啡吧台",
    ),
    "office": (
        "office", "eng_bullpen", "engineering bullpen", "bullpen",
        "办公室", "工位", "办公区", "研发办公区", "研发工位",
    ),
    "ceo_suite": ("ceo_suite", "ceo suite", "executive_office", "总裁办公室", "总裁室"),
    "living_room": ("living_room", "living room", "客厅", "休息室", "会客厅"),
    "bedroom": ("bedroom", "卧室", "睡房"),
    "bathroom": ("bathroom", "restroom", "toilet", "卫生间", "洗手间", "厕所"),
    "dining": ("dining", "dining_room", "dining room", "餐厅", "饭厅", "食堂"),
    "charging_bay": ("charging_bay", "charging bay", "charging", "充电区", "充电桩"),
    "loading_dock": ("loading_dock", "loading dock", "装卸区", "装货区"),
    "qc_lab": ("qc_lab", "lab", "质检室", "实验室"),
    "electrical_room": ("electrical_room", "配电室"),
    "server_room": (
        "server_room", "server room", "server room (+0.12m)", "data_center",
        "server_aisle", "机房", "数据中心机房", "机房巡检道",
    ),
    "warehouse_racks": ("warehouse_racks", "storage", "仓库", "货架区"),
    "corridor": (
        "corridor", "hallway", "boulevard", "avenue",
        "north_boulevard", "north boulevard", "south_boulevard", "south boulevard",
        "west_avenue", "west avenue", "east_avenue", "east avenue",
        "走廊", "过道", "北主干道", "南主干道", "西纵廊", "东纵廊", "机房坡道口",
    ),
    "reception": (
        "reception", "grand_reception", "grand reception", "lobby",
        "前台", "大堂", "大堂接待区", "前台广场", "大堂充电位",
    ),
    "meeting_room": (
        "meeting_room", "boardroom", "conference",
        "horizon_boardroom", "horizon boardroom",
        "atlas_meeting", "atlas meeting",
        "nova_meeting", "nova meeting", "nova meeting room",
        "会议室", "天际会议室", "阿特拉斯会议室", "新星会议室",
    ),
    "showroom": (
        "showroom", "robotics_showroom", "robotics showroom", "exhibition",
        "展厅", "机器人展厅", "展厅快充区",
    ),
    "design_studio": (
        "design_studio", "design studio", "hardware_studio", "studio",
        "硬件设计坊", "原型坊", "设计坊",
    ),
    "noc": ("noc", "it_noc", "it noc", "ops", "运维指挥室", "指挥室"),
    "mailroom": (
        "mailroom", "mailroom_hub", "hr_mailroom", "hr & mailroom", "print_room",
        "文印室", "收发室", "文印收发室",
    ),
    "library": (
        "library", "exec_library", "executive_wing", "executive wing", "reading_room",
        "阅览室", "静思阅览室",
    ),
}

_ALIAS_TO_ROOM: dict[str, str] = {
    alias.lower(): room for room, aliases in _ROOM_SYNONYMS.items() for alias in aliases
}


def _canonical_room(raw: str) -> str:
    text = str(raw or "").strip().lower()
    if not text:
        return "unknown"
    return _ALIAS_TO_ROOM.get(text, text)


def _room_terms(raw_text: str) -> tuple[set[str], set[str]]:
    """Extract matched canonical room labels and plain search tokens."""
    low = str(raw_text or "").strip().lower()
    rooms: set[str] = set()
    for alias, canon in _ALIAS_TO_ROOM.items():
        if alias and alias in low:
            rooms.add(canon)
    tokens = {tok for tok in re.findall(r"[a-z0-9_]+|[\u4e00-\u9fff]{2,}", low) if tok}
    return rooms, tokens


@dataclass(slots=True)
class PlaceNode:
    """One hierarchical place node in the Embodied-RAG spatial semantic forest."""

    place_id: str
    parent_place_id: str = ""
    level: int = 1
    room_label: str = "unknown"
    name: str = ""
    center_xy: tuple[float, float] = (0.0, 0.0)
    center_z: float = 0.0
    radius_m: float = 2.5
    summary_text: str = ""
    labels: tuple[str, ...] = ()
    source: str = "camera"
    visits: int = 1
    updated_ts: float = 0.0
    snapshot_id: str = ""
    neighbors: tuple[str, ...] = ()

    def to_row(self) -> dict[str, Any]:
        return {
            "place_id": self.place_id,
            "parent_place_id": self.parent_place_id,
            "level": int(self.level),
            "room_label": self.room_label,
            "name": self.name,
            "center_x": float(self.center_xy[0]),
            "center_y": float(self.center_xy[1]),
            "center_z": float(self.center_z),
            "radius_m": float(self.radius_m),
            "summary_text": self.summary_text,
            "labels": list(self.labels),
            "neighbors": list(self.neighbors),
            "source": self.source,
            "visits": int(self.visits),
            "updated_ts": float(self.updated_ts),
            "snapshot_id": self.snapshot_id,
        }

    def to_dict(self) -> dict[str, Any]:
        return {
            "place_id": self.place_id,
            "parent_place_id": self.parent_place_id,
            "level": int(self.level),
            "room_label": self.room_label,
            "name": self.name,
            "x": round(float(self.center_xy[0]), 3),
            "y": round(float(self.center_xy[1]), 3),
            "z": round(float(self.center_z), 3),
            "radius_m": round(float(self.radius_m), 2),
            "summary_text": self.summary_text,
            "labels": list(self.labels),
            "neighbors": list(self.neighbors),
            "source": self.source,
            "visits": int(self.visits),
            "updated_ts": float(self.updated_ts),
            "snapshot_id": self.snapshot_id,
        }

    @classmethod
    def from_row(cls, row: Mapping[str, Any]) -> PlaceNode:
        raw_labels = row.get("labels", row.get("labels_json", ()))
        if isinstance(raw_labels, str):
            try:
                raw_labels = json.loads(raw_labels)
            except Exception:
                raw_labels = ()
        raw_neighbors = row.get("neighbors", row.get("neighbors_json", ()))
        if isinstance(raw_neighbors, str):
            try:
                raw_neighbors = json.loads(raw_neighbors)
            except Exception:
                raw_neighbors = ()
        return cls(
            place_id=str(row["place_id"]),
            parent_place_id=str(row.get("parent_place_id") or ""),
            level=int(row.get("level", 1)),
            room_label=str(row.get("room_label") or "unknown"),
            name=str(row.get("name") or ""),
            center_xy=(float(row.get("center_x", row.get("x", 0.0))), float(row.get("center_y", row.get("y", 0.0)))),
            center_z=float(row.get("center_z", row.get("z", 0.0))),
            radius_m=float(row.get("radius_m", 2.5)),
            summary_text=str(row.get("summary_text") or ""),
            labels=tuple(str(x) for x in (raw_labels or ())),
            source=str(row.get("source") or "camera"),
            visits=max(1, int(row.get("visits", 1))),
            updated_ts=float(row.get("updated_ts", 0.0)),
            snapshot_id=str(row.get("snapshot_id") or ""),
            neighbors=tuple(str(x) for x in (raw_neighbors or ())),
        )


def _merge_labels(existing: tuple[str, ...], incoming: Sequence[str], limit: int = 8) -> tuple[str, ...]:
    merged: list[str] = []
    seen: set[str] = set()
    for raw in (*incoming, *existing):
        lbl = str(raw or "").strip().lower()
        if not lbl or lbl in seen:
            continue
        seen.add(lbl)
        merged.append(lbl)
        if len(merged) >= limit:
            break
    return tuple(merged)


class SemanticPlaceForest:
    """Two-level persistent semantic place hierarchy (level 1 room zone -> level 2 named spot)."""

    def __init__(self) -> None:
        self._nodes: dict[str, PlaceNode] = {}
        self._last_zone_id: str = ""
        self._counters: dict[str, int] = {}

    def clear(self) -> None:
        self._nodes.clear()
        self._last_zone_id = ""
        self._counters.clear()

    def _next_id(self, prefix: str) -> str:
        nxt = self._counters.get(prefix, 0) + 1
        while f"{prefix}:{nxt}" in self._nodes:
            nxt += 1
        self._counters[prefix] = nxt
        return f"{prefix}:{nxt}"

    def _link_neighbor(self, a: PlaceNode, b_id: str) -> None:
        if not b_id or b_id == a.place_id:
            return
        if b_id not in a.neighbors:
            a.neighbors = (*a.neighbors, b_id)
        other = self._nodes.get(b_id)
        if other is not None and a.place_id not in other.neighbors:
            other.neighbors = (*other.neighbors, a.place_id)

    def link_zones(self, zone_id_a: str, zone_id_b: str) -> bool:
        """Bidirectionally connect two existing place nodes without altering traversal history."""
        node_a = self._nodes.get(zone_id_a)
        if node_a is None or zone_id_b not in self._nodes or zone_id_a == zone_id_b:
            return False
        had_edge = zone_id_b in node_a.neighbors
        self._link_neighbor(node_a, zone_id_b)
        return not had_edge

    def upsert_zone(
        self,
        room_label: str,
        center_xy: tuple[float, float],
        labels: Sequence[str],
        *,
        ts: float,
        snapshot_id: str = "",
        center_z: float = 0.0,
        radius_m: float = 2.5,
        summary: str = "",
        source: str = "camera",
        link_last: bool = True,
    ) -> PlaceNode:
        room = _canonical_room(room_label)
        x, y, z = float(center_xy[0]), float(center_xy[1]), float(center_z)
        clean_labels = tuple(dict.fromkeys(str(lbl).strip().lower() for lbl in labels if str(lbl).strip()))

        best: PlaceNode | None = None
        best_dist = float("inf")
        for node in self._nodes.values():
            if node.level != 1 or node.room_label != room:
                continue
            d = math.hypot(node.center_xy[0] - x, node.center_xy[1] - y)
            if d <= max(float(radius_m), float(node.radius_m)) and d < best_dist:
                best = node
                best_dist = d

        if best is None:
            pid = self._next_id(f"room:{room}")
            lbls = clean_labels[:8]
            desc = summary.strip() or (f"{room}: {', '.join(lbls[:4])}" if lbls else room)
            best = PlaceNode(
                place_id=pid,
                parent_place_id="",
                level=1,
                room_label=room,
                name=room,
                center_xy=(x, y),
                center_z=z,
                radius_m=float(radius_m),
                summary_text=desc,
                labels=lbls,
                source=str(source or "camera"),
                visits=1,
                updated_ts=float(ts),
                snapshot_id=str(snapshot_id or ""),
            )
            self._nodes[pid] = best
        else:
            v = best.visits
            best.center_xy = ((best.center_xy[0] * v + x) / (v + 1), (best.center_xy[1] * v + y) / (v + 1))
            best.center_z = (best.center_z * v + z) / (v + 1)
            best.visits = v + 1
            best.labels = _merge_labels(best.labels, clean_labels, limit=8)
            best.updated_ts = max(best.updated_ts, float(ts))
            if snapshot_id:
                best.snapshot_id = snapshot_id
            if summary.strip():
                best.summary_text = summary.strip()
            elif best.labels:
                best.summary_text = f"{room}: {', '.join(best.labels[:4])}"

        if link_last and self._last_zone_id and self._last_zone_id != best.place_id:
            self._link_neighbor(best, self._last_zone_id)
        if link_last:
            self._last_zone_id = best.place_id
        return best

    def remember_spot(
        self,
        name: str,
        center_xy: tuple[float, float],
        *,
        room_label: str = "unknown",
        center_z: float = 0.0,
        summary: str = "",
        source: str = "user_note",
        ts: float = 0.0,
        snapshot_id: str = "",
    ) -> PlaceNode:
        clean_name = str(name or "").strip()
        if not clean_name:
            raise ValueError("place name must not be empty")
        x, y, z = float(center_xy[0]), float(center_xy[1]), float(center_z)
        parent = self._nearest_room(x, y, max_dist=6.0)
        eff_room = _canonical_room(room_label)
        if eff_room == "unknown" and parent is not None:
            eff_room = parent.room_label
        eff_source = str(source or "user_note").strip() or "user_note"

        existing = next(
            (n for n in self._nodes.values() if n.level == 2 and n.name.lower() == clean_name.lower()),
            None,
        )
        if existing is None:
            slug = re.sub(r"[^a-z0-9\u4e00-\u9fff]+", "_", clean_name.lower()).strip("_") or "spot"
            pid = self._next_id(f"spot:{slug}")
            existing = PlaceNode(
                place_id=pid,
                parent_place_id=parent.place_id if parent is not None else "",
                level=2,
                room_label=eff_room,
                name=clean_name,
                center_xy=(x, y),
                center_z=z,
                radius_m=1.2,
                summary_text=summary.strip() or clean_name,
                labels=(),
                source=eff_source,
                visits=1,
                updated_ts=float(ts),
                snapshot_id=str(snapshot_id or ""),
            )
            self._nodes[pid] = existing
        else:
            existing.parent_place_id = parent.place_id if parent is not None else existing.parent_place_id
            existing.room_label = eff_room if eff_room != "unknown" else existing.room_label
            existing.center_xy = (x, y)
            existing.center_z = z
            existing.summary_text = summary.strip() or existing.summary_text
            existing.source = eff_source
            existing.visits += 1
            existing.updated_ts = max(existing.updated_ts, float(ts))
            if snapshot_id:
                existing.snapshot_id = snapshot_id
        return existing

    def _nearest_room(self, x: float, y: float, *, max_dist: float) -> PlaceNode | None:
        best: PlaceNode | None = None
        best_d = float(max_dist)
        for node in self._nodes.values():
            if node.level != 1:
                continue
            d = math.hypot(node.center_xy[0] - x, node.center_xy[1] - y)
            if d <= best_d:
                best = node
                best_d = d
        return best

    def place_at(self, x: float, y: float) -> PlaceNode | None:
        spots: list[tuple[float, PlaceNode]] = []
        rooms: list[tuple[float, PlaceNode]] = []
        for node in self._nodes.values():
            d = math.hypot(node.center_xy[0] - float(x), node.center_xy[1] - float(y))
            if node.level == 2 and d <= min(node.radius_m, 1.5):
                spots.append((d, node))
            elif node.level == 1 and d <= node.radius_m:
                rooms.append((d, node))
        if spots:
            return min(spots, key=lambda pair: pair[0])[1]
        if rooms:
            return min(rooms, key=lambda pair: pair[0])[1]
        return None

    def nearest_place(self, x: float, y: float, *, max_dist_m: float = 5.0) -> PlaceNode | None:
        """Return nearest spot or room within max_dist_m, preferring level-1 zones beyond spot radius."""
        direct = self.place_at(x, y)
        if direct is not None:
            return direct
        limit = max(0.0, float(max_dist_m))
        best_room: tuple[float, PlaceNode] | None = None
        best_spot: tuple[float, PlaceNode] | None = None
        for node in self._nodes.values():
            d = math.hypot(node.center_xy[0] - float(x), node.center_xy[1] - float(y))
            if d > limit:
                continue
            if node.level == 1 and (best_room is None or d < best_room[0]):
                best_room = (d, node)
            elif node.level == 2 and (best_spot is None or d < best_spot[0]):
                best_spot = (d, node)
        if best_room is not None:
            return best_room[1]
        return best_spot[1] if best_spot is not None else None

    def query(
        self,
        text: str = "",
        *,
        room_label: str = "",
        near_xy: tuple[float, float] | None = None,
        limit: int = 8,
    ) -> list[dict[str, Any]]:
        q_raw = str(text or "").strip().lower()
        room_f = _canonical_room(room_label) if room_label else ""
        q_rooms, q_tokens = _room_terms(q_raw)
        if room_f and room_f != "unknown":
            q_rooms.add(room_f)

        scored: list[tuple[float, PlaceNode]] = []
        for node in self._nodes.values():
            if room_f and room_f != "unknown" and node.room_label != room_f:
                continue
            if not q_raw and not q_rooms:
                base = float(node.visits) + (0.5 if node.level == 2 else 0.0)
                if near_xy is not None:
                    base -= 0.05 * math.hypot(node.center_xy[0] - near_xy[0], node.center_xy[1] - near_xy[1])
                scored.append((base, node))
                continue

            score = 0.0
            name_low = node.name.lower()
            room_low = node.room_label.lower()
            if q_raw and name_low == q_raw:
                score += 5.0
            elif q_raw and (q_raw in name_low or (name_low and name_low in q_raw)):
                score += 3.0
            if node.room_label in q_rooms or (room_low and any(tok in room_low for tok in q_tokens)):
                score += 2.5
            summary_low = node.summary_text.lower()
            label_blob = " ".join(node.labels)
            for tok in q_tokens:
                if tok in label_blob:
                    score += 1.5
                elif tok in summary_low:
                    score += 1.0
            if score <= 0.0:
                continue
            score += min(0.5, 0.05 * node.visits)
            if near_xy is not None:
                score -= 0.02 * math.hypot(node.center_xy[0] - near_xy[0], node.center_xy[1] - near_xy[1])
            scored.append((score, node))

        scored.sort(key=lambda pair: (pair[0], pair[1].updated_ts), reverse=True)
        return [node.to_dict() for _, node in scored[: max(1, int(limit))]]

    def freshness_at(self, place_id: str, now_ts: float, *, half_life_s: float = 3600.0) -> float:
        """Compute exponential DejaVenu freshness decay [0, 1] for a remembered place."""
        node = self._nodes.get(place_id)
        if node is None:
            return 0.0
        updated = float(getattr(node, "updated_ts", 0.0) or 0.0)
        if updated <= 0.0:
            return 0.25 if getattr(node, "source", "") == "map_poi" else 0.0
        age_s = max(0.0, float(now_ts) - updated)
        return float(0.5 ** (age_s / max(1.0, float(half_life_s))))

    def reconcile_visit(
        self,
        place_id: str,
        observed_labels: Iterable[str],
        *,
        ts: float,
        cleared_labels: Iterable[str] = (),
    ) -> list[str]:
        """Reconcile a revisit observation into a place node and refresh its timestamp."""
        node = self._nodes.get(place_id)
        if node is None:
            return []
        cleared = {str(lbl).strip().lower() for lbl in cleared_labels if str(lbl).strip()}
        existing = [str(lbl).strip().lower() for lbl in getattr(node, "labels", ()) if str(lbl).strip()]
        merged: list[str] = []
        seen: set[str] = set()
        for lbl in existing:
            if lbl in cleared or lbl in seen:
                continue
            seen.add(lbl)
            merged.append(lbl)
        for raw in observed_labels:
            lbl = str(raw).strip().lower()
            if not lbl or lbl in cleared or lbl in seen:
                continue
            seen.add(lbl)
            merged.append(lbl)
        row = node.to_row()
        row["labels"] = merged
        row["updated_ts"] = max(float(row.get("updated_ts", 0.0) or 0.0), float(ts))
        self._nodes[place_id] = PlaceNode.from_row(row)
        return merged

    def visited_rooms(self) -> list[str]:
        """Return sorted canonical room labels directly observed outside static map seeding."""
        return sorted({
            node.room_label
            for node in self._nodes.values()
            if node.level == 1
            and node.room_label not in {"", "unknown"}
            and (node.source != "map_poi" or node.updated_ts > 0.0)
        })

    def unvisited_rooms(self) -> list[str]:
        """Return sorted room labels seeded as prior knowledge without any camera visit yet."""
        visited = set(self.visited_rooms())
        return sorted({
            node.room_label
            for node in self._nodes.values()
            if node.level == 1
            and node.room_label not in {"", "unknown"}
            and node.room_label not in visited
            and node.source == "map_poi"
            and node.updated_ts <= 0.0
        })

    def to_rows(self) -> list[dict[str, Any]]:
        return [node.to_row() for node in self._nodes.values()]

    def load_rows(self, rows: Iterable[Mapping[str, Any]]) -> None:
        for row in rows:
            node = PlaceNode.from_row(row)
            self._nodes[node.place_id] = node
            prefix, _, tail = node.place_id.rpartition(":")
            if prefix and tail.isdigit():
                self._counters[prefix] = max(self._counters.get(prefix, 0), int(tail))


PlaceForest = SemanticPlaceForest
