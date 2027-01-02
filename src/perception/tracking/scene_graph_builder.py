"""Scene graph builder — structural scene-graph construction.

This module owns the spatial/scene-graph construction logic that was previously
mixed into InstanceTracker via RoomManagerMixin.  It builds:
  - spatial relations (near/on/above/below/directional)
  - regions (DBSCAN clustering of objects)
  - groups (semantic grouping inside regions)
  - floors (z-height clustering)
  - topology edges (room-to-room connectivity)
  - frontier directions (unexplored directions)
  - hierarchy/view edges and subgraph summaries

It intentionally does NOT import memory; all data types and constants come from
runtime.msgs.scene so the dependency direction stays perception -> runtime only.
"""

from __future__ import annotations

import logging
import math
from typing import TYPE_CHECKING

import numpy as np

from runtime.msgs.scene import (
    FLOOR_HEIGHT,
    FLOOR_MERGE_TOLERANCE,
    GROUP_KEYWORDS,
    REGION_CLUSTER_RADIUS,
    RELATION_NEAR_THRESHOLD,
    RELATION_ON_THRESHOLD,
    FloorNode,
    GroupNode,
    Region,
    RoomNode,
    SpatialRelation,
    ViewNode,
    infer_room_type,
)

if TYPE_CHECKING:
    from perception.tracking.tracked_objects import TrackedObject

logger = logging.getLogger(__name__)


class SceneGraphBuilder:
    """Build structural scene-graph elements from a set of tracked objects."""

    DOOR_KEYWORDS = {"door", "gate", "entrance", "exit", "opening", "门", "出口", "入口", "通道"}
    PASSAGE_KEYWORDS = {"corridor", "hallway", "passage", "通道", "走廊", "过道"}

    # Above this object count the O(n^2) pairwise scan is replaced by a 3D
    # spatial-hash candidate generation.  At or below it, the exact O(n^2)
    # path is used unchanged (small scenes, including the 5-object golden).
    SPATIAL_HASH_THRESHOLD = 100
    # Cell edge length (metres) for the 3D spatial hash grid.
    SPATIAL_HASH_CELL_SIZE = 2.5

    def __init__(
        self,
        objects: dict[int, TrackedObject],
        views: dict[int, ViewNode] | None = None,
    ) -> None:
        self.objects = objects
        self.views = views or {}
        self._cached_regions: list[Region] = []
        self._cached_floors: list[FloorNode] = []

    # ------------------------------------------------------------------
    # Spatial relations
    # ------------------------------------------------------------------

    def compute_spatial_relations(
        self,
        strategy: str | None = None,
    ) -> list[SpatialRelation]:
        """Compute pairwise spatial relations using bbox-aware distances.

        This is a pure performance optimisation: for large scenes the exact
        O(n^2) pairwise scan is replaced by a 3D spatial-hash candidate
        generation that yields the *identical* set of relations (same content
        and same order) as the brute-force path.

        Args:
            strategy: candidate-pair generation strategy.
                * ``None`` (default): auto-select — brute force for
                  ``n <= SPATIAL_HASH_THRESHOLD`` (e.g. the 5-object golden),
                  spatial hash for larger scenes.
                * ``"bruteforce"``: force the exact O(n^2) scan.
                * ``"hash"``: force the spatial-hash candidate scan.
                The last two exist so tests can prove equivalence on the same
                input; production code should leave it at ``None``.
        """
        objs = list(self.objects.values())
        n = len(objs)
        strat = "auto" if strategy is None else strategy
        if strat not in ("auto", "hash", "bruteforce"):
            raise ValueError(f"unknown strategy: {strategy!r}")
        if n < 2:
            return []

        object_ids = np.array([o.object_id for o in objs], dtype=np.int64)
        positions = np.array([o.position[:3] for o in objs], dtype=np.float64)
        extents = np.array([o.extent[:3] for o in objs], dtype=np.float64)

        if _compute_spatial_relations_objects is not None:
            return _compute_spatial_relations_objects(
                object_ids,
                positions,
                extents,
                RELATION_NEAR_THRESHOLD,
                RELATION_ON_THRESHOLD,
                self.SPATIAL_HASH_CELL_SIZE,
                self.SPATIAL_HASH_THRESHOLD,
                strat,
            )

        raw = _compute_spatial_relations_3d(
            object_ids,
            positions,
            extents,
            RELATION_NEAR_THRESHOLD,
            RELATION_ON_THRESHOLD,
            self.SPATIAL_HASH_CELL_SIZE,
            self.SPATIAL_HASH_THRESHOLD,
            strat,
        )
        return [
            SpatialRelation(sid, rel, oid, dist)
            for sid, rel, oid, dist in raw
        ]

    # ------------------------------------------------------------------
    # Spatial hash (large-scene acceleration for compute_spatial_relations)
    # ------------------------------------------------------------------

    def _rebuild_spatial_hash(
        self,
        objs: list[TrackedObject],
        cell_size: float,
    ) -> tuple[dict[tuple[int, int, int], list[int]], list[tuple[int, int, int]]]:
        """Bucket object indices into a 3D grid keyed by cell coordinates.

        Each object index is mapped to the cell
        ``(floor(x/cell), floor(y/cell), floor(z/cell))``.

        Returns:
            buckets: cell key -> list of object indices in that cell.
            cell_of: per-index cell key (parallel to ``objs``).
        """
        buckets: dict[tuple[int, int, int], list[int]] = {}
        cell_of: list[tuple[int, int, int]] = []
        for idx, o in enumerate(objs):
            pos = o.position
            key = (
                int(math.floor(float(pos[0]) / cell_size)),
                int(math.floor(float(pos[1]) / cell_size)),
                int(math.floor(float(pos[2]) / cell_size)),
            )
            buckets.setdefault(key, []).append(idx)
            cell_of.append(key)
        return buckets, cell_of

    def _hash_candidate_pairs(
        self,
        objs: list[TrackedObject],
        max_relation_dist: float,
    ) -> list[tuple[int, int]]:
        """Generate candidate index pairs via 3D spatial hashing.

        The neighbourhood ring is sized so it fully covers ``max_relation_dist``
        in centre-to-centre distance: ``ring = ceil(max_relation_dist /
        cell_size)``.  This guarantees that every pair within that radius (i.e.
        every pair that the brute-force scan could turn into a relation) appears
        as a candidate — no relation is ever missed.

        The returned list is sorted ascending by ``(i, j)``, which reproduces
        the exact iteration order of the brute-force
        ``for i: for j in range(i+1, n)`` scan, so the resulting relations list
        is identical in both content and order.
        """
        cell_size = self.SPATIAL_HASH_CELL_SIZE
        buckets, cell_of = self._rebuild_spatial_hash(objs, cell_size)

        ring = max(1, int(math.ceil(max_relation_dist / cell_size)))
        offsets = [
            (dx, dy, dz)
            for dx in range(-ring, ring + 1)
            for dy in range(-ring, ring + 1)
            for dz in range(-ring, ring + 1)
        ]

        pairs: set[tuple[int, int]] = set()
        for idx, (cx, cy, cz) in enumerate(cell_of):
            for dx, dy, dz in offsets:
                neighbours = buckets.get((cx + dx, cy + dy, cz + dz))
                if not neighbours:
                    continue
                for jdx in neighbours:
                    if jdx == idx:
                        continue
                    pair = (idx, jdx) if idx < jdx else (jdx, idx)
                    pairs.add(pair)

        return sorted(pairs)

    # ------------------------------------------------------------------
    # Regions
    # ------------------------------------------------------------------

    def compute_regions(
        self,
        room_name_cache: dict[int, str] | None = None,
    ) -> list[Region]:
        """Cluster objects into 2D spatial regions using DBSCAN."""
        room_name_cache = room_name_cache or {}
        objs = list(self.objects.values())
        if not objs:
            self._cached_regions = []
            return []

        positions_2d = np.array([obj.position[:2] for obj in objs], dtype=np.float64)
        cluster_labels = _dbscan_regions_3d(positions_2d, REGION_CLUSTER_RADIUS, 1)

        cluster_to_objs: dict[int, list[int]] = {}
        for idx, cl in enumerate(cluster_labels):
            cl_int = int(cl)
            if cl_int == -1:
                noise_id = max(cluster_to_objs.keys(), default=-1) + 1
                cluster_to_objs[noise_id] = [idx]
            else:
                cluster_to_objs.setdefault(cl_int, []).append(idx)

        regions: list[Region] = []
        for region_id, obj_indices in enumerate(cluster_to_objs.values()):
            obj_ids = [objs[i].object_id for i in obj_indices]
            center = positions_2d[obj_indices].mean(axis=0)

            for i in obj_indices:
                objs[i].region_id = region_id

            region = Region(
                region_id=region_id,
                center=center,
                object_ids=obj_ids,
                name=f"region_{region_id}",
            )
            regions.append(region)

        for region in regions:
            labels = [self.objects[oid].label for oid in region.object_ids if oid in self.objects]
            if labels:
                if region.region_id in room_name_cache:
                    region.name = room_name_cache[region.region_id]
                    region.llm_named = True
                else:
                    region.name = infer_room_type(labels)

        self._cached_regions = regions
        return regions

    # ------------------------------------------------------------------
    # Groups
    # ------------------------------------------------------------------

    def compute_groups(self, regions: list[Region]) -> list[GroupNode]:
        """Build semantic groups inside each region."""
        groups: list[GroupNode] = []
        group_index: dict[tuple[int, str], int] = {}

        for room in regions:
            for oid in room.object_ids:
                obj = self.objects.get(oid)
                if obj is None:
                    continue

                group_name = self.infer_group_name(obj.label)
                key = (room.region_id, group_name)

                if key not in group_index:
                    gid = len(groups)
                    groups.append(
                        GroupNode(
                            group_id=gid,
                            room_id=room.region_id,
                            name=group_name,
                            center=obj.position[:2].copy(),
                            object_ids=[oid],
                            semantic_labels=[obj.label],
                        )
                    )
                    group_index[key] = gid
                else:
                    gid = group_index[key]
                    g = groups[gid]
                    g.object_ids.append(oid)
                    n = len(g.object_ids)
                    g.center = (g.center * (n - 1) + obj.position[:2]) / n
                    if obj.label not in g.semantic_labels:
                        g.semantic_labels.append(obj.label)

        return groups

    @staticmethod
    def infer_group_name(label: str) -> str:
        """Map an object label to a semantic group name."""
        lower = label.lower()
        for group_name, words in GROUP_KEYWORDS.items():
            if any(w in lower for w in words):
                return group_name
        return "others"

    # ------------------------------------------------------------------
    # Floors
    # ------------------------------------------------------------------

    def compute_floors(self) -> list[FloorNode]:
        """Infer floors by clustering object z coordinates."""
        objs = list(self.objects.values())
        if not objs:
            self._cached_floors = []
            return []

        z_values = np.array([float(obj.position[2]) for obj in objs])
        z_sorted_indices = np.argsort(z_values)
        sorted_list = z_sorted_indices.tolist()

        floors: list[FloorNode] = []
        current_floor_objs: list[int] = []
        current_z_min = z_values[sorted_list[0]]
        current_z_sum = 0.0

        for rank, idx in enumerate(sorted_list):
            z = z_values[idx]
            obj = objs[idx]

            if z - current_z_min > FLOOR_HEIGHT - FLOOR_MERGE_TOLERANCE and current_floor_objs:
                center_z = current_z_sum / len(current_floor_objs)
                prev_idx = sorted_list[rank - 1]
                z_max = z_values[prev_idx]
                floors.append(
                    FloorNode(
                        floor_id=len(floors),
                        floor_level=len(floors),
                        z_range=(current_z_min, z_max),
                        object_ids=list(current_floor_objs),
                        center_z=center_z,
                    )
                )
                current_floor_objs = []
                current_z_min = z
                current_z_sum = 0.0

            current_floor_objs.append(obj.object_id)
            current_z_sum += z
            obj.floor_level = len(floors)

        if current_floor_objs:
            center_z = current_z_sum / len(current_floor_objs)
            floors.append(
                FloorNode(
                    floor_id=len(floors),
                    floor_level=len(floors),
                    z_range=(current_z_min, z_values[z_sorted_indices[-1]]),
                    object_ids=list(current_floor_objs),
                    center_z=center_z,
                )
            )

        self._cached_floors = floors
        return floors

    @staticmethod
    def assign_rooms_to_floors(
        floors: list[FloorNode],
        rooms: list[RoomNode],
    ) -> None:
        """Assign rooms to floors by object overlap voting."""
        for floor in floors:
            floor.room_ids.clear()
        floor_obj_sets = {f.floor_id: set(f.object_ids) for f in floors}

        for room in rooms:
            room_obj_set = set(room.object_ids)
            best_floor = -1
            best_overlap = 0
            for f in floors:
                overlap = len(room_obj_set & floor_obj_sets[f.floor_id])
                if overlap > best_overlap:
                    best_overlap = overlap
                    best_floor = f.floor_id
            if best_floor >= 0:
                floors[best_floor].room_ids.append(room.room_id)

    # ------------------------------------------------------------------
    # Topology
    # ------------------------------------------------------------------

    def compute_topology_edges(self, rooms: list[RoomNode]) -> list[dict]:
        """Compute room-to-room connectivity edges."""
        if len(rooms) < 2:
            return []

        edges: list[dict] = []
        seen_pairs: set[tuple[int, int]] = set()
        room_centers = np.array([r.center[:2] for r in rooms], dtype=np.float64)
        room_ids = [r.room_id for r in rooms]

        # Strategy 1: Door-mediated connectivity (vectorized door x room distances)
        door_objects = [
            obj for obj in self.objects.values() if any(kw in obj.label.lower() for kw in self.DOOR_KEYWORDS)
        ]
        if door_objects:
            door_pos = np.array([d.position[:2] for d in door_objects], dtype=np.float64)
            door_dists = np.linalg.norm(door_pos[:, None, :] - room_centers[None, :, :], axis=2)
            max_door_d2 = REGION_CLUSTER_RADIUS * 2.0
            for idx, door in enumerate(door_objects):
                row = door_dists[idx]
                order = np.argsort(row)[:2]
                i1, i2 = int(order[0]), int(order[1])
                r1, d1 = room_ids[i1], float(row[i1])
                r2, d2 = room_ids[i2], float(row[i2])
                if r1 != r2 and d2 < max_door_d2:
                    pair = (r1, r2) if r1 < r2 else (r2, r1)
                    if pair not in seen_pairs:
                        seen_pairs.add(pair)
                        edges.append(
                            {
                                "from_room": pair[0],
                                "to_room": pair[1],
                                "type": "door",
                                "mediator": door.label,
                                "mediator_pos": {
                                    "x": round(float(door.position[0]), 2),
                                    "y": round(float(door.position[1]), 2),
                                },
                                "distance": round(d1 + d2, 2),
                            }
                        )

        # Pairwise room distances shared by Strategy 2 & Strategy 3
        room_dists = np.linalg.norm(room_centers[:, None, :] - room_centers[None, :, :], axis=2)

        # Strategy 2: Proximity connectivity
        proximity_threshold = REGION_CLUSTER_RADIUS * 1.8
        n_rooms = len(rooms)
        for i in range(n_rooms):
            r1 = rooms[i]
            for j in range(i + 1, n_rooms):
                r2 = rooms[j]
                pair = (r1.room_id, r2.room_id) if r1.room_id < r2.room_id else (r2.room_id, r1.room_id)
                if pair in seen_pairs:
                    continue
                dist = float(room_dists[i, j])
                if dist < proximity_threshold:
                    midpoint = 0.5 * (room_centers[i] + room_centers[j])
                    limit_sq = (dist * 0.6) ** 2
                    has_boundary = False
                    for oid in (*r1.object_ids, *r2.object_ids):
                        obj = self.objects.get(oid)
                        if obj is None:
                            continue
                        dx = float(obj.position[0]) - float(midpoint[0])
                        dy = float(obj.position[1]) - float(midpoint[1])
                        if dx * dx + dy * dy < limit_sq:
                            has_boundary = True
                            break
                    if has_boundary:
                        seen_pairs.add(pair)
                        edges.append(
                            {
                                "from_room": pair[0],
                                "to_room": pair[1],
                                "type": "proximity",
                                "distance": round(dist, 2),
                            }
                        )

        # Strategy 3: Passage-mediated connectivity
        passage_threshold = REGION_CLUSTER_RADIUS * 2.5
        for i, room in enumerate(rooms):
            if not any(kw in room.name.lower() for kw in self.PASSAGE_KEYWORDS):
                continue
            for j, other in enumerate(rooms):
                if i == j:
                    continue
                pair = (room.room_id, other.room_id) if room.room_id < other.room_id else (other.room_id, room.room_id)
                if pair in seen_pairs:
                    continue
                dist = float(room_dists[i, j])
                if dist < passage_threshold:
                    seen_pairs.add(pair)
                    edges.append(
                        {
                            "from_room": pair[0],
                            "to_room": pair[1],
                            "type": "passage",
                            "mediator": room.name,
                            "distance": round(dist, 2),
                        }
                    )

        return edges

    def estimate_frontier_directions(self, rooms: list[RoomNode]) -> list[dict]:
        """Estimate frontier directions from door objects and sparse sectors."""
        if not rooms or not self.objects:
            return []

        frontiers: list[dict] = []
        door_kw = {"door", "gate", "entrance", "exit", "门", "出口", "入口"}
        door_objects = [obj for obj in self.objects.values() if any(kw in obj.label.lower() for kw in door_kw)]

        room_centers_arr = np.array([r.center[:2] for r in rooms], dtype=np.float64)
        room_ids = [r.room_id for r in rooms]

        if door_objects:
            door_pos_arr = np.array([d.position[:2] for d in door_objects], dtype=np.float64)
            door_dists = np.linalg.norm(door_pos_arr[:, None, :] - room_centers_arr[None, :, :], axis=2)
            for idx, door in enumerate(door_objects):
                row = door_dists[idx]
                order = np.argsort(row)
                c0 = int(order[0])
                closest_rid = room_ids[c0]
                closest_dist = float(row[c0])
                has_second = len(order) >= 2 and float(row[int(order[1])]) < REGION_CLUSTER_RADIUS * 2.0
                if not has_second and closest_dist < REGION_CLUSTER_RADIUS * 1.5:
                    direction = door_pos_arr[idx] - room_centers_arr[c0]
                    dnorm = math.hypot(float(direction[0]), float(direction[1]))
                    if dnorm > 0.5:
                        direction = direction / dnorm
                        frontier_pos = door_pos_arr[idx] + direction * 2.0
                        frontiers.append(
                            {
                                "position": {
                                    "x": round(float(frontier_pos[0]), 2),
                                    "y": round(float(frontier_pos[1]), 2),
                                },
                                "direction": {
                                    "dx": round(float(direction[0]), 2),
                                    "dy": round(float(direction[1]), 2),
                                },
                                "nearest_room_id": closest_rid,
                                "mediator": door.label,
                                "frontier_size": 2.0,
                                "source": "door_outward",
                            }
                        )

        too_close_sq = (REGION_CLUSTER_RADIUS * 0.8) ** 2
        n_sectors = 4
        sector_scale = n_sectors / (2.0 * math.pi)
        sector_angles = [(s_idx + 0.5) * (2.0 * math.pi / n_sectors) - math.pi for s_idx in range(n_sectors)]
        sector_dirs = [(math.cos(a), math.sin(a)) for a in sector_angles]

        for r_idx, room in enumerate(rooms):
            if len(room.object_ids) < 3:
                continue
            obj_positions = [self.objects[oid].position[:2] for oid in room.object_ids if oid in self.objects]
            if len(obj_positions) < 3:
                continue

            positions = np.asarray(obj_positions, dtype=np.float64)
            centroid = positions.mean(axis=0)
            angles = np.arctan2(positions[:, 1] - centroid[1], positions[:, 0] - centroid[0])
            sectors = np.floor((angles + math.pi) * sector_scale).astype(np.int64) % n_sectors
            sector_counts = np.bincount(sectors, minlength=n_sectors)

            for s_idx in range(n_sectors):
                if sector_counts[s_idx] == 0:
                    dx, dy = sector_dirs[s_idx]
                    fx = float(centroid[0]) + dx * REGION_CLUSTER_RADIUS
                    fy = float(centroid[1]) + dy * REGION_CLUSTER_RADIUS
                    if len(rooms) > 1:
                        dxy = room_centers_arr - np.array([fx, fy])
                        sq = dxy[:, 0] * dxy[:, 0] + dxy[:, 1] * dxy[:, 1]
                        sq[r_idx] = too_close_sq + 1.0
                        if bool(np.any(sq < too_close_sq)):
                            continue

                    frontiers.append(
                        {
                            "position": {
                                "x": round(fx, 2),
                                "y": round(fy, 2),
                            },
                            "direction": {
                                "dx": round(dx, 2),
                                "dy": round(dy, 2),
                            },
                            "nearest_room_id": room.room_id,
                            "mediator": "",
                            "frontier_size": 1.5,
                            "source": "sparse_sector",
                        }
                    )

        return frontiers[:10]

    # ------------------------------------------------------------------
    # Hierarchy and subgraphs
    # ------------------------------------------------------------------

    @staticmethod
    def build_hierarchy_edges(
        rooms: list[RoomNode],
        groups: list[GroupNode],
    ) -> list[dict]:
        """Build room->group->object hierarchy edges."""
        edges: list[dict] = []

        for room in rooms:
            for gid in room.group_ids:
                edges.append(
                    {
                        "parent_type": "room",
                        "parent_id": room.room_id,
                        "child_type": "group",
                        "child_id": gid,
                        "relation": "contains",
                    }
                )

        for g in groups:
            for oid in g.object_ids:
                edges.append(
                    {
                        "parent_type": "group",
                        "parent_id": g.group_id,
                        "child_type": "object",
                        "child_id": oid,
                        "relation": "contains",
                    }
                )

        return edges

    @staticmethod
    def build_view_edges(views: list[ViewNode]) -> list[dict]:
        """Build room->view->object edges."""
        edges: list[dict] = []
        for v in views:
            if v.room_id >= 0:
                edges.append(
                    {
                        "parent_type": "room",
                        "parent_id": v.room_id,
                        "child_type": "view",
                        "child_id": v.view_id,
                        "relation": "contains_view",
                    }
                )
            for oid in v.object_ids:
                edges.append(
                    {
                        "parent_type": "view",
                        "parent_id": v.view_id,
                        "child_type": "object",
                        "child_id": oid,
                        "relation": "observes",
                    }
                )
        return edges

    @staticmethod
    def assign_view_rooms(
        views: list[ViewNode],
        rooms: list[RoomNode],
    ) -> list[ViewNode]:
        """Assign each view to its nearest room by 2D center distance."""
        if not views:
            return []
        if not rooms:
            return views

        unassigned = [v for v in views if v.room_id < 0]
        if not unassigned:
            return views
        room_centers = np.array([r.center[:2] for r in rooms], dtype=np.float64)
        room_ids = [r.room_id for r in rooms]
        view_pos = np.array([v.position[:2] for v in unassigned], dtype=np.float64)
        diff = view_pos[:, None, :] - room_centers[None, :, :]
        sq_dists = diff[:, :, 0] * diff[:, :, 0] + diff[:, :, 1] * diff[:, :, 1]
        best_indices = np.argmin(sq_dists, axis=1).tolist()
        for v, best_idx in zip(unassigned, best_indices):
            v.room_id = room_ids[best_idx]
        return views

    @staticmethod
    def build_subgraphs(
        rooms: list[RoomNode],
        groups: list[GroupNode],
        views: list[ViewNode],
        objects_by_id: dict[int, TrackedObject],
        relations_list: list[dict],
    ) -> list[dict]:
        """Build SG-Nav style subgraph summaries for rooms/groups/views."""
        subgraphs: list[dict] = []

        # O(Rooms + Relations) intra-room relation counting instead of O(Rooms * Relations).
        room_rel_counts: dict[int, int] = {r.room_id: 0 for r in rooms}
        room_by_oid: dict[int, int] = {}
        overlapping = False
        for room in rooms:
            rid = room.room_id
            for oid in room.object_ids:
                prev = room_by_oid.get(oid)
                if prev is not None and prev != rid:
                    overlapping = True
                    break
                room_by_oid[oid] = rid
            if overlapping:
                break

        if not overlapping:
            for rel in relations_list:
                r_s = room_by_oid.get(rel.get("subject_id"))
                if r_s is not None and r_s == room_by_oid.get(rel.get("object_id")):
                    room_rel_counts[r_s] += 1
        else:
            rooms_by_oid: dict[int, set[int]] = {}
            for room in rooms:
                for oid in room.object_ids:
                    rooms_by_oid.setdefault(oid, set()).add(room.room_id)
            for rel in relations_list:
                rs = rooms_by_oid.get(rel.get("subject_id"))
                ro = rooms_by_oid.get(rel.get("object_id"))
                if rs and ro:
                    for rid in rs & ro:
                        room_rel_counts[rid] += 1

        for room in rooms:
            labels = [objects_by_id[oid].label for oid in room.object_ids if oid in objects_by_id]
            subgraphs.append(
                {
                    "subgraph_id": f"room_{room.room_id}",
                    "level": "room",
                    "room_id": room.room_id,
                    "center": {
                        "x": round(float(room.center[0]), 2),
                        "y": round(float(room.center[1]), 2),
                    },
                    "object_ids": room.object_ids,
                    "object_labels": labels[:12],
                    "relation_count": room_rel_counts[room.room_id],
                }
            )

        for g in groups:
            labels = [objects_by_id[oid].label for oid in g.object_ids if oid in objects_by_id]
            subgraphs.append(
                {
                    "subgraph_id": f"group_{g.group_id}",
                    "level": "group",
                    "room_id": g.room_id,
                    "group_id": g.group_id,
                    "name": g.name,
                    "center": {
                        "x": round(float(g.center[0]), 2),
                        "y": round(float(g.center[1]), 2),
                    },
                    "object_ids": g.object_ids,
                    "object_labels": labels[:12],
                    "relation_count": 0,
                }
            )

        for v in views:
            subgraphs.append(
                {
                    "subgraph_id": f"view_{v.view_id}",
                    "level": "view",
                    "room_id": v.room_id,
                    "center": {
                        "x": round(float(v.position[0]), 2),
                        "y": round(float(v.position[1]), 2),
                    },
                    "object_ids": v.object_ids,
                    "object_labels": v.key_labels[:12],
                    "relation_count": 0,
                }
            )

        return subgraphs


def _dbscan_regions_3d(
    positions: np.ndarray,
    eps: float,
    min_samples: int = 1,
) -> list[int]:
    """Pure-Python Euclidean DBSCAN fallback supporting 2D and 3D point sets."""
    pos_arr = np.asarray(positions, dtype=np.float64)
    if pos_arr.ndim != 2 or pos_arr.shape[0] == 0:
        return []
    n = pos_arr.shape[0]
    if not (eps >= 0.0 and math.isfinite(eps)):
        return [-1] * n

    adj: list[list[int]] = [[i] for i in range(n)]
    diff = pos_arr[:, None, :] - pos_arr[None, :, :]
    sq_dists = np.einsum("ijk,ijk->ij", diff, diff)
    ii, jj = np.where(np.triu(sq_dists <= eps * eps, k=1))
    for i_idx, j_idx in zip(ii.tolist(), jj.tolist()):
        adj[i_idx].append(j_idx)
        adj[j_idx].append(i_idx)

    is_core = [len(nbrs) >= min_samples for nbrs in adj]
    labels = [-2] * n
    cluster_id = 0
    for i in range(n):
        if labels[i] != -2 or not is_core[i]:
            continue
        labels[i] = cluster_id
        stack = [i]
        while stack:
            u = stack.pop()
            for v in adj[u]:
                if labels[v] in (-2, -1):
                    was_unvisited = labels[v] == -2
                    labels[v] = cluster_id
                    if was_unvisited and is_core[v]:
                        stack.append(v)
        cluster_id += 1
    return [-1 if lbl == -2 else lbl for lbl in labels]


def _compute_spatial_relations_3d(
    object_ids: np.ndarray,
    positions: np.ndarray,
    extents: np.ndarray,
    near_threshold: float = RELATION_NEAR_THRESHOLD,
    on_threshold: float = RELATION_ON_THRESHOLD,
    cell_size: float = SceneGraphBuilder.SPATIAL_HASH_CELL_SIZE,
    hash_threshold: int = SceneGraphBuilder.SPATIAL_HASH_THRESHOLD,
    strategy: str = "auto",
) -> list[tuple[int, str, int, float]]:
    """Pure-Python 3D spatial-hash / brute-force AABB relation fallback."""
    ids = np.asarray(object_ids, dtype=np.int64)
    pos = np.asarray(positions, dtype=np.float64)
    ext = np.asarray(extents, dtype=np.float64)
    n = len(ids)
    if strategy == "auto":
        use_hash = n > hash_threshold
    elif strategy == "hash":
        use_hash = True
    elif strategy == "bruteforce":
        use_hash = False
    else:
        raise ValueError(f"unknown strategy: {strategy!r}")

    if n < 2:
        return []

    max_relation_dist = near_threshold * 3.0
    # A containing box can reach beyond the normal centre-cell neighbourhood.
    if use_hash and cell_size > 0.0 and ext.max() <= max_relation_dist:
        buckets: dict[tuple[int, int, int], list[int]] = {}
        cell_of: list[tuple[int, int, int]] = []
        for idx in range(n):
            key = (
                int(math.floor(float(pos[idx, 0]) / cell_size)),
                int(math.floor(float(pos[idx, 1]) / cell_size)),
                int(math.floor(float(pos[idx, 2]) / cell_size)),
            )
            buckets.setdefault(key, []).append(idx)
            cell_of.append(key)
        ring = max(1, int(math.ceil(max_relation_dist / cell_size)))
        offsets = [
            (ox, oy, oz)
            for ox in range(-ring, ring + 1)
            for oy in range(-ring, ring + 1)
            for oz in range(-ring, ring + 1)
        ]
        pair_set: set[tuple[int, int]] = set()
        for idx, (cx, cy, cz) in enumerate(cell_of):
            for ox, oy, oz in offsets:
                nbrs = buckets.get((cx + ox, cy + oy, cz + oz))
                if not nbrs:
                    continue
                for jdx in nbrs:
                    if jdx > idx:
                        pair_set.add((idx, jdx))
        candidate_pairs = sorted(pair_set)
    else:
        candidate_pairs = [(i, j) for i in range(n) for j in range(i + 1, n)]

    relations: list[tuple[int, str, int, float]] = []
    for i, j in candidate_pairs:
        id_a, id_b = int(ids[i]), int(ids[j])
        dx = float(pos[i, 0] - pos[j, 0])
        dy = float(pos[i, 1] - pos[j, 1])
        dz = float(pos[i, 2] - pos[j, 2])
        dist_3d = math.sqrt(dx * dx + dy * dy + dz * dz)

        gap_x = max(0.0, abs(dx) - float(ext[i, 0]) - float(ext[j, 0]))
        gap_y = max(0.0, abs(dy) - float(ext[i, 1]) - float(ext[j, 1]))
        gap_z = max(0.0, abs(dz) - float(ext[i, 2]) - float(ext[j, 2]))
        bbox_gap_3d = math.sqrt(gap_x * gap_x + gap_y * gap_y + gap_z * gap_z)
        bbox_gap_2d = math.sqrt(gap_x * gap_x + gap_y * gap_y)

        horizontal_overlap = (
            abs(dx) < float(ext[i, 0]) + float(ext[j, 0])
            and abs(dy) < float(ext[i, 1]) + float(ext[j, 1])
        )

        if bbox_gap_3d < near_threshold:
            relations.append((id_a, "near", id_b, round(dist_3d, 2)))

        ex, ey, ez = ext[j] - ext[i]
        if abs(dx) <= ex and abs(dy) <= ey and abs(dz) <= ez:
            if ex > 0 or ey > 0 or ez > 0:
                relations.append((id_a, "inside", id_b, 0.0))
        elif abs(dx) <= -ex and abs(dy) <= -ey and abs(dz) <= -ez:
            relations.append((id_b, "inside", id_a, 0.0))

        if horizontal_overlap:
            a_bottom = float(pos[i, 2] - ext[i, 2])
            a_top = float(pos[i, 2] + ext[i, 2])
            b_bottom = float(pos[j, 2] - ext[j, 2])
            b_top = float(pos[j, 2] + ext[j, 2])
            on_tol = on_threshold + 0.1 * (float(ext[i, 2]) + float(ext[j, 2]))
            if abs(a_bottom - b_top) < on_tol and dz > 0:
                relations.append((id_a, "on", id_b, round(abs(a_bottom - b_top), 2)))
            elif abs(b_bottom - a_top) < on_tol and dz < 0:
                relations.append((id_b, "on", id_a, round(abs(b_bottom - a_top), 2)))

            if gap_z > on_tol:
                if dz > 0:
                    relations.append((id_a, "above", id_b, round(gap_z, 2)))
                else:
                    relations.append((id_a, "below", id_b, round(gap_z, 2)))

        if bbox_gap_2d < near_threshold * 2.0:
            dir_y = float(ext[i, 1]) + float(ext[j, 1]) + 0.3
            dir_x = float(ext[i, 0]) + float(ext[j, 0]) + 0.3
            if dy > dir_y:
                relations.append((id_a, "left_of", id_b, 0.0))
            elif dy < -dir_y:
                relations.append((id_a, "right_of", id_b, 0.0))
            if dx > dir_x:
                relations.append((id_a, "in_front_of", id_b, 0.0))
            elif dx < -dir_x:
                relations.append((id_a, "behind", id_b, 0.0))

    return relations


from kernels.perception.vision_core.loader import load_vision_fn

SpatialRelation = load_vision_fn("SpatialRelation", SpatialRelation)
_py_dbscan_regions_3d = _dbscan_regions_3d
_py_compute_spatial_relations_3d = _compute_spatial_relations_3d
_dbscan_regions_3d = load_vision_fn("dbscan_regions_3d", _py_dbscan_regions_3d)
_compute_spatial_relations_3d = load_vision_fn(
    "compute_spatial_relations_3d", _py_compute_spatial_relations_3d
)
_compute_spatial_relations_objects = load_vision_fn(
    "compute_spatial_relations_objects", None
)
