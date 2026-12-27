"""Lightweight online 3D semantic landmark graph, snapshot store, and room priors."""

from __future__ import annotations

import base64
import json
import math
import time
import uuid
from bisect import bisect_right
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import asdict
from itertools import pairwise
from pathlib import Path
from typing import Any

import cv2

from decision.semantic_navigation import _rust_kernels as _rk
from decision.semantic_navigation.active_viewpoints import (
    MemorySiteHint,
    estimate_mark_normal,
    propose_inspection_views,
    score_frontiers_with_memory,
)
from decision.semantic_navigation.evidence_store import (
    _ROOM_NAMES,
    _ROOM_PRIOR_ALIASES,
    _ROOM_WEIGHTS,
    _RUST_ROOM_NAMES,
    _RUST_ROOM_WEIGHTS,
    _RUST_SYNONYMS,
    _RUST_TARGET_AFFINITIES,
    _SUPPORT_LABELS,
    _TARGET_ROOM_AFFINITY,
    _TARGET_SYNONYMS,
    MIN_CONFIRMED_HITS,
    FrameObject,
    LandmarkNode,
    ObjectReference,
    ViewSnapshot,
    VisitedNode,
    _history_sheet,
    _label_matches_norm,
    _label_matches_query,
    _local_cue_similarity,
    _match_target_key,
    _match_target_key_cached,
    _query_colour,
    _region_crop_bgr,
    _region_extent,
)
from decision.semantic_navigation.metacognition import MetacognitiveMonitor
from decision.semantic_navigation.object_memory import (
    appearance_cue_from_event,
    apply_view_to_relations,
    assess_site_pair,
    build_relation_graph,
    co_visible_distractor_sim,
    select_site_gallery,
)
from decision.semantic_navigation.observation import ObjectTarget
from decision.semantic_navigation.query import parse_relation_filter
from decision.semantic_navigation.route_review import select_uniform_history
from decision.semantic_navigation.search_index import (
    compute_location_history,
    compute_support_visit_stats,
    rank_memory_frontiers,
    rank_region_candidates,
    relation_matched_sites,
    resolve_target_candidates,
)
from memory.spatial.episodic import SiteEvent, compare_sites, in_time_range, summarize_episode
from memory.spatial.identity import (
    AppearanceCue,
    SitePrototypeBank,
    assess_site_identity,
    best_gallery_patch_match,
    bhattacharyya_sim,
    depth_foreground_mask,
    extent_compatibility,
    extract_crop_patches,
    extract_frame_appearances,
    extract_lab_hist,
    patch_mnn_score,
)
from memory.spatial.interaction_graph import InteractionGraph
from memory.spatial.place_forest import SemanticPlaceForest, _canonical_room, _room_terms
from memory.spatial.relations import LocatedEntity, TemporalRelationGraph
from memory.spatial.retrospective_prior import RetrospectivePrevalenceField
from memory.spatial.spatial_recollection import LocalSplatMemory
from memory.spatial.surprise_memory import SurpriseEventGate
from memory.spatial.visibility import DepthView, Surface
from memory.storage.temporal_store import encode_jpeg, thumbnail_crop
from runtime.msgs.geometry import PoseStamped
from runtime.msgs.numpy_compat import np
from runtime.msgs.scene import BELIEF_SIGMA_BASE, BELIEF_SIGMA_DEPTH_COEFF
from runtime.msgs.sensor import Image


class OnlineSceneMemory:
    """Maintains observed 3D semantic landmarks, snapshots, and room priors online."""

    def __init__(
        self,
        max_nodes: int = 96,
        max_snapshots: int = 48,
        max_highres_snapshots: int = 12,
    ) -> None:
        self._max_nodes = max(16, int(max_nodes))
        self._max_snapshots = max(8, int(max_snapshots))
        self._max_highres = max(2, int(max_highres_snapshots))
        self._map_context: tuple[str, str, int] | None = None
        self._nodes: list[LandmarkNode] = []
        self._room_affinity_overrides: dict[str, dict[str, float]] = {}
        self._semantic_prior: Any | None = None
        self._snapshots: list[ViewSnapshot] = []
        self._attempts: dict[str, dict[str, Any]] = {}
        self._support_tail: ViewSnapshot | None = None
        self._snapshot_seq: int = 0
        self._history: Any | None = None
        self._vectors: Any | None = None
        self._session_id = ""
        self._archive: list[ViewSnapshot] = []
        self._snapshot_by_id: dict[str, ViewSnapshot] = {}
        self._prior_sites: list[LandmarkNode] = []
        self._last_capture: tuple[float, int] | None = None
        self._trajectory: list[tuple[float, float, float, float]] = []
        self._visited_nodes: list[VisitedNode] = []
        self._visited_edges: dict[tuple[int, int], float] = {}
        self._relations: TemporalRelationGraph | None = None
        self._relations_dirty: bool = True
        self._relations_tail_clock: tuple[float, int] | None = None
        self._relations_tail_id: str = ""
        self._persisted_relations: list[dict[str, Any]] = []
        self._places = SemanticPlaceForest()
        self._prototypes = SitePrototypeBank()
        self._prevalence = RetrospectivePrevalenceField()
        self._surprise = SurpriseEventGate()
        self._splats = LocalSplatMemory()
        self._metacognition = MetacognitiveMonitor()
        self._interactions = InteractionGraph()
        self._last_zone_id = ""
        self._site_events_cache: tuple[tuple[int, int, str], dict[str, list[SiteEvent]]] | None = None
        self._current_node_id: int | None = None
        self._left_path_index: int = 0
        self._segment_arc_m: float = 0.0
        self._revision: int = 0
        self._traj_rev: int = 0
        self._nodes_cache_sig: tuple[int, int] | None = None
        self._nodes_xy_cache: np.ndarray | None = None
        self._nodes_confs_cache: np.ndarray | None = None
        self._nodes_hits_cache: np.ndarray | None = None
        self._nodes_doors_cache: np.ndarray | None = None
        self._nodes_weights_cache: np.ndarray | None = None
        self._visited_cache_sig: tuple[int, int] | None = None
        self._visited_xyz_cache: np.ndarray | None = None
        self._visited_pidx_cache: np.ndarray | None = None
        self._traj_cache_sig: tuple[int, int] | None = None
        self._traj_xy_cache: np.ndarray | None = None
        self._rust_core: Any | None = _rk.create_scene_memory_core(
            _RUST_ROOM_NAMES,
            _RUST_ROOM_WEIGHTS,
            _RUST_TARGET_AFFINITIES,
            _RUST_SYNONYMS,
            self._max_nodes,
        )

    def _active_rust_core(self) -> Any | None:
        if _rk.is_vision_core_disabled():
            return None
        return self._rust_core

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def metacognition(self) -> MetacognitiveMonitor:
        return self._metacognition

    def set_metacognition(self, monitor: MetacognitiveMonitor) -> None:
        self._metacognition = monitor

    @property
    def interactions(self) -> InteractionGraph:
        return self._interactions

    def upsert_affordance(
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
    ) -> Any:
        """Create or update an affordance node and persist it to TemporalStore when bound."""
        node = self._interactions.upsert_node(
            node_id,
            label,
            kind,
            position_xy,
            state=state,
            radius_m=radius_m,
            interaction_cost_m=interaction_cost_m,
            confidence=confidence,
            ts=ts,
            source=source,
        )
        self._persist_affordance(node)
        return node

    def _persist_affordance(self, node: Any) -> None:
        if node is None or self._history is None or not self._map_context:
            return
        _, map_id, epoch = self._map_context
        if not map_id or epoch <= 0:
            return
        save_fn = getattr(self._history, "save_affordance_node", None)
        if callable(save_fn):
            save_fn(map_id, epoch, node.to_dict())
        else:
            store = getattr(self._history, "store", None)
            if store is not None and callable(getattr(store, "save_affordance_node", None)):
                store.save_affordance_node(map_id, epoch, node.to_dict())

    def record_interaction_outcome(
        self,
        node_id: str,
        *,
        displaced_m: float = 0.0,
        opened_deg: float = 0.0,
        stalled: bool = False,
        contact_confirmed: bool = True,
        body_disp_m: float | None = None,
        ts: float = 0.0,
    ) -> Any:
        """Record physical push outcome, persist it, and sync immovable obstacles into taboo zones."""
        node = self._interactions.record_push_outcome(
            node_id,
            displaced_m=displaced_m,
            opened_deg=opened_deg,
            stalled=stalled,
            contact_confirmed=contact_confirmed,
            body_disp_m=body_disp_m,
            ts=ts,
        )
        if node is not None:
            if node.state == "immovable":
                self._metacognition.record_failure(
                    node.position_xy,
                    ts=ts,
                    reason="immovable_obstacle",
                    ttl_s=86400.0,
                )
            self._persist_affordance(node)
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
        """Verify portal opening via depth probes and persist verified or revoked updates."""
        res = self._interactions.verify_portal_clear(
            node_id,
            depth,
            K,
            cam_to_world,
            robot_z=robot_z,
            min_clear_m=min_clear_m,
            ts=ts,
        )
        if res.get("verified") or res.get("revoked"):
            node = self._interactions.get_node(node_id)
            self._persist_affordance(node)
        return res

    @property
    def nodes(self) -> list[LandmarkNode]:
        return list(self._nodes)

    @property
    def snapshots(self) -> list[ViewSnapshot]:
        return list(self._snapshots)

    @property
    def visited_nodes(self) -> list[VisitedNode]:
        return list(self._visited_nodes)

    @property
    def current_node_id(self) -> int | None:
        return self._current_node_id

    @property
    def map_context(self) -> tuple[str, str, int] | None:
        return self._map_context

    def reset(self) -> None:
        self._nodes.clear()
        self._room_affinity_overrides.clear()
        # Keep the counter across maps so old conversation references expire.
        self._snapshots.clear()
        self._attempts.clear()
        self._support_tail = None
        self._last_capture = None
        self._archive.clear()
        self._snapshot_by_id.clear()
        self._prior_sites.clear()
        self._trajectory.clear()
        self._visited_nodes.clear()
        self._visited_edges.clear()
        self._relations = None
        self._relations_dirty = True
        self._relations_tail_clock = None
        self._relations_tail_id = ""
        self._persisted_relations.clear()
        self._places.clear()
        self._prototypes.clear()
        self._prevalence.clear()
        self._surprise.clear()
        self._splats.clear()
        self._metacognition.reset()
        self._interactions.reset()
        self._last_zone_id = ""
        self._site_events_cache = None
        self._current_node_id = None
        self._left_path_index = 0
        self._segment_arc_m = 0.0
        self._revision += 1
        self._traj_rev += 1
        if self._rust_core is not None:
            self._rust_core.reset()

    def _ensure_nodes_cache(
        self,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        sig = (self._revision, len(self._nodes))
        if (
            self._nodes_cache_sig == sig
            and self._nodes_xy_cache is not None
            and self._nodes_confs_cache is not None
            and self._nodes_hits_cache is not None
            and self._nodes_doors_cache is not None
            and self._nodes_weights_cache is not None
        ):
            return (
                self._nodes_xy_cache,
                self._nodes_confs_cache,
                self._nodes_hits_cache,
                self._nodes_doors_cache,
                self._nodes_weights_cache,
            )
        if not self._nodes:
            self._nodes_xy_cache = np.empty((0, 2), dtype=np.float64)
            self._nodes_confs_cache = np.empty((0,), dtype=np.float64)
            self._nodes_hits_cache = np.empty((0,), dtype=np.int64)
            self._nodes_doors_cache = np.empty((0,), dtype=np.uint8)
            self._nodes_weights_cache = np.empty((0, len(_ROOM_NAMES)), dtype=np.float64)
        else:
            zero_row = [0.0] * len(_ROOM_NAMES)
            self._nodes_xy_cache = np.asarray([(n.x, n.y) for n in self._nodes], dtype=np.float64)
            self._nodes_confs_cache = np.asarray([n.conf for n in self._nodes], dtype=np.float64)
            self._nodes_hits_cache = np.asarray([n.hits for n in self._nodes], dtype=np.int64)
            self._nodes_doors_cache = np.asarray(
                [1 if n.label == "doorway" else 0 for n in self._nodes], dtype=np.uint8
            )
            # Gate room voting on MIN_CONFIRMED_HITS (node.confirmed) by zeroing provisional weights.
            self._nodes_weights_cache = np.asarray(
                [
                    (
                        [float(_ROOM_WEIGHTS[r].get(n.label.lower(), 0.0)) for r in _ROOM_NAMES]
                        if n.confirmed
                        else zero_row
                    )
                    for n in self._nodes
                ],
                dtype=np.float64,
            )
        self._nodes_cache_sig = sig
        return (
            self._nodes_xy_cache,
            self._nodes_confs_cache,
            self._nodes_hits_cache,
            self._nodes_doors_cache,
            self._nodes_weights_cache,
        )

    def _ensure_visited_cache(self) -> tuple[np.ndarray, np.ndarray]:
        sig = (self._traj_rev, len(self._visited_nodes))
        if (
            self._visited_cache_sig == sig
            and self._visited_xyz_cache is not None
            and self._visited_pidx_cache is not None
        ):
            return self._visited_xyz_cache, self._visited_pidx_cache
        if not self._visited_nodes:
            self._visited_xyz_cache = np.empty((0, 3), dtype=np.float64)
            self._visited_pidx_cache = np.empty((0,), dtype=np.int64)
        else:
            self._visited_xyz_cache = np.asarray(
                [(n.x, n.y, n.z) for n in self._visited_nodes], dtype=np.float64
            )
            self._visited_pidx_cache = np.asarray(
                [n.path_index for n in self._visited_nodes], dtype=np.int64
            )
        self._visited_cache_sig = sig
        return self._visited_xyz_cache, self._visited_pidx_cache

    def _ensure_traj_cache(self) -> np.ndarray:
        sig = (self._traj_rev, len(self._trajectory))
        if self._traj_cache_sig == sig and self._traj_xy_cache is not None:
            return self._traj_xy_cache
        self._traj_xy_cache = (
            np.asarray([(p[0], p[1]) for p in self._trajectory], dtype=np.float64)
            if self._trajectory
            else np.empty((0, 2), dtype=np.float64)
        )
        self._traj_cache_sig = sig
        return self._traj_xy_cache

    def get_visited_node(self, node_id: int) -> VisitedNode | None:
        for node in self._visited_nodes:
            if node.node_id == int(node_id):
                return node
        return None

    def record_pose(
        self,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        snapshot_id: str | None = None,
        spacing_m: float = 2.5,
        snap_frac: float = 0.6,
        max_floor_dz: float = 0.6,
        max_visited: int = 64,
    ) -> VisitedNode | None:
        """Append pose to trajectory and maintain a same-floor junction graph."""

        if not all(math.isfinite(float(v)) for v in (x, y, z, yaw)):
            return None
        rx, ry, rz, ryaw = float(x), float(y), float(z), float(yaw)
        if self._rust_core is not None:
            self._rust_core.record_pose(
                rx,
                ry,
                rz,
                ryaw,
                snapshot_id=snapshot_id,
                spacing_m=float(spacing_m),
                snap_frac=float(snap_frac),
                max_floor_dz=float(max_floor_dz),
                max_visited=int(max_visited),
            )
        if not self._trajectory:
            self._trajectory.append((rx, ry, rz, ryaw))
            room, _ = self.infer_zone_room(rx, ry, radius_m=3.0)
            first = VisitedNode(
                node_id=0,
                x=rx,
                y=ry,
                z=rz,
                yaw=ryaw,
                visits=1,
                path_index=0,
                snapshot_id=snapshot_id,
                room=room,
            )
            self._visited_nodes.append(first)
            self._current_node_id = 0
            self._left_path_index = 0
            self._segment_arc_m = 0.0
            self._revision += 1
            self._traj_rev += 1
            return first

        px, py, pz, _ = self._trajectory[-1]
        step_3d = math.sqrt((rx - px) ** 2 + (ry - py) ** 2 + (rz - pz) ** 2)
        if step_3d > 0.05:
            seg_xy = math.hypot(rx - px, ry - py)
            self._trajectory.append((rx, ry, rz, ryaw))
            if len(self._trajectory) > 2048:
                drop = len(self._trajectory) - 2048
                del self._trajectory[:drop]
                self._left_path_index = max(0, self._left_path_index - drop)
                for node in self._visited_nodes:
                    node.path_index = max(0, node.path_index - drop)
            self._segment_arc_m += seg_xy
            self._traj_rev += 1

        path_idx = len(self._trajectory) - 1
        snap_dist = float(snap_frac) * float(spacing_m)
        best: VisitedNode | None = None
        best_d = float("inf")
        if not self._visited_nodes:
            pass
        elif len(self._visited_nodes) < 128:
            dz_limit = float(max_floor_dz)
            for node in self._visited_nodes:
                if abs(rz - node.z) > dz_limit:
                    continue
                d = math.hypot(rx - node.x, ry - node.y)
                if d < best_d:
                    best_d = d
                    best = node
        else:
            v_xyz, _ = self._ensure_visited_cache()
            nearest = _rk.nearest_visited_node(v_xyz, rx, ry, rz, float(max_floor_dz))
            if nearest is not None:
                best = self._visited_nodes[nearest[0]]
                best_d = float(nearest[1])

        def _link_edge(a: int, b: int, arc_len: float) -> None:
            key = (a, b) if a < b else (b, a)
            prev = self._visited_edges.get(key)
            if prev is None or arc_len < prev:
                self._visited_edges[key] = round(float(arc_len), 3)

        if best is not None and best_d <= snap_dist and best.node_id != self._current_node_id:
            if self._current_node_id is not None:
                _link_edge(self._current_node_id, best.node_id, self._segment_arc_m)
            best.visits += 1
            best.path_index = path_idx
            self._current_node_id = best.node_id
            self._left_path_index = path_idx
            self._segment_arc_m = 0.0
            self._traj_rev += 1
        elif (best is None or best_d > float(spacing_m)) and len(self._visited_nodes) < int(max_visited):
            room, _ = self.infer_zone_room(rx, ry, radius_m=3.0)
            node = VisitedNode(
                node_id=len(self._visited_nodes),
                x=rx,
                y=ry,
                z=rz,
                yaw=ryaw,
                visits=1,
                path_index=path_idx,
                snapshot_id=snapshot_id,
                room=room,
            )
            self._visited_nodes.append(node)
            if self._current_node_id is not None:
                _link_edge(self._current_node_id, node.node_id, self._segment_arc_m)
            self._current_node_id = node.node_id
            self._left_path_index = path_idx
            self._segment_arc_m = 0.0
            self._revision += 1
            self._traj_rev += 1

        current = (
            self.get_visited_node(self._current_node_id)
            if self._current_node_id is not None
            else None
        )
        if current is not None:
            if snapshot_id and (
                current.snapshot_id is None
                or math.hypot(rx - current.x, ry - current.y) <= 1.0
            ):
                current.snapshot_id = snapshot_id
            room, _ = self.infer_zone_room(current.x, current.y, radius_m=3.0)
            if room != "unknown" and current.room != room:
                current.room = room
                self._revision += 1
        return current

    def mark_branch_rejected(self, node_id: int, branch: str) -> bool:
        """Record one rejected direction/branch against a visited node."""

        node = self.get_visited_node(node_id)
        tag = str(branch or "").strip()[:80]
        if node is None or not tag:
            return False
        if tag not in node.rejected_branches:
            node.rejected_branches.append(tag)
            del node.rejected_branches[:-8]
            self._revision += 1
        if self._rust_core is not None:
            self._rust_core.mark_branch_rejected(int(node_id), tag)
        return True

    def visited_node_table(self, robot_pose: Sequence[float] | PoseStamped, *, limit: int = 12) -> list[dict[str, Any]]:
        """Summarize visited junction nodes relative to the current robot pose."""

        if isinstance(robot_pose, PoseStamped):
            rx, ry, ryaw = float(robot_pose.x), float(robot_pose.y), float(robot_pose.yaw)
        else:
            rx, ry = float(robot_pose[0]), float(robot_pose[1])
            ryaw = float(robot_pose[3]) if len(robot_pose) >= 4 else 0.0

        core = self._active_rust_core()
        if core is not None:
            rows: list[dict[str, Any]] = core.visited_node_table(rx, ry, ryaw, int(limit))
            return rows

        k = min(len(self._visited_nodes), max(1, int(limit)))
        if k == 0:
            return []
        nodes = self._visited_nodes[:k]
        v_xyz, v_pidx = self._ensure_visited_cache()
        traj_xy = self._ensure_traj_cache()
        dists, bearings, walked = _rk.visited_node_metrics(v_xyz[:k], v_pidx[:k], traj_xy, rx, ry, ryaw)

        table: list[dict[str, Any]] = []
        for idx, node in enumerate(nodes):
            neighbors = sorted(
                b if a == node.node_id else a
                for (a, b) in self._visited_edges
                if node.node_id in (a, b)
            )
            table.append({
                "node_id": node.node_id,
                "x": round(node.x, 3),
                "y": round(node.y, 3),
                "z": round(node.z, 3),
                "dist_m": round(float(dists[idx]), 2),
                "rel_bearing_deg": round(float(bearings[idx]), 1),
                "visits": node.visits,
                "neighbors": neighbors,
                "return_walked_m": round(float(walked[idx]), 2),
                "snapshot_id": node.snapshot_id,
                "room": node.room,
                "rejected_branches": list(node.rejected_branches),
                "is_current": node.node_id == self._current_node_id,
            })
        return table

    def select_history_snapshots(
        self,
        max_frames: int = 4,
        *,
        key_snapshot_ids: Sequence[str] = (),
    ) -> list[ViewSnapshot]:
        """Return Uniform-K snapshots keeping start, latest, and junction key frames."""

        snaps = self._snapshots
        if not snaps:
            return []
        explicit_ids = {str(s).strip() for s in key_snapshot_ids if str(s).strip()}
        branch_ids = {
            node.snapshot_id
            for node in self._visited_nodes
            if node.snapshot_id and (node.visits > 1 or node.rejected_branches)
        }
        key_indices = [idx for idx, snap in enumerate(snaps) if snap.snapshot_id in explicit_ids]
        key_indices.extend(
            idx
            for idx, snap in enumerate(snaps)
            if snap.snapshot_id in branch_ids and snap.snapshot_id not in explicit_ids
        )
        return select_uniform_history(snaps, max_frames=max_frames, key_indices=key_indices)

    def _restore_affordances(self, map_id: str, epoch: int) -> None:
        if self._history is None or not map_id or epoch <= 0:
            return
        load_aff = getattr(self._history.store, "load_affordance_nodes", None)
        if not callable(load_aff):
            return
        self._interactions.load_rows(load_aff(map_id, epoch))
        now_wall = time.time()
        for node in self._interactions.nodes():
            now_ref = now_wall if node.updated_ts > 1e8 else None
            if self._interactions.effective_state(node, now_ref) == "immovable":
                self._metacognition.record_failure(
                    node.position_xy,
                    ts=node.updated_ts,
                    reason="immovable_obstacle",
                    ttl_s=86400.0,
                )

    def use_history(self, temporal: Any, session_id: str, vectors: Any = None) -> None:
        """Bind the existing Host writer. A named view must remain unique across restarts."""
        self._session_id = session_id
        self._vectors = vectors
        if temporal is not None and temporal.store is not None:
            self._history = temporal
            self._snapshot_seq = temporal.store.view_number()
            if self._map_context is not None:
                _, map_id, epoch = self._map_context
                self._interactions.reset()
                self._restore_affordances(map_id, epoch)

    def start_attempt(
        self, run_id: str, instruction: str, target: str, snapshot_id: str = "",
        *, reference: ObjectReference | None = None,
    ) -> str:
        _, map_id, epoch = self._map_context or ("", "", 0)
        attempt_id = uuid.uuid4().hex
        self._attempts[attempt_id] = {
            "attempt_id": attempt_id, "run_id": run_id, "instruction": instruction,
            "label": _match_target_key(target) or target.strip().lower(), "snapshot_id": snapshot_id,
            "map_id": map_id, "map_content_epoch": epoch, "session_id": self._session_id,
            "started": time.time(), "events": [],
        }
        if reference:
            self._attempts[attempt_id]["reference"] = reference.citation
        if len(self._attempts) > self._max_snapshots:
            del self._attempts[next(iter(self._attempts))]
        self.record_action(attempt_id, "requested")
        return attempt_id

    def record_action(self, attempt_id: str, state: str, **details: Any) -> None:
        attempt = self._attempts.get(attempt_id)
        if attempt is None:
            return
        # The background writer must see the same event sequence as the reader.
        event = {"state": state, "ts": time.time(), **details}
        attempt = {**attempt, "events": [*attempt["events"], event]}
        self._attempts[attempt_id] = attempt
        if self._history is not None and attempt["map_id"] and attempt["map_content_epoch"] > 0:
            self._history.save_attempt(attempt)

    def interrupt_attempt(self, attempt_id: str, reason: str) -> None:
        """Explain incomplete work without replacing the last terminal receipt or claiming a stop."""
        attempt = self._attempts.get(attempt_id)
        if attempt and attempt["events"][-1]["state"] in {
            "requested", "preview_rejected", "dispatched", "accepted", "reached", "reviewed",
        }:
            state = "superseded" if reason == "semantic_instruction_replaced" else "interrupted"
            self.record_action(attempt_id, state, reason=reason)

    def recall_attempts(self, text: str = "", *, run_id: str = "", limit: int = 5) -> list[dict[str, Any]]:
        """Read a search trace without restoring ownership or resuming motion."""
        label = _match_target_key(text) or text.strip().lower()
        recent = {
            key: item for key, item in reversed(self._attempts.copy().items())
            if (not run_id or item["run_id"] == run_id) and (not label or item["label"] == label)
        }
        if self._history is not None and self._map_context and len(recent) < limit:
            _, map_id, epoch = self._map_context
            for item in self._history.store.load_attempts(map_id, epoch, label=label, run_id=run_id, limit=limit):
                recent.setdefault(item["attempt_id"], item)
        return list(recent.values())[:limit]

    def _store_view(self, view: ViewSnapshot) -> None:
        if self._history is None or not self._map_context or view.archived:
            return
        _, map_id, epoch = self._map_context
        if not map_id or epoch <= 0:
            return
        meta = view.to_meta()
        meta["yaw"] = view.yaw
        meta["frame_size"] = view.frame_size
        meta["regions"] = [obj.saved_region() for obj in view.regions]
        crops = {r.site: r.detail for r in view.regions if r.detail is not None}
        self._history.save_view(int(view.snapshot_id[5:]), map_id, epoch, meta, view.bgr, crops=crops)

    def _saved_views(
        self, as_of: float | None = None, *, snapshot_id: str = "", text: str = "",
        sites: tuple[str, ...] = (), numbers: tuple[int, ...] = (),
    ) -> list[ViewSnapshot]:
        if self._history is None or not self._map_context:
            return []
        _, map_id, epoch = self._map_context
        labels: tuple[str, ...] = ()
        if text:
            key = _match_target_key(text)
            labels = next((aliases for aliases, name in _TARGET_SYNONYMS if name == key), (text.strip().lower(),))
        records = self._history.store.load_views(
            map_id, epoch, limit=self._max_snapshots, as_of=as_of, snapshot_id=snapshot_id,
            labels=labels, sites=sites, numbers=numbers,
        )
        return [ViewSnapshot.restore(meta, bgr) for meta, bgr in records]

    def _restore_history(self, frames: Iterable[dict[str, Any]]) -> None:
        # Restored locations are only checked against a fresh frame. They cannot
        # become navigation landmarks or contribute hits until observed again.
        self._archive = self._saved_views()
        self._snapshot_by_id = {
            v.snapshot_id.lower(): v
            for v in (*self._archive, *self._snapshots)
            if v.snapshot_id
        }
        self._relations = None
        self._relations_dirty = True
        self._relations_tail_clock = None
        self._relations_tail_id = ""
        self._site_events_cache = None
        resolved: set[str] = set()
        self._prior_sites.clear()
        for frame in frames:
            for event in frame["reviews"]:
                if event["state"] in {"clear", "appearance_changed"}:
                    resolved.add(event["site"])
            for region in frame["regions"]:
                if not region["patch"] or region["site"] in resolved:
                    continue
                obj = FrameObject.from_region(region)
                if obj.surface is not None and obj.surface.observer is None:
                    obj.surface.observer = (float(frame["x"]), float(frame["y"]), float(frame["z"]))
                resolved.add(obj.site)
                self._prior_sites.append(LandmarkNode(
                    obj.target.label, *obj.target.position, obj.conf, last_seen=frame["ts"],
                    sequence=frame["sequence"], site=obj.site, surface=obj.surface, colour=obj.colour,
                    lab_hist=obj.lab_hist,
                ))
                if len(self._prior_sites) >= self._max_nodes:
                    return

    def bind_context(self, context: tuple[str, str, int] | None) -> bool:
        """Bind memory to a runtime navigation context; clear when map/boot changes."""
        cleared = False
        if self._map_context is not None and context is not None and context != self._map_context:
            self.finish_visit()
            self.reset()
            cleared = True
        if context is not None and self._map_context != context:
            self._map_context = (str(context[0]), str(context[1]), int(context[2]))
            if self._history is not None:
                _, map_id, epoch = self._map_context
                self._places.clear()
                self._persisted_relations.clear()
                self._prototypes.clear()
                self._prevalence.clear()
                self._surprise.clear()
                self._splats.clear()
                self._interactions.reset()
                self._last_zone_id = ""
                if map_id and epoch > 0:
                    self._places.load_rows(self._history.store.load_places(map_id, epoch))
                    self._persisted_relations = self._history.store.load_relations(map_id, epoch)
                    self._prototypes.load_rows(self._history.store.load_prototypes(map_id, epoch))
                    self._prevalence.load_rows(self._history.store.load_zone_observations(map_id, epoch))
                    self._surprise.load_rows(self._history.store.load_episodic_events(map_id, epoch))
                    self._restore_affordances(map_id, epoch)
                self._restore_history(self._history.store.site_history(map_id, epoch))
                self._warm_surprise_baselines()
                if getattr(self._vectors, "image_model", ""):
                    self._history.index_history(map_id, epoch, self._vectors)
                for view in self._snapshots:
                    self._store_view(view)
                    self._persist_snapshot_derived(view, record_2026=False)
        return cleared

    def _warm_surprise_baselines(self) -> None:
        """Seed visual baselines from snapshots and semantic priors from reconciled PlaceNode.labels."""
        for snap in (*self._archive, *self._snapshots):
            place = self._places.place_at(snap.x, snap.y)
            pid = place.place_id if place is not None else self._zone_key_for_pose(snap.x, snap.y, snap.room)
            bgr = snap.full_bgr if snap.full_bgr is not None else snap.bgr
            # Avoid reviving cleared labels from older frames when a reconciled PlaceNode exists.
            snap_labels = () if place is not None else snap.labels
            self._surprise.warm_baseline(pid, snap.room, bgr=bgr, labels=snap_labels, visits=1)
        for node in self._places._nodes.values():
            self._surprise.warm_baseline(
                node.place_id,
                node.room_label,
                labels=node.labels,
                visits=max(1, node.visits),
            )

    def observe_landmark(self, label: str, xyz: tuple[float, float, float], conf: float = 0.5) -> None:
        lbl = str(label or "").strip().lower()
        if not lbl or len(xyz) < 3 or not all(math.isfinite(float(v)) for v in xyz[:3]):
            return
        x, y, z = float(xyz[0]), float(xyz[1]), float(xyz[2])
        c = float(max(0.1, min(1.0, conf)))
        if self._rust_core is not None:
            update = self._rust_core.observe_landmark(lbl, x, y, z, c)
            if update is not None:
                merged, evicted = update
                if merged is None:
                    self._nodes.append(LandmarkNode(lbl, x, y, z, c))
                    if evicted is not None:
                        self._nodes.pop(evicted)
                else:
                    node = self._nodes[merged[0]]
                    _, node.x, node.y, node.z, node.conf, node.hits = merged
                self._revision += 1
                return
        best: LandmarkNode | None = None
        if len(self._nodes) < 128:
            best_d = 1.2
            for node in self._nodes:
                if node.label != lbl or abs(node.z - z) > 0.8:
                    continue
                d = math.hypot(node.x - x, node.y - y)
                if d <= best_d:
                    best_d = d
                    best = node
        else:
            node_xy, _, _, _, _ = self._ensure_nodes_cache()
            best_idx = _rk.match_landmark_2d(
                node_xy,
                np.asarray(
                    [1 if (n.label == lbl and abs(n.z - z) <= 0.8) else 0 for n in self._nodes],
                    dtype=np.uint8,
                ),
                x,
                y,
                1.2,
            )
            if best_idx is not None:
                best = self._nodes[best_idx]
        if best is not None:
            w_old = best.conf * float(best.hits)
            w_tot = w_old + c
            best.x = (best.x * w_old + x * c) / w_tot
            best.y = (best.y * w_old + y * c) / w_tot
            best.z = (best.z * w_old + z * c) / w_tot
            best.hits += 1
            best.conf = max(best.conf, c)
            self._revision += 1
            return
        self._nodes.append(LandmarkNode(lbl, x, y, z, c, 1))
        if len(self._nodes) > self._max_nodes:
            weakest = min(self._nodes, key=lambda n: (n.label == "doorway", n.confirmed, n.hits, n.conf))
            self._nodes.remove(weakest)
        self._revision += 1

    def observe_frame(
        self,
        objects: list[FrameObject],
        camera: DepthView | None,
        *,
        ts: float,
        sequence: int,
        source_generation: int = 0,
        supplement: bool = False,
    ) -> tuple[bool, tuple[dict[str, Any], ...]]:
        """Associate a whole capture before updating either landmark store."""
        key = ts, sequence
        if self._last_capture is not None and key < self._last_capture:
            # Late recognition enriches the old photograph only.
            return False, ()
        same = key == self._last_capture
        if same and not supplement:
            return False, ()
        self._last_capture = key

        reviews = []
        removed: set[int] = set()
        updates = []
        changed = False
        measurements = {}
        edges = []
        active = len(self._nodes)
        candidates = self._nodes + self._prior_sites
        patches = {i: n.surface for i, n in enumerate(candidates) if n.surface is not None}
        checks = dict(zip(patches, camera.review_many(list(patches.values())))) if camera else {}
        for i, node in enumerate(candidates):
            point = (node.x, node.y, node.z)
            state, counts, box = checks.get(i, ("unknown", {}, None))
            if node.surface is not None and not same and state != "outside":
                measurements[i] = state, counts, box
            if state in {"clear", "outside"}:
                continue
            observer = node.surface.observer if node.surface is not None else None
            for j, obj in enumerate(objects):
                if node.label != obj.target.label:
                    continue
                distance = math.dist(obj.target.position, point)
                if (distance == 0 and state != "blocked") or obj.covers(point, camera, state, node.track, observer=observer):
                    edges.append((distance, point, obj.target.position, i, j))

        # Prefer the closest compatible observation across the whole frame, independent
        # of detector order. One detection and one old site can each be used only once.
        matched: set[int] = set()
        claimed: set[int] = set()
        reused: set[int] = set()
        for _, _, _, i, j in sorted(edges):
            if i in matched or j in claimed:
                continue
            node, obj = candidates[i], objects[j]
            matched.add(i)
            if node.colour and obj.colour and node.colour != obj.colour and not same:
                hist_ok = (
                    node.lab_hist is not None
                    and obj.lab_hist is not None
                    and bhattacharyya_sim(node.lab_hist, obj.lab_hist) >= 0.72
                )
                if not hist_ok:
                    _, counts, box = checks.get(i, ("", {}, None))
                    measurements[i] = "appearance_changed", counts, box
                    continue
            claimed.add(j)
            obj.site = node.site
            measurements.pop(i, None)
            if i >= active:
                continue
            reused.add(j)
            if (node.last_seen, node.sequence) == key:
                continue
            changed |= bool(node.review)
            node.review = ""
            node.x, node.y, node.z = obj.target.position
            node.conf = max(node.conf, obj.conf)
            node.hits += 1
            node.last_seen, node.sequence, node.track = ts, sequence, obj.target.object_id
            node.colour = obj.colour or node.colour
            if obj.lab_hist is not None:
                node.lab_hist = obj.lab_hist
            if obj.surface is not None:
                node.surface = obj.surface
            updates.append((i, node.x, node.y, node.z, node.conf, node.hits))

        for i, (state, counts, box) in measurements.items():
            node = candidates[i]
            if state == node.review and state != "surface":
                continue
            changed |= state != node.review
            node.review = state
            reviews.append({
                "label": node.label, "object_position": [node.x, node.y, node.z],
                "observed_ts": node.last_seen, "observed_sequence": node.sequence,
                "state": state, "samples": counts, "site": node.site, "colour": node.colour, "box": box,
            })
            if state in {"clear", "appearance_changed"}:
                removed.add(i)

        if self._prior_sites:
            self._prior_sites = [node for i, node in enumerate(self._prior_sites, active)
                                 if i not in matched and i not in removed]
            removed = {i for i in removed if i < active}
        for j, obj in enumerate(objects):
            if j in reused:
                continue
            if not obj.site:
                obj.site = f"{self._session_id}:{source_generation}:{ts}:{sequence}:{j}"
            node = LandmarkNode(
                obj.target.label, *obj.target.position, obj.conf, last_seen=ts, sequence=sequence,
                track=obj.target.object_id, surface=obj.surface, colour=obj.colour, site=obj.site,
                lab_hist=obj.lab_hist,
            )
            self._nodes.append(node)
            changed = True
            if self._rust_core is not None:
                self._rust_core.push_landmark(node.label, node.x, node.y, node.z, node.conf)

        excess = len(self._nodes) - len(removed) - self._max_nodes
        if excess > 0:
            order = sorted(
                (n.label == "doorway", n.confirmed, n.hits, n.conf, i)
                for i, n in enumerate(self._nodes) if i not in removed
            )
            removed.update(row[-1] for row in order[:excess])
        if self._rust_core is not None and (updates or removed):
            self._rust_core.update_landmarks(updates, list(removed))
        for i in sorted(removed, reverse=True):
            self._nodes.pop(i)
        if changed or updates or removed:
            self._revision += 1
        return changed, tuple(reviews)

    def record_snapshot(
        self,
        bgr: np.ndarray | Image | None,
        x: float,
        y: float,
        z: float,
        yaw: float,
        *,
        labels: Sequence[str] = (),
        ts: float = 0.0,
        sequence: int = 0,
        objects: tuple[ObjectTarget, ...] = (),
        verification: dict[str, Any] | None = None,
        reviews: tuple[dict[str, Any], ...] = (),
        regions: tuple[FrameObject, ...] = (),
        source_generation: int = 0,
        changed: bool = False,
        keep_full: bool = True,
        depth: np.ndarray | None = None,
        K: np.ndarray | None = None,
        cam_to_world: np.ndarray | None = None,
        D: np.ndarray | Sequence[float] | None = None,
    ) -> ViewSnapshot | None:
        """Retain a pose-anchored view thumbnail (plus high-res copy for newest views)."""
        if bgr is None:
            return None
        if not all(math.isfinite(float(v)) for v in (x, y, z, yaw)):
            return None
        rx, ry, rz, ryaw = float(x), float(y), float(z), float(yaw)
        clean_labels = tuple(dict.fromkeys(str(lbl).strip().lower() for lbl in labels if str(lbl).strip()))
        tail = self._support_tail
        if tail is not None and (ts, sequence) >= (tail.ts, tail.sequence):
            # A cited photo must remain addressable, even during a continuous sighting.
            seen = {r.site for r in regions}
            surfaces = {r["site"] for r in reviews if r["state"] == "surface"}
            if (tail.snapshot_id or (ts, sequence) == (tail.ts, tail.sequence)
                    or any(r.site not in seen for r in tail.regions)
                    or any(r["state"] == "surface" and r["site"] not in surfaces for r in tail.reviews)):
                self.finish_visit()
            self._support_tail = None
        index = len(self._snapshots)
        redundant = False
        if index and ts and ts <= self._snapshots[-1].ts:
            # A clock tick can span several frames. Late labels belong to one capture.
            index = bisect_right(self._snapshots, (ts, sequence), key=lambda v: (v.ts, v.sequence))
            if not index:
                return None
        if index:
            last = self._snapshots[index - 1]
            if ts and (ts, sequence) == (last.ts, last.sequence):
                merged = tuple(dict.fromkeys((*last.labels, *clean_labels)))
                targets = tuple(dict.fromkeys((*last.objects, *objects)))
                merged_regions = (
                    tuple({obj.site: obj for obj in (*last.regions, *regions) if obj.site}.values())
                    if regions
                    else last.regions
                )
                def _reg_sig(seq: tuple[FrameObject, ...]) -> list[tuple[Any, ...]]:
                    return [(r.site, r.target.label, r.target.position, r.box, r.colour) for r in seq]
                regions_changed = bool(regions) and _reg_sig(merged_regions) != _reg_sig(last.regions)
                reviews_changed = bool(reviews) and reviews != last.reviews
                content_changed = (
                    merged != last.labels
                    or targets != last.objects
                    or regions_changed
                    or reviews_changed
                )
                if content_changed or verification:
                    last.reviews = reviews or last.reviews
                    last.regions = merged_regions
                    last.labels, last.objects = merged, targets
                    last.verification = verification or last.verification
                    if regions_changed or reviews_changed:
                        self._relations = None
                        self._relations_dirty = True
                        self._relations_tail_clock = None
                        self._relations_tail_id = ""
                    self._store_view(last)
                    merged_frame = bgr.to_bgr().data if isinstance(bgr, Image) else bgr
                    if content_changed:
                        self._persist_snapshot_derived(
                            last,
                            bgr=merged_frame,
                            depth=depth,
                            K=K,
                            cam_to_world=cam_to_world,
                            D=D,
                        )
                    elif depth is not None and K is not None and cam_to_world is not None:
                        room_lbl = last.room if last.room != "unknown" else self.infer_zone_room(last.x, last.y, radius_m=3.0)[0]
                        place = self._places.place_at(last.x, last.y)
                        zone_id = place.place_id if place is not None else self._zone_key_for_pose(last.x, last.y, room_lbl)
                        self._ingest_snapshot_splats(last, zone_id, merged_frame, depth, K, cam_to_world, D=D)
                    self._revision += 1
                return last
            ang_delta = abs(math.atan2(math.sin(ryaw - last.yaw), math.cos(ryaw - last.yaw)))
            redundant = (not changed and verification is None
                         and math.hypot(rx - last.x, ry - last.y) < 0.55 and ang_delta < math.radians(22.0)
                         and not set(clean_labels).difference(last.labels))

        regions = tuple(obj for obj in regions if obj.site)
        if redundant and (index != len(self._snapshots) or self._support_tail is not None or not (regions or reviews)):
            return None

        frame: np.ndarray = bgr.to_bgr().data if isinstance(bgr, Image) else bgr
        if frame.size == 0:
            return None
        room = self._snapshots[-1].room if redundant else self.infer_zone_room(rx, ry, radius_m=3.0)[0]
        thumb = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_LINEAR)
        snap = ViewSnapshot(
            snapshot_id="",
            x=rx,
            y=ry,
            z=rz,
            yaw=ryaw,
            room=room,
            labels=clean_labels,
            ts=float(ts or 0.0),
            sequence=sequence,
            objects=objects,
            verification=verification,
            reviews=reviews,
            regions=regions,
            session_id=self._session_id,
            source_generation=source_generation,
            bgr=thumb,
            frame_size=(frame.shape[1], frame.shape[0]),
            full_bgr=frame.copy() if keep_full and not redundant else None,
        )
        if redundant:
            snap.visit = self._snapshots[-1].visit
            self._support_tail = snap
            return None
        self._retain_view(snap, index, bgr=frame, depth=depth, K=K, cam_to_world=cam_to_world, D=D)
        return snap

    def finish_visit(self) -> None:
        """Keep the last supported frame before a transition, map switch or clean shutdown."""
        if self._support_tail is not None:
            self._retain_view(self._support_tail, len(self._snapshots))
            self._support_tail = None

    def _name_view(self, snap: ViewSnapshot) -> None:
        if not snap.snapshot_id:
            self._snapshot_seq += 1
            snap.snapshot_id = f"snap_{self._snapshot_seq:02d}"

    def _retain_view(
        self,
        snap: ViewSnapshot,
        index: int,
        *,
        bgr: np.ndarray | None = None,
        depth: np.ndarray | None = None,
        K: np.ndarray | None = None,
        cam_to_world: np.ndarray | None = None,
        D: np.ndarray | Sequence[float] | None = None,
    ) -> None:
        self._name_view(snap)
        appending_tail = index == len(self._snapshots)
        self._snapshots.insert(index, snap)
        if snap.snapshot_id:
            self._snapshot_by_id[snap.snapshot_id.lower()] = snap
        self._revision += 1
        if self._snapshots[-1] is snap and snap is not self._support_tail:
            node = self.record_pose(snap.x, snap.y, snap.z, snap.yaw, snapshot_id=snap.snapshot_id)
            if node is not None:
                snap.visit = (node.node_id, node.visits)
        # A late capture can fall outside the hot window on insertion. Queue its crops first.
        self._store_view(snap)
        cutoff = len(self._snapshots) - self._max_highres
        if cutoff > 0:
            expired = self._snapshots[min(index, cutoff - 1)]
            expired.full_bgr = None
            for region in expired.regions:
                region.detail = None
        evicted_items: list[ViewSnapshot] = []
        if len(self._snapshots) > self._max_snapshots:
            evicted_items = self._snapshots[: -self._max_snapshots]
            del self._snapshots[: -self._max_snapshots]
            for old in evicted_items:
                k = old.snapshot_id.lower()
                if k and self._snapshot_by_id.get(k) is old:
                    self._snapshot_by_id.pop(k, None)
                    archived_match = next(
                        (v for v in reversed(self._archive) if v.snapshot_id.lower() == k),
                        None,
                    )
                    if archived_match is not None:
                        self._snapshot_by_id[k] = archived_match
        if evicted_items and self._history is None:
            self._relations = None
            self._relations_dirty = True
            self._relations_tail_clock = None
            self._relations_tail_id = ""
        elif (
            appending_tail
            and self._relations is not None
            and not self._relations_dirty
            and not self._relations_tail_id
            and (
                self._relations_tail_clock is None
                or (snap.ts, snap.sequence) >= self._relations_tail_clock
            )
        ):
            apply_view_to_relations(self._relations, snap)
            self._relations_tail_clock = (snap.ts, snap.sequence)
        else:
            self._relations_dirty = True
        self._persist_snapshot_derived(snap, bgr=bgr, depth=depth, K=K, cam_to_world=cam_to_world, D=D)

    def _ingest_snapshot_splats(
        self,
        snap: ViewSnapshot,
        zone_id: str,
        bgr: np.ndarray | None,
        depth: np.ndarray,
        K: np.ndarray,
        cam_to_world: np.ndarray,
        *,
        D: np.ndarray | Sequence[float] | None = None,
    ) -> None:
        eff_bgr = bgr if bgr is not None else (snap.full_bgr if snap.full_bgr is not None else snap.bgr)
        if eff_bgr is None:
            return
        ingested = 0
        for region in snap.regions:
            if region.site:
                self._splats.ingest_rgbd(
                    region.site,
                    eff_bgr,
                    depth,
                    K,
                    cam_to_world,
                    bbox_px=getattr(region, "box", None) or getattr(region, "bbox_px", None),
                    D=D,
                )
                ingested += 1
        if ingested == 0 and zone_id:
            self._splats.ingest_rgbd(zone_id, eff_bgr, depth, K, cam_to_world, D=D)

    def _update_prototypes(self, snap: ViewSnapshot) -> list[dict[str, Any]]:
        updated: list[dict[str, Any]] = []
        obs_xy = (float(snap.x), float(snap.y))
        for region in snap.regions:
            if not region.site or (region.lab_hist is None and region.patches is None):
                continue
            ext = _region_extent(region) if region.surface is not None else None
            cue = AppearanceCue(
                lab_hist=region.lab_hist,
                patches=region.patches,
                extent_m=ext,
                colour_tag=region.colour,
            )
            proto = self._prototypes.observe(
                region.site,
                region.target.label,
                obs_xy,
                (float(region.target.position[0]), float(region.target.position[1])),
                cue,
                snapshot_id=snap.snapshot_id,
                ts=snap.ts,
            )
            if proto is not None:
                updated.append(proto.to_row())
        return updated

    def _zone_key_for_pose(self, x: float, y: float, room_lbl: str) -> str:
        """Find nearest existing zone around (x, y) or construct a stable zone bucket key."""
        best_id = ""
        best_d = 5.0
        px, py = float(x), float(y)
        for node in self._places._nodes.values():
            d = math.hypot(node.center_xy[0] - px, node.center_xy[1] - py)
            if d <= best_d:
                best_d = d
                best_id = node.place_id
        if best_id:
            return best_id
        if room_lbl and room_lbl != "unknown":
            return f"zone:{room_lbl}"
        return f"zone:grid:{int(round(px / 4.0))}_{int(round(py / 4.0))}"

    def _nearest_observed_zone(self, x: float, y: float, *, max_dist_m: float = 6.0) -> str:
        best_id = ""
        best_d = float(max_dist_m)
        px, py = float(x), float(y)
        for node in self._places._nodes.values():
            d = math.hypot(node.center_xy[0] - px, node.center_xy[1] - py)
            if d <= best_d and self._prevalence.has_zone_observations(node.place_id):
                best_d = d
                best_id = node.place_id
        if best_id:
            return best_id
        room, _ = self.infer_zone_room(px, py, radius_m=3.0)
        for zid in (f"zone:{room}", f"zone:grid:{int(round(px / 4.0))}_{int(round(py / 4.0))}"):
            if self._prevalence.has_zone_observations(zid):
                return zid
        return ""

    def _persist_snapshot_derived(
        self,
        snap: ViewSnapshot,
        *,
        bgr: np.ndarray | None = None,
        depth: np.ndarray | None = None,
        K: np.ndarray | None = None,
        cam_to_world: np.ndarray | None = None,
        D: np.ndarray | Sequence[float] | None = None,
        record_2026: bool = True,
    ) -> None:
        """Update place forest, ECROM prevalence, surprise gate, surfels, and persist asynchronously."""
        updated_protos = self._update_prototypes(snap)
        room_lbl = snap.room if snap.room != "unknown" else self.infer_zone_room(snap.x, snap.y, radius_m=3.0)[0]
        cleared_labels = tuple(
            dict.fromkeys(
                str(r.get("label") or str(r.get("site") or "").rpartition(":")[0].replace("_", " ")).strip().lower()
                for r in snap.reviews
                if r.get("state") in {"clear", "appearance_changed"} and (r.get("label") or r.get("site"))
            )
        )

        place = None
        pids: list[str] = []
        if room_lbl != "unknown" or snap.labels:
            prev_zone_id = self._places._last_zone_id
            place = self._places.upsert_zone(
                room_lbl,
                (snap.x, snap.y),
                snap.labels,
                ts=snap.ts,
                snapshot_id=snap.snapshot_id,
            )
            if cleared_labels:
                self._places.reconcile_visit(place.place_id, snap.labels, ts=snap.ts, cleared_labels=cleared_labels)
            pids = [place.place_id]
            if prev_zone_id and prev_zone_id != place.place_id and prev_zone_id in self._places._nodes:
                pids.append(prev_zone_id)

        zone_id = place.place_id if place is not None else self._zone_key_for_pose(snap.x, snap.y, room_lbl)
        self._last_zone_id = zone_id
        zone_rows: list[dict[str, Any]] = []
        new_event = None
        if record_2026:
            eff_ts = float(snap.ts or time.time())
            zone_rows = self._prevalence.record_observation(
                zone_id,
                room_lbl,
                snap.labels,
                ts=eff_ts,
                coverage=1.0,
                cleared_labels=cleared_labels,
            )
            eff_bgr = bgr if bgr is not None else (snap.full_bgr if snap.full_bgr is not None else snap.bgr)
            _, new_event = self._surprise.evaluate(
                zone_id,
                room_lbl,
                bgr=eff_bgr,
                depth=depth,
                labels=snap.labels,
                xyz=(snap.x, snap.y, snap.z),
                ts=eff_ts,
                snapshot_id=snap.snapshot_id,
            )
            if eff_bgr is not None and depth is not None and K is not None and cam_to_world is not None:
                self._ingest_snapshot_splats(snap, zone_id, eff_bgr, depth, K, cam_to_world, D=D)

        if not self._map_context:
            return
        _, map_id, epoch = self._map_context
        if not map_id or epoch <= 0:
            return
        if self._history is not None:
            if updated_protos:
                self._history.save_prototypes(map_id, epoch, updated_protos)
            if pids:
                self._history.save_places(map_id, epoch, [self._places._nodes[p].to_row() for p in pids])
            if zone_rows:
                self._history.save_zone_observations(map_id, epoch, zone_rows)
            if new_event is not None:
                self._history.save_episodic_events(map_id, epoch, [new_event.to_row()])
        has_retract = any(r["state"] in {"clear", "appearance_changed"} for r in snap.reviews)
        if has_retract or len(snap.regions) >= 2:
            graph = self._relation_graph()
            if self._history is not None:
                rows = graph.export_rows()
                if rows:
                    self._history.save_relations(map_id, epoch, rows)

    def remember_place(
        self,
        name: str,
        xyz: tuple[float, float, float],
        *,
        room: str = "",
        summary: str = "",
        source: str = "user_note",
        ts: float | None = None,
        snapshot_id: str = "",
    ) -> dict[str, Any]:
        """Store a named spot in the persistent place forest without adding a landmark."""
        eff_ts = float(ts if ts is not None else time.time())
        node = self._places.remember_spot(
            name,
            (float(xyz[0]), float(xyz[1])),
            room_label=room or "unknown",
            center_z=float(xyz[2]),
            summary=summary,
            source=source,
            ts=eff_ts,
            snapshot_id=snapshot_id,
        )
        if self._history is not None and self._map_context:
            _, map_id, epoch = self._map_context
            if map_id and epoch > 0:
                pids = [node.place_id]
                if node.parent_place_id and node.parent_place_id in self._places._nodes:
                    pids.append(node.parent_place_id)
                self._history.save_places(map_id, epoch, [self._places._nodes[p].to_row() for p in pids])
        return node.to_dict()

    def seed_layout_metadata(
        self,
        meta: Mapping[str, Any] | str | Path,
        *,
        ts: float | None = None,
    ) -> dict[str, Any]:
        """Seed level-1 room zones, level-2 POIs, and tour edges from layout_metadata.json."""
        data = json.loads(Path(meta).read_text(encoding="utf-8")) if isinstance(meta, (str, Path)) else dict(meta)
        eff_ts = float(ts if ts is not None else time.time())
        pois = data.get("pois") or {}
        zone_buckets: dict[str, list[tuple[str, Mapping[str, Any]]]] = {}
        for poi_key, info in pois.items():
            if not isinstance(info, Mapping):
                continue
            zone = str(info.get("zone") or poi_key)
            zone_buckets.setdefault(zone, []).append((str(poi_key), info))

        zone_nodes: dict[str, Any] = {}
        poi_to_zone: dict[str, str] = {}
        touched_ids: set[str] = set()
        for zone, items in zone_buckets.items():
            xs = [float(info["xyz"][0]) for _, info in items]
            ys = [float(info["xyz"][1]) for _, info in items]
            zs = [float(info["xyz"][2]) for _, info in items]
            canon = _canonical_room(zone)
            zone_low = zone.strip().lower()
            if canon == zone_low:
                z_rooms, _ = _room_terms(zone)
                if z_rooms:
                    canon = next(iter(sorted(z_rooms)))
                else:
                    for poi_key, info in items:
                        lbl = str(info.get("label") or poi_key)
                        p_rooms, _ = _room_terms(f"{poi_key} {lbl}")
                        if p_rooms:
                            canon = next(iter(sorted(p_rooms)))
                            break
            znode = self._places.upsert_zone(
                canon,
                (sum(xs) / len(xs), sum(ys) / len(ys)),
                [str(info.get("label") or pk) for pk, info in items],
                ts=eff_ts,
                center_z=sum(zs) / len(zs),
                radius_m=4.5,
                summary=zone,
                source="map_poi",
                link_last=False,
            )
            zone_nodes[zone] = znode
            touched_ids.add(znode.place_id)
            for poi_key, _info in items:
                poi_to_zone[poi_key] = znode.place_id

        poi_count = 0
        for zone, items in zone_buckets.items():
            znode = zone_nodes[zone]
            for poi_key, info in items:
                x, y, z = (float(v) for v in info["xyz"][:3])
                label = str(info.get("label") or poi_key).strip()
                spot = self._places.remember_spot(
                    label,
                    (x, y),
                    room_label=znode.room_label,
                    center_z=z,
                    summary=f"{poi_key} ({zone})",
                    source="map_poi",
                    ts=eff_ts,
                )
                spot.parent_place_id = znode.place_id
                touched_ids.add(spot.place_id)
                poi_count += 1

        edge_count = 0
        tours = data.get("recommended_tours") or {}
        for tour in tours.values():
            if not isinstance(tour, Mapping):
                continue
            seq = [
                poi_to_zone[str(wp.get("poi") or "")]
                for wp in (tour.get("waypoints") or ())
                if isinstance(wp, Mapping) and str(wp.get("poi") or "") in poi_to_zone
            ]
            for a_id, b_id in pairwise(seq):
                if self._places.link_zones(a_id, b_id):
                    edge_count += 1

        if self._history is not None and self._map_context and touched_ids:
            _, map_id, epoch = self._map_context
            if map_id and epoch > 0:
                self._history.save_places(
                    map_id,
                    epoch,
                    [self._places._nodes[pid].to_row() for pid in touched_ids if pid in self._places._nodes],
                )
        return {
            "world_id": str(data.get("id") or ""),
            "zones": len(zone_nodes),
            "pois": poi_count,
            "edges": edge_count,
        }

    def query_places(
        self,
        text: str = "",
        *,
        room: str = "",
        near_xy: tuple[float, float] | None = None,
        limit: int = 8,
    ) -> list[dict[str, Any]]:
        """Query hierarchical remembered rooms and named spots."""
        return self._places.query(text, room_label=room, near_xy=near_xy, limit=limit)

    def place_at(self, x: float, y: float) -> dict[str, Any] | None:
        """Return the nearest persisted spot or enclosing room for coordinates ``(x, y)``."""
        node = self._places.place_at(x, y)
        return node.to_dict() if node is not None else None

    def get_snapshot(self, snapshot_id: str) -> ViewSnapshot | None:
        key = str(snapshot_id or "").strip().lower()
        if not key:
            return None
        if self._support_tail is not None and self._support_tail.snapshot_id.lower() == key:
            return self._support_tail
        if hit := self._snapshot_by_id.get(key):
            return hit
        return next(iter(self._saved_views(snapshot_id=key)), None)

    def sighting_refs(self, selections: Sequence[tuple[str, str]]) -> dict[str, Any]:
        """Resolve the cited detections without promoting later surface reviews to sightings."""
        _, map_id, epoch = self._map_context or ("", "", 0)
        views = []
        for snapshot_id, site in selections:
            photo = self.get_snapshot(snapshot_id)
            if photo is None:
                return {"error": "snapshot_unavailable"}
            subject = next((obj for obj in photo.regions if obj.site == site), None)
            if subject is None or subject.box is None:
                return {"error": "region_unavailable"}
            views.append({
                "snapshot_id": photo.snapshot_id, "site": site, "session_id": photo.session_id,
                "sequence": photo.sequence, "ts": photo.ts, "label": subject.target.label, "box": list(subject.box),
            })
        return {"map_id": map_id, "map_content_epoch": epoch, "views": views}

    def match_snapshot(self, hit: Mapping[str, Any]) -> ViewSnapshot | None:
        """Join a memory index hit to the exact capture in this navigation context."""
        if self._map_context is None or self._map_context[1:] != (hit.get("map_id"), hit.get("map_content_epoch")):
            return None
        sequence, ts = hit.get("sequence"), hit.get("ts")
        return next((v for v in reversed(self._snapshots) if v.sequence == sequence and v.ts == ts), None)

    def can_revisit(self, view: ViewSnapshot, query: str) -> bool:
        """Keep a contradicted sighting readable without letting a label index revive it."""
        sites = {obj.site for obj in view.regions if _label_matches_query(obj.target.label, query)}
        if not sites:
            return True
        for later in reversed(self._snapshots):
            if (later.ts, later.sequence) <= (view.ts, view.sequence):
                break
            for review in later.reviews:
                if review["state"] in {"clear", "appearance_changed"}:
                    sites.discard(review["site"])
        return bool(sites)

    def review_snapshot(self, snapshot_id: str, target: ObjectTarget, verdict: str, *, confirmed: bool) -> None:
        """Attach the verdict to the frame actually examined, even if newer views arrived."""
        snap = self.get_snapshot(snapshot_id)
        if snap is None or snap.verification is None:
            return
        snap.verification.update(verdict=verdict, confirmed=confirmed)
        if confirmed:
            snap.labels = tuple(dict.fromkeys((*snap.labels, target.label)))
            snap.objects = tuple(dict.fromkeys((*snap.objects, target)))
        self._store_view(snap)
        self._revision += 1

    def _evidence_frames(
        self, views: dict[str, ViewSnapshot], sites: set[str] | None, since: float | None, as_of: float | None,
        *, with_depth: bool = False,
    ) -> Iterable[dict[str, Any]]:
        """Merge resident captures with older metadata, giving unsaved edits precedence."""
        if self._history is not None and self._map_context and (
            len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
        ):
            _, map_id, epoch = self._map_context
            for frame in self._history.store.site_history(
                map_id, epoch, since=since, as_of=as_of, sites=tuple(sites or ()),
            ):
                if frame["snapshot_id"] not in views:
                    yield frame
        for view in views.values():
            if view.regions or view.reviews:
                meta = view.to_meta()
                meta["regions"] = [r.saved_region(with_depth=with_depth) for r in view.regions]
                meta["yaw"] = view.yaw
                yield meta

    def _full_site_events_index(self) -> dict[str, list[SiteEvent]]:
        tail_id = self._support_tail.snapshot_id if self._support_tail is not None else ""
        sig = (self._revision, len(self._archive), tail_id)
        if self._site_events_cache is not None and self._site_events_cache[0] == sig:
            return self._site_events_cache[1]
        views = {v.snapshot_id: v for v in self._retained_views(None)}
        grouped: dict[str, list[SiteEvent]] = {}
        if self._history is not None and self._map_context and (
            len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
        ):
            _, map_id, epoch = self._map_context
            for frame in self._history.store.site_history(map_id, epoch):
                if frame["snapshot_id"] not in views:
                    for event in SiteEvent.from_frame(frame):
                        grouped.setdefault(event.site, []).append(event)
        for view in views.values():
            if view.regions or view.reviews:
                for event in SiteEvent.from_snapshot(view):
                    grouped.setdefault(event.site, []).append(event)
        for events in grouped.values():
            events.sort(key=lambda e: (e.ts, e.sequence))
        self._site_events_cache = (sig, grouped)
        return grouped

    def _site_events(
        self, text: str = "", sites: set[str] | None = None, *, views: dict[str, ViewSnapshot] | None = None,
        since: float | None = None, as_of: float | None = None, relative: str = "", pivot: tuple[float, int] | None = None,
    ) -> dict[str, list[SiteEvent]]:
        colour = _query_colour(text)
        grouped: dict[str, list[SiteEvent]] = {}
        if views is None:
            index = self._full_site_events_index()
            cand_sites = [s for s in sites if s in index] if sites is not None else index.keys()
            for site in cand_sites:
                filtered = [
                    e for e in index[site]
                    if (since is None or e.ts >= since)
                    and (as_of is None or e.ts <= as_of)
                    and in_time_range((e.ts, e.sequence), relative, pivot)
                    and _label_matches_query(e.label, text)
                ]
                if not filtered:
                    continue
                if colour:
                    if not any(e.colour == colour for e in filtered):
                        continue
                    filtered = [e for e in filtered if e.colour == colour or (e.state != "seen" and not e.colour)]
                grouped[site] = filtered
            return grouped

        if self._history is not None and self._map_context and (
            len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
        ):
            _, map_id, epoch = self._map_context
            for frame in self._history.store.site_history(
                map_id, epoch, since=since, as_of=as_of, sites=tuple(sites or ()),
            ):
                if frame["snapshot_id"] not in views and in_time_range((frame["ts"], frame["sequence"]), relative, pivot):
                    for event in SiteEvent.from_frame(frame):
                        if (sites is None or event.site in sites) and _label_matches_query(event.label, text):
                            grouped.setdefault(event.site, []).append(event)
        for view in views.values():
            if (view.regions or view.reviews) and in_time_range((view.ts, view.sequence), relative, pivot):
                for event in SiteEvent.from_snapshot(view):
                    if (sites is None or event.site in sites) and _label_matches_query(event.label, text):
                        grouped.setdefault(event.site, []).append(event)

        for site, events in list(grouped.items()):
            events.sort(key=lambda e: (e.ts, e.sequence))
            if colour:
                if not any(e.colour == colour for e in events):
                    del grouped[site]
                else:
                    grouped[site] = [e for e in events if e.colour == colour or (e.state != "seen" and not e.colour)]
        return grouped

    def latest_sighting(
        self, target: str, *, since: float | None = None, as_of: float | None = None,
        supports: tuple[str, ...] = (),
    ) -> tuple[ViewSnapshot | None, set[str]]:
        """Find the last photographed detection, keeping support evidence tied to that frame."""
        grouped = self._site_events(target, since=since, as_of=as_of)
        seen = [e for events in grouped.values() for e in events if e.state == "seen" and e.box]
        on_surface = set()
        if supports and seen:
            on_surface = {
                (rel.subject_site, sid)
                for rel in self._relation_graph().query(predicate="on", as_of=as_of)
                if rel.object_label.lower() in supports
                for sid in rel.support_snapshots
            }
            supported = [e for e in seen if (e.site, e.snapshot_id) in on_surface]
            if supported:
                seen = supported
        if not seen:
            return None, set()
        latest = max(seen, key=lambda e: (e.ts, e.sequence))
        return self.get_snapshot(latest.snapshot_id), {s for s, sid in on_surface if sid == latest.snapshot_id}

    def _relation_matched_sites(
        self,
        predicate: str,
        anchor: str,
        *,
        as_of: float | None = None,
        active_only: bool = False,
    ) -> set[str]:
        return relation_matched_sites(
            self._relation_graph(), predicate, anchor, as_of=as_of, active_only=active_only,
        )

    def anchor_positions(self, anchor: str, *, as_of: float | None = None) -> list[tuple[float, float]]:
        """Return unique `(x, y)` coordinates of observed landmarks or archived sites matching `anchor`."""
        anchor_q = str(anchor or "").strip()
        if not anchor_q:
            return []
        coords: list[tuple[float, float]] = []
        seen: set[tuple[float, float]] = set()
        for node in self._nodes:
            if _label_matches_query(node.label, anchor_q) or (
                anchor_q in ("桌子", "桌") and node.label.strip().lower() in _SUPPORT_LABELS
            ):
                xy = (float(node.x), float(node.y))
                if xy not in seen:
                    seen.add(xy)
                    coords.append(xy)
        if coords:
            return coords
        grouped = self._site_events(anchor_q, as_of=as_of)
        if not grouped and anchor_q in ("桌子", "桌"):
            grouped = {
                site: evs
                for site, evs in self._full_site_events_index().items()
                if evs and evs[-1].label.strip().lower() in _SUPPORT_LABELS
                and (as_of is None or any(e.ts <= as_of for e in evs))
            }
        for events in grouped.values():
            filtered = [e for e in events if as_of is None or e.ts <= as_of]
            if not filtered or filtered[-1].state in {"clear", "appearance_changed"}:
                continue
            last_seen = next((e for e in reversed(filtered) if e.state == "seen"), None)
            if last_seen is None:
                continue
            xy = (float(last_seen.position[0]), float(last_seen.position[1]))
            if xy not in seen:
                seen.add(xy)
                coords.append(xy)
        return coords

    def support_visit_stats(
        self,
        target: str,
        *,
        as_of: float | None = None,
        since: float | None = None,
    ) -> dict[str, dict[str, Any]]:
        """Track how often support surfaces were clearly seen vs confirmed holding `target`."""
        return compute_support_visit_stats(
            self._full_site_events_index(), self._relation_graph(), target, as_of=as_of, since=since,
        )

    def _resolve_place_room(self, x: float, y: float) -> str:
        node = self._places.place_at(x, y)
        if node is not None and node.room_label and node.room_label != "unknown":
            return node.room_label
        room, _ = self.infer_zone_room(x, y, radius_m=3.0)
        return room

    def location_history(
        self,
        target: str,
        *,
        as_of: float | None = None,
        room: str = "",
    ) -> list[dict[str, Any]]:
        """Rank inspection leads by active state, room, colour, relation, and support presence rate."""
        subject, _, _ = parse_relation_filter(target)
        grouped = self._site_events(subject, as_of=as_of)
        return compute_location_history(
            target,
            grouped,
            self._full_site_events_index(),
            self._relation_graph(),
            as_of=as_of,
            room=room,
            place_at_fn=self._resolve_place_room,
        )

    def resolve_target(
        self,
        target: str,
        *,
        room: str = "",
        snapshot_id: str = "",
        site: str = "",
        as_of: float | None = None,
    ) -> dict[str, Any]:
        """Resolve a compound target query with constraint matching and ambiguity detection."""
        if snapshot_id and site:
            snap = self.get_snapshot(snapshot_id)
            if snap is not None:
                region = next((r for r in snap.regions if r.site == site), None)
                if region is not None:
                    v_room = snap.room if (snap.room and snap.room != "unknown") else self._resolve_place_room(snap.x, snap.y)
                    return {
                        "spec": {
                            "raw": str(target or "").strip(),
                            "label": region.target.label,
                            "colour": region.colour,
                            "room": v_room if v_room != "unknown" else "",
                            "relation": "",
                            "anchor": "",
                        },
                        "status": "resolved_exact",
                        "clarity_score": 0.95,
                        "best": {
                            "site": site,
                            "label": region.target.label,
                            "colour": region.colour,
                            "object_position": list(region.target.position),
                            "snapshot_id": snapshot_id,
                            "state": "seen",
                            "room": v_room,
                            "matched_constraints": ["explicit_reference"],
                            "missing_constraints": [],
                        },
                        "alternatives": [],
                        "support_leads": [],
                        "cleared_count": 0,
                        "clarification": None,
                        "nbv_recommended": False,
                    }
        locations = self.location_history(target, as_of=as_of, room=room)
        has_active = any(row.get("state") not in {"clear", "appearance_changed"} for row in locations)
        support_leads = (
            self.recall_support_surfaces(target, room=room, as_of=as_of)["views"]
            if not has_active
            else []
        )
        return resolve_target_candidates(
            target,
            locations,
            room=room,
            place_at_fn=self._resolve_place_room,
            prototype_bins_fn=lambda s: len(self._prototypes.bins_for(s)),
            support_leads=support_leads,
            assess_pair_fn=lambda a, b: self.assess_sites(a, b, as_of=as_of),
        )

    def _episodes(
        self, views: dict[str, ViewSnapshot], text: str, sites: set[str] | None,
        since: float | None, as_of: float | None, relative: str, pivot: tuple[float, int] | None,
        *, all_frames: bool = False,
    ) -> tuple[list[dict[str, Any]], dict[str, list[SiteEvent]]]:
        """Project observations and their later reviews independently of the image ranking."""
        grouped = self._site_events(text, sites, views=views, since=since, as_of=as_of, relative=relative, pivot=pivot)
        colour = _query_colour(text)
        evidence: dict[str, dict[str, Any]] = {}
        steps: dict[str, list[SiteEvent]] = {}
        for site, events in grouped.items():
            item, anchors = summarize_episode(events)
            evidence[site] = item
            for event in (events if all_frames else anchors):
                steps.setdefault(event.snapshot_id, []).append(event)

        if as_of is None and since is None and pivot is None:
            for node in self._nodes:
                if node.site in evidence and (not colour or node.colour == colour):
                    evidence[node.site].update(last_seen_ts=node.last_seen, observed_sequence=node.sequence)
        return sorted(evidence.values(), key=lambda r: r["last_seen_ts"], reverse=True), steps

    def _load_photos(
        self, by_id: dict[str, ViewSnapshot], ids: Sequence[str], as_of: float | None,
    ) -> None:
        missing = tuple(int(key[5:]) for key in ids if key not in by_id)
        if missing:
            for view in self._saved_views(as_of, numbers=missing):
                by_id[view.snapshot_id] = view

    def _image_scores(
        self, by_id: dict[str, ViewSnapshot], text: str, similar_to: str, as_of: float | None,
    ) -> dict[str, float]:
        _, map_id, epoch = self._map_context or ("", "", 0)
        rank = getattr(self._vectors, "rank_images", None)
        if callable(rank):
            images = {v.snapshot_id: (v.ts, v.bgr) for v in by_id.values()}
            # Expand an object alias without discarding colours and spatial relations.
            prompt = text.strip()
            if not prompt.isascii():
                for aliases, key in _TARGET_SYNONYMS:
                    if prompt in aliases:
                        prompt = key
                        break
                    if any(alias in prompt for alias in aliases):
                        prompt = f"{prompt} {key}"
                        break
            scores: dict[str, float] = rank(
                prompt, images, similar_to=similar_to, map_id=map_id, epoch=epoch, as_of=as_of,
                store=self._history.store if self._history is not None else None,
            )
            # Score the whole archive but only decode the best missing photos for display.
            best = sorted(scores, key=scores.__getitem__, reverse=True)[:self._max_snapshots]
            self._load_photos(by_id, best, as_of)
            return scores
        return {}

    @staticmethod
    def _rank_photos(
        by_id: dict[str, ViewSnapshot], text: str, matching: set[str],
        similar_to: str, scores: dict[str, float],
    ) -> tuple[list[str], set[str]]:
        colour = _query_colour(text)
        views = list(by_id.values())
        matched = {
            v.snapshot_id for v in views
            if (any(o.site in matching and o.colour == colour for o in v.regions) if colour
                else any(_label_matches_query(lbl, text) for lbl in v.labels))
        }
        reviewed = {v.snapshot_id for v in views if any(r["site"] in matching for r in v.reviews)}
        if similar_to:
            views = [v for v in views if v.snapshot_id in scores]
            views.sort(key=lambda v: (scores[v.snapshot_id], v.ts, v.sequence), reverse=True)
        else:
            views.sort(key=lambda v: (
                v.snapshot_id in matched,
                0.0 if v.snapshot_id in matched else scores.get(v.snapshot_id, -2.0),
                v.ts, v.sequence,
            ), reverse=True)
        if scores:
            # The best frame from each visit precedes repeats within its match group.
            visits = set()
            repeats = set()
            for v in views:
                if v.visit is None:
                    continue
                group = v.snapshot_id in matched and not similar_to
                visit = (group, v.session_id, v.source_generation, v.visit)
                if visit in visits:
                    repeats.add(v.snapshot_id)
                visits.add(visit)
            views.sort(key=lambda v: (
                not similar_to and v.snapshot_id not in matched, v.snapshot_id in repeats,
            ))
        if reviewed and not similar_to:
            latest = max((by_id[key] for key in reviewed), key=lambda v: (v.ts, v.sequence))
            if views[0] is not latest:
                views = views[:1] + [latest] + [v for v in views[1:] if v is not latest]
        return [v.snapshot_id for v in views], matched

    def _region_photo(self, view: ViewSnapshot, site: str) -> tuple[dict[str, Any], bytes] | None:
        """Read a direct detection. A projected position cannot supply an object's pixels."""
        obj = next((o for o in view.regions if o.site == site), None)
        if obj is None or obj.box is None or view.frame_size is None:
            return None
        crop = obj.detail
        stored = None
        if crop is None and self._history is not None and self._map_context:
            _, map_id, epoch = self._map_context
            stored = self._history.store.load_crop(map_id, epoch, int(view.snapshot_id[5:]), site)
        source = "capture"
        if stored:
            data, width, height = stored
        else:
            if crop is None:
                source = "thumbnail"
                crop = thumbnail_crop(view.bgr, view.frame_size, obj.box)
                if not crop.size:
                    return None
            height, width = crop.shape[:2]
            data = encode_jpeg(crop)
        return {
            "snapshot_id": view.snapshot_id, "ts": view.ts, "sequence": view.sequence,
            "session_id": view.session_id, "archived": view.archived, "object_position": list(obj.target.position),
            "match": {"site": site, "label": obj.target.label, "colour": obj.colour,
                      "box": list(obj.box), "size": [width, height], "source": source},
        }, data

    def object_reference(self, reference: dict[str, str]) -> ObjectReference | None:
        """Read the original pixels once, even if later captures evict the viewpoint."""
        if not isinstance(reference, dict):
            return None
        view = self.get_snapshot(reference.get("snapshot_id", ""))
        site = reference.get("site", "")
        photo = self._region_photo(view, site) if view and site else None
        if not view or not photo:
            return None
        url = "data:image/jpeg;base64," + base64.b64encode(photo[1]).decode("ascii")
        return ObjectReference(view.snapshot_id, site, url)

    def rank_regions(
        self, snapshot_id: str, site: str, *, companions: Sequence[tuple[ViewSnapshot, str]] = (),
        views: dict[str, ViewSnapshot] | None = None, relative: str = "after", since: float | None = None,
        as_of: float | None = None, exclude_sites: Sequence[str] = (), after: str = "", jpeg: bytes | None = None,
        allow_local_fallback: bool = False,
    ) -> dict[str, Any]:
        """Rank indexed detections, fusing cached Lab/patch cues with optional CLIP-free fallback."""
        if views is None:
            if self._support_tail is not None:
                self._name_view(self._support_tail)
            views = {v.snapshot_id: v for v in self._retained_views(as_of)}
        selected = views.get(snapshot_id) or self.get_snapshot(snapshot_id)
        if selected is None:
            return {"error": "snapshot_unavailable"}
        return rank_region_candidates(
            selected,
            site,
            views,
            map_context=self._map_context,
            history=self._history,
            vectors=self._vectors,
            region_photo_fn=self._region_photo,
            site_events_fn=self._site_events,
            companions=companions,
            relative=relative,
            since=since,
            as_of=as_of,
            exclude_sites=exclude_sites,
            after=after,
            jpeg=jpeg,
            allow_local_fallback=allow_local_fallback,
        )

    def _region_recall(
        self, selected: ViewSnapshot, site: str, views: dict[str, ViewSnapshot], *,
        detail: bool, relative: str, since: float | None, as_of: float | None,
        exclude_sites: Sequence[str], after: str, relations: bool = False,
    ) -> dict[str, Any]:
        photo = self._region_photo(selected, site)
        if not photo:
            return {"error": "region_unavailable", "views": []}
        ref, jpeg = photo
        _, map_id, epoch = self._map_context or ("", "", 0)
        result: dict[str, Any] = {
            "source": "visual_history", "map_id": map_id, "map_content_epoch": epoch, "views": [],
        }
        if relations:
            result["relations"] = self.query_relations(site=site, as_of=as_of)
        url = "data:image/jpeg;base64," + base64.b64encode(jpeg).decode("ascii")
        if detail:
            result.update(detail=ref.pop("match"), views=[ref], image_data_url=url)
            return result
        ranking = self.rank_regions(
            selected.snapshot_id, site, views=views, relative=relative, since=since, as_of=as_of,
            exclude_sites=exclude_sites, after=after, jpeg=jpeg,
        )
        if "error" in ranking:
            return {"error": ranking["error"], "views": []}
        if "indexing" in ranking:
            result.update(
                indexing=ranking["indexing"], reference={**ref, "site": site, "relative": relative},
                exclude_sites=list(exclude_sites), since=since, as_of=as_of, after=after,
            )
            return result
        result.update(
            candidates=True, image_model=ranking["image_model"], total_sites=ranking["total_sites"], image_data_urls=[url],
            reference={**ref, "site": site, "relative": relative, "co_visible": ranking["co_visible"]},
            exclude_sites=sorted(exclude_sites), since=since, as_of=as_of,
        )
        if "next_after" in ranking:
            result["next_after"] = ranking["next_after"]
        grouped = ranking["events"]
        self._load_photos(views, [v["snapshot_id"] for v in ranking["candidates"]], as_of)
        ref_img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR) if jpeg else None
        ref_hist = extract_lab_hist(ref_img) if ref_img is not None and ref_img.size else None
        ref_patches = extract_crop_patches(ref_img) if ref_img is not None and ref_img.size else None
        ref_colour = str(ref["match"]["colour"])
        ref_events = grouped.get(site, [])
        # The selected example may be outside the search interval.
        if not any(e.snapshot_id == selected.snapshot_id for e in ref_events):
            ref_events.append(SiteEvent(
                selected.snapshot_id, selected.ts, selected.sequence, site,
                str(ref["match"]["label"]), ref_colour, tuple(ref["object_position"]),
                "seen", selected.ts, selected.sequence, None, ref["match"].get("box"),
            ))
        ref_cue = AppearanceCue(lab_hist=ref_hist, patches=ref_patches, colour_tag=ref_colour)
        for candidate in ranking["candidates"]:
            place, sid = candidate["site"], candidate["snapshot_id"]
            view = views.get(sid)
            winner = self._region_photo(view, place) if view else None
            if winner:
                meta, data = winner
                distance = math.dist(ref["object_position"], meta["object_position"])
                cand_img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if data else None
                cand_hist = extract_lab_hist(cand_img) if cand_img is not None and cand_img.size else None
                cand_patches = extract_crop_patches(cand_img) if cand_img is not None and cand_img.size else None
                cand_colour = str(meta["match"]["colour"])
                cand_events = grouped[place]
                latest = cand_events[-1]
                verdict = assess_site_identity(
                    ref_events,
                    cand_events,
                    ref_cue,
                    AppearanceCue(lab_hist=cand_hist, patches=cand_patches, colour_tag=cand_colour),
                )
                result["views"].append({
                    **meta, "image_score": candidate["image_score"], "distance_m": round(distance, 3),
                    "site_status": {"state": latest.state, "snapshot_id": latest.snapshot_id, "ts": latest.ts},
                    "identity": {
                        "state": verdict.state,
                        "is_proven": verdict.is_proven,
                        "needs_disambiguation": verdict.needs_disambiguation,
                        "color_sim": verdict.color_sim,
                        "patch_mnn_frac": verdict.patch_mnn_frac,
                        "patch_mnn_sim": verdict.patch_mnn_sim,
                        "reasons": list(verdict.reasons),
                    },
                })
                result["image_data_urls"].append("data:image/jpeg;base64," + base64.b64encode(data).decode("ascii"))
        return result

    def recall_support_surfaces(
        self,
        query: str = "",
        *,
        room: str = "",
        since: float | None = None,
        as_of: float | None = None,
        limit: int = 6,
    ) -> dict[str, Any]:
        """Return retained high-res crops of visited support surfaces for retroactive inspection."""
        _, map_id, epoch = self._map_context or ("", "", 0)
        saved = self._archive if as_of is None else self._saved_views(as_of)
        views = [
            v for v in (*saved, *self._snapshots)
            if (as_of is None or v.ts <= as_of) and (since is None or v.ts >= since)
        ]
        q_rooms, q_tokens = _room_terms(query)
        room_filter = _canonical_room(room) if room else ""
        if room_filter and room_filter != "unknown":
            q_rooms.add(room_filter)
        label_hits = {lbl for lbl in _SUPPORT_LABELS if lbl in str(query or "").lower()}

        # Pick the highest-resolution (then newest) retained crop per support site.
        best_by_site: dict[str, tuple[tuple[int, float, int], ViewSnapshot, FrameObject]] = {}
        for view in views:
            v_room = _canonical_room(view.room) if view.room else "unknown"
            if v_room == "unknown":
                place = self._places.place_at(view.x, view.y)
                if place is not None:
                    v_room = _canonical_room(place.room_label)
            for region in view.regions:
                lbl = region.target.label.strip().lower()
                if not region.site or lbl not in _SUPPORT_LABELS or region.box is None:
                    continue
                if room_filter and room_filter != "unknown" and v_room != room_filter:
                    continue
                bw = max(0, int(region.box[2]) - int(region.box[0]))
                bh = max(0, int(region.box[3]) - int(region.box[1]))
                score_match = 0
                if q_rooms and v_room in q_rooms:
                    score_match += 2
                if label_hits and lbl in label_hits:
                    score_match += 2
                if q_tokens and lbl in q_tokens:
                    score_match += 1
                rank = (score_match, bw * bh, float(view.ts))
                prev = best_by_site.get(region.site)
                if prev is None or rank > prev[0]:
                    best_by_site[region.site] = (rank, view, region)

        ordered = sorted(best_by_site.values(), key=lambda row: row[0], reverse=True)
        out_views: list[dict[str, Any]] = []
        image_urls: list[str] = []
        for _, view, region in ordered[: max(1, int(limit))]:
            photo = self._region_photo(view, region.site)
            if photo is None:
                continue
            meta, data = photo
            v_room = view.room if view.room and view.room != "unknown" else ""
            if not v_room:
                place = self._places.place_at(view.x, view.y)
                if place is not None and place.room_label != "unknown":
                    v_room = place.room_label
            out_views.append({
                "snapshot_id": view.snapshot_id,
                "site": region.site,
                "label": region.target.label,
                "room": v_room or "unknown",
                "ts": view.ts,
                "object_position": list(region.target.position),
                "size": meta["match"]["size"],
                "crop_source": meta["match"]["source"],
                "observed_from": [view.x, view.y, view.z],
            })
            image_urls.append("data:image/jpeg;base64," + base64.b64encode(data).decode("ascii"))
        return {
            "source": "support_surface_archive",
            "map_id": map_id,
            "map_content_epoch": epoch,
            "query": query,
            "views": out_views,
            "image_data_urls": image_urls,
        }

    def recall(
        self, text: str, *, snapshot_id: str = "", after: str = "", as_of: float | None = None,
        similar_to: str = "", timeline: bool = False, since: float | None = None, site: str = "",
        relative: str = "", detail: bool = False, exclude_sites: Sequence[str] = (), all_frames: bool = False,
        relations: bool = False, support_surfaces: bool = False,
    ) -> dict[str, Any]:
        """Read historical photos or a chronological account of changes at the requested sites."""
        from decision.vision.vlm_scene import encode_image_b64

        if support_surfaces:
            return self.recall_support_surfaces(text, since=since, as_of=as_of)

        timeline = timeline or all_frames
        if detail:
            if not snapshot_id or not site:
                return {"error": "detail_reference_required", "views": []}
            if relative or timeline or similar_to or after or since is not None:
                return {"error": "detail_filters_conflict", "views": []}
        if relative and relative not in ("before", "through", "after"):
            return {"error": "invalid_relative", "views": []}
        region_search = bool(similar_to and site)
        if relative and not (snapshot_id or region_search):
            return {"error": "snapshot_required", "views": []}
        if exclude_sites and not region_search:
            return {"error": "region_reference_required", "views": []}
        if region_search and snapshot_id:
            return {"error": "choose_one_reference", "views": []}
        timeline = timeline or (not region_search and (since is not None or bool(site or relative)))
        if timeline and similar_to:
            return {"error": "choose_timeline_or_similarity", "views": []}
        if since is not None and as_of is not None and since > as_of:
            return {"error": "invalid_time_range", "views": []}
        subject, rel_predicate, rel_anchor = parse_relation_filter(text)
        text_query = subject if (rel_predicate and rel_anchor) else text
        rel_sites: set[str] = set()
        if rel_predicate and rel_anchor:
            rel_sites = self._relation_matched_sites(rel_predicate, rel_anchor, as_of=as_of)

        saved = self._archive if timeline or region_search or as_of is None else self._saved_views(as_of)
        by_id = {
            v.snapshot_id: v for v in (*saved, *self._snapshots)
            if (as_of is None or v.ts <= as_of) and (since is None or v.ts >= since)
        }
        pinned = snapshot_id or similar_to
        tail = self._support_tail
        if (tail is not None and (timeline or region_search or (pinned and pinned == tail.snapshot_id))
                and (as_of is None or tail.ts <= as_of) and (since is None or tail.ts >= since)):
            self._name_view(tail)
            by_id[tail.snapshot_id] = tail
        sites = {site} if site else (set(rel_sites) if rel_sites else None)
        pivot = None
        if pinned:
            selected = by_id.get(pinned) or self.get_snapshot(pinned)
            if selected is None or (as_of is not None and selected.ts > as_of):
                return {"error": "snapshot_unavailable", "views": []}
            if detail or region_search:
                return self._region_recall(selected, site, by_id, detail=detail, relative=relative,
                                           since=since, as_of=as_of, exclude_sites=exclude_sites, after=after,
                                           relations=relations)
            # A prior photo may identify the site without contributing to this interval.
            if since is None or selected.ts >= since:
                by_id[selected.snapshot_id] = selected
            if snapshot_id:
                snapshot_id = selected.snapshot_id
                focus = {region.site for region in selected.regions}
                focus.update(review["site"] for review in selected.reviews)
                if site and site not in focus:
                    return {"error": "site_unavailable", "views": []}
                sites = sites or focus
                if relative:
                    pivot = selected.ts, selected.sequence
            else:
                similar_to = selected.snapshot_id
        elif not timeline and text_query and len(by_id) >= self._max_snapshots:
            for view in self._saved_views(as_of, text=text_query):
                by_id.setdefault(view.snapshot_id, view)
        _, map_id, epoch = self._map_context or ("", "", 0)
        scores: dict[str, float] = {}
        if not timeline and not snapshot_id and (similar_to or text.strip()) and by_id:
            scores = self._image_scores(by_id, text, similar_to, as_of)
            if similar_to and len(by_id) > 1 and not scores:
                return {"error": "image_encoder_unavailable", "views": []}

        evidence, steps = self._episodes(by_id, text_query, sites, since, as_of, relative, pivot, all_frames=all_frames)
        if timeline:
            ids = sorted(steps, key=lambda key: (steps[key][0].ts, steps[key][0].sequence))
            matched = {key for key, events in steps.items() if any(e.state == "seen" for e in events)}
        else:
            matching = {row["site"] for row in evidence}
            ids, matched = self._rank_photos(by_id, text_query, matching, "" if snapshot_id else similar_to, scores)
            if snapshot_id:
                ids = [snapshot_id]

        if after and (timeline or not snapshot_id):
            if after not in ids:
                return {"error": "snapshot_unavailable", "views": []}
            ids = ids[ids.index(after) + 1:]
        self._load_photos(by_id, ids[:6], as_of)
        page = [by_id[key] for key in ids[:6] if key in by_id]
        result: dict[str, Any] = {
            "source": "visual_history", "map_id": map_id, "map_content_epoch": epoch,
            "query": text, "views": [], "evidence": evidence[:12],
            "region_search": bool(getattr(self._vectors, "image_model", "")),
        }
        if relations or (rel_predicate and rel_anchor):
            if rel_predicate and rel_anchor:
                anchor_table = rel_anchor in ("桌子", "桌")
                rels = self.query_relations(site=site, predicate=rel_predicate, as_of=as_of)
                result["relations"] = [
                    r for r in rels
                    if (
                        _label_matches_query(r["subject_label"], subject)
                        and (
                            _label_matches_query(r["object_label"], rel_anchor)
                            or (anchor_table and r["object_label"].strip().lower() in _SUPPORT_LABELS)
                        )
                    ) or (
                        rel_predicate == "next_to"
                        and _label_matches_query(r["object_label"], subject)
                        and (
                            _label_matches_query(r["subject_label"], rel_anchor)
                            or (anchor_table and r["subject_label"].strip().lower() in _SUPPORT_LABELS)
                        )
                    )
                ]
            else:
                rel_label = "" if site else text_query.strip()
                result["relations"] = self.query_relations(site=site, label=rel_label, as_of=as_of)
        if not timeline and as_of is not None:
            result["as_of"] = as_of
        if timeline:
            result.update(timeline=True, since=since, as_of=as_of, total_frames=len(steps))
            if all_frames:
                result["all_frames"] = True
            if pivot is not None:
                result["reference"] = {"snapshot_id": snapshot_id, "site": site, "relative": relative, "ts": pivot[0]}
            frames = [steps[view.snapshot_id] for view in page]
            page_sites = {e.site for frame_events in frames for e in frame_events}
            result["evidence"] = [row for row in evidence if row["site"] in page_sites]
            comparison = compare_sites(evidence, frames)
            if comparison:
                result["comparison"] = comparison
        if not page:
            return result
        if len(ids) > 6:
            result["next_after"] = page[-1].snapshot_id
        frame, rects = _history_sheet(page)
        result["sheet_size"] = [frame.shape[1], frame.shape[0]]
        for view, rect in zip(page, rects):
            meta = view.to_meta()
            meta["observed_from"] = [meta.pop(axis) for axis in ("x", "y", "z")]
            meta["label_match"] = view.snapshot_id in matched
            if timeline or any(obj.box for obj in view.regions):
                meta["image_rect"] = rect
                if view.frame_size:
                    meta["frame_size"] = list(view.frame_size)
                if view.regions:
                    # Direct detections remain selectable even if another site's review selected this frame.
                    meta["subjects"] = [
                        {"site": obj.site, "label": obj.target.label, "colour": obj.colour,
                         "box": list(obj.box) if obj.box else None}
                        for obj in view.regions
                    ]
            if timeline:
                meta["events"] = [
                    {"site": e.site, "state": e.state, "label": e.label, "colour": e.colour,
                     "object_position": list(e.position), "box": list(e.box) if e.box else None} for e in steps[view.snapshot_id]
                ]
            if view.snapshot_id in scores:
                meta["image_score"] = round(scores[view.snapshot_id], 5)
            result["views"].append(meta)

        # The contact sheet is already made of thumbnails. Keep their captions legible.
        encoded = encode_image_b64(frame, max_dim=max(frame.shape[:2]))
        if encoded:
            result["image_data_url"] = f"data:image/jpeg;base64,{encoded}"
        return result

    @staticmethod
    def _apply_view_to_relations(graph: TemporalRelationGraph, view: ViewSnapshot) -> None:
        apply_view_to_relations(graph, view)

    def _relation_graph(self, as_of: float | None = None) -> TemporalRelationGraph:
        """Project relations in capture order, including persisted edges and archived clearances."""
        tail_id = (
            self._support_tail.snapshot_id
            if (self._support_tail is not None and self._support_tail.snapshot_id)
            else ""
        )
        if self._relations is None or self._relations_dirty or tail_id != self._relations_tail_id:
            views = self._retained_views(None)
            spilled: Iterable[Mapping[str, Any]] = ()
            if self._history is not None and self._map_context and (
                len(self._archive) >= self._max_snapshots or len(self._snapshots) >= self._max_snapshots
            ):
                _, map_id, epoch = self._map_context
                spilled = self._history.store.site_history(map_id, epoch)
            self._relations = build_relation_graph(
                views,
                spilled_frames=spilled,
                persisted_rows=self._persisted_relations,
            )
            self._relations_dirty = False
            self._relations_tail_id = tail_id
            self._relations_tail_clock = (views[-1].ts, views[-1].sequence) if views else None

        if as_of is None:
            return self._relations

        sliced = TemporalRelationGraph()
        for rel in self._relations.query(as_of=as_of):
            key = (rel.subject_site, rel.predicate, rel.object_site, None if rel.viewpoint_yaw is None else round(math.degrees(rel.viewpoint_yaw) / 20.0))
            sliced._edges.setdefault(key, []).append(rel)
            sliced._index_relation(rel)
        return sliced

    def _retained_views(self, as_of: float | None = None) -> list[ViewSnapshot]:
        by_id: dict[str, ViewSnapshot] = {}
        for view in (*self._archive, *self._snapshots):
            if as_of is not None and view.ts > as_of:
                continue
            by_id[view.snapshot_id] = view
        if self._support_tail is not None and (as_of is None or self._support_tail.ts <= as_of):
            if self._support_tail.snapshot_id:
                by_id[self._support_tail.snapshot_id] = self._support_tail
        return sorted(by_id.values(), key=lambda v: (v.ts, v.sequence))

    def query_relations(
        self,
        *,
        site: str = "",
        label: str = "",
        predicate: str = "",
        as_of: float | None = None,
        active_only: bool = False,
    ) -> list[dict[str, Any]]:
        """Query temporal spatial relations reconstructed at ``as_of``."""
        rels = self._relation_graph().query(
            site=site or None,
            label=None,
            predicate=predicate or None,
            as_of=as_of,
            active_only=active_only,
        )
        label_query = str(label or "").strip()
        if label_query:
            rels = [
                rel
                for rel in rels
                if _label_matches_query(rel.subject_label, label_query)
                or _label_matches_query(rel.object_label, label_query)
            ]
        return [rel.to_dict() for rel in rels]

    def _appearance_cue(self, event: SiteEvent) -> AppearanceCue:
        return appearance_cue_from_event(event, self.get_snapshot)

    def _site_gallery(
        self,
        events: Sequence[SiteEvent],
        max_views: int = 4,
    ) -> list[tuple[SiteEvent, AppearanceCue]]:
        return select_site_gallery(events, self.get_snapshot, max_views=max_views)

    def _co_visible_distractor_sim(
        self,
        pairs: Sequence[tuple[SiteEvent | None, AppearanceCue | None]],
        exclude_sites: set[str],
    ) -> float | None:
        return co_visible_distractor_sim(pairs, exclude_sites, self.get_snapshot)

    def compare_sightings(self, first: dict[str, Any], second: dict[str, Any]) -> dict[str, Any]:
        """Only the selected detections can establish whether those two subjects were co-visible."""
        grouped = self._site_events(
            sites={first["site"], second["site"]},
            since=min(first["ts"], second["ts"]), as_of=max(first["ts"], second["ts"]),
        )
        a, b = (
            next(e for e in grouped[ref["site"]] if e.snapshot_id == ref["snapshot_id"] and e.state == "seen")
            for ref in (first, second)
        )
        cue_a, cue_b = self._appearance_cue(a), self._appearance_cue(b)
        events_a, events_b = [a], [b]
        distractor: float | None = None
        if first["site"] != second["site"] and first["snapshot_id"] != second["snapshot_id"]:
            a_clock, b_clock = (a.ts, a.sequence), (b.ts, b.sequence)
            earlier, later_clock, target_events = (
                (a, b_clock, events_a) if a_clock <= b_clock else (b, a_clock, events_b)
            )
            earlier_clock = (earlier.ts, earlier.sequence)
            target_events.extend(
                ev for ev in grouped.get(earlier.site, [])
                if ev.state != "seen" and earlier_clock < (ev.ts, ev.sequence) <= later_clock
            )
            distractor = self._co_visible_distractor_sim([(a, cue_b), (b, cue_a)], {a.site, b.site})
        verdict = assess_site_identity(events_a, events_b, cue_a, cue_b, distractor_sim=distractor)
        return {**asdict(verdict), "reasons": list(verdict.reasons)}

    def assess_sites(
        self,
        site_a: str,
        site_b: str,
        *,
        as_of: float | None = None,
        cue_a: AppearanceCue | None = None,
        cue_b: AppearanceCue | None = None,
        distractor_sim: float | None = None,
    ) -> dict[str, Any]:
        """Compare two sites with epistemic non-overclaiming and an advisory disambiguation action."""
        grouped = self._site_events(sites={site_a, site_b}, as_of=as_of)
        return assess_site_pair(
            site_a,
            site_b,
            grouped.get(site_a, []),
            grouped.get(site_b, []),
            self.get_snapshot,
            cue_a=cue_a,
            cue_b=cue_b,
            distractor_sim=distractor_sim,
            extra_cues_a=self._prototypes.cues_for(site_a),
            extra_cues_b=self._prototypes.cues_for(site_b),
            observed_bins_a=self._prototypes.bins_for(site_a),
            observed_bins_b=self._prototypes.bins_for(site_b),
        )

    def propose_disambiguation_views(
        self,
        site: str,
        grid: np.ndarray,
        origin: float,
        res: float,
        robot_xy: tuple[float, float],
        *,
        other_site: str = "",
        robot_z: float = 0.0,
        radii: Sequence[float] = (1.0, 1.5, 2.0),
        n_angles: int = 16,
        dist_weight: float = 0.25,
        max_views: int = 4,
        now_ts: float | None = None,
    ) -> list[dict[str, Any]]:
        """Propose collision-free unseen-side NBV viewpoints to resolve identity ambiguity."""
        del other_site
        events = self._site_events(sites={site}).get(site, [])
        if not events:
            return []
        summary, _ = summarize_episode(events)
        tx, ty, _ = events[-1].position
        obs_az = self._prototypes.observed_azimuths(site)
        if not obs_az:
            obs_az = [
                math.atan2(float(e.observer[1]) - ty, float(e.observer[0]) - tx)
                for e in events
                if e.state == "seen" and e.observer is not None
            ]
        unseen_az = self._prototypes.unobserved_azimuths(site)
        blocked_poses: list[tuple[float, float]] = [
            e.observer[:2] for e in events if e.state in {"blocked", "partial"} and e.observer is not None
        ]
        # Treat already-observed azimuths as directions to move away from.
        blocked_poses.extend((tx + 1.5 * math.cos(a), ty + 1.5 * math.sin(a)) for a in obs_az)
        mark_normal_xy = (math.cos(unseen_az[0]), math.sin(unseen_az[0])) if unseen_az else None
        ref_ts = float(now_ts) if now_ts is not None else float(events[-1].ts)
        age_s = max(0.0, ref_ts - float(summary.get("last_seen_ts", events[-1].ts)))
        hint = MemorySiteHint(
            site=site,
            label=str(summary.get("label", events[-1].label)),
            position=events[-1].position,
            state=str(summary.get("state", "unknown")),
            age_s=age_s,
            blocked_observer_poses=tuple(blocked_poses),
            mark_normal_xy=mark_normal_xy,
        )
        cands = propose_inspection_views(
            grid,
            origin,
            res,
            hint,
            robot_xy,
            robot_z=robot_z,
            radii=radii,
            n_angles=n_angles,
            dist_weight=dist_weight,
            max_views=max_views,
        )
        unseen_deg = [round(math.degrees(a), 1) for a in unseen_az]
        return [
            {
                **asdict(cand),
                "reason": "disambiguate_unseen_side",
                "requires_authorization": True,
                "unobserved_azimuths_deg": unseen_deg,
            }
            for cand in cands
        ]

    def alternate_view(self, site: str, failed: set[str]) -> dict[str, Any] | None:
        """Pick a previously successful line of sight furthest from the blocked one."""
        grouped = self._site_events()
        events = grouped.get(site, [])
        if not events:
            return None
        blocked = events[-1]
        observer = blocked.observer
        if observer is None:
            return None
        ray = np.subtract(observer, blocked.position)

        def separation(a: np.ndarray, b: np.ndarray) -> float:
            angle = math.atan2(float(np.linalg.norm(np.cross(a, b))), float(a @ b))
            return round(math.degrees(angle), 1)

        seen = {e.snapshot_id for e in events if e.state == "seen"}
        candidates = []
        for candidate_site, history in grouped.items():
            if candidate_site != site and any(e.snapshot_id in seen and e.state == "seen" for e in history):
                continue
            for event in reversed(history):
                if event.state in {"clear", "appearance_changed"}:
                    break
                if event.state != "seen" or event.snapshot_id in failed or event.observer is None:
                    continue
                if candidate_site != site:
                    # Opposite sides of a visible object can produce different surface locations.
                    # Overlap licenses borrowing the view only, never merging the two records.
                    if event.label != blocked.label:
                        continue
                    ranges = math.dist(event.observer, event.position) + math.dist(observer, blocked.position)
                    if math.dist(event.position, blocked.position) > 2 * BELIEF_SIGMA_BASE + BELIEF_SIGMA_DEPTH_COEFF * ranges:
                        continue
                other = np.subtract(event.observer, blocked.position)
                angle = separation(ray, other)
                if angle:
                    candidates.append((angle, event, other))
        if not candidates:
            return None
        angle, chosen, primary = max(candidates, key=lambda row: (row[0], row[1].ts))
        result: dict[str, Any] = {
            "snapshot_id": chosen.snapshot_id, "site": chosen.site, "blocked_by": blocked.snapshot_id,
            "basis": "same_site" if chosen.site == site else "overlapping_observations",
            "separation_deg": angle,
        }
        # A mark can be hidden on just one of two similar objects. A second view
        # should inspect the other side, not repeat the best first angle.
        others = [(separation(primary, v), e) for _, e, v in candidates if e.snapshot_id != chosen.snapshot_id]
        if others:
            distance, second = max(others, key=lambda row: (row[0], row[1].ts))
            if distance:
                result["complement"] = {
                    "snapshot_id": second.snapshot_id, "site": second.site, "separation_deg": distance,
                }
        return result

    def propose_memory_views(
        self,
        site: str,
        grid: np.ndarray,
        origin: float,
        res: float,
        robot_xy: tuple[float, float],
        *,
        robot_z: float = 0.0,
        mark_points_3d: np.ndarray | None = None,
        mark_observer_xyz: np.ndarray | None = None,
        radii: Sequence[float] = (1.0, 1.5, 2.0),
        n_angles: int = 16,
        dist_weight: float = 0.25,
        max_views: int = 4,
        now_ts: float | None = None,
    ) -> list[dict[str, Any]]:
        """Propose advisory collision-free viewpoints from blocked history and optional mark normal."""
        events = self._site_events(sites={site}).get(site, [])
        if not events:
            return []
        summary, _ = summarize_episode(events)
        blocked_poses = tuple(
            e.observer[:2] for e in events if e.state in {"blocked", "partial"} and e.observer is not None
        )
        mark_normal_xy: tuple[float, float] | None = None
        if mark_points_3d is not None and mark_observer_xyz is not None:
            normal = estimate_mark_normal(mark_points_3d, mark_observer_xyz)
            if normal is not None:
                mark_normal_xy = (normal[0], normal[1])
        ref_ts = float(now_ts) if now_ts is not None else float(events[-1].ts)
        age_s = max(0.0, ref_ts - float(summary.get("last_seen_ts", events[-1].ts)))
        hint = MemorySiteHint(
            site=site,
            label=str(summary.get("label", events[-1].label)),
            position=events[-1].position,
            state=str(summary.get("state", "unknown")),
            age_s=age_s,
            blocked_observer_poses=blocked_poses,
            mark_normal_xy=mark_normal_xy,
        )
        cands = propose_inspection_views(
            grid,
            origin,
            res,
            hint,
            robot_xy,
            robot_z=robot_z,
            radii=radii,
            n_angles=n_angles,
            dist_weight=dist_weight,
            max_views=max_views,
        )
        return [asdict(cand) for cand in cands]

    def rank_frontiers_with_memory(
        self,
        frontiers: Sequence[dict[str, Any]],
        target_label: str,
        *,
        now_ts: float | None = None,
        anchor_label: str = "",
        anchor_predicate: str = "",
        search_since_ts: float | None = None,
        taboo_penalties: Sequence[float] | None = None,
        freshness_bonuses: Sequence[float] | None = None,
    ) -> list[dict[str, Any]]:
        """Re-rank frontiers using site clearance, uncertainty, anchors, absent supports, priors, taboo, and freshness."""
        del anchor_predicate
        subject, _, parsed_anchor = parse_relation_filter(target_label)
        eff_anchor = str(anchor_label or parsed_anchor or "").strip()
        grouped = self._site_events(subject)
        anchors = self.anchor_positions(eff_anchor) if eff_anchor else ()
        if now_ts is not None:
            eff_ts = float(now_ts)
        elif self._snapshots:
            eff_ts = max(float(s.ts) for s in self._snapshots)
        else:
            eff_ts = max(
                max((float(n.updated_ts) for n in self._places._nodes.values()), default=0.0),
                max((float(z.get("last_obs_ts", 0.0)) for z in self._prevalence._zone_obs.values()), default=0.0),
            ) or time.time()

        room_priors = (
            self.frontier_room_priors(
                [(float(f.get("x", 0.0)), float(f.get("y", 0.0))) for f in frontiers],
                subject,
            )
            if frontiers
            else ()
        )
        eff_taboo: Sequence[float]
        if taboo_penalties is not None:
            eff_taboo = taboo_penalties
        else:
            eff_taboo = [
                self._metacognition.penalty_at(float(f.get("x", 0.0)), float(f.get("y", 0.0)), now_ts=eff_ts)
                for f in frontiers
            ]
        eff_fresh: Sequence[float]
        if freshness_bonuses is not None:
            eff_fresh = freshness_bonuses
        else:
            fresh_vals: list[float] = []
            for f in frontiers:
                place = self._places.nearest_place(float(f.get("x", 0.0)), float(f.get("y", 0.0)), max_dist_m=5.0)
                if place is not None and (place.updated_ts > 0.0 or place.source == "map_poi"):
                    fresh_vals.append(1.0 - self._places.freshness_at(place.place_id, eff_ts))
                else:
                    fresh_vals.append(0.0)
            eff_fresh = fresh_vals
        return rank_memory_frontiers(
            frontiers,
            subject,
            grouped,
            self._full_site_events_index(),
            self._relation_graph(),
            self._nodes,
            now_ts=now_ts,
            anchors=anchors,
            room_priors=room_priors,
            search_since_ts=search_since_ts,
            taboo_penalties=eff_taboo,
            freshness_bonuses=eff_fresh,
        )

    def list_snapshots(
        self,
        *,
        room: str = "",
        label: str = "",
        limit: int = 12,
    ) -> list[dict[str, Any]]:
        room_f = str(room or "").strip().lower()
        out: list[dict[str, Any]] = []
        for snap in reversed(self._snapshots):
            resolved_room = snap.room
            if resolved_room == "unknown":
                resolved_room, _ = self.infer_zone_room(snap.x, snap.y, radius_m=3.0)
            if room_f and resolved_room.lower() != room_f:
                continue
            if label and not any(_label_matches_query(lbl, label) for lbl in snap.labels):
                continue
            meta = snap.to_meta()
            meta["room"] = resolved_room
            out.append(meta)
            if len(out) >= max(1, int(limit)):
                break
        return out

    def infer_zone_room(self, x: float, y: float, radius_m: float = 3.0) -> tuple[str, list[str]]:
        core = self._active_rust_core()
        if core is not None:
            inferred: tuple[str, list[str]] = core.infer_zone_room(float(x), float(y), float(radius_m))
            return inferred
        nearby = [
            node
            for node in self._nodes
            if node.label != "doorway" and math.hypot(node.x - x, node.y - y) <= radius_m
        ]
        if not nearby:
            return "unknown", []
        nearby.sort(key=lambda n: (n.confirmed, n.hits, n.conf), reverse=True)
        labels: list[str] = []
        for node in nearby:
            if node.label not in labels:
                labels.append(node.label)
        # Gate room voting on multi-frame hits so single-frame noise never pollutes zone priors.
        confirmed = [node for node in nearby if node.confirmed]
        if not confirmed:
            return "unknown", labels[:4]
        room_scores = {
            room: sum(weights.get(node.label.lower(), 0.0) * max(0.2, node.conf) for node in confirmed)
            for room, weights in _ROOM_WEIGHTS.items()
        }
        best_room, best_score = max(room_scores.items(), key=lambda kv: kv[1])
        if best_score <= 0.0:
            return "unknown", labels[:4]
        return best_room, labels[:4]

    def room_clusters(self, *, anchor_xy: tuple[float, float] = (0.0, 0.0)) -> list[dict[str, Any]]:
        """Group non-doorway 3D landmarks into room-level semantic zones."""
        core = self._active_rust_core()
        if core is not None:
            return [
                {
                    "room": room,
                    "x": round(float(gx), 3),
                    "y": round(float(gy), 3),
                    "labels": labels,
                    "count": count,
                    "confirmed_count": confirmed_count,
                    "provisional": provisional,
                }
                for room, gx, gy, labels, count, confirmed_count, provisional in core.room_clusters(
                    float(anchor_xy[0]), float(anchor_xy[1]), 3.5
                )
            ]
        if not any(n.label != "doorway" for n in self._nodes):
            return []
        node_xy, node_confs, node_hits, node_is_doorway, node_room_weights = self._ensure_nodes_cache()
        raw_clusters = _rk.cluster_room_nodes(
            node_xy,
            node_confs,
            node_hits,
            node_is_doorway,
            node_room_weights,
            len(_ROOM_NAMES),
            float(anchor_xy[0]),
            float(anchor_xy[1]),
            3.5,
        )
        result: list[dict[str, Any]] = []
        for best_room_idx, gx, gy, count, nearby_idx in raw_clusters:
            room = _ROOM_NAMES[best_room_idx] if best_room_idx is not None else "unknown"
            nearby_nodes = sorted(
                (self._nodes[i] for i in nearby_idx),
                key=lambda n: (n.confirmed, n.hits, n.conf),
                reverse=True,
            )
            labels: list[str] = []
            for node in nearby_nodes:
                if node.label not in labels:
                    labels.append(node.label)
            confirmed_cnt = sum(1 for node in nearby_nodes if node.confirmed)
            result.append({
                "room": room,
                "x": round(float(gx), 3),
                "y": round(float(gy), 3),
                "labels": labels[:4],
                "count": int(count),
                "confirmed_count": confirmed_cnt,
                "provisional": confirmed_cnt == 0,
            })
        return result

    def matching_sites(self, query: str) -> list[LandmarkNode]:
        """Return observed positions, prioritizing landmarks matching any spatial relation filter."""
        subject, predicate, anchor = parse_relation_filter(query)
        rel_sites = self._relation_matched_sites(predicate, anchor, active_only=True) if (predicate and anchor) else set()
        return sorted(
            (n for n in self._nodes if _label_matches_query(n.label, subject)),
            key=lambda n: (n.site in rel_sites, n.confirmed, n.hits, n.conf),
            reverse=True,
        )

    def has_site(self, site: str) -> bool:
        return any(n.site == site for n in self._nodes)

    def seen_together(self, first: str, second: str) -> bool:
        if not first or not second or first == second:
            return False
        return any({first, second} <= {obj.site for obj in view.regions} for view in reversed(self._snapshots))

    def query_landmarks(
        self,
        query: str = "",
        *,
        room: str = "",
        limit: int = 8,
    ) -> list[dict[str, Any]]:
        """Query persisted 3D landmarks by target alias/substring or inferred room."""
        core = self._active_rust_core()
        if core is not None:
            rows = []
            for lbl, x, y, z, n_room, conf, hits, confirmed in core.query_landmarks(
                str(query or ""), str(room or ""), int(limit)
            ):
                site = next(
                    (
                        n.site
                        for n in self._nodes
                        if n.site and n.label == lbl and math.hypot(n.x - x, n.y - y) <= 0.02 and abs(n.z - z) <= 0.02
                    ),
                    "",
                )
                rows.append({
                    "site": site,
                    "label": lbl,
                    "x": round(float(x), 3),
                    "y": round(float(y), 3),
                    "z": round(float(z), 3),
                    "room": n_room,
                    "conf": round(float(conf), 3),
                    "hits": int(hits),
                    "confirmed": bool(confirmed),
                    "provisional": not bool(confirmed),
                })
            return rows
        room_f = str(room or "").strip().lower()
        hits: list[dict[str, Any]] = []
        for node in self.matching_sites(query):
            n_room, _ = self.infer_zone_room(node.x, node.y, radius_m=3.0)
            if room_f and n_room.lower() != room_f:
                continue
            hits.append({
                "site": node.site,
                "label": node.label,
                "x": round(node.x, 3),
                "y": round(node.y, 3),
                "z": round(node.z, 3),
                "room": n_room,
                "conf": round(node.conf, 3),
                "hits": int(node.hits),
                "confirmed": node.confirmed,
                "provisional": not node.confirmed,
            })
            if len(hits) >= max(1, int(limit)):
                break
        return hits

    def set_semantic_prior(self, engine: Any | None) -> None:
        """Bind a shared SemanticPriorEngine (with optional learned RoomObjectKG) for zero-shot priors."""
        self._semantic_prior = engine

    def _room_prior_delta(self, room: str, instruction: str) -> float:
        if not room or room == "unknown":
            return 0.0
        target_key = _match_target_key(instruction)
        if target_key and target_key in _TARGET_ROOM_AFFINITY:
            return float(_TARGET_ROOM_AFFINITY[target_key].get(room, 0.0))
        if self._semantic_prior is None:
            from memory.knowledge.semantic_prior import SemanticPriorEngine

            self._semantic_prior = SemanticPriorEngine()
        query_text = target_key or str(instruction or "").strip()
        if not query_text:
            return 0.0
        predicted = self._semantic_prior.predict_target_rooms(query_text)
        if not predicted and target_key and " " in target_key:
            for part in reversed(target_key.split()):
                if len(part) > 2:
                    predicted = self._semantic_prior.predict_target_rooms(part)
                    if predicted:
                        break
        if not predicted and target_key and str(instruction or "").strip() != target_key:
            predicted = self._semantic_prior.predict_target_rooms(str(instruction).strip())
        if not predicted:
            return 0.0
        prob_map = {rt: float(prob) for rt, prob, _ in predicted}
        prob = prob_map.get(room)
        if prob is None and room in _ROOM_PRIOR_ALIASES:
            prob = prob_map.get(_ROOM_PRIOR_ALIASES[room])
        if prob is not None:
            return float(min(0.25, 0.25 * prob))
        if float(predicted[0][1]) >= 0.50:
            return -0.12
        return 0.0

    def set_room_affinity_override(self, instruction: str, affinity: Mapping[str, float]) -> None:
        """Register zero-shot room affinity deltas for an unseen instruction."""
        key = str(instruction or "").strip().lower()
        if not key or not affinity:
            return
        cleaned = {
            str(room): float(max(-0.30, min(0.30, float(val))))
            for room, val in affinity.items()
            if math.isfinite(float(val))
        }
        if not cleaned:
            return
        if len(self._room_affinity_overrides) >= 64:
            self._room_affinity_overrides.clear()
        self._room_affinity_overrides[key] = cleaned

    def query_events(
        self,
        *,
        place_id: str = "",
        room_label: str = "",
        since: float | None = None,
        as_of: float | None = None,
        min_surprise: float = 0.0,
        limit: int = 12,
    ) -> list[dict[str, Any]]:
        """Query surprise-gated episodic events accumulated in memory."""
        return [
            ev.to_dict()
            for ev in self._surprise.query_events(
                place_id=place_id,
                room_label=room_label,
                since=since,
                as_of=as_of,
                min_surprise=min_surprise,
                limit=limit,
            )
        ]

    def zone_prevalence(
        self,
        zone_id: str,
        query_concept: str,
        *,
        now_ts: float | None = None,
    ) -> dict[str, Any]:
        """Inspect ECROM censored prevalence posterior for one zone and concept."""
        eff_ts = float(now_ts if now_ts is not None else (self._snapshots[-1].ts if self._snapshots else time.time()))
        return self._prevalence.predict_prevalence(zone_id, query_concept, now_ts=eff_ts)

    def ingest_region_splats(
        self,
        site: str,
        bgr: np.ndarray,
        depth: np.ndarray,
        K: np.ndarray,
        cam_to_world: np.ndarray,
        *,
        bbox_px: tuple[int, int, int, int] | None = None,
        D: np.ndarray | Sequence[float] | None = None,
    ) -> int:
        """Ingest RGB-D colored surfels for a site or zone into LocalSplatMemory."""
        return self._splats.ingest_rgbd(site, bgr, depth, K, cam_to_world, bbox_px=bbox_px, D=D)

    def recollect_site_view(
        self,
        site: str,
        *,
        target_xyz: tuple[float, float, float] | None = None,
        azimuth_rad: float = 0.0,
        elevation_rad: float = 0.32,
        distance_m: float = 1.4,
        size: tuple[int, int] = (320, 240),
    ) -> tuple[np.ndarray | None, dict[str, Any]]:
        """Render a novel-view recollection from stored colored surfels for a site."""
        return self._splats.render_novel_view(
            site,
            target_xyz=target_xyz,
            azimuth_rad=azimuth_rad,
            elevation_rad=elevation_rad,
            distance_m=distance_m,
            size=size,
        )

    def _fuse_frontier_prior(
        self,
        x: float,
        y: float,
        instruction: str,
        static_adj: float,
        *,
        now_ts: float | None = None,
    ) -> float:
        zone_id = self._nearest_observed_zone(x, y, max_dist_m=6.0)
        if not zone_id:
            return float(max(-0.25, min(0.35, static_adj)))
        if now_ts is not None:
            eff_ts = float(now_ts)
        elif self._snapshots:
            eff_ts = float(self._snapshots[-1].ts)
        else:
            eff_ts = max(
                (float(z.get("last_obs_ts", 0.0)) for z in self._prevalence._zone_obs.values()),
                default=0.0,
            ) or time.time()
        fused = self._prevalence.score_zone_delta(
            zone_id,
            instruction,
            now_ts=eff_ts,
            static_prior_delta=static_adj,
        )
        return float(max(-0.28, min(0.35, fused)))

    def frontier_room_prior(self, x: float, y: float, instruction: str) -> float:
        key = str(instruction or "").strip().lower()
        override = self._room_affinity_overrides.get(key)
        target_key = _match_target_key(key)
        if override is None and target_key in _TARGET_ROOM_AFFINITY and self._nodes:
            core = self._active_rust_core()
            if core is not None:
                static_adj = float(core.frontier_room_prior(float(x), float(y), str(instruction or "")))
                return self._fuse_frontier_prior(x, y, instruction, static_adj)
        room, _ = self.infer_zone_room(x, y, radius_m=3.0)
        if room == "unknown":
            place = self._places.place_at(x, y)
            if place is not None and place.room_label not in {"", "unknown"}:
                room = place.room_label
        if override is not None:
            adj = float(override.get(room, 0.0)) if room != "unknown" else 0.0
        else:
            adj = self._room_prior_delta(room, instruction)
        if any(node.label == "doorway" and math.hypot(node.x - x, node.y - y) <= 2.4 for node in self._nodes):
            adj += 0.10
        return self._fuse_frontier_prior(x, y, instruction, adj)

    def frontier_room_priors(self, points_xy: Sequence[tuple[float, float]], instruction: str) -> list[float]:
        """Batch-evaluate frontier room priors for candidate XY coordinates."""
        pts = [(float(x), float(y)) for x, y in points_xy]
        key = str(instruction or "").strip().lower()
        target_key = _match_target_key(key)
        if key not in self._room_affinity_overrides and target_key in _TARGET_ROOM_AFFINITY and self._nodes:
            core = self._active_rust_core()
            if core is not None:
                base = [float(v) for v in core.frontier_room_priors_batch(pts, str(instruction or ""))]
                if not self._prevalence._zone_obs:
                    return base
                return [
                    self._fuse_frontier_prior(px, py, instruction, val)
                    for (px, py), val in zip(pts, base, strict=False)
                ]
        if not self._nodes and not self._prevalence._zone_obs and not self._places._nodes:
            return [0.0 for _ in pts]
        return [self.frontier_room_prior(x, y, instruction) for x, y in pts]

    def summarize_for_prompt(self, robot_xy: tuple[float, float], candidates: Sequence[Any] = ()) -> str:
        core = self._active_rust_core()
        if core is not None:
            cands_list = list(candidates)[:6]
            cand_xy = [
                (
                    float(c["x"] if isinstance(c, dict) else c.x),
                    float(c["y"] if isinstance(c, dict) else c.y),
                )
                for c in cands_list
            ]
            cand_labels = [
                str(c.get("label", "") if isinstance(c, dict) else getattr(c, "label", "")).strip()
                for c in cands_list
            ]
            summary: str = core.summarize_for_prompt(float(robot_xy[0]), float(robot_xy[1]), cand_xy, cand_labels)
            return summary
        if not self._nodes:
            return ""
        clusters = self.room_clusters(anchor_xy=robot_xy)
        room_parts: list[str] = []
        for cluster in clusters[:4]:
            labels = cluster["labels"]
            if labels:
                if cluster.get("provisional"):
                    room_parts.append(f"area({','.join(f'{lbl}?' for lbl in labels[:3])})")
                else:
                    tag = cluster["room"] if cluster["room"] != "unknown" else "area"
                    room_parts.append(f"{tag}({','.join(labels[:3])})")

        cue_parts: list[str] = []
        for cand in list(candidates)[:6]:
            cx = float(cand["x"] if isinstance(cand, dict) else cand.x)
            cy = float(cand["y"] if isinstance(cand, dict) else cand.y)
            lbl = str(cand.get("label", "") if isinstance(cand, dict) else getattr(cand, "label", "")).strip()
            if not lbl:
                continue
            tags: list[str] = []
            if any(n.label == "doorway" and math.hypot(n.x - cx, n.y - cy) <= 2.4 for n in self._nodes):
                tags.append("doorway")
            room, _ = self.infer_zone_room(cx, cy, radius_m=3.0)
            if room != "unknown":
                tags.append(room)
            if tags:
                cue_parts.append(f"{lbl}={'/'.join(tags)}")

        sections: list[str] = []
        if room_parts:
            sections.append(f"Rooms: {'; '.join(room_parts)}.")
        if cue_parts:
            sections.append(f"Cues: {', '.join(cue_parts)}.")
        return " ".join(sections)[:280]

    def to_dict(self, *, include_provisional: bool = True) -> dict[str, Any]:
        nodes = self._nodes if include_provisional else [n for n in self._nodes if n.confirmed or n.label == "doorway"]
        return {
            "map_context": list(self._map_context) if self._map_context is not None else None,
            "revision": self._revision,
            "nodes": [n.to_dict() for n in nodes],
            "snapshots": [s.to_meta() for s in self._snapshots],
            "visited_nodes": [n.to_dict() for n in self._visited_nodes],
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> OnlineSceneMemory:
        mem = cls()
        ctx = data.get("map_context")
        if isinstance(ctx, (list, tuple)) and len(ctx) >= 3:
            mem._map_context = (str(ctx[0]), str(ctx[1]), int(ctx[2]))
        for raw in data.get("nodes", ()) or ():
            if not isinstance(raw, Mapping):
                continue
            try:
                mem._nodes.append(LandmarkNode(
                    label=str(raw["label"]),
                    x=float(raw["x"]),
                    y=float(raw["y"]),
                    z=float(raw["z"]),
                    conf=float(raw.get("conf", 0.5)),
                    hits=max(1, int(raw.get("hits", 1))),
                ))
            except (KeyError, TypeError, ValueError):
                continue
        for raw in data.get("visited_nodes", ()) or ():
            if not isinstance(raw, Mapping):
                continue
            try:
                mem._visited_nodes.append(VisitedNode(
                    node_id=int(raw["node_id"]),
                    x=float(raw["x"]),
                    y=float(raw["y"]),
                    z=float(raw["z"]),
                    yaw=math.radians(float(raw.get("yaw_deg", 0.0))),
                    visits=max(1, int(raw.get("visits", 1))),
                    path_index=max(0, int(raw.get("path_index", 0))),
                    snapshot_id=(str(raw["snapshot_id"]) if raw.get("snapshot_id") else None),
                    room=str(raw.get("room") or "unknown"),
                    rejected_branches=[str(b) for b in (raw.get("rejected_branches") or ()) if str(b).strip()],
                ))
            except (KeyError, TypeError, ValueError):
                continue
        if mem._visited_nodes:
            mem._current_node_id = mem._visited_nodes[-1].node_id
        if mem._rust_core is not None:
            for node in mem._nodes:
                mem._rust_core.push_landmark(node.label, node.x, node.y, node.z, node.conf, node.hits)
            for vn in mem._visited_nodes:
                mem._rust_core.push_visited_node(
                    vn.node_id,
                    vn.x,
                    vn.y,
                    vn.z,
                    vn.yaw,
                    vn.visits,
                    vn.path_index,
                    vn.snapshot_id,
                    vn.room,
                    vn.rejected_branches,
                )
        return mem

    def save_json(self, path: str | Path) -> Path:
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps(self.to_dict(include_provisional=False), indent=2, ensure_ascii=False),
            encoding="utf-8",
        )
        return out

    @classmethod
    def load_json(
        cls,
        path: str | Path,
        *,
        expected_context: tuple[str, str, int] | None = None,
    ) -> OnlineSceneMemory:
        src = Path(path)
        if not src.exists():
            mem = cls()
            mem.bind_context(expected_context)
            return mem
        data = json.loads(src.read_text(encoding="utf-8"))
        mem = cls.from_dict(data)
        if expected_context is not None and mem.map_context is not None and mem.map_context != expected_context:
            fresh = cls()
            fresh.bind_context(expected_context)
            return fresh
        if expected_context is not None:
            mem.bind_context(expected_context)
        return mem
