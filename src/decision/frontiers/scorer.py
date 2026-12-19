"""Frontier extraction and semantic frontier scoring."""

from __future__ import annotations

import logging
import math
import time as _time_mod
from collections import deque
from pathlib import Path
from typing import Any

import yaml

from runtime.msgs.numpy_compat import np
from runtime.utils.sanitize import safe_json_dumps

logger = logging.getLogger(__name__)


_DEFAULT_SEMANTIC_PRIOR_WEIGHT: float = 0.15
_frontier_config_weight: float = _DEFAULT_SEMANTIC_PRIOR_WEIGHT
_frontier_weights_loaded: bool = False


def _load_semantic_scoring_yaml() -> dict:
    """Load config/semantics/scoring.yaml from the repo root."""
    repo_root = Path(__file__).resolve().parents[3]
    yaml_path = repo_root / "config" / "semantics" / "scoring.yaml"
    try:
        with open(yaml_path, encoding="utf-8") as fh:
            return yaml.safe_load(fh) or {}
    except (FileNotFoundError, OSError):
        return {}


def _load_frontier_weights() -> None:
    """Load frontier_scorer.semantic_prior_weight from config (once)."""
    global _frontier_config_weight, _frontier_weights_loaded
    if _frontier_weights_loaded:
        return
    _frontier_weights_loaded = True
    try:
        section = _load_semantic_scoring_yaml().get("frontier_scorer")
        if section is None:
            logger.info(
                "frontier_scorer section absent - using default weights. "
                "See config/semantics/scoring.yaml to tune."
            )
            return
        _frontier_config_weight = float(section.get("semantic_prior_weight", _DEFAULT_SEMANTIC_PRIOR_WEIGHT))
        logger.debug(
            "frontier_scorer semantic_prior_weight=%.3f loaded from config",
            _frontier_config_weight,
        )
    except Exception as exc:
        logger.warning("Failed to load frontier_scorer weights from config: %s", exc)


from .types import (
    FREE_CELL,
    UNKNOWN_CELL,
    Frontier,
    angle_diff,
    angle_to_label,
    compute_kg_room_score,
    compute_semantic_prior_score,
    compute_uncertainty_score,
    cooccurrence_score,
    extract_bilingual_keywords,
    generate_frontier_description,
    tsp_sort_frontiers,
)


def _extract_frontier_clusters(
    grid: np.ndarray,
    cluster_radius_cells: int,
    min_frontier_size: int,
) -> list[list[tuple[int, int]]]:
    """Extract connected frontier cell clusters from an occupancy grid."""
    if grid.ndim != 2:
        return []
    rows, cols = grid.shape
    if rows < 3 or cols < 3:
        return []

    frontier_mask = np.zeros((rows, cols), dtype=bool)
    free_mask = grid[1:-1, 1:-1] == FREE_CELL
    has_unknown_neighbor = (
        (grid[:-2, 1:-1] == UNKNOWN_CELL)
        | (grid[2:, 1:-1] == UNKNOWN_CELL)
        | (grid[1:-1, :-2] == UNKNOWN_CELL)
        | (grid[1:-1, 2:] == UNKNOWN_CELL)
    )
    frontier_mask[1:-1, 1:-1] = free_mask & has_unknown_neighbor

    visited = np.zeros_like(frontier_mask, dtype=bool)
    clusters: list[list[tuple[int, int]]] = []

    for r in range(rows):
        for c in range(cols):
            if frontier_mask[r, c] and not visited[r, c]:
                cluster: list[tuple[int, int]] = []
                queue = deque([(r, c)])
                visited[r, c] = True

                while queue:
                    cr, cc = queue.popleft()
                    cluster.append((cr, cc))
                    for dr in range(-cluster_radius_cells, cluster_radius_cells + 1):
                        for dc in range(-cluster_radius_cells, cluster_radius_cells + 1):
                            nr, nc = cr + dr, cc + dc
                            if (
                                0 <= nr < rows
                                and 0 <= nc < cols
                                and frontier_mask[nr, nc]
                                and not visited[nr, nc]
                            ):
                                visited[nr, nc] = True
                                queue.append((nr, nc))

                if len(cluster) >= min_frontier_size:
                    clusters.append(cluster)

    return clusters


def _tsp_sort_order(
    centers_rc: np.ndarray,
    centers_xy: np.ndarray,
    sizes: np.ndarray,
    robot_xy: np.ndarray,
    grid: np.ndarray | None,
    frontier_limit: int,
    ig_radius_cells: int,
) -> list[int]:
    """Compute greedy information-gain TSP visitation order for frontiers."""
    if centers_xy.ndim != 2 or centers_rc.ndim != 2 or centers_xy.shape[1] < 2 or centers_rc.shape[1] < 2:
        return list(range(len(centers_xy)))
    n = len(centers_xy)
    if (
        n < 2
        or n > frontier_limit
        or len(centers_rc) != n
        or len(sizes) != n
        or len(robot_xy) < 2
    ):
        return list(range(n))

    ig: list[float] = []
    for idx in range(n):
        if grid is None or grid.ndim != 2 or ig_radius_cells < 0:
            ig.append(max(float(sizes[idx]), 1.0))
            continue
        r_val = float(centers_rc[idx, 0])
        c_val = float(centers_rc[idx, 1])
        if not (math.isfinite(r_val) and math.isfinite(c_val)):
            ig.append(1.0)
            continue
        rows, cols = grid.shape
        center_r = int(round(r_val))
        center_c = int(round(c_val))
        r_lo = max(0, center_r - ig_radius_cells)
        r_hi = min(rows, center_r + ig_radius_cells + 1)
        c_lo = max(0, center_c - ig_radius_cells)
        c_hi = min(cols, center_c + ig_radius_cells + 1)
        if r_hi <= r_lo or c_hi <= c_lo:
            ig.append(1.0)
        else:
            unknown_count = int(np.count_nonzero(grid[r_lo:r_hi, c_lo:c_hi] == UNKNOWN_CELL))
            ig.append(max(float(unknown_count), 1.0))

    visited = [False] * n
    order: list[int] = []
    curr_x = float(robot_xy[0])
    curr_y = float(robot_xy[1])

    for _ in range(n):
        best_idx = -1
        best_cost = float("inf")
        for j in range(n):
            if visited[j]:
                continue
            dx = curr_x - float(centers_xy[j, 0])
            dy = curr_y - float(centers_xy[j, 1])
            dist = (dx * dx + dy * dy) ** 0.5
            cost = 1.0 / ig[j] + dist
            if cost < best_cost:
                best_cost = cost
                best_idx = j
        if best_idx < 0:
            break
        visited[best_idx] = True
        order.append(best_idx)
        curr_x = float(centers_xy[best_idx, 0])
        curr_y = float(centers_xy[best_idx, 1])

    return order


def _score_frontiers_numeric(
    frontier_xy: np.ndarray,
    frontier_dists: np.ndarray,
    robot_xy: np.ndarray,
    visited_xy: np.ndarray | None = None,
    obj_xy: np.ndarray | None = None,
    obj_kw_match: np.ndarray | None = None,
    obj_cooc: np.ndarray | None = None,
    obj_rel_hits: np.ndarray | None = None,
    failed_xy: np.ndarray | None = None,
    sticky_xy: np.ndarray | None = None,
    sticky_ages: np.ndarray | None = None,
    novelty_distance: float = 5.0,
    nearby_object_radius: float = 3.0,
    grounding_angle_threshold: float = 0.7854,
    grounding_spatial_bonus: float = 0.1,
    grounding_keyword_bonus: float = 0.4,
    grounding_relation_bonus: float = 0.15,
    failure_penalty_radius: float = 3.0,
    failure_penalty_decay: float = 0.7,
    sticky_distance: float = 1.5,
    sticky_cooldown: float = 60.0,
    sticky_max_penalty: float = 0.5,
) -> tuple[
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[list[int]],
]:
    """Pure-Python numeric frontier scoring fallback matching `lingtu_vision_core`."""
    nf = len(frontier_dists)
    if nf == 0:
        return [], [], [], [], [], [], [], []

    max_dist = max(float(np.max(frontier_dists)), 1.0)
    rx, ry = float(robot_xy[0]), float(robot_xy[1])

    obj_dirs: list[tuple[float, bool]] = []
    no = 0
    if obj_xy is not None and len(obj_xy) > 0:
        no = len(obj_xy)
        deltas = obj_xy - np.array([rx, ry], dtype=np.float64)
        dists = np.linalg.norm(deltas, axis=1)
        for oi in range(no):
            if float(dists[oi]) > 0.5:
                obj_dirs.append(
                    (
                        math.atan2(float(deltas[oi, 1]), float(deltas[oi, 0])),
                        bool(obj_kw_match[oi]) if obj_kw_match is not None else False,
                    )
                )

    dist_scores: list[float] = []
    novelty_scores: list[float] = []
    language_scores: list[float] = []
    grounding_scores: list[float] = []
    frontier_angles: list[float] = []
    failure_penalties: list[float] = []
    sticky_penalties: list[float] = []
    nearby_indices: list[list[int]] = []

    has_visited = visited_xy is not None and len(visited_xy) > 0
    has_failed = failed_xy is not None and len(failed_xy) > 0 and failure_penalty_radius > 0.0
    has_sticky = (
        sticky_xy is not None
        and sticky_ages is not None
        and len(sticky_xy) > 0
        and sticky_distance > 0.0
        and sticky_cooldown > 0.0
    )

    for fi in range(nf):
        fx, fy = float(frontier_xy[fi, 0]), float(frontier_xy[fi, 1])
        dist_scores.append(1.0 - (float(frontier_dists[fi]) / max_dist))

        if has_visited:
            min_v = float(np.min(np.linalg.norm(visited_xy - np.array([fx, fy]), axis=1)))
            novelty_scores.append(min(1.0, min_v / novelty_distance))
        else:
            novelty_scores.append(1.0)

        lang = 0.0
        rel_hits = 0
        nearby: list[int] = []
        if no > 0:
            dists_to_f = np.linalg.norm(obj_xy - np.array([fx, fy]), axis=1)
            for idx in np.where(dists_to_f < nearby_object_radius)[0]:
                oi = int(idx)
                nearby.append(oi)
                if obj_kw_match is not None and obj_kw_match[oi]:
                    lang += 0.5
                if obj_cooc is not None:
                    lang += float(obj_cooc[oi])
                if obj_rel_hits is not None:
                    rel_hits += int(obj_rel_hits[oi])
        language_scores.append(min(1.0, lang))
        nearby_indices.append(nearby)

        f_angle = math.atan2(fy - ry, fx - rx)
        frontier_angles.append(f_angle)

        grounding = 0.0
        for obj_angle, kw_match in obj_dirs:
            if abs(angle_diff(f_angle, obj_angle)) < grounding_angle_threshold:
                grounding += grounding_spatial_bonus
                if kw_match:
                    grounding += grounding_keyword_bonus
        if rel_hits > 0:
            grounding += rel_hits * grounding_relation_bonus
        grounding_scores.append(min(1.0, grounding))

        max_fail = 0.0
        if has_failed:
            for ki in range(len(failed_xy)):
                d = math.hypot(fx - float(failed_xy[ki, 0]), fy - float(failed_xy[ki, 1]))
                if d < failure_penalty_radius:
                    p = failure_penalty_decay * (1.0 - d / failure_penalty_radius)
                    if p > max_fail:
                        max_fail = p
        failure_penalties.append(min(1.0, max_fail))

        max_sticky = 0.0
        if has_sticky:
            for si in range(len(sticky_xy)):
                age = float(sticky_ages[si])
                if age > sticky_cooldown:
                    continue
                d = math.hypot(fx - float(sticky_xy[si, 0]), fy - float(sticky_xy[si, 1]))
                if d < sticky_distance:
                    tf = 1.0 - (age / sticky_cooldown)
                    df = 1.0 - (d / sticky_distance)
                    p = sticky_max_penalty * tf * df
                    if p > max_sticky:
                        max_sticky = p
        sticky_penalties.append(min(1.0, max_sticky))

    return (
        dist_scores,
        novelty_scores,
        language_scores,
        grounding_scores,
        frontier_angles,
        failure_penalties,
        sticky_penalties,
        nearby_indices,
    )


class FrontierScorer:
    """Frontier Scorer."""

    def __init__(
        self,
        min_frontier_size: int = 5,
        max_frontiers: int = 10,
        cluster_radius_cells: int = 3,
        distance_weight: float = 0.2,
        novelty_weight: float = 0.3,
        language_weight: float = 0.2,
        grounding_weight: float = 0.3,
        vision_weight: float = 0.0,
        semantic_prior_weight: float = 0.15,
        semantic_uncertainty_weight: float = 0.15,
        tsp_reorder: bool = True,
        tsp_frontier_limit: int = 20,
        tsp_ig_radius_cells: int = 10,
        novelty_distance: float = 5.0,
        nearby_object_radius: float = 3.0,
        grounding_angle_threshold: float = 0.7854,
        cooccurrence_bonus: float = 0.25,
        grounding_spatial_bonus: float = 0.1,
        grounding_keyword_bonus: float = 0.4,
        grounding_relation_bonus: float = 0.15,
    ):
        self.min_frontier_size = min_frontier_size
        self.max_frontiers = max_frontiers
        self.cluster_radius_cells = cluster_radius_cells
        self.distance_weight = distance_weight
        self.novelty_weight = novelty_weight
        self.language_weight = language_weight
        self.grounding_weight = grounding_weight
        self.novelty_distance = max(novelty_distance, 0.1)
        self.nearby_object_radius = max(nearby_object_radius, 0.1)
        self.grounding_angle_threshold = max(grounding_angle_threshold, 0.01)
        self.cooccurrence_bonus = cooccurrence_bonus
        self.grounding_spatial_bonus = grounding_spatial_bonus
        self.grounding_keyword_bonus = grounding_keyword_bonus
        self.grounding_relation_bonus = grounding_relation_bonus

        self.vision_weight = max(vision_weight, 0.0)
        self.semantic_prior_weight = max(semantic_prior_weight, 0.0)
        self.semantic_uncertainty_weight = max(semantic_uncertainty_weight, 0.0)
        self._room_type_posteriors: dict[int, Any] = {}

        self.tsp_reorder = tsp_reorder
        self.tsp_frontier_limit = max(tsp_frontier_limit, 2)
        self.tsp_ig_radius_cells = max(tsp_ig_radius_cells, 1)

        self._grid: np.ndarray | None = None
        self._resolution: float = 0.05
        self._origin_x: float = 0.0
        self._origin_y: float = 0.0
        self._frontiers: list[Frontier] = []

        self._failed_positions: list[np.ndarray] = []
        self._failure_penalty_radius: float = 3.0
        self._failure_penalty_decay: float = 0.7

        # Sticky frontier: anti-oscillation (ASCENT-inspired)
        self._selected_history: list[tuple[np.ndarray, float]] = []
        self._sticky_distance: float = 1.5  # meters
        self._sticky_cooldown: float = 60.0  # seconds
        self._sticky_max_penalty: float = 0.5  # max score multiplier reduction

        self._directional_features: dict[int, np.ndarray] = {}
        self._clip_encoder = None

        self._semantic_prior_engine = None
        self._room_priors_cache: dict[int, float] = {}

        self._room_object_kg = None
        self._scene_memory = None

        self._frontier_desc_cache: dict[str, str] = {}

        self._bilingual_kw_cache: dict[str, set[str]] = {}

    def set_scene_memory(self, scene_memory: Any | None) -> None:
        """Bind OnlineSceneMemory for unified anchor, room-prior, and absent-support scoring."""
        self._scene_memory = scene_memory

    def update_costmap(
        self,
        grid_data: np.ndarray,
        resolution: float,
        origin_x: float,
        origin_y: float,
    ) -> None:
        """Update costmap."""
        self._grid = grid_data
        self._resolution = resolution
        self._origin_x = origin_x
        self._origin_y = origin_y

    def extract_frontiers(self, robot_position: np.ndarray) -> list[Frontier]:
        """Extract frontiers."""
        if self._grid is None:
            return []

        clusters = _extract_frontier_clusters(
            self._grid,
            self.cluster_radius_cells,
            self.min_frontier_size,
        )

        self._frontiers = []
        for i, cluster in enumerate(clusters):
            cells = np.array(cluster, dtype=np.float64)
            center_cell = cells.mean(axis=0)
            center_world = np.array(
                [
                    self._origin_x + center_cell[1] * self._resolution,
                    self._origin_y + center_cell[0] * self._resolution,
                ]
            )
            dist = float(np.linalg.norm(center_world - robot_position[:2]))
            dx = center_world[0] - robot_position[0]
            dy = center_world[1] - robot_position[1]
            direction = angle_to_label(math.atan2(dy, dx))
            self._frontiers.append(
                Frontier(
                    frontier_id=i,
                    cells=cluster,
                    center=center_cell,
                    center_world=center_world,
                    size=len(cluster),
                    distance=dist,
                    direction_label=direction,
                )
            )

        self._frontiers.sort(key=lambda f: f.size, reverse=True)
        self._frontiers = self._frontiers[: self.max_frontiers]
        return self._frontiers

    def set_clip_encoder(self, clip_encoder) -> None:
        """Set clip encoder."""
        self._clip_encoder = clip_encoder
        if self.vision_weight <= 0.0:
            self.vision_weight = 0.15
            logger.info("Frontier vision scoring enabled (weight=0.15)")

    def set_semantic_prior_engine(self, engine) -> None:
        """Set semantic prior engine."""
        self._semantic_prior_engine = engine
        if self.semantic_prior_weight <= 0.0:
            self.semantic_prior_weight = 0.2
            logger.info("Frontier semantic prior scoring enabled (weight=0.2)")

    def set_room_type_posteriors(self, posteriors: dict[int, Any]) -> None:
        """Set room type posteriors."""
        self._room_type_posteriors = dict(posteriors)

    def set_room_type_posteriors_from_json(self, posteriors_json: dict[str, dict]) -> None:
        """Set room type posteriors from json."""

        class _PosteriorProxy:
            __slots__ = ("entropy", "hypotheses")

            def __init__(self, entropy: float, top3: list):
                self.entropy = entropy
                self.hypotheses = {}
                for item in top3:
                    if isinstance(item, dict):
                        for k, v in item.items():
                            self.hypotheses[k] = v

        parsed: dict[int, Any] = {}
        for rid_str, data in posteriors_json.items():
            try:
                rid = int(rid_str)
                parsed[rid] = _PosteriorProxy(
                    float(data.get("entropy", 0.0)),
                    data.get("top3", []),
                )
            except (ValueError, TypeError, AttributeError):
                continue
        self._room_type_posteriors = parsed

    def set_room_object_kg(self, kg) -> None:
        """Set room object kg."""
        self._room_object_kg = kg

    def record_frontier_failure(self, position: np.ndarray) -> None:
        """Record frontier failure."""
        pos = np.asarray(position[:2], dtype=np.float64)
        self._failed_positions.append(pos)
        logger.info(
            "Frontier failure recorded at (%.2f, %.2f), total failures: %d",
            pos[0],
            pos[1],
            len(self._failed_positions),
        )

    def clear_failure_memory(self) -> None:
        """Clear failure memory."""
        self._failed_positions.clear()
        self._selected_history.clear()

    def record_frontier_selection(self, position: np.ndarray) -> None:
        """Record a selected frontier position to prevent re-selection oscillation."""
        pos = np.asarray(position[:2], dtype=np.float64)
        now = _time_mod.time()
        self._selected_history.append((pos, now))
        # Prune expired entries
        cutoff = now - self._sticky_cooldown
        self._selected_history = [(p, t) for p, t in self._selected_history if t > cutoff]

    def clear_sticky_history(self) -> None:
        """Clear sticky frontier history (on new task / goal change)."""
        self._selected_history.clear()

    def _compute_sticky_penalty(self, frontier_center: np.ndarray) -> float:
        """Penalize frontiers too close to recently selected ones.

        Prevents oscillation between adjacent frontiers. Penalty decays
        with both time elapsed and spatial distance.
        """
        if not self._selected_history:
            return 0.0
        now = _time_mod.time()
        max_penalty = 0.0
        for pos, ts in self._selected_history:
            age = now - ts
            if age > self._sticky_cooldown:
                continue
            dist = float(np.linalg.norm(frontier_center - pos))
            if dist < self._sticky_distance:
                time_factor = 1.0 - (age / self._sticky_cooldown)
                dist_factor = 1.0 - (dist / self._sticky_distance)
                penalty = self._sticky_max_penalty * time_factor * dist_factor
                max_penalty = max(max_penalty, penalty)
        return min(1.0, max_penalty)

    def _compute_failure_penalty(self, frontier_center: np.ndarray) -> float:
        """Compute failure penalty."""
        if not self._failed_positions:
            return 0.0
        max_penalty = 0.0
        for fp in self._failed_positions:
            dist = float(np.linalg.norm(frontier_center - fp))
            if dist < self._failure_penalty_radius:
                penalty = self._failure_penalty_decay * (1.0 - dist / self._failure_penalty_radius)
                max_penalty = max(max_penalty, penalty)
        return min(1.0, max_penalty)

    def update_room_priors(
        self,
        instruction: str,
        rooms: list[dict],
        visited_room_ids: set | None = None,
    ) -> None:
        """Update room priors."""
        if not self._semantic_prior_engine:
            return
        priors = self._semantic_prior_engine.score_rooms_for_target(
            instruction,
            rooms,
            visited_room_ids,
        )
        self._room_priors_cache.clear()
        for rp in priors:
            self._room_priors_cache[rp.room_id] = rp.prior_score

    def update_directional_observation(
        self,
        robot_position: np.ndarray,
        camera_yaw: float,
        image_features: np.ndarray,
    ) -> None:
        """Update directional observation."""
        if image_features.size == 0:
            return
        angle_bin = round(camera_yaw / (2 * math.pi) * 8) % 8
        feat = np.asarray(image_features, dtype=np.float64)
        feat_norm = np.linalg.norm(feat)
        if feat_norm > 0:
            feat = feat / feat_norm
        self._directional_features[angle_bin] = feat

    def _compute_vision_score(self, frontier_angle: float, instruction: str) -> float:
        """Compute vision score."""
        if not self._clip_encoder or not self._directional_features:
            return 0.0
        target_bin = round(frontier_angle / (2 * math.pi) * 8) % 8
        for offset in [0, 1, -1]:
            candidate_bin = (target_bin + offset) % 8
            if candidate_bin in self._directional_features:
                img_feat = self._directional_features[candidate_bin]
                try:
                    sim = self._clip_encoder.text_image_similarity(instruction, [img_feat])
                    if sim and len(sim) > 0:
                        return max(0.0, min(1.0, float(sim[0])))
                except (ValueError, TypeError, AttributeError) as e:
                    logger.debug("CLIP frontier vision scoring failed: %s", e)
        return 0.0

    def score_frontiers(
        self,
        instruction: str,
        robot_position: np.ndarray,
        visited_positions: list[np.ndarray] | None = None,
        scene_objects: list[dict] | None = None,
        scene_relations: list[dict] | None = None,
        scene_rooms: list[dict] | None = None,
        scene_memory: Any | None = None,
        search_since_ts: float | None = None,
        now_ts: float | None = None,
    ) -> list[Frontier]:
        """Score frontiers."""
        if not self._frontiers:
            return []

        self._frontiers = [f for f in self._frontiers if np.isfinite(f.center_world).all() and np.isfinite(f.distance)]
        if not self._frontiers:
            return []

        inst_lower = instruction.lower()

        if inst_lower not in self._bilingual_kw_cache:
            if len(self._bilingual_kw_cache) >= 64:
                self._bilingual_kw_cache.clear()
            self._bilingual_kw_cache[inst_lower] = extract_bilingual_keywords(inst_lower)
        inst_keywords = self._bilingual_kw_cache[inst_lower]

        obj_xy = None
        obj_kw_match = None
        obj_cooc = None
        obj_rel_hits = None
        if scene_objects:
            obj_xy = np.array(
                [[obj["position"]["x"], obj["position"]["y"]] for obj in scene_objects],
                dtype=np.float64,
            )
            obj_labels_lower = [obj["label"].lower() for obj in scene_objects]
            obj_kw_match = np.fromiter(
                (1 if any(kw in lbl or lbl in kw for kw in inst_keywords) else 0 for lbl in obj_labels_lower),
                dtype=np.uint8,
                count=len(obj_labels_lower),
            )
            obj_cooc = np.fromiter(
                (cooccurrence_score(inst_keywords, lbl) for lbl in obj_labels_lower),
                dtype=np.float64,
                count=len(obj_labels_lower),
            )
            if scene_relations:
                # O(O + R) index replaces the O(F * R * L * O) nested generator scan.
                obj_labels_by_id: dict[Any, set[str]] = {}
                for obj in scene_objects:
                    obj_labels_by_id.setdefault(obj.get("id"), set()).add(obj.get("label", "").lower())
                rel_count_by_label: dict[str, int] = {}
                for rel in scene_relations:
                    for lbl in obj_labels_by_id.get(rel.get("object_id"), ()):
                        rel_count_by_label[lbl] = rel_count_by_label.get(lbl, 0) + 1
                obj_rel_hits = np.fromiter(
                    (rel_count_by_label.get(lbl, 0) for lbl in obj_labels_lower),
                    dtype=np.int64,
                    count=len(obj_labels_lower),
                )
            else:
                obj_rel_hits = np.zeros(len(obj_labels_lower), dtype=np.int64)

        visited_arr = (
            np.array([vp[:2] for vp in visited_positions], dtype=np.float64)
            if visited_positions
            else None
        )
        failed_arr = (
            np.array([fp[:2] for fp in self._failed_positions], dtype=np.float64)
            if self._failed_positions
            else None
        )
        sticky_arr = None
        sticky_ages = None
        if self._selected_history:
            now = _time_mod.time()
            sticky_arr = np.array([pos[:2] for pos, _ in self._selected_history], dtype=np.float64)
            sticky_ages = np.array([now - ts for _, ts in self._selected_history], dtype=np.float64)

        frontier_xy = np.array([f.center_world[:2] for f in self._frontiers], dtype=np.float64)
        frontier_dists = np.array([f.distance for f in self._frontiers], dtype=np.float64)
        robot_xy = np.asarray(robot_position[:2], dtype=np.float64)

        (
            dist_scores,
            novelty_scores,
            language_scores,
            grounding_scores,
            frontier_angles,
            failure_penalties,
            sticky_penalties,
            nearby_indices,
        ) = _score_frontiers_numeric(
            frontier_xy,
            frontier_dists,
            robot_xy,
            visited_arr,
            obj_xy,
            obj_kw_match,
            obj_cooc,
            obj_rel_hits,
            failed_arr,
            sticky_arr,
            sticky_ages,
            self.novelty_distance,
            self.nearby_object_radius,
            self.grounding_angle_threshold,
            self.grounding_spatial_bonus,
            self.grounding_keyword_bonus,
            self.grounding_relation_bonus,
            self._failure_penalty_radius,
            self._failure_penalty_decay,
            self._sticky_distance,
            self._sticky_cooldown,
            self._sticky_max_penalty,
        )

        total_w = (
            self.distance_weight
            + self.novelty_weight
            + self.language_weight
            + self.grounding_weight
            + self.vision_weight
            + self.semantic_prior_weight
            + self.semantic_uncertainty_weight
        )

        for fi, frontier in enumerate(self._frontiers):
            nearby_labels = (
                [scene_objects[idx]["label"] for idx in nearby_indices[fi]]
                if scene_objects and nearby_indices[fi]
                else []
            )
            frontier.nearby_labels = nearby_labels

            vision_score = (
                self._compute_vision_score(frontier_angles[fi], instruction)
                if self.vision_weight > 0.0 and self._clip_encoder
                else 0.0
            )
            semantic_score = (
                compute_semantic_prior_score(
                    frontier,
                    robot_position,
                    scene_rooms,
                    self._room_priors_cache,
                    self._semantic_prior_engine,
                )
                if self.semantic_prior_weight > 0.0 and scene_rooms
                else 0.0
            )
            uncertainty_score = (
                compute_uncertainty_score(
                    frontier,
                    robot_position,
                    scene_rooms,
                    self._room_type_posteriors,
                )
                if self.semantic_uncertainty_weight > 0.0 and scene_rooms
                else 0.0
            )
            kg_room_score = (
                compute_kg_room_score(inst_keywords, nearby_labels, self._room_object_kg)
                if self._room_object_kg and nearby_labels
                else 0.0
            )

            if total_w > 0:
                frontier.score = (
                    self.distance_weight / total_w * dist_scores[fi]
                    + self.novelty_weight / total_w * novelty_scores[fi]
                    + self.language_weight / total_w * language_scores[fi]
                    + self.grounding_weight / total_w * grounding_scores[fi]
                    + self.vision_weight / total_w * vision_score
                    + self.semantic_prior_weight / total_w * semantic_score
                    + self.semantic_uncertainty_weight / total_w * uncertainty_score
                )
            else:
                frontier.score = 0.0

            frontier.score += 0.1 * kg_room_score

            failure_penalty = failure_penalties[fi]
            if failure_penalty > 0:
                frontier.score *= 1.0 - failure_penalty

            # Sticky frontier: penalize re-selection of recently visited areas
            sticky_penalty = sticky_penalties[fi]
            if sticky_penalty > 0:
                frontier.score *= 1.0 - sticky_penalty

        for frontier in self._frontiers:
            frontier.memory_reason = ""
        mem = scene_memory or self._scene_memory
        if mem is not None and callable(getattr(mem, "rank_frontiers_with_memory", None)):
            raw_frontiers = [
                {
                    "idx": idx,
                    "x": float(frontier.center_world[0]),
                    "y": float(frontier.center_world[1]),
                    "score": float(frontier.score),
                }
                for idx, frontier in enumerate(self._frontiers)
            ]
            # Use wall clock when timestamps are wall-clock or unseeded; preserve active sim clocks.
            snaps = getattr(mem, "_snapshots", None)
            max_snap_ts = max((float(getattr(s, "ts", 0.0)) for s in snaps), default=0.0) if snaps else 0.0
            meta = getattr(mem, "metacognition", None)
            raw_meta_ts = getattr(meta, "_last_ts", None) if meta is not None else None
            rules = getattr(meta, "_rules", ()) if meta is not None else ()
            sim_meta_ts: float | None = (
                float(raw_meta_ts)
                if raw_meta_ts is not None
                else (max((float(getattr(r, "created_ts", 0.0)) for r in rules), default=0.0) if rules else None)
            )
            if now_ts is not None:
                eff_now_ts = now_ts
            elif snaps:
                if max_snap_ts > 1e9:
                    eff_now_ts = _time_mod.time()
                elif sim_meta_ts is not None and 0.0 <= sim_meta_ts < 1e9 and sim_meta_ts > max_snap_ts:
                    eff_now_ts = sim_meta_ts
                else:
                    eff_now_ts = None
            elif sim_meta_ts is not None and 0.0 <= sim_meta_ts < 1e9:
                eff_now_ts = sim_meta_ts
            else:
                eff_now_ts = _time_mod.time()
            ranked = mem.rank_frontiers_with_memory(
                raw_frontiers,
                instruction,
                now_ts=eff_now_ts,
                search_since_ts=search_since_ts,
            )
            for item in ranked:
                idx = item.get("idx")
                if isinstance(idx, int) and 0 <= idx < len(self._frontiers):
                    self._frontiers[idx].score = float(item.get("score", self._frontiers[idx].score))
                    self._frontiers[idx].memory_reason = str(item.get("memory_reason", ""))

        self._frontiers.sort(key=lambda f: f.score, reverse=True)

        if self.tsp_reorder and 2 <= len(self._frontiers) <= self.tsp_frontier_limit:
            top_score = float(self._frontiers[0].score)
            blocked_tags = ("taboo_zone", "refuted_clear_site", "blocked_view_direction", "checked_absent_support")
            band = [
                f for f in self._frontiers
                if (top_score - float(f.score)) <= 0.05
                and not any(tag in f.memory_reason for tag in blocked_tags)
            ]
            if len(band) >= 2:
                centers_rc = np.array([f.center for f in band], dtype=np.float64)
                centers_xy = np.array([f.center_world for f in band], dtype=np.float64)
                sizes = np.array([f.size for f in band], dtype=np.int64)
                order = _tsp_sort_order(
                    centers_rc,
                    centers_xy,
                    sizes,
                    np.asarray(robot_position[:2], dtype=np.float64),
                    self._grid,
                    self.tsp_frontier_limit,
                    self.tsp_ig_radius_cells,
                )
                band_ids = {id(f) for f in band}
                rest = [f for f in self._frontiers if id(f) not in band_ids]
                self._frontiers = [band[i] for i in order] + rest
                if logger.isEnabledFor(logging.DEBUG):
                    logger.debug("TSP reorder: %s", [f.frontier_id for f in self._frontiers])

        for frontier in self._frontiers:
            frontier.description = generate_frontier_description(
                frontier,
                self._semantic_prior_engine,
                self._frontier_desc_cache,
            )

        return self._frontiers

    def _compute_uncertainty_score(
        self,
        frontier: Frontier,
        robot_position: np.ndarray,
        scene_rooms: list[dict],
    ) -> float:
        """Compute uncertainty score."""
        return compute_uncertainty_score(
            frontier,
            robot_position,
            scene_rooms,
            self._room_type_posteriors,
        )

    def _compute_kg_room_score(
        self,
        inst_keywords: set[str],
        nearby_labels: list[str],
    ) -> float:
        """Compute kg room score."""
        return compute_kg_room_score(inst_keywords, nearby_labels, self._room_object_kg)

    def _compute_semantic_prior_score(
        self,
        frontier: Frontier,
        robot_position: np.ndarray,
        scene_rooms: list[dict],
    ) -> float:
        """Compute semantic prior score."""
        return compute_semantic_prior_score(
            frontier,
            robot_position,
            scene_rooms,
            self._room_priors_cache,
            self._semantic_prior_engine,
        )

    def get_best_frontier(self) -> Frontier | None:
        """Get best frontier."""
        return self._frontiers[0] if self._frontiers else None

    def get_frontiers_summary(self) -> str:
        """Get frontiers summary."""
        return safe_json_dumps(
            {
                "frontier_count": len(self._frontiers),
                "frontiers": [f.to_dict() for f in self._frontiers[:5]],
            }
        )


from kernels.perception.vision_core.loader import load_vision_fn

_py_extract_frontier_clusters = _extract_frontier_clusters
_py_tsp_sort_order = _tsp_sort_order
_py_score_frontiers_numeric = _score_frontiers_numeric
_extract_frontier_clusters = load_vision_fn("extract_frontier_clusters", _py_extract_frontier_clusters)
_tsp_sort_order = load_vision_fn("tsp_sort_order", _py_tsp_sort_order)
_score_frontiers_numeric = load_vision_fn("score_frontiers_numeric", _py_score_frontiers_numeric)
