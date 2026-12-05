"""Spatial lateral belief propagation mixin for InstanceTracker."""

from __future__ import annotations

import logging
import math
import time
from typing import TYPE_CHECKING

import numpy as np

from runtime.msgs.scene import (
    BELIEF_LATERAL_SHARE,
    BP_CONVERGENCE_EPS,
    BP_LATERAL_DECAY,
    BP_MAX_ITERATIONS,
    RELATION_NEAR_THRESHOLD,
    PhantomNode,
    RoomTypePosterior,
)

if TYPE_CHECKING:
    from runtime.msgs.scene import Region

logger = logging.getLogger(__name__)


class BeliefPropagationMixin:
    """Iterative distance-weighted lateral belief propagation across tracked objects."""

    def propagate_beliefs(self, regions: list[Region] | None = None) -> None:
        """Share existence belief laterally among spatially nearby tracked objects."""
        if not self._objects:
            return

        if regions is None:
            regions = self.compute_regions()
        self._cached_regions = regions

        self._room_type_posteriors.clear()
        self._phantom_nodes.clear()
        self._bp_messages_log.clear()

        prev_beliefs: dict[int, float] = {
            oid: obj.existence_prob for oid, obj in self._objects.items()
        }

        for iteration in range(BP_MAX_ITERATIONS):
            self._bp_phase_lateral()

            for obj in self._objects.values():
                obj._update_credibility()

            max_delta = 0.0
            for oid, obj in self._objects.items():
                delta = abs(obj.existence_prob - prev_beliefs.get(oid, 0.5))
                if delta > max_delta:
                    max_delta = delta
                prev_beliefs[oid] = obj.existence_prob

            self._bp_convergence_history.append(max_delta)
            if len(self._bp_convergence_history) > 100:
                del self._bp_convergence_history[:-100]
            self._bp_iteration_count += 1

            if max_delta < BP_CONVERGENCE_EPS:
                logger.debug("Belief propagation converged at iteration %d (delta=%.6f)", iteration, max_delta)
                break

    def _bp_phase_lateral(self) -> None:
        """Boost belief alpha of nearby lower-credibility objects from high-credibility neighbors."""
        obj_list = list(self._objects.values())
        n = len(obj_list)
        if n < 2:
            return

        positions = np.array([o.position[:2] for o in obj_list], dtype=np.float64)
        denom = max(BP_LATERAL_DECAY * RELATION_NEAR_THRESHOLD, 0.1)

        if n > 30:
            try:
                from scipy.spatial import cKDTree

                pairs = cKDTree(positions).query_pairs(r=RELATION_NEAR_THRESHOLD)
            except ImportError:
                diffs = positions[:, None, :] - positions[None, :, :]
                dists = np.linalg.norm(diffs, axis=2)
                ii, jj = np.where((dists < RELATION_NEAR_THRESHOLD) & (dists > 0))
                pairs = {(int(min(a, b)), int(max(a, b))) for a, b in zip(ii, jj)}
        else:
            pairs = [
                (i, j)
                for i in range(n)
                for j in range(i + 1, n)
                if float(np.linalg.norm(positions[i] - positions[j])) < RELATION_NEAR_THRESHOLD
            ]

        for i, j in pairs:
            o1, o2 = obj_list[i], obj_list[j]
            dist = float(np.linalg.norm(positions[i] - positions[j]))
            decay = math.exp(-dist / denom)
            if o2.credibility > o1.credibility + 0.1:
                delta = BELIEF_LATERAL_SHARE * decay * (o2.credibility - 0.5)
                if delta > 0.0:
                    o1.belief_alpha += delta
            elif o1.credibility > o2.credibility + 0.1:
                delta = BELIEF_LATERAL_SHARE * decay * (o1.credibility - 0.5)
                if delta > 0.0:
                    o2.belief_alpha += delta

    def get_phantom_nodes(self) -> list[PhantomNode]:
        """Return phantom nodes sorted by existence probability descending."""
        return sorted(
            self._phantom_nodes.values(),
            key=lambda p: p.existence_prob,
            reverse=True,
        )

    def promote_phantom(self, phantom_id: int, detection):
        """Promote a phantom node into a TrackedObject, preserving its prior."""
        phantom = self._phantom_nodes.pop(phantom_id, None)
        if phantom is None:
            return None

        obj = self._create_tracked_object(
            object_id=self._next_id,
            label=detection.label,
            position=detection.position.copy(),
            best_score=detection.score,
            last_seen=time.time(),
            features=detection.features.copy() if detection.features.size > 0 else np.array([]),
            belief_alpha=1.5 + phantom.belief_alpha,
            belief_beta=1.0,
            kg_prior_alpha=phantom.belief_alpha,
            kg_prior_source=phantom.source,
            is_kg_expected=True,
            safety_level=phantom.safety_level,
        )
        self._objects[self._next_id] = obj
        self._next_id += 1
        return obj

    def get_room_type_posteriors(self) -> dict[int, RoomTypePosterior]:
        """Return current room-type posteriors."""
        return dict(self._room_type_posteriors)

    def get_bp_diagnostics(self) -> dict:
        """Return summary counters for belief propagation."""
        return {
            "total_iterations": self._bp_iteration_count,
            "convergence_history": self._bp_convergence_history[-20:],
            "num_room_posteriors": len(self._room_type_posteriors),
            "num_phantom_nodes": len(self._phantom_nodes),
            "num_messages_last_round": len(self._bp_messages_log),
        }
