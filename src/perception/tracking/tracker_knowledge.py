"""KG / Belief enrichment service for InstanceTracker.

Extracted from ``instance_tracker.py`` (Phase 3.5c) to keep the tracker
focused on its core matching / update loop while KG knowledge enrichment,
belief-model loading, and training live in a dedicated, testable module.

Public surface
--------------
- :class:`TrackerKnowledgeEnrichment` – composition-based service that
  operates on the tracker's mutable state (objects dict, knowledge-graph
  reference, belief-model reference).
"""

from __future__ import annotations

import logging
from typing import Any

from .tracked_objects import (
    SAFETY_PRIOR_ALPHA_SCALE,
    SAFETY_THRESHOLDS_INTERACTION,
    SAFETY_THRESHOLDS_NAVIGATION,
    TrackedObject,
)

logger = logging.getLogger(__name__)


class TrackerKnowledgeEnrichment:
    """Knowledge-graph enrichment and belief-model management.

    This service is owned by :class:`InstanceTracker` via composition and
    replaces the inline KG / belief methods that previously lived directly
    on the tracker.

    Parameters
    ----------
    get_objects:
        Callable returning the current ``dict[int, TrackedObject]`` (the
        tracker's internal ``_objects``).  A callable is used so the
        service always sees the latest state without holding a stale
        reference.
    get_knowledge_graph:
        Callable returning the current knowledge-graph instance (or None).
    set_knowledge_graph:
        Callable to mutate the tracker's ``_knowledge_graph`` attribute.
    get_belief_model:
        Callable returning the current belief model (or None).
    set_belief_model:
        Callable to mutate the tracker's ``_belief_model`` attribute.
    queries:
        The :class:`InstanceTrackerQueries` instance so that KG changes
        can be propagated to the query layer.
    """

    def __init__(
        self,
        get_objects: Any,
        get_knowledge_graph: Any,
        set_knowledge_graph: Any,
        get_belief_model: Any,
        set_belief_model: Any,
        queries: Any,
    ) -> None:
        self._get_objects = get_objects
        self._get_kg = get_knowledge_graph
        self._set_kg = set_knowledge_graph
        self._get_belief_model = get_belief_model
        self._set_belief_model = set_belief_model
        self._queries = queries

    # ------------------------------------------------------------------
    #  KG injection
    # ------------------------------------------------------------------

    def set_knowledge_graph(self, kg: Any) -> None:
        """Inject a knowledge graph at runtime.

        Propagates the KG to the query layer and enriches every existing
        tracked object with KG-derived properties.
        """
        self._set_kg(kg)
        self._queries.set_knowledge_graph(kg)
        objects = self._get_objects()
        logger.info(
            "KG injected into InstanceTracker (%d existing objects to enrich)",
            len(objects),
        )
        for obj in objects.values():
            self.enrich_from_kg(obj)

    def enrich_from_kg(self, obj: TrackedObject) -> None:
        """Enrich a single *TrackedObject* with KG properties.

        Uses ConceptBot OPE style property injection plus safety-aware
        differential thresholds.
        """
        kg = self._get_kg()
        if kg is None:
            return
        props = kg.enrich_object_properties(obj.label)
        if props.get("kg_matched"):
            obj.kg_concept_id = props.get("concept_id", "")
            obj.safety_level = props.get("safety_level", "safe")
            obj.affordances = props.get("affordances", [])
            obj.functional_properties = props

            # Safety-Aware Differential Thresholds
            obj.safety_nav_threshold = SAFETY_THRESHOLDS_NAVIGATION.get(obj.safety_level, 0.25)
            obj.safety_interact_threshold = SAFETY_THRESHOLDS_INTERACTION.get(obj.safety_level, 0.40)

            # Protective bias: dangerous objects get a higher initial alpha
            # so they are "believed" sooner and trigger avoidance earlier.
            safety_boost = SAFETY_PRIOR_ALPHA_SCALE.get(obj.safety_level, 1.0)
            if safety_boost > 1.0 and obj.detection_count <= 1:
                obj.belief_alpha += (safety_boost - 1.0) * 0.5

    # ------------------------------------------------------------------
    #  Belief model (KG-BELIEF GCN)
    # ------------------------------------------------------------------

    def load_belief_model(self, path: str) -> bool:
        """Deprecated: KG-BELIEF GCN support has been removed."""
        logger.warning("Belief GCN model support has been removed (path=%s)", path)
        return False

    def train_belief_model(
        self,
        num_scenes: int = 5000,
        epochs: int = 50,
        save_path: str | None = None,
    ) -> bool:
        """Deprecated: KG-BELIEF GCN support has been removed."""
        logger.warning("Belief GCN model training support has been removed")
        return False
