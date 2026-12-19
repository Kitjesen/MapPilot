"""Decision module."""

import math
import unittest
from unittest.mock import patch

import numpy as np

from decision.frontiers.scorer import (
    FREE_CELL,
    UNKNOWN_CELL,
    FrontierScorer,
)
from decision.frontiers.types import (
    angle_diff,
    angle_to_label,
    cooccurrence_score,
)


class TestCostmapUpdate(unittest.TestCase):
    """Test Costmap Update."""

    def test_update_stores_params(self):
        scorer = FrontierScorer()
        grid = np.zeros((20, 20), dtype=np.int8)
        scorer.update_costmap(grid, resolution=0.1, origin_x=-1.0, origin_y=-1.0)
        self.assertIsNotNone(scorer._grid)
        self.assertAlmostEqual(scorer._resolution, 0.1)


class TestFrontierExtraction(unittest.TestCase):
    """Test Frontier Extraction."""

    def _make_grid(self, rows=20, cols=20):
        """Make grid."""
        grid = np.full((rows, cols), UNKNOWN_CELL, dtype=np.int8)
        grid[: rows // 2, :] = FREE_CELL
        return grid

    def test_extract_finds_frontiers(self):
        scorer = FrontierScorer(min_frontier_size=3)
        grid = self._make_grid(20, 20)
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        frontiers = scorer.extract_frontiers(np.array([0.5, 0.5]))
        self.assertGreater(len(frontiers), 0)

        for f in frontiers:
            self.assertGreater(f.size, 0)
            self.assertGreater(f.distance, 0)

    def test_all_free_no_frontiers(self):
        scorer = FrontierScorer(min_frontier_size=3)
        grid = np.full((20, 20), FREE_CELL, dtype=np.int8)
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        frontiers = scorer.extract_frontiers(np.array([0.5, 0.5]))
        self.assertEqual(len(frontiers), 0)

    def test_all_unknown_no_frontiers(self):
        scorer = FrontierScorer(min_frontier_size=3)
        grid = np.full((20, 20), UNKNOWN_CELL, dtype=np.int8)
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        frontiers = scorer.extract_frontiers(np.array([0.5, 0.5]))
        self.assertEqual(len(frontiers), 0)

    def test_no_grid_returns_empty(self):
        scorer = FrontierScorer()
        frontiers = scorer.extract_frontiers(np.array([0.0, 0.0]))
        self.assertEqual(len(frontiers), 0)


class TestFrontierScoring(unittest.TestCase):
    """Test Frontier Scoring."""

    def _make_scorer_with_frontiers(self):
        scorer = FrontierScorer(min_frontier_size=3)
        grid = np.full((30, 30), UNKNOWN_CELL, dtype=np.int8)
        grid[:15, :] = FREE_CELL
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        scorer.extract_frontiers(np.array([0.5, 0.5]))
        return scorer

    def test_scoring_assigns_nonzero_scores(self):
        scorer = self._make_scorer_with_frontiers()
        if not scorer._frontiers:
            self.skipTest("No frontiers extracted")
        scored = scorer.score_frontiers(
            instruction="find the door",
            robot_position=np.array([0.5, 0.5]),
        )
        for f in scored:
            self.assertGreater(f.score, 0)

    def test_language_relevance_boosts_score(self):
        scorer = self._make_scorer_with_frontiers()
        if not scorer._frontiers:
            self.skipTest("No frontiers extracted")

        scored_no_obj = scorer.score_frontiers(
            instruction="find door",
            robot_position=np.array([0.5, 0.5]),
        )
        max_score_no_obj = max(f.score for f in scored_no_obj)

        door_pos = scored_no_obj[0].center_world
        scene_objects = [
            {
                "id": 0,
                "label": "door",
                "position": {"x": float(door_pos[0]), "y": float(door_pos[1])},
            }
        ]
        scored_with_obj = scorer.score_frontiers(
            instruction="find door",
            robot_position=np.array([0.5, 0.5]),
            scene_objects=scene_objects,
        )
        max_score_with_obj = max(f.score for f in scored_with_obj)
        self.assertGreaterEqual(max_score_with_obj, max_score_no_obj)

    def test_get_best_frontier(self):
        scorer = self._make_scorer_with_frontiers()
        if not scorer._frontiers:
            self.skipTest("No frontiers extracted")
        scorer.score_frontiers("test", np.array([0.5, 0.5]))
        best = scorer.get_best_frontier()
        self.assertIsNotNone(best)


class TestHelperMethods(unittest.TestCase):
    """Test Helper Methods."""

    def test_angle_diff(self):
        self.assertAlmostEqual(angle_diff(0, 0), 0)
        self.assertAlmostEqual(angle_diff(math.pi, -math.pi), 0, places=5)
        diff = angle_diff(0.1, -0.1)
        self.assertAlmostEqual(diff, 0.2, places=5)

    def test_angle_to_label(self):
        self.assertEqual(angle_to_label(0), "east")
        self.assertEqual(angle_to_label(math.pi / 2), "north")

    def test_cooccurrence_score(self):
        score = cooccurrence_score({"fire extinguisher", "find"}, "door")
        self.assertGreater(score, 0)
        score_none = cooccurrence_score({"cat", "find"}, "door")
        self.assertEqual(score_none, 0.0)

    def test_frontiers_summary_json(self):
        import json

        scorer = FrontierScorer(min_frontier_size=3)
        grid = np.full((20, 20), UNKNOWN_CELL, dtype=np.int8)
        grid[:10, :] = FREE_CELL
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        scorer.extract_frontiers(np.array([0.5, 0.5]))
        summary_str = scorer.get_frontiers_summary()
        summary = json.loads(summary_str)
        self.assertIn("frontier_count", summary)
        self.assertIn("frontiers", summary)


class TestFailureMemory(unittest.TestCase):
    """Test Failure Memory."""

    def _make_scorer_with_frontiers(self):
        scorer = FrontierScorer(min_frontier_size=3)
        grid = np.full((30, 30), UNKNOWN_CELL, dtype=np.int8)
        grid[:15, :] = FREE_CELL
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        scorer.extract_frontiers(np.array([0.5, 0.5]))
        return scorer

    def test_record_failure_and_penalty(self):
        scorer = self._make_scorer_with_frontiers()
        if not scorer._frontiers:
            self.skipTest("No frontiers extracted")

        # Score without failure memory
        scored_before = scorer.score_frontiers(
            instruction="find door",
            robot_position=np.array([0.5, 0.5]),
        )
        best_before = scored_before[0].score

        # Record failure at best frontier's position
        scorer.record_frontier_failure(scored_before[0].center_world)
        self.assertEqual(len(scorer._failed_positions), 1)

        scored_after = scorer.score_frontiers(
            instruction="find door",
            robot_position=np.array([0.5, 0.5]),
        )
        # Find the same frontier by ID
        same = [f for f in scored_after if f.frontier_id == scored_before[0].frontier_id]
        if same:
            self.assertLess(same[0].score, best_before)

    def test_clear_failure_memory(self):
        scorer = FrontierScorer()
        scorer.record_frontier_failure(np.array([1.0, 2.0]))
        scorer.record_frontier_failure(np.array([3.0, 4.0]))
        self.assertEqual(len(scorer._failed_positions), 2)

        scorer.clear_failure_memory()
        self.assertEqual(len(scorer._failed_positions), 0)

    def test_failure_penalty_far_away_no_effect(self):
        scorer = FrontierScorer()

        scorer.record_frontier_failure(np.array([100.0, 100.0]))
        penalty = scorer._compute_failure_penalty(np.array([0.0, 0.0]))
        self.assertAlmostEqual(penalty, 0.0)

    def test_failure_penalty_close(self):
        scorer = FrontierScorer()
        scorer.record_frontier_failure(np.array([1.0, 1.0]))
        # Same position = max penalty
        penalty = scorer._compute_failure_penalty(np.array([1.0, 1.0]))
        self.assertGreater(penalty, 0.5)


class TestKGRoomScore(unittest.TestCase):
    """Test K G Room Score."""

    def test_kg_room_score_with_kg(self):
        from memory.knowledge.room_object_kg import RoomObjectKG

        kg = RoomObjectKG()
        for _ in range(10):
            kg.observe_room("office", ["desk", "chair", "monitor"], [0.9, 0.85, 0.8])
        for _ in range(10):
            kg.observe_room("kitchen", ["refrigerator", "sink"], [0.9, 0.85])

        scorer = FrontierScorer()
        scorer.set_room_object_kg(kg)

        score = scorer._compute_kg_room_score(
            inst_keywords={"refrigerator", "冰箱"},
            nearby_labels=["sink"],
        )
        self.assertGreater(score, 0.0)

    def test_kg_room_score_without_kg(self):
        scorer = FrontierScorer()
        score = scorer._compute_kg_room_score(
            inst_keywords={"desk"},
            nearby_labels=["chair"],
        )
        self.assertEqual(score, 0.0)


class TestFrontierScoringWeights(unittest.TestCase):
    def test_loads_semantic_prior_weight_from_yaml(self):
        import decision.frontiers.scorer as scorer_module

        scorer_module._frontier_weights_loaded = False
        scorer_module._frontier_config_weight = scorer_module._DEFAULT_SEMANTIC_PRIOR_WEIGHT
        with patch.object(
            scorer_module,
            "_load_semantic_scoring_yaml",
            return_value={"frontier_scorer": {"semantic_prior_weight": 0.25}},
        ):
            scorer_module._load_frontier_weights()

        self.assertAlmostEqual(scorer_module._frontier_config_weight, 0.25)


class TestFrontierMemoryTsp(unittest.TestCase):
    """TSP reordering preserves memory-ranked non-taboo winners over suppressed near frontiers."""

    def test_tsp_keeps_memory_winner(self):
        from decision.frontiers.types import Frontier
        from decision.semantic_navigation.scene_memory import OnlineSceneMemory

        grid = np.full((60, 60), UNKNOWN_CELL, dtype=np.int8)
        grid[:25, :] = FREE_CELL
        mem = OnlineSceneMemory()
        mem.metacognition.record_failure((1.2, 1.5), ts=100.0, reason="blocked_test")

        scorer = FrontierScorer(tsp_reorder=True)
        scorer.update_costmap(grid, resolution=0.1, origin_x=0.0, origin_y=0.0)
        f_near = Frontier(
            frontier_id=1,
            center=np.array([15.0, 12.0]),
            center_world=np.array([1.2, 1.5]),
            size=10,
            distance=0.7,
        )
        f_far = Frontier(
            frontier_id=2,
            center=np.array([15.0, 48.0]),
            center_world=np.array([4.8, 1.5]),
            size=10,
            distance=4.3,
        )
        scorer._frontiers = [f_near, f_far]
        scorer.score_frontiers(
            instruction="find cup",
            robot_position=np.array([0.5, 1.5]),
            scene_memory=mem,
            now_ts=105.0,
        )
        best = scorer.get_best_frontier()
        self.assertIsNotNone(best)
        self.assertEqual(best.frontier_id, 2)
        self.assertIn("taboo_zone", f_near.memory_reason)


if __name__ == "__main__":
    unittest.main()
