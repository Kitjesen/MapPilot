"""Focused tests split from the former monolithic offline semantic pipeline."""

import json

import numpy as np


class TestSceneGraphDynamic:
    """DovSG 动态场景图 + 嵌入索引测试。"""

    def setup_method(self):
        from perception.tracking.instance_tracker import InstanceTracker, TrackedObject
        from perception.tracking.projection import Detection3D

        self.InstanceTracker = InstanceTracker
        self.TrackedObject = TrackedObject
        self.Detection3D = Detection3D

    def _make_det(self, label, x, y, z=0.5, score=0.8):
        return self.Detection3D(
            label=label,
            score=score,
            position=np.array([x, y, z]),
            depth=2.0,
            bbox_2d=np.array([100, 100, 200, 200]),
            features=np.random.randn(512).astype(np.float32),
        )

    def test_scene_diff_detects_new_object(self):
        """场景 diff 应检测到新增物体。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        tracker.update([self._make_det("chair", 1.0, 2.0)])
        prev_snapshot = {"objects": []}
        diff = tracker.compute_scene_diff(prev_snapshot)
        assert diff["total_events"] >= 1
        added = [e for e in diff["events"] if e["type"] == "object_added"]
        assert len(added) >= 1

    def test_scene_diff_detects_removed_object(self):
        """场景 diff 应检测到消失的物体。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        prev_snapshot = {
            "objects": [
                {"id": 999, "label": "ghost_chair", "position": {"x": 5, "y": 5, "z": 0.5}}
            ]
        }
        diff = tracker.compute_scene_diff(prev_snapshot)
        removed = [e for e in diff["events"] if e["type"] == "object_removed"]
        assert len(removed) >= 1

    def test_local_update_region(self):
        """局部更新应只影响指定区域。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        tracker.update([
            self._make_det("chair", 1.0, 1.0),
            self._make_det("desk", 1.5, 1.5),
            self._make_det("door", 10.0, 10.0),
        ])
        regions = tracker.compute_regions()
        if len(regions) < 2:
            return

        target_region = regions[0].region_id
        result = tracker.apply_local_update(
            region_id=target_region,
            new_detections=[self._make_det("bottle", 1.2, 1.2)],
        )
        assert result["added"] >= 0
        assert result["region_id"] == target_region

    def test_embedding_index_build(self):
        """嵌入索引应能构建。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        tracker.update([
            self._make_det("chair", 1.0, 1.0),
            self._make_det("desk", 2.0, 2.0),
            self._make_det("cup", 3.0, 3.0),
        ])
        success = tracker.build_embedding_index()
        assert success is True

    def test_embedding_query(self):
        """嵌入查询应返回结果。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        tracker.update([
            self._make_det("chair", 1.0, 1.0),
            self._make_det("desk", 2.0, 2.0),
        ])
        tracker.build_embedding_index()
        q = np.random.randn(512).astype(np.float32)
        results = tracker.query_by_embedding(q, top_k=2, min_similarity=-1.0)
        assert len(results) >= 1

    def test_open_vocabulary_matches(self):
        """开放词汇查询应融合多个信号。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        tracker.update([
            self._make_det("chair", 1.0, 1.0),
            self._make_det("desk", 2.0, 2.0),
            self._make_det("fire extinguisher", 3.0, 3.0),
        ])
        results = tracker.get_open_vocabulary_matches("chair")
        assert len(results) >= 1
        assert results[0]["label"] == "chair"

    def test_scene_diff_summary(self):
        """场景 diff 摘要应是可读的字符串。"""
        tracker = self.InstanceTracker(merge_distance=0.5)
        tracker.update([self._make_det("chair", 1.0, 2.0)])
        diff = tracker.compute_scene_diff({"objects": []})
        assert isinstance(diff["summary"], str)
        assert len(diff["summary"]) > 0


class TestLoopyBeliefPropagation:
    """Lateral belief propagation tests (KG-free)."""

    def setup_method(self):
        from perception.tracking.instance_tracker import Detection3D, InstanceTracker

        self.InstanceTracker = InstanceTracker
        self.Detection3D = Detection3D

    def test_bp_convergence(self):
        """Lateral BP should converge and record diagnostics."""
        tracker = self.InstanceTracker(max_objects=100)
        for label, pos in [("desk", [2.0, 3.0, 0.7]), ("chair", [2.5, 3.2, 0.5])]:
            tracker.update([self.Detection3D(
                label=label, score=0.9, position=np.array(pos),
                features=np.array([]), bbox_2d=np.array([0, 0, 100, 100]), depth=2.0,
            )])
        tracker.propagate_beliefs()
        diag = tracker.get_bp_diagnostics()
        assert diag["total_iterations"] > 0
        if diag["convergence_history"]:
            assert diag["convergence_history"][-1] < 1.0

    def test_lateral_sharing_near_objects(self):
        """High-credibility neighbor should boost nearby object alpha."""
        tracker = self.InstanceTracker(max_objects=100)
        det_high = self.Detection3D(
            label="desk", score=0.95,
            position=np.array([1.0, 1.0, 0.7]),
            features=np.array([]),
            bbox_2d=np.array([0, 0, 100, 100]), depth=1.0,
        )
        for _ in range(5):
            tracker.update([det_high])

        det_low = self.Detection3D(
            label="lamp", score=0.6,
            position=np.array([1.3, 1.0, 0.5]),
            features=np.array([]),
            bbox_2d=np.array([0, 0, 50, 50]), depth=1.0,
        )
        tracker.update([det_low])
        lamp = next(o for o in tracker.objects.values() if o.label == "lamp")
        alpha_before = lamp.belief_alpha
        tracker.propagate_beliefs()
        assert lamp.belief_alpha > alpha_before


class TestSafetyAwareCredibility:
    """安全感知差异化阈值测试 — 论文创新点。"""

    def setup_method(self):
        from perception.tracking.instance_tracker import (
            SAFETY_PRIOR_ALPHA_SCALE,
            SAFETY_THRESHOLDS_INTERACTION,
            SAFETY_THRESHOLDS_NAVIGATION,
            TrackedObject,
        )

        self.TrackedObject = TrackedObject
        self.SAFETY_NAV = SAFETY_THRESHOLDS_NAVIGATION
        self.SAFETY_INTERACT = SAFETY_THRESHOLDS_INTERACTION
        self.SAFETY_ALPHA = SAFETY_PRIOR_ALPHA_SCALE

    def _make_obj(self, label, safety_level):
        obj = self.TrackedObject(
            object_id=0, label=label,
            position=np.array([0.0, 0.0, 0.0]),
            best_score=0.85,
            safety_level=safety_level,
        )
        obj.safety_nav_threshold = self.SAFETY_NAV.get(safety_level, 0.25)
        obj.safety_interact_threshold = self.SAFETY_INTERACT.get(safety_level, 0.40)
        return obj

    def test_safe_thresholds(self):
        obj = self._make_obj("chair", "safe")
        assert obj.safety_nav_threshold == 0.25
        assert obj.safety_interact_threshold == 0.40

    def test_dangerous_thresholds(self):
        obj = self._make_obj("gas_cylinder", "dangerous")
        assert obj.safety_nav_threshold == 0.10
        assert obj.safety_interact_threshold == 0.80

    def test_forbidden_thresholds(self):
        obj = self._make_obj("electrical_panel", "forbidden")
        assert obj.safety_nav_threshold == 0.05
        assert obj.safety_interact_threshold == 0.95

    def test_caution_between_safe_and_dangerous(self):
        assert self.SAFETY_NAV["caution"] < self.SAFETY_NAV["safe"]
        assert self.SAFETY_NAV["caution"] > self.SAFETY_NAV["dangerous"]
        assert self.SAFETY_INTERACT["caution"] > self.SAFETY_INTERACT["safe"]
        assert self.SAFETY_INTERACT["caution"] < self.SAFETY_INTERACT["dangerous"]

    def test_nav_threshold_monotonically_decreasing(self):
        levels = ["safe", "caution", "dangerous", "forbidden"]
        thresholds = [self.SAFETY_NAV[lv] for lv in levels]
        for i in range(len(thresholds) - 1):
            assert thresholds[i] > thresholds[i + 1]

    def test_interact_threshold_monotonically_increasing(self):
        levels = ["safe", "caution", "dangerous", "forbidden"]
        thresholds = [self.SAFETY_INTERACT[lv] for lv in levels]
        for i in range(len(thresholds) - 1):
            assert thresholds[i] < thresholds[i + 1]

    def test_protective_bias_alpha(self):
        assert self.SAFETY_ALPHA["dangerous"] > self.SAFETY_ALPHA["safe"]
        assert self.SAFETY_ALPHA["forbidden"] > self.SAFETY_ALPHA["dangerous"]

    def test_confirmed_for_navigation(self):
        obj = self._make_obj("gas_cylinder", "dangerous")
        obj.credibility = 0.12
        assert obj.is_confirmed_for_navigation
        obj.credibility = 0.08
        assert not obj.is_confirmed_for_navigation

    def test_not_confirmed_for_interaction(self):
        obj = self._make_obj("gas_cylinder", "dangerous")
        obj.credibility = 0.70
        assert not obj.is_confirmed_for_interaction
        obj.credibility = 0.85
        assert obj.is_confirmed_for_interaction


class TestBPDiagnostics:
    """BP diagnostics and scene-graph v3.0 serialization tests."""

    def setup_method(self):
        from perception.tracking.instance_tracker import Detection3D, InstanceTracker

        self.InstanceTracker = InstanceTracker
        self.Detection3D = Detection3D

    def test_diagnostics_structure(self):
        tracker = self.InstanceTracker(max_objects=100)
        tracker.update([self.Detection3D(
            label="desk", score=0.9, position=np.array([1.0, 1.0, 0.7]),
            features=np.array([]),
            bbox_2d=np.array([0, 0, 100, 100]), depth=2.0,
        )])
        diag = tracker.get_bp_diagnostics()
        assert "total_iterations" in diag
        assert "convergence_history" in diag
        assert "num_room_posteriors" in diag
        assert "num_phantom_nodes" in diag
        assert "num_messages_last_round" in diag

    def test_scene_graph_v3_fields(self):
        tracker = self.InstanceTracker(max_objects=100)
        for label, pos in [("desk", [2.0, 3.0, 0.7]), ("chair", [2.5, 3.0, 0.5])]:
            tracker.update([self.Detection3D(
                label=label, score=0.9, position=np.array(pos),
                features=np.array([]),
                bbox_2d=np.array([0, 0, 100, 100]), depth=2.0,
            )])
        sg = json.loads(tracker.get_scene_graph_json())
        assert sg["graph_version"] == "3.0"
        assert "phantom_nodes" in sg
        assert "room_type_posteriors" in sg
        assert "belief_propagation" in sg
        assert isinstance(sg["phantom_nodes"], list)
        assert isinstance(sg["belief_propagation"], dict)

    def test_belief_dict_new_fields(self):
        tracker = self.InstanceTracker(max_objects=100)
        for label, pos in [("desk", [2.0, 3.0, 0.7]), ("chair", [2.5, 3.0, 0.5])]:
            tracker.update([self.Detection3D(
                label=label, score=0.9, position=np.array(pos),
                features=np.array([]),
                bbox_2d=np.array([0, 0, 100, 100]), depth=2.0,
            )])
        for obj in tracker.objects.values():
            bd = obj.to_belief_dict()
            assert "confirmed_nav" in bd
            assert "confirmed_interact" in bd
            assert isinstance(bd["confirmed_nav"], bool)
            assert isinstance(bd["confirmed_interact"], bool)


class TestRoomTypePosteriorDataclass:
    """RoomTypePosterior 数据类测试。"""

    def setup_method(self):
        from perception.tracking.instance_tracker import RoomTypePosterior

        self.RoomTypePosterior = RoomTypePosterior

    def test_empty_posterior(self):
        rtp = self.RoomTypePosterior(room_id=0)
        assert rtp.best_type == "unknown"
        assert rtp.best_confidence == 0.0
        assert rtp.entropy == 0.0

    def test_certain_posterior(self):
        rtp = self.RoomTypePosterior(room_id=0, hypotheses={"office": 0.95, "kitchen": 0.05})
        assert rtp.best_type == "office"
        assert rtp.best_confidence == 0.95
        assert rtp.entropy < 0.5

    def test_uncertain_posterior(self):
        rtp = self.RoomTypePosterior(room_id=0, hypotheses={
            "office": 0.25, "kitchen": 0.25, "corridor": 0.25, "storage": 0.25,
        })
        assert rtp.entropy > 1.5

    def test_entropy_ordering(self):
        certain = self.RoomTypePosterior(room_id=0, hypotheses={"office": 0.9, "kitchen": 0.1})
        uncertain = self.RoomTypePosterior(room_id=1, hypotheses={"office": 0.5, "kitchen": 0.5})
        assert certain.entropy < uncertain.entropy


class TestPhantomNodeDataclass:
    """PhantomNode 数据类测试。"""

    def setup_method(self):
        from perception.tracking.instance_tracker import PhantomNode

        self.PhantomNode = PhantomNode

    def test_phantom_existence_prob(self):
        p = self.PhantomNode(
            phantom_id=0, label="printer", room_id=0, room_type="office",
            position=np.array([0.0, 0.0]),
            belief_alpha=0.8, belief_beta=1.0,
        )
        assert 0.0 < p.existence_prob < 1.0
        expected = 0.8 / (0.8 + 1.0)
        assert abs(p.existence_prob - expected) < 1e-6

    def test_phantom_high_alpha(self):
        p = self.PhantomNode(
            phantom_id=0, label="fire_extinguisher", room_id=0, room_type="corridor",
            position=np.array([0.0, 0.0]),
            belief_alpha=3.0, belief_beta=1.0,
            safety_level="caution",
        )
        assert p.existence_prob > 0.7
