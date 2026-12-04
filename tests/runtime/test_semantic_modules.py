"""Unit tests for semantic planner and reconstruction modules.

Pure unit tests -- no ROS2, no hardware, no LLM API calls.
Follows the patterns established in test_llm_module.py.
"""

import unittest

# ---------------------------------------------------------------------------
# 1. VisualServoModule
# ---------------------------------------------------------------------------


class TestVisualServoModuleInstantiation(unittest.TestCase):
    """Test VisualServoModule creation and initial state."""

    def _make(self, **kw):
        from decision.modules.visual_servo import (
            VisualServoModule,
        )

        return VisualServoModule(**kw)

    def test_initial_mode_is_idle(self):
        m = self._make()
        self.assertEqual(m._mode, "idle")

    def test_target_label_initially_empty(self):
        m = self._make()
        self.assertEqual(m._target_label, "")


class TestVisualServoModeTransitions(unittest.TestCase):
    """Test VisualServoModule mode transitions via _on_servo_target."""

    def _make(self):
        from decision.modules.visual_servo import (
            VisualServoModule,
        )

        m = VisualServoModule()
        # Bypass status throttle for tests
        m._last_status_time = 0.0
        return m

    def test_find_command_sets_find_mode(self):
        m = self._make()
        m._on_servo_target("find:red chair")
        self.assertEqual(m._mode, "find")
        self.assertEqual(m._target_label, "red chair")

    def test_follow_command_sets_follow_mode(self):
        m = self._make()
        m._on_servo_target("follow:person in blue jacket")
        self.assertEqual(m._mode, "follow")
        self.assertEqual(m._target_label, "person in blue jacket")

    def test_stop_command_returns_to_idle(self):
        m = self._make()
        m._on_servo_target("find:chair")
        self.assertEqual(m._mode, "find")
        m._on_servo_target("stop")
        self.assertEqual(m._mode, "idle")
        self.assertEqual(m._target_label, "")

    def test_bare_label_defaults_to_find(self):
        m = self._make()
        m._on_servo_target("red cup")
        self.assertEqual(m._mode, "find")
        self.assertEqual(m._target_label, "red cup")

    def test_cancel_tracking_cancels_owned_goal(self):
        import numpy as np

        m = self._make()
        cancels = []
        m.goal_cancel._add_callback(cancels.append)
        self.assertTrue(m._publish_goal_from_3d(np.array([1.0, 2.0, 0.3])))
        owned_tasks = tuple(sorted(m._navigation_tasks))
        m._cancel_tracking()
        self.assertEqual(len(cancels), 1)
        self.assertEqual(cancels[0].task_ids, owned_tasks)
        self.assertEqual(cancels[0].reason, "visual_servo_stop")
        self.assertFalse(m._goal_published)
        self.assertEqual(m._mode, "idle")


class TestVisualServoHealth(unittest.TestCase):
    """Test VisualServoModule.health() output."""

    def _make(self):
        from decision.modules.visual_servo import (
            VisualServoModule,
        )

        return VisualServoModule()

    def test_health_idle_mode(self):
        m = self._make()
        h = m.health()
        self.assertIsInstance(h, dict)
        self.assertEqual(h["mode"], "idle")
        self.assertFalse(h["tracking_active"])

    def test_health_find_mode(self):
        m = self._make()
        m._mode = "find"
        h = m.health()
        self.assertTrue(h["tracking_active"])
        self.assertEqual(h["mode"], "find")

    def test_health_follow_mode(self):
        m = self._make()
        m._mode = "follow"
        h = m.health()
        self.assertTrue(h["tracking_active"])
        self.assertEqual(h["mode"], "follow")

    def test_health_has_module_key(self):
        m = self._make()
        h = m.health()
        self.assertIn("module", h)
        self.assertEqual(h["module"], "VisualServoModule")


class TestVisualServoSkills(unittest.TestCase):
    """Test @skill methods on VisualServoModule."""

    def _make(self):
        from decision.modules.visual_servo import (
            VisualServoModule,
        )

        m = VisualServoModule()
        m._last_status_time = 0.0
        return m

    def test_find_object_skill(self):
        m = self._make()
        result = m.find_object("red chair")
        self.assertIn("red chair", result)
        self.assertEqual(m._mode, "find")

    def test_follow_person_skill(self):
        m = self._make()
        m._person_tracker.set_clip_encoder(
            type(
                "ImageSelector",
                (),
                {
                    "encode_text": lambda self, texts: texts,
                    "encode_image": lambda self, image: image,
                },
            )()
        )
        result = m.follow_person("person in hat")
        self.assertTrue(result["accepted"])
        self.assertTrue(result["follow_task_id"])
        self.assertEqual(m._target_label, "person in hat")
        self.assertEqual(m._mode, "follow")

    def test_stop_servo_skill(self):
        m = self._make()
        m._on_servo_target("find:chair")
        result = m.stop_servo()
        self.assertTrue(result["accepted"])
        self.assertEqual(result["reason"], "stop_requested")
        self.assertFalse(result["execution_confirmed"])
        self.assertEqual(m._mode, "idle")

    def test_get_servo_status_skill(self):
        m = self._make()
        m._on_servo_target("find:table")
        status = m.get_servo_status()
        self.assertIsInstance(status, dict)
        self.assertEqual(status["mode"], "find")
        self.assertEqual(status["target"], "table")

    def test_status_reports_hot_switch_and_goal_ownership(self):
        m = self._make()
        status = m.get_servo_status()
        self.assertEqual(status["state"], "idle")
        self.assertEqual(status["navigation_state"], "idle")


if __name__ == "__main__":
    unittest.main()
