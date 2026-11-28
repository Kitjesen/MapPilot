"""Test LingTu SDK client with mocked HTTP."""

from __future__ import annotations

import json
import sys
import unittest
import urllib.error
from pathlib import Path
from unittest.mock import Mock, call, patch

import lingtu.sdk as sdk_pkg
from lingtu.sdk import (
    CommandResult,
    LingTuClient,
    MapList,
    NavigationStatus,
    NavigationTask,
    Pose2D,
    Position,
    RobotState,
    SessionInfo,
)
from lingtu.sdk import cli as sdk_cli


class TestLingTuClient(unittest.TestCase):
    """Suite of mocked HTTP tests for the sync client."""

    def setUp(self) -> None:
        self.robot = LingTuClient()
        http = patch("urllib.request.urlopen", side_effect=AssertionError("SDK tests must stub HTTP"))
        http.start()
        self.addCleanup(http.stop)

    def test_public_all_exports_both_clients(self) -> None:
        self.assertIn("AsyncLingTuClient", sdk_pkg.__all__)
        self.assertIn("LingTuClient", sdk_pkg.__all__)
        self.assertIn("LocalizationClient", sdk_pkg.__all__)
        self.assertIn("AsyncLocalizationClient", sdk_pkg.__all__)
        self.assertIn("Pose2D", sdk_pkg.__all__)

    def test_removed_direct_runtime_mutations_are_not_sdk_methods(self) -> None:
        for name in (
            "batch_go",
            "use_map",
            "restore_map",
            "start_session",
            "end_session",
            "drive",
        ):
            self.assertFalse(hasattr(LingTuClient, name), name)
        async_source = (
            Path(__file__).resolve().parents[3] / "src/lingtu/sdk/async_client.py"
        ).read_text(encoding="utf-8")
        self.assertNotIn("async def use_map", async_source)
        self.assertNotIn("async def restore_map", async_source)
        self.assertNotIn("async def start_session", async_source)
        self.assertNotIn("async def end_session", async_source)
        self.assertNotIn("async def drive", async_source)

    def test_removed_slam_relocalization_aliases_are_not_sdk_methods(self) -> None:
        self.assertFalse(hasattr(LingTuClient, "slam_relocalize"))
        self.assertFalse(hasattr(LingTuClient, "slam_auto_relocalize"))

    def _mock_http(self, mock_urlopen, response: dict) -> None:
        """Set up a mock that returns the given JSON dict."""
        mock_urlopen.return_value.__enter__.return_value.read.return_value = (
            json.dumps(response).encode("utf-8")
        )

    def test_simple_get_routes(self) -> None:
        routes = (
            (self.robot.scene, "/api/v1/scene_graph"),
            (self.robot.locations, "/api/v1/locations"),
            (self.robot.slam_status, "/api/v1/slam/status"),
            (self.robot.explore_status, "/api/v1/explore/status"),
            (self.robot.recording_status, "/api/v1/recordings/status"),
            (self.robot.memory_temporal, "/api/v1/memory/temporal"),
            (self.robot.capabilities, "/api/v1/app/capabilities"),
            (self.robot.bootstrap, "/api/v1/app/bootstrap"),
            (self.robot.readiness, "/api/v1/readiness"),
            (self.robot.map_points, "/api/v1/map/points"),
            (self.robot.localization_status, "/api/v1/localization/status"),
            (self.robot.path, "/api/v1/path"),
            (self.robot.runtime_contract, "/api/v1/diagnostics/runtime-contract"),
        )
        for invoke, path in routes:
            with self.subTest(path=path):
                self.robot._get = Mock(return_value={})
                self.assertEqual(invoke(), {})
                self.robot._get.assert_called_once_with(path)

    def test_simple_command_routes(self) -> None:
        routes = (
            (lambda: self.robot.rename_map("old", "new"), "/api/v1/map/rename", {"old_name": "old", "new_name": "new"}),
            (lambda: self.robot.set_mode("autonomous"), "/api/v1/mode/switch", {"mode": "autonomous"}),
            (self.robot.explore_start, "/api/v1/explore/start", None),
            (self.robot.explore_stop, "/api/v1/explore/stop", None),
            (self.robot.reset_map_cloud, "/api/v1/map_cloud/reset", None),
            (self.robot.field_check, "/api/v1/diagnostics/field-check", None),
        )
        for invoke, path, payload in routes:
            with self.subTest(path=path):
                expected = CommandResult(ok=True)
                self.robot._command = Mock(return_value=expected)
                self.assertIs(invoke(), expected)
                if payload is None:
                    self.robot._command.assert_called_once_with(path)
                else:
                    self.robot._command.assert_called_once_with(path, payload)

    def test_slam_hot_switch_is_not_exposed(self) -> None:
        self.assertFalse(hasattr(self.robot, "slam_switch"))

    def test_seeded_relocalization_uses_domain_api(self) -> None:
        expected = CommandResult(ok=True)
        self.robot._command = Mock(return_value=expected)

        result = self.robot.localization.relocalize(
            "factory",
            initial_pose=Pose2D(x=1.0, y=2.0, yaw=0.5),
        )

        self.assertIs(result, expected)
        self.robot._command.assert_called_once_with(
            "/api/v1/localization/relocalizations",
            {
                "mode": "seeded",
                "map_name": "factory",
                "initial_pose": {"x": 1.0, "y": 2.0, "yaw": 0.5},
            },
        )

    def test_global_relocalization_uses_domain_api(self) -> None:
        expected = CommandResult(ok=True)
        self.robot._command = Mock(return_value=expected)

        result = self.robot.localization.global_relocalize("factory")

        self.assertIs(result, expected)
        self.robot._command.assert_called_once_with(
            "/api/v1/localization/relocalizations",
            {"mode": "global", "map_name": "factory"},
        )

    def test_map_tracking_uses_domain_api(self) -> None:
        expected = CommandResult(ok=True)
        self.robot._command = Mock(return_value=expected)

        result = self.robot.localization.start_map_tracking("factory")

        self.assertIs(result, expected)
        self.robot._command.assert_called_once_with(
            "/api/v1/localization/map-tracking",
            {"map_name": "factory"},
        )

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_go(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {
                "ok": True,
                "status": "planning_started",
                "message": "goal set",
                "command": {
                    "accepted": True,
                    "request_id": "goal-123",
                    "task_id": "navigation-task-123",
                },
            },
        )
        r = self.robot.go(10.0, 5.0, request_id="goal-123")
        self.assertIsInstance(r, CommandResult)
        self.assertTrue(r.ok)
        self.assertTrue(r.accepted)
        self.assertEqual(r.message, "goal set")
        self.assertEqual(r.request_id, "goal-123")
        self.assertEqual(r.task_id, "navigation-task-123")
        self.assertEqual(r.stage, "planning_started")

        request = mock_urlopen.call_args.args[0]
        self.assertEqual(json.loads(request.data), {
            "x": 10.0,
            "y": 5.0,
            "yaw": None,
            "z": 0.0,
            "client_id": "sdk",
            "request_id": "goal-123",
        })

    @patch("urllib.request.urlopen")
    def test_go_to(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.go_to("meeting room")
        self.assertIsInstance(r, CommandResult)

    @patch("urllib.request.urlopen")
    def test_stop(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.stop()
        self.assertIsInstance(r, CommandResult)

    @patch("urllib.request.urlopen")
    def test_cancel(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.cancel()
        self.assertIsInstance(r, CommandResult)

    @patch("urllib.request.urlopen")
    def test_navigate_click(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.navigate_click(10.0, 5.0)
        self.assertIsInstance(r, CommandResult)

    def test_start_follow_preserves_task_and_product_session_identity(self) -> None:
        self.robot._command = Mock(
            return_value=CommandResult(
                ok=True,
                accepted=True,
                request_id="follow-request-1",
                task_id="follow/task 1",
                follow_task_id="follow/task 1",
                product_session_id="product/session 1",
            )
        )

        result = self.robot.start_follow(
            description="person wearing a gray shirt",
            request_id="follow-request-1",
            client_id="sdk-test",
        )

        self.assertEqual(result.follow_task_id, "follow/task 1")
        self.assertEqual(result.product_session_id, "product/session 1")
        self.robot._command.assert_called_once_with(
            "/api/v1/visual_servo",
            {
                "mode": "follow",
                "target": "person wearing a gray shirt",
                "request_id": "follow-request-1",
                "client_id": "sdk-test",
            },
        )

    @patch("urllib.request.urlopen")
    def test_start_follow_parses_gateway_owner_identity(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {
                "ok": True,
                "accepted": True,
                "follow_task_id": "follow-1",
                "product_session_id": "product-session-1",
                "command": {
                    "accepted": True,
                    "request_id": "follow-request-1",
                    "task_id": "follow-1",
                },
            },
        )

        result = self.robot.start_follow(
            target_id="person-1",
            request_id="follow-request-1",
        )

        self.assertEqual(result.follow_task_id, "follow-1")
        self.assertEqual(result.product_session_id, "product-session-1")
        self.assertEqual(result.task_id, "follow-1")
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            json.loads(request.data),
            {
                "mode": "follow",
                "target_id": "person-1",
                "request_id": "follow-request-1",
                "client_id": "sdk",
            },
        )

    def test_start_follow_rejects_an_accepted_receipt_without_owner_identity(self) -> None:
        self.robot._command = Mock(
            return_value=CommandResult(ok=True, accepted=True, task_id="follow-1")
        )

        with self.assertRaisesRegex(RuntimeError, "Follow start receipt is missing"):
            self.robot.start_follow(target_id="person-1")

    def test_get_follow_task_encodes_task_and_product_session(self) -> None:
        expected = {"found": True, "state": "running", "terminal": False}
        self.robot._get = Mock(return_value=expected)

        result = self.robot.get_follow_task("follow/task 1", "product/session 1")

        self.assertIs(result, expected)
        self.robot._get.assert_called_once_with(
            "/api/v1/follow/follow%2Ftask%201?product_session_id=product%2Fsession+1"
        )

    def test_cancel_follow_task_uses_exact_owner_reference(self) -> None:
        expected = CommandResult(
            ok=True,
            accepted=True,
            task_id="follow-old",
            follow_task_id="follow-old",
            product_session_id="product-old",
        )
        self.robot._command = Mock(return_value=expected)

        result = self.robot.cancel_follow_task(
            "follow-old",
            "product-old",
            reason="operator_cancel",
            request_id="cancel-follow-old",
            client_id="sdk-test",
        )

        self.assertIs(result, expected)
        self.robot._command.assert_called_once_with(
            "/api/v1/follow/follow-old/cancel",
            {
                "product_session_id": "product-old",
                "reason": "operator_cancel",
                "request_id": "cancel-follow-old",
                "client_id": "sdk-test",
            },
        )

    def test_stop_following_requires_the_original_owner_reference(self) -> None:
        self.robot.cancel_follow_task = Mock(return_value=CommandResult(ok=True))

        self.robot.stop_following("follow-1", "product-session-1")

        self.robot.cancel_follow_task.assert_called_once_with(
            "follow-1",
            "product-session-1",
            reason="operator_cancel",
            request_id=None,
            client_id="sdk",
        )

    def test_follow_query_and_cancel_reject_missing_owner_reference(self) -> None:
        with self.assertRaisesRegex(ValueError, "follow_task_id is required"):
            self.robot.get_follow_task("", "product-session-1")
        with self.assertRaisesRegex(ValueError, "product_session_id is required"):
            self.robot.cancel_follow_task("follow-1", "")

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_state(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {
            "mode": "autonomous",
            "localization": {
                "odometry": {
                    "frame_id": "map",
                    "x": 1.0,
                    "y": 2.0,
                    "z": 0.3,
                    "yaw": 1.57,
                }
            },
            "mission_state": "navigating",
        })
        s = self.robot.state()
        self.assertIsInstance(s, RobotState)
        self.assertEqual(s.mode, "autonomous")
        self.assertIsInstance(s.odometry, Position)
        self.assertEqual(s.odometry.x, 1.0)
        self.assertEqual(s.odometry.y, 2.0)
        self.assertEqual(s.odometry.z, 0.3)
        self.assertEqual(s.odometry.yaw, 1.57)

    @patch("urllib.request.urlopen")
    def test_position(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {
            "mode": "idle",
            "localization": {
                "odometry": {
                    "frame_id": "map",
                    "x": 61.25,
                    "y": 16.75,
                    "z": 0.46,
                    "yaw": 1.57,
                }
            },
        })
        p = self.robot.position()
        self.assertIsInstance(p, Position)
        self.assertEqual((p.x, p.y, p.z, p.yaw), (61.25, 16.75, 0.46, 1.57))

    @patch("urllib.request.urlopen")
    def test_state_and_position_preserve_missing_map_pose(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {"mode": "idle", "localization": {"odometry": None}},
        )

        state = self.robot.state()
        self.assertIsNone(state.odometry)
        with self.assertRaisesRegex(RuntimeError, "map-frame position is unavailable"):
            self.robot.position()

    def test_state_cli_displays_unavailable_when_map_pose_is_missing(self) -> None:
        robot = Mock()
        robot.system.state.return_value = RobotState(mode="idle", odometry=None)
        with (
            patch.object(sys, "argv", ["lingtu", "state"]),
            patch.object(sdk_cli, "LingTuClient", return_value=robot),
            patch("builtins.print") as print_mock,
        ):
            sdk_cli.main()

        self.assertIn(call("Pos: unavailable"), print_mock.call_args_list)
        robot.close.assert_called_once_with()

    @patch("urllib.request.urlopen")
    def test_health(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {
            "modules_ok": 8,
            "modules_fail": 0,
            "slam_rate": 10.0,
            "mode": "autonomous",
            "session": "navigating",
        })
        h = self.robot.health()
        self.assertEqual(h.modules_ok, 8)
        self.assertEqual(h.modules_total, 8)

    @patch("urllib.request.urlopen")
    def test_health_unreachable_is_not_reported_as_zero_health(self, mock_urlopen) -> None:
        mock_urlopen.side_effect = urllib.error.URLError("connection refused")

        with self.assertRaises(ConnectionError):
            self.robot.health()

    @patch("urllib.request.urlopen")
    def test_session(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {
            "mode": "navigating",
            "active_map": "factory_01",
            "slam_profile": "native_dds",
        })
        s = self.robot.session()
        self.assertIsInstance(s, SessionInfo)
        self.assertEqual(s.mode, "navigating")
        self.assertEqual(s.active_map, "factory_01")

    # ------------------------------------------------------------------
    # Navigation status
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_navigation_status_parses_v3_state_axes(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {
                "schema_version": 3,
                "task": {
                    "state": "EXECUTING",
                    "task_id": "navigation-task-1",
                    "reason": "path_active",
                },
                "goal_admission": {
                    "state": "BLOCKED",
                    "reason": "input_gate_stale",
                },
                "control": {
                    "authority": "AUTONOMY",
                    "resume_required": False,
                    "reason": "autonomy_selected",
                },
                "motion": {
                    "permission": "HELD",
                    "observation": "QUIET",
                    "stop_confirmation": "PENDING",
                    "reason": "input_gate_stale",
                },
            },
        )

        status = self.robot.navigation_status()

        self.assertEqual(status.task.task_id, "navigation-task-1")
        self.assertEqual(status.goal_admission.reason, "input_gate_stale")
        self.assertEqual(status.control.authority, "AUTONOMY")
        self.assertEqual(status.motion.permission, "HELD")
        self.assertEqual(status.motion.stop_confirmation, "PENDING")

    def test_navigation_task_status_queries_exact_encoded_task(self) -> None:
        expected = {
            "found": True,
            "task_id": "navigation/task-1",
            "status": {"state_name": "EXECUTING", "terminal": False},
        }
        self.robot._get = Mock(return_value=expected)

        status = self.robot.navigation_task_status("navigation/task-1")

        self.assertIs(status, expected)
        self.robot._get.assert_called_once_with(
            "/api/v1/navigation/tasks/navigation%2Ftask-1"
        )

    @patch("urllib.request.urlopen")
    def test_navigation_status_does_not_read_removed_operator_wrapper(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {"operator_state": {"task": {"state": "SUCCESS"}}},
        )

        status = self.robot.navigation_status()

        self.assertEqual(status.task.state, "UNKNOWN")

    def test_wait_until_arrived_ignores_other_task_terminal(self) -> None:
        self.robot.navigation.status = Mock()
        self.robot.navigation.task = Mock(
            side_effect=[
                {
                    "found": True,
                    "task_id": "navigation-task-other",
                    "request_id": "goal-other",
                    "status": {"state_name": "SUCCESS", "terminal": True},
                },
                {
                    "found": True,
                    "task_id": "navigation-task-1",
                    "request_id": "goal-1",
                    "status": {"state_name": "EXECUTING", "terminal": False},
                },
                {
                    "found": True,
                    "task_id": "navigation-task-1",
                    "request_id": "goal-1",
                    "status": {"state_name": "SUCCESS", "terminal": True},
                },
            ]
        )

        result = self.robot.navigation.wait_until_arrived(
            "navigation-task-1",
            timeout=1.0,
            poll_interval=0.0,
        )

        self.assertEqual(result.task.state, "SUCCESS")
        self.assertEqual(self.robot.navigation.task.call_count, 3)
        self.robot.navigation.status.assert_not_called()

    def test_wait_until_arrived_reports_exact_task_failure(self) -> None:
        self.robot.navigation.task = Mock(
            return_value={
                "found": True,
                "task_id": "navigation-task-1",
                "request_id": "goal-1",
                "status": {
                    "state_name": "FAILED",
                    "terminal": True,
                    "reason": "planner_failed",
                },
            }
        )

        with self.assertRaisesRegex(RuntimeError, "FAILED.*planner_failed"):
            self.robot.navigation.wait_until_arrived(
                "navigation-task-1",
                timeout=1.0,
                poll_interval=0.0,
            )

    def test_wait_until_arrived_without_task_id_uses_current_v3_task(self) -> None:
        executing = NavigationStatus(
            task=NavigationTask(state="EXECUTING", task_id="navigation-task-1")
        )
        success = NavigationStatus(
            task=NavigationTask(state="SUCCESS", task_id="navigation-task-1")
        )
        self.robot.navigation.status = Mock(side_effect=[executing, success])
        self.robot.navigation.task = Mock()

        result = self.robot.navigation.wait_until_arrived(timeout=1.0, poll_interval=0.0)

        self.assertIs(result, success)
        self.robot.navigation.task.assert_not_called()

    def test_wait_until_arrived_without_task_id_reports_v3_failure(self) -> None:
        self.robot.navigation.status = Mock(
            return_value=NavigationStatus(
                task=NavigationTask(
                    state="FAILED",
                    task_id="navigation-task-1",
                    reason="planner_failed",
                )
            )
        )

        with self.assertRaisesRegex(RuntimeError, "FAILED.*planner_failed"):
            self.robot.navigation.wait_until_arrived(timeout=1.0, poll_interval=0.0)

    @patch("urllib.request.urlopen")
    def test_command_without_explicit_success_signal_is_not_accepted(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"status": "queued"})

        result = self.robot.go(1.0, 2.0, request_id="goal-no-ack")

        self.assertFalse(result.ok)
        self.assertFalse(result.accepted)

    # ------------------------------------------------------------------
    # Maps
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_maps(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {
            "active_map": "factory_01",
            "maps": [
                {"name": "factory_01", "has_pcd": True, "is_active": True},
                {"name": "lab_01", "has_pcd": True, "is_active": False},
            ],
        })
        ml = self.robot.maps()
        self.assertIsInstance(ml, MapList)
        self.assertEqual(ml.active_map, "factory_01")
        self.assertEqual(len(ml.maps), 2)
        self.assertEqual(ml.maps[0].name, "factory_01")
        self.assertTrue(ml.maps[0].has_pcd)
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(request.full_url, "http://127.0.0.1:5050/api/v1/slam/maps")

    @patch("urllib.request.urlopen")
    def test_maps_prefers_current_active_contract(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {
            "active": "warehouse",
            "active_map": "legacy_map",
            "maps": [
                {"name": "warehouse", "has_pcd": True},
                {"name": "legacy_map", "has_pcd": True},
            ],
        })

        maps = self.robot.maps()

        self.assertEqual(maps.active_map, "warehouse")
        self.assertTrue(maps.maps[0].is_active)
        self.assertFalse(maps.maps[1].is_active)


    # ------------------------------------------------------------------
    # Save / use / rename map
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_save_map(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {
                "ok": True,
                "accepted": True,
                "request_id": "save-test-001",
                "message": "map save queued",
            },
        )

        r = self.robot.save_map(
            "test_map",
            request_id="save-test-001",
        )

        self.assertTrue(r.ok)
        self.assertEqual(r.request_id, "save-test-001")
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            json.loads(request.data),
            {
                "name": "test_map",
                "request_id": "save-test-001",
                "auto_process": True,
            },
        )

    @patch("urllib.request.urlopen")
    def test_save_map_generates_request_id_when_omitted(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True, "accepted": True})

        result = self.robot.save_map("test_map")

        request = mock_urlopen.call_args.args[0]
        request_id = json.loads(request.data)["request_id"]
        self.assertRegex(request_id, r"^[0-7][0-9A-HJKMNP-TV-Z]{25}$")
        self.assertEqual(result.request_id, request_id)

    @patch("urllib.request.urlopen")
    def test_save_map_does_not_expose_internal_job_id(
        self,
        mock_urlopen,
    ) -> None:
        self._mock_http(
            mock_urlopen,
            {
                "ok": True,
                "accepted": True,
                "request_id": "request_1",
                "job_id": "internal_job_1",
            },
        )

        result = self.robot.save_map("test_map", request_id="request_1")

        self.assertEqual(result.request_id, "request_1")
        self.assertIsNone(result.operation_id)

    def test_save_map_and_wait_returns_immediate_success(self) -> None:
        receipt = CommandResult(
            ok=True,
            accepted=True,
            request_id="request_1",
            operation_id="operation_1",
            raw={"request_id": "request_1", "operation_id": "operation_1"},
        )
        completed = {
            "ok": True,
            "request_id": "request_1",
            "operation_id": "operation_1",
            "operation": {
                "operation_id": "operation_1",
                "state": "SUCCEEDED",
                "map_id": "test_map",
            },
        }
        self.robot.map.save = Mock(return_value=receipt)
        self.robot.map.operation = Mock(return_value=completed)

        result = self.robot.map.save_and_wait(
            "test_map",
            request_id="request_1",
            poll_interval=0.0,
        )

        self.assertIs(result, completed)
        self.robot.map.save.assert_called_once_with(
            "test_map",
            request_id="request_1",
            auto_process=True,
        )
        self.robot.map.operation.assert_called_once_with("operation_1")

    def test_manual_map_save_returns_when_source_is_saved(self) -> None:
        receipt = CommandResult(
            ok=True, accepted=True, operation_id="archive_1",
            raw={"operation_id": "archive_1"},
        )
        captured = {
            "ok": True, "operation_id": "archive_1",
            "operation": {"operation_id": "archive_1", "state": "CAPTURED", "source_saved": True},
        }
        self.robot.map.save = Mock(return_value=receipt)
        self.robot.map.operation = Mock(return_value=captured)
        self.assertEqual(self.robot.map.save_and_wait(
            "yard", request_id="archive_1", auto_process=False, poll_interval=0,
        ), captured)
        self.robot.map.save.assert_called_once_with("yard", request_id="archive_1", auto_process=False)

    def test_map_source_wait_preserves_archive_success_when_processing_fails(self) -> None:
        receipt = CommandResult(ok=True, accepted=True, operation_id="archive_2", raw={"operation_id": "archive_2"})
        failed = {
            "ok": True, "operation_id": "archive_2",
            "operation": {"operation_id": "archive_2", "state": "FAILED", "source_saved": True},
        }
        self.robot.map.save = Mock(return_value=receipt)
        self.robot.map.operation = Mock(return_value=failed)
        self.assertEqual(self.robot.map.save_and_wait("yard", wait_for_source=True, poll_interval=0), failed)

    def test_process_map_source_uses_the_existing_operation(self) -> None:
        self.robot._command = Mock(return_value=CommandResult(ok=True, accepted=True))
        self.robot.map.process_operation("archive_1")
        self.robot._command.assert_called_once_with("/api/v1/maps/operations/archive_1/process")

    def test_save_map_and_wait_uses_server_operation_id(self) -> None:
        receipt = CommandResult(
            ok=True,
            accepted=True,
            request_id="request_1",
            operation_id="operation_9",
            raw={
                "request_id": "request_1",
                "operation_id": "operation_9",
            },
        )
        completed = {
            "ok": True,
            "operation_id": "operation_9",
            "operation": {
                "operation_id": "operation_9",
                "state": "SUCCEEDED",
                "map_id": "test_map",
            },
        }
        self.robot.map.save = Mock(return_value=receipt)
        self.robot.map.operation = Mock(return_value=completed)

        result = self.robot.map.save_and_wait(
            "test_map",
            request_id="request_1",
            poll_interval=0.0,
        )

        self.assertIs(result, completed)
        self.robot.map.operation.assert_called_once_with("operation_9")

    def test_legacy_save_job_methods_are_not_public(self) -> None:
        self.assertFalse(hasattr(self.robot, "get_save_map_job"))
        self.assertFalse(hasattr(self.robot, "cancel_save_map_job"))
        self.assertFalse(hasattr(self.robot, "retry_save_map_job"))

    def test_save_map_and_wait_polls_operation_with_generated_request_id(self) -> None:
        completed = {
            "ok": True,
            "operation_id": "operation_generated",
            "operation": {
                "operation_id": "operation_generated",
                "state": "SUCCEEDED",
            },
        }

        def admit_save(_name, *, request_id, auto_process):
            self.assertTrue(auto_process)
            return CommandResult(
                ok=True,
                accepted=True,
                request_id=request_id,
                operation_id="operation_generated",
                raw={
                    "request_id": request_id,
                    "operation_id": "operation_generated",
                },
            )

        self.robot.map.save = Mock(side_effect=admit_save)
        self.robot.map.operation = Mock(
            side_effect=[
                {
                    "ok": True,
                    "operation_id": "operation_generated",
                    "operation": {
                        "operation_id": "operation_generated",
                        "state": "RUNNING",
                    },
                },
                completed,
            ]
        )

        result = self.robot.map.save_and_wait("test_map", poll_interval=0.0)

        resolved_id = self.robot.map.save.call_args.kwargs["request_id"]
        self.assertRegex(resolved_id, r"^[0-7][0-9A-HJKMNP-TV-Z]{25}$")
        self.assertIs(result, completed)
        self.assertEqual(
            self.robot.map.operation.call_args_list,
            [call("operation_generated"), call("operation_generated")],
        )

    def test_save_map_and_wait_fails_fast_when_submission_is_rejected(self) -> None:
        self.robot.map.save = Mock(
            return_value=CommandResult(
                ok=False,
                accepted=False,
                message="invalid map name",
                request_id="save-test-001",
                raw={
                    "ok": False,
                    "reason_code": "invalid_map_name",
                    "message": "invalid map name",
                },
            )
        )
        self.robot.map.operation = Mock()

        with self.assertRaisesRegex(
            RuntimeError,
            "request rejected.*invalid_map_name",
        ):
            self.robot.map.save_and_wait(
                "bad/name",
                request_id="save-test-001",
                timeout=0.01,
                poll_interval=0.0,
            )

        self.robot.map.operation.assert_not_called()

    def test_save_map_and_wait_fails_fast_on_explicit_status_query_error(self) -> None:
        self.robot.map.save = Mock(
            return_value=CommandResult(
                ok=True,
                accepted=True,
                request_id="request_1",
                operation_id="operation_1",
                raw={"request_id": "request_1", "operation_id": "operation_1"},
            )
        )
        self.robot.map.operation = Mock(
            return_value={
                "ok": False,
                "success": False,
                "operation_id": "operation_1",
                "operation": {
                    "operation_id": "operation_1",
                    "reason_code": "forbidden",
                    "message": "invalid API key",
                },
            }
        )

        with self.assertRaisesRegex(
            RuntimeError,
            "status query failed.*forbidden",
        ):
            self.robot.map.save_and_wait(
                "test_map",
                request_id="request_1",
                poll_interval=0.0,
            )

        self.robot.map.operation.assert_called_once_with("operation_1")

    def test_save_map_and_wait_rejects_mismatched_request_identity(self) -> None:
        self.robot.map.save = Mock(
            return_value=CommandResult(
                ok=True,
                accepted=True,
                request_id="request_1",
                operation_id="operation_1",
                raw={"request_id": "different-request", "operation_id": "operation_1"},
            )
        )
        self.robot.map.operation = Mock()

        with self.assertRaisesRegex(RuntimeError, "request identity mismatch"):
            self.robot.map.save_and_wait(
                "test_map",
                request_id="request_1",
                poll_interval=0.0,
            )

        self.robot.map.operation.assert_not_called()

    def test_save_map_and_wait_rejects_mismatched_operation_identity(self) -> None:
        self.robot.map.save = Mock(
            return_value=CommandResult(
                ok=True,
                accepted=True,
                request_id="request_1",
                operation_id="operation_1",
                raw={"request_id": "request_1", "operation_id": "operation_1"},
            )
        )
        self.robot.map.operation = Mock(
            return_value={
                "operation_id": "different-operation",
                "operation": {
                    "operation_id": "different-operation",
                    "state": "SUCCEEDED",
                },
            }
        )

        with self.assertRaisesRegex(RuntimeError, "identity mismatch"):
            self.robot.map.save_and_wait(
                "test_map",
                request_id="request_1",
                poll_interval=0.0,
            )

    def test_save_map_and_wait_raises_with_failed_operation_reason(self) -> None:
        self.robot.map.save = Mock(
            return_value=CommandResult(
                ok=True,
                accepted=True,
                request_id="request_1",
                operation_id="operation_1",
                raw={"request_id": "request_1", "operation_id": "operation_1"},
            )
        )
        self.robot.map.operation = Mock(
            return_value={
                "operation_id": "operation_1",
                "operation": {
                    "operation_id": "operation_1",
                    "state": "FAILED",
                    "reason_code": "snapshot_failed",
                },
            }
        )

        with patch("lingtu.sdk.maps.time.monotonic", side_effect=[0.0, 0.0, 1.0]), \
                self.assertRaisesRegex(RuntimeError, "FAILED.*snapshot_failed"):
            self.robot.map.save_and_wait(
                "test_map",
                request_id="request_1",
                timeout=0.01,
                poll_interval=0.0,
            )
        self.robot.map.operation.assert_called_once_with("operation_1")

    def test_save_map_and_wait_raises_for_cancelled_operation_spellings(self) -> None:
        for state in ("CANCELLED", "CANCELED"):
            with self.subTest(state=state):
                self.robot.map.save = Mock(
                    return_value=CommandResult(
                        ok=True,
                        accepted=True,
                        request_id="request_1",
                        operation_id="operation_1",
                        raw={
                            "request_id": "request_1",
                            "operation_id": "operation_1",
                        },
                    )
                )
                self.robot.map.operation = Mock(
                    return_value={
                        "operation_id": "operation_1",
                        "operation": {
                            "operation_id": "operation_1",
                            "state": state,
                            "message": "operator cancelled",
                        },
                    }
                )

                with self.assertRaisesRegex(
                    RuntimeError,
                    f"{state}.*operator cancelled",
                ):
                    self.robot.map.save_and_wait(
                        "test_map",
                        request_id="request_1",
                        timeout=1.0,
                        poll_interval=0.0,
                    )

    def test_save_map_and_wait_recovers_from_post_timeout_and_delayed_admission(self) -> None:
        completed = {
            "ok": True,
            "operation_id": "operation_recovered",
            "operation": {
                "operation_id": "operation_recovered",
                "state": "SUCCEEDED",
                "map_id": "test_map",
            },
        }
        self.robot.map.save = Mock(
            side_effect=[
                CommandResult(
                    ok=False,
                    accepted=False,
                    message="robot not reachable",
                    raw={"ok": False, "error": "robot not reachable"},
                ),
                CommandResult(
                    ok=True,
                    accepted=True,
                    operation_id="operation_recovered",
                    raw={"operation_id": "operation_recovered"},
                ),
            ]
        )
        self.robot.map.operation = Mock(
            side_effect=[
                {
                    "ok": False,
                    "operation_id": "operation_recovered",
                    "operation": {
                        "operation_id": "operation_recovered",
                        "state": "NOT_FOUND",
                        "reason_code": "operation_not_found",
                    },
                },
                {
                    "ok": False,
                    "success": False,
                    "operation_id": "operation_recovered",
                    "error": "robot not reachable",
                },
                completed,
            ]
        )

        result = self.robot.map.save_and_wait("test_map", poll_interval=0.0)

        first_call, second_call = self.robot.map.save.call_args_list
        resolved_id = first_call.kwargs["request_id"]
        self.assertRegex(resolved_id, r"^[0-7][0-9A-HJKMNP-TV-Z]{25}$")
        self.assertEqual(second_call.kwargs["request_id"], resolved_id)
        self.assertIs(result, completed)
        self.assertEqual(
            self.robot.map.operation.call_args_list,
            [
                call("operation_recovered"),
                call("operation_recovered"),
                call("operation_recovered"),
            ],
        )

    @patch("lingtu.sdk.maps.time.monotonic", side_effect=[10.0, 10.1, 11.1])
    def test_save_map_and_wait_times_out_with_last_state(self, _monotonic) -> None:
        self.robot.map.save = Mock(
            return_value=CommandResult(
                ok=True,
                accepted=True,
                request_id="request_1",
                operation_id="operation_1",
                raw={"request_id": "request_1", "operation_id": "operation_1"},
            )
        )
        self.robot.map.operation = Mock(
            return_value={
                "operation_id": "operation_1",
                "operation": {
                    "operation_id": "operation_1",
                    "state": "RUNNING",
                },
            }
        )

        with self.assertRaisesRegex(TimeoutError, "within 1.0s.*RUNNING"):
            self.robot.map.save_and_wait(
                "test_map",
                request_id="request_1",
                timeout=1.0,
                poll_interval=0.0,
            )

        self.robot.map.operation.assert_called_once_with("operation_1")

    @patch("urllib.request.urlopen")
    def test_get_map_operation(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {
                "ok": True,
                "operation_id": "operation-1",
                "operation": {"state": "RUNNING"},
            },
        )

        operation = self.robot.get_map_operation("operation-1")

        self.assertEqual(operation["operation"]["state"], "RUNNING")
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            request.full_url,
            "http://127.0.0.1:5050/api/v1/maps/operations/operation-1",
        )

    @patch("urllib.request.urlopen")
    def test_cancel_map_operation(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {"ok": True, "success": True, "accepted": True, "message": "cancelled"},
        )

        result = self.robot.cancel_map_operation("operation-1")

        self.assertTrue(result.ok)
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            request.full_url,
            "http://127.0.0.1:5050/api/v1/maps/operations/operation-1/cancel",
        )
        self.assertEqual(request.method, "POST")

    @patch("urllib.request.urlopen")
    def test_retry_map_operation(self, mock_urlopen) -> None:
        self._mock_http(
            mock_urlopen,
            {"ok": True, "success": True, "accepted": True, "message": "queued"},
        )

        result = self.robot.retry_map_operation("operation-1")

        self.assertTrue(result.ok)
        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            request.full_url,
            "http://127.0.0.1:5050/api/v1/maps/operations/operation-1/retry",
        )
        self.assertEqual(request.method, "POST")

    @patch("urllib.request.urlopen")
    def test_download_map_pcd_streams_with_authentication(self, mock_urlopen) -> None:
        response = mock_urlopen.return_value.__enter__.return_value
        response.headers = {"Content-Length": "9"}
        response.read.side_effect = [b"pcd-", b"bytes", b""]
        robot = LingTuClient(api_key="secret")

        target = Path.cwd() / ".sdk-test-sync-download-success.pcd"
        try:
            result = robot.download_map_pcd("factory_01", target)
            self.assertEqual(result, target)
            self.assertEqual(target.read_bytes(), b"pcd-bytes")
        finally:
            target.unlink(missing_ok=True)

        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            request.full_url,
            "http://127.0.0.1:5050/api/v1/maps/factory_01/pcd",
        )
        self.assertEqual(dict(request.header_items())["X-api-key"], "secret")
        self.assertGreaterEqual(response.read.call_count, 3)

    @patch("urllib.request.urlopen")
    def test_download_map_pcd_preserves_target_on_interrupted_stream(
        self,
        mock_urlopen,
    ) -> None:
        response = mock_urlopen.return_value.__enter__.return_value
        response.headers = {"Content-Length": "100"}
        response.read.side_effect = [b"partial", OSError("connection lost")]
        target = Path.cwd() / ".sdk-test-sync-download.pcd"
        target.write_bytes(b"previous-map")

        try:
            with self.assertRaisesRegex(OSError, "connection lost"):
                self.robot.download_map_pcd("factory_01", target)

            self.assertEqual(target.read_bytes(), b"previous-map")
            self.assertEqual(
                list(target.parent.glob(f".{target.name}.*.part")),
                [],
            )
        finally:
            target.unlink(missing_ok=True)
            for partial in target.parent.glob(f".{target.name}.*.part"):
                partial.unlink(missing_ok=True)

    # ------------------------------------------------------------------
    # Mode
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Perception
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_tag_location(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.tag_location("test", use_current_pose=True)
        self.assertIsInstance(r, CommandResult)

    # ------------------------------------------------------------------
    # Camera
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_camera_snapshot(self, mock_urlopen) -> None:
        mock_urlopen.return_value.__enter__.return_value.read.return_value = b"fake_jpeg_bytes"
        jpg = self.robot.camera_snapshot()
        self.assertEqual(jpg, b"fake_jpeg_bytes")

    # ------------------------------------------------------------------
    # SLAM
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Exploration
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Native recording
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_recording(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.recording_start(
            "test",
            duration=60,
            capture_profile="evidence",
            task_id="inspection-task-1",
            camera=True,
            minimum_free_gib=12,
        )
        self.assertIsInstance(r, CommandResult)
        request = mock_urlopen.call_args.args[0]
        self.assertTrue(request.full_url.endswith("/api/v1/recordings/start"))
        self.assertEqual(
            json.loads(request.data),
            {
                "duration": 60,
                "prefix": "test",
                "capture_profile": "evidence",
                "task_id": "inspection-task-1",
                "camera": True,
                "minimum_free_gib": 12,
            },
        )
        r = self.robot.recording_stop()
        self.assertIsInstance(r, CommandResult)

    @patch("urllib.request.urlopen")
    def test_recording_sensors_omits_task_id(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})

        self.robot.recording_start(capture_profile="sensors")

        request = mock_urlopen.call_args.args[0]
        self.assertEqual(
            json.loads(request.data),
            {"duration": 600, "capture_profile": "sensors"},
        )

    # ------------------------------------------------------------------
    # Memory
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_memory_temporal_semantic(self, mock_urlopen) -> None:
        with self.assertRaisesRegex(NotImplementedError, "search_memory_embedding"):
            self.robot.memory_temporal_semantic("where was the backpack?")
        mock_urlopen.assert_not_called()

    # ------------------------------------------------------------------
    # Lease
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_lease(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True, "message": "acquired"})
        r = self.robot.acquire_lease("my_app")
        self.assertIsInstance(r, CommandResult)
        self.assertTrue(r.ok)

    @patch("urllib.request.urlopen")
    def test_renew_release_lease(self, mock_urlopen) -> None:
        self._mock_http(mock_urlopen, {"ok": True})
        r = self.robot.renew_lease("my_app")
        self.assertIsInstance(r, CommandResult)
        r = self.robot.release_lease("my_app")
        self.assertIsInstance(r, CommandResult)

    # ------------------------------------------------------------------
    # App endpoints
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Map operations
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Navigation status / path / localization
    # ------------------------------------------------------------------

    # ------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_command_unreachable_returns_failed_result(self, mock_urlopen) -> None:
        mock_urlopen.side_effect = urllib.error.URLError("no route to host")

        r = self.robot.go(1.0, 2.0)

        self.assertIsInstance(r, CommandResult)
        self.assertFalse(r.ok)
        self.assertEqual(r.message, "robot not reachable")
        self.assertEqual(r.raw["path"], "/api/v1/goal")

    # ------------------------------------------------------------------
    # Context manager
    # ------------------------------------------------------------------

    @patch("urllib.request.urlopen")
    def test_context_manager(self, mock_urlopen) -> None:
        with LingTuClient() as r:
            self.assertIsNotNone(r)


if __name__ == "__main__":
    unittest.main()
