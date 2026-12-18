"""Tests for object-to-map 3D grounding, distortion handling, and world tools."""

from __future__ import annotations

import asyncio
import json
import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from decision.semantic_navigation.agentic_harness import (
    bbox_to_map_coords,
    camera_pose_from_robot,
)
from decision.semantic_navigation.scene_memory import OnlineSceneMemory
from decision.tasks.agent import AGENT_TOOLS, AgentLoop
from decision.tasks.world_tools import WORLD_INTERFACE_TOOLS, AgentWorldToolAdapter
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.semantic import SemanticObservation
from runtime.msgs.sensor import CameraIntrinsics, Image, ImageFormat


def _pinhole_k(w: int = 640, h: int = 480, f: float = 520.0) -> np.ndarray:
    return np.array(
        [[f, 0.0, 0.5 * (w - 1)], [0.0, f, 0.5 * (h - 1)], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )


def _pose_cam(x: float, y: float, z: float, yaw: float) -> np.ndarray:
    return camera_pose_from_robot((x, y, z, yaw), cam_offset=(0.0, 0.0, 0.0), pitch_rad=0.0)


# Hollow foreground frames (both ~39% and ~16% fill) against an 8.5m rear wall.
@pytest.mark.parametrize("border_px", [18, 7])
def test_hollow_bbox_rejects_wall(border_px: int) -> None:
    k = _pinhole_k()
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0))
    depth = np.full((480, 640), 8.5, dtype=np.float32)

    x0, y0, x1, y1 = 240, 160, 400, 320
    depth[y0:y1, x0:x1] = 2.1
    depth[y0 + border_px : y1 - border_px, x0 + border_px : x1 - border_px] = 8.5

    # Naive center ray hits the rear wall, whereas bbox_to_map_coords locks onto foreground.
    assert depth[(y0 + y1) // 2, (x0 + x1) // 2] == pytest.approx(8.5)
    res = bbox_to_map_coords(
        [x0, y0, x1, y1],
        depth,
        k,
        cam_t,
        label="chair",
        standoff_m=0.85,
        robot_xy=(0.0, 0.0),
    )
    assert res["ok"] is True
    assert res["frame_id"] == "map"
    assert res["label"] == "chair"
    assert res["depth_m"] == pytest.approx(2.1, abs=0.05)
    assert res["x"] == pytest.approx(2.40, abs=0.08)
    assert res["map_xyz"][0] == pytest.approx(res["x"], abs=1e-4)
    assert res["extent_m"][1] > 0.35
    assert res["confidence"] >= 0.70
    assert res["goal_xy"][0] == pytest.approx(res["x"] - 0.85, abs=0.05)
    assert res["goal_yaw"] == pytest.approx(0.0, abs=0.02)


# Explicit boolean mask overrides foreground clustering and respects close-range standoff.
def test_mask_grounding_and_standoff() -> None:
    k = _pinhole_k()
    cam_t = camera_pose_from_robot((0.0, 0.0, 0.0, 0.0))
    depth = np.full((480, 640), 6.5, dtype=np.float32)
    # Closer occluder on the left of bbox and target object on the right.
    depth[180:300, 260:310] = 1.0
    depth[200:280, 320:390] = 3.2

    mask = np.zeros((480, 640), dtype=bool)
    mask[205:275, 325:385] = True

    res = bbox_to_map_coords(
        None,
        depth,
        k,
        cam_t,
        mask=mask,
        label="mug",
        standoff_m=0.85,
        robot_xy=(0.0, 0.0),
    )
    assert res["ok"] is True
    assert res["depth_m"] == pytest.approx(3.2, abs=0.05)
    assert res["x"] == pytest.approx(3.50, abs=0.08)

    # Robot already within standoff distance must not advance past the target.
    near = bbox_to_map_coords(
        [320, 200, 390, 280],
        depth,
        k,
        cam_t,
        mask=mask,
        standoff_m=0.85,
        robot_xy=(3.1, res["y"]),
    )
    assert near["ok"] is True
    assert near["goal_xy"][0] == pytest.approx(3.1, abs=0.02)


# OpenCV distortion D corrects off-axis barrel/tangential projection error.
def test_distortion_undistort_roundtrip() -> None:
    k = _pinhole_k(640, 480, 500.0)
    dist = np.array([-0.34, 0.12, 0.002, -0.001, 0.0], dtype=np.float64)
    cam_t = _pose_cam(1.0, 2.0, 0.5, 0.0)

    # Known off-axis target near corner in camera frame (+X right, +Y down, +Z forward).
    pt_cam = np.array([1.25, -0.60, 2.5], dtype=np.float64)
    pt_map = cam_t[:3, :3] @ pt_cam + cam_t[:3, 3]

    uv, _ = cv2.projectPoints(pt_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3), k, dist)
    u_d, v_d = (float(val) for val in uv.ravel())
    assert 10.0 <= u_d <= 630.0 and 10.0 <= v_d <= 470.0
    depth = np.full((480, 640), 2.5, dtype=np.float32)
    box = [u_d - 4, v_d - 4, u_d + 4, v_d + 4]

    corr = bbox_to_map_coords(box, depth, k, cam_t, D=dist)
    raw = bbox_to_map_coords(box, depth, k, cam_t, D=None)
    zero = bbox_to_map_coords(box, depth, k, cam_t, D=[0.0, 0.0, 0.0, 0.0, 0.0])

    assert corr["ok"] is True
    corr_err = math.dist(corr["map_xyz"], pt_map.tolist())
    raw_err = math.dist(raw["map_xyz"], pt_map.tolist())
    assert corr_err < 0.03
    assert raw_err > 0.10
    assert corr_err < raw_err * 0.25
    assert zero["map_xyz"] == raw["map_xyz"]

    bad = bbox_to_map_coords(box, depth, k, cam_t, D=[float("nan"), 0.0, 0.0, 0.0, 0.0])
    assert bad["ok"] is False
    assert bad["error"] == "invalid_distortion"


# Calibrated map_from_camera and distortion D override robot-pose camera estimation.
def test_calibrated_cam_pose_precedence() -> None:
    k = _pinhole_k(640, 480, 500.0)
    dist = np.array([-0.28, 0.09, 0.0, 0.0, 0.0], dtype=np.float64)
    depth = np.full((480, 640), 3.0, dtype=np.float32)

    cam_obs = _pose_cam(10.0, -4.0, 0.65, math.pi * 0.5)  # facing +Y
    cam_attr = _pose_cam(-5.0, 8.0, 0.65, 0.0)
    cam_backend = _pose_cam(4.0, 4.0, 0.65, math.pi)

    stub = SimpleNamespace(
        _robot_pos=(0.0, 0.0, 0.0),
        _current_robot_pose=SimpleNamespace(x=0.0, y=0.0, z=0.0, yaw=0.0),
        _observation_depth=depth,
        _camera_intrinsics=k,
        _observation_map_from_camera=cam_obs,
        _map_from_camera=cam_attr,
        _camera_distortion=dist,
        _backends=SimpleNamespace(scene_memory=OnlineSceneMemory(), map_from_camera=cam_backend),
    )
    adapter = AgentWorldToolAdapter(stub)
    assert np.allclose(adapter._current_camera_pose(), cam_obs)

    # _observation_map_from_camera takes precedence over _map_from_camera and backends.
    pt_cam = np.array([0.45, 0.0, 3.0], dtype=np.float64)
    uv, _ = cv2.projectPoints(pt_cam.reshape(1, 1, 3), np.zeros(3), np.zeros(3), k, dist)
    u_d, v_d = (float(val) for val in uv.ravel())
    expected_map = cam_obs[:3, :3] @ pt_cam + cam_obs[:3, 3]

    handlers = adapter.handlers(None, navigate_fn=lambda **kw: {"accepted": True, **kw})
    q_res = json.loads(asyncio.run(handlers["query_pixel_depth"](u_d, v_d)))
    assert q_res["ok"] is True
    assert math.dist(q_res["world_xyz"], expected_map.tolist()) < 0.04

    # Removing _observation_map_from_camera falls back to _map_from_camera, then backends.
    stub._observation_map_from_camera = None
    assert np.allclose(adapter._current_camera_pose(), cam_attr)
    stub._map_from_camera = None
    assert np.allclose(adapter._current_camera_pose(), cam_backend)

    # Removing all calibrated matrices falls back to robot pose estimate.
    stub._backends.map_from_camera = None
    est = camera_pose_from_robot(stub._current_robot_pose)
    assert np.allclose(adapter._current_camera_pose(), est)

    # Fallback to SemanticPlannerModule._latest_observation works with CameraIntrinsics.
    intr = CameraIntrinsics(fx=500.0, fy=500.0, cx=319.5, cy=239.5, width=640, height=480, dist_k1=-0.28, dist_k2=0.09)
    obs = SemanticObservation(
        depth=Image(depth, format=ImageFormat.DEPTH_F32),
        camera_info=intr,
        robot_pose=PoseStamped(Pose(Vector3(10.0, -4.0, 0.0), Quaternion.from_yaw(0.0)), frame_id="map"),
        map_from_camera=cam_obs,
    )
    planner_stub = SimpleNamespace(
        _latest_observation=obs,
        world_memory=OnlineSceneMemory(),
    )
    obs_agent = SimpleNamespace(
        _robot_pos=(10.0, -4.0, 0.0),
        _backends=SimpleNamespace(get=lambda name: planner_stub if name == "SemanticPlannerModule" else None),
    )
    obs_adapter = AgentWorldToolAdapter(obs_agent)
    d_out, k_out = obs_adapter._current_depth_and_k()
    assert d_out is not None and k_out is not None
    assert np.allclose(k_out, intr.K_matrix)
    assert np.allclose(obs_adapter._current_camera_pose(), cam_obs)
    assert obs_adapter._current_distortion() is not None


# localize_object_to_map schema, handlers, navigate_fn isolation, and AgentLoop execution.
def test_localize_tool_and_agent_loop() -> None:
    tool_names = {t["function"]["name"] for t in WORLD_INTERFACE_TOOLS}
    assert "localize_object_to_map" in tool_names
    assert "localize_object_to_map" in {t["function"]["name"] for t in AGENT_TOOLS}

    k = _pinhole_k()
    cam_t = _pose_cam(2.0, 1.0, 0.5, 0.0)
    depth = np.full((480, 640), 7.5, dtype=np.float32)
    depth[190:290, 270:370] = 2.4
    depth[215:265, 295:345] = 7.5

    nav_calls: list[dict[str, float]] = []

    async def fake_nav(**kwargs) -> dict[str, object]:
        nav_calls.append(kwargs)
        return {"accepted": True, **kwargs}

    agent_stub = SimpleNamespace(
        _robot_pos=(2.0, 1.0, 0.0),
        _current_robot_pose=SimpleNamespace(x=2.0, y=1.0, z=0.0, yaw=0.0),
        _observation_depth=depth,
        _camera_intrinsics=k,
        _observation_map_from_camera=cam_t,
        _backends=SimpleNamespace(scene_memory=OnlineSceneMemory()),
    )
    adapter = AgentWorldToolAdapter(agent_stub)
    handlers = adapter.handlers(None, navigate_fn=fake_nav)

    # Box grounding does not trigger navigation by itself.
    box_out = json.loads(asyncio.run(handlers["localize_object_to_map"](bbox_px=[270, 190, 370, 290], label="stool", standoff_m=0.80)))
    assert box_out["ok"] is True
    assert box_out["frame_id"] == "map"
    assert box_out["x"] == pytest.approx(4.4, abs=0.08)
    assert box_out["goal_xy"][0] == pytest.approx(4.4 - 0.80, abs=0.08)
    assert nav_calls == []

    # Pixel (u, v) fallback also works cleanly.
    uv_out = json.loads(asyncio.run(handlers["localize_object_to_map"](u=280, v=200, label="edge")))
    assert uv_out["ok"] is True
    assert uv_out["x"] == pytest.approx(4.4, abs=0.08)

    missing = json.loads(asyncio.run(handlers["localize_object_to_map"]()))
    assert missing["ok"] is False
    assert missing["error"] == "missing_bbox_or_pixel"

    # point_to_navigate still dispatches strictly via navigate_fn.
    nav_out = json.loads(asyncio.run(handlers["point_to_navigate"](280, 200, 0.85, "stool_edge")))
    assert nav_out["ok"] is True
    assert len(nav_calls) == 1
    assert nav_calls[0]["x"] == pytest.approx(4.4 - 0.85, abs=0.08)

    # Verify AgentLoop can invoke localize_object_to_map end-to-end without editing agent.py.
    calls = iter([
        {
            "tool_calls": [
                {
                    "id": "loc1",
                    "type": "function",
                    "function": {
                        "name": "localize_object_to_map",
                        "arguments": json.dumps({"bbox_px": [270, 190, 370, 290], "label": "stool"}),
                    },
                }
            ]
        },
        {
            "tool_calls": [
                {
                    "id": "done1",
                    "type": "function",
                    "function": {"name": "done", "arguments": '{"summary":"localized stool","success":true}'},
                }
            ]
        },
    ])

    class _LoopLLM:
        async def chat_with_tools(self, messages, tools=None):
            del messages, tools
            return next(calls)

    loop = AgentLoop(
        llm_client=_LoopLLM(),
        tool_registry={},
        tool_list=[],
        context_fn=lambda: {
            "robot_x": 2.0,
            "robot_y": 1.0,
            "nav_status": "IDLE",
            "visible_objects": "stool",
            "memory_context": "none",
            "camera_available": True,
        },
        tool_handlers=handlers,
        max_steps=4,
    )
    state = asyncio.run(loop.run("Locate the stool in map coordinates."))
    assert state.completed is True
    tool_msgs = [m for m in state.messages if m.get("role") == "tool"]
    assert len(tool_msgs) == 2
    assert tool_msgs[0]["tool_call_id"] == "loc1"
    loc_payload = json.loads(tool_msgs[0]["content"])
    assert loc_payload["ok"] is True
    assert loc_payload["x"] == pytest.approx(4.4, abs=0.08)
