"""Semantic perception, memory, planner, and visual-servo wires."""

from __future__ import annotations

from runtime.wiring import WireSpec

from .context import (
    SEMANTIC_CAMERA_CONSUMERS,
    WiringContext,
)


def semantic_camera_specs(ctx: WiringContext) -> tuple[WireSpec, ...]:
    """Wire camera outputs to semantic consumers."""
    specs: list[WireSpec] = []
    for consumer in SEMANTIC_CAMERA_CONSUMERS:
        specs.extend(
            [
                WireSpec(ctx.camera_src, ctx.color_out, consumer, "color_image"),
                WireSpec(ctx.camera_src, "depth_image", consumer, "depth_image"),
                WireSpec(ctx.camera_src, "camera_info", consumer, "camera_info"),
            ]
        )
    return tuple(specs)


def semantic_command_specs(ctx: WiringContext) -> tuple[WireSpec, ...]:
    """Wire commands and planner outputs for semantic planning."""
    specs = [
        WireSpec("sensor.controls", "state", "measurements", "control_state"),
        WireSpec("sensor.controls", "state", "GatewayModule", "sensor_control_state"),
        WireSpec("sensor.controls", "state", "InspectionEvidenceModule", "sensor_control_state"),
        WireSpec("measurements", "thermal", "InspectionEvidenceModule", "thermal"),
        WireSpec("measurements", "acoustic", "InspectionEvidenceModule", "acoustic"),
        WireSpec("measurements", "semantic", "InspectionEvidenceModule", "semantic"),
        WireSpec("measurements", "thermal", "GatewayModule", "thermal"),
        WireSpec("measurements", "acoustic", "GatewayModule", "acoustic"),
        WireSpec("measurements", "semantic", "GatewayModule", "semantic"),
        WireSpec("GatewayModule", "instruction", "SemanticPlannerModule", "instruction"),
        WireSpec("MCPServerModule", "instruction", "SemanticPlannerModule", "instruction"),
        WireSpec("host.bus", "navigation_state", "SemanticPlannerModule", "navigation_state"),
        WireSpec("host.bus", "navigation_state", "PerceptionModule", "navigation_state"),
        WireSpec("host.bus", "navigation_state", "VectorMemoryModule", "navigation_state"),
        WireSpec("nav.goals", "goal_status", "SemanticPlannerModule", "goal_status"),
        WireSpec("nav.goals", "task_status", "SemanticPlannerModule", "navigation_goal_status"),
        WireSpec("PerceptionModule", "observation", "SemanticPlannerModule", "observation"),
        WireSpec("PerceptionModule", "observation", "EpisodicMemoryModule", "observation"),
        WireSpec("PerceptionModule", "observation", "TemporalMemoryModule", "observation"),
        WireSpec("PerceptionModule", "observation", "VectorMemoryModule", "observation"),
        WireSpec("PerceptionModule", "observation", "AgentPlannerModule", "observation"),
        WireSpec("PerceptionModule", "robot_pose", "AgentPlannerModule", "robot_pose"),
        WireSpec("PerceptionModule", "observation_image", "AgentPlannerModule", "observation_image"),
        WireSpec("PerceptionModule", "detections_3d", "InspectionEvidenceModule", "detections_3d"),
    ]
    specs.append(WireSpec("SemanticPlannerModule", "nav_command", "nav.goals", "goal_command"))
    if "LLMModule" in ctx.names:
        specs.extend(
            [
                WireSpec("SemanticPlannerModule", "llm_request", "LLMModule", "request"),
                WireSpec("LLMModule", "response", "SemanticPlannerModule", "llm_response"),
            ]
        )
    return tuple(specs)


def semantic_scene_specs() -> tuple[WireSpec, ...]:
    """Wire scene graph outputs to semantic consumers."""
    return (
        WireSpec("PerceptionModule", "scene_graph", "GatewayModule", "scene_graph"),
        WireSpec("PerceptionModule", "scene_graph", "MCPServerModule", "scene_graph"),
        WireSpec("PerceptionModule", "scene_graph", "SemanticMapperModule", "scene_graph"),
        WireSpec("PerceptionModule", "scene_graph", "AgentPlannerModule", "scene_graph"),
        WireSpec("SemanticMapperModule", "topo_summary", "SemanticPlannerModule", "topo_summary"),
        WireSpec("SemanticMapperModule", "room_graph", "SemanticPlannerModule", "room_graph"),
    )


def visual_servo_specs(ctx: WiringContext) -> tuple[WireSpec, ...]:
    """Wire visual servo inputs and outputs."""
    specs = [
        WireSpec("PerceptionModule", "follow_observation", "VisualServoModule", "observation"),
        WireSpec("host.bus", "navigation_state", "VisualServoModule", "navigation_state"),
        WireSpec("GatewayModule", "servo_target", "VisualServoModule", "servo_target"),
        WireSpec("SemanticPlannerModule", "servo_target", "VisualServoModule", "servo_target"),
        WireSpec("VisualServoModule", "goal_pose", "nav.goals", "visual_goal_request"),
        WireSpec("VisualServoModule", "goal_cancel", "nav.goals", "visual_cancel_request"),
        WireSpec("nav.goals", "goal_status", "VisualServoModule", "goal_status"),
        WireSpec("nav.goals", "task_status", "VisualServoModule", "navigation_goal_status"),
        WireSpec("VisualServoModule", "servo_status", "GatewayModule", "visual_servo_status"),
    ]
    return tuple(specs)
