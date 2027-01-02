"""Gateway stack: HTTP/WebSocket/SSE + MCP server + camera relay.

External interfaces are assembled into one Host:
  GatewayModule: REST, SSE, and teleop WebSocket on port 5050.
  MCPServerModule: JSON-RPC on port 8090.
"""

from __future__ import annotations

import logging
import os
from typing import Any

from runtime.host import HostBuilder
from runtime.plugin_resolution import optional_stack_module, stack_module

logger = logging.getLogger(__name__)


def gateway(
    port: int = 5050,
    mcp_port: int = 8090,
    *,
    enable_teleop: bool = True,
    enable_camera: bool = False,
    command_output_mode: str | None = None,
    hardware_control_boundary: str | None = None,
    product: str | None = None,
    run_plan: Any | None = None,
    measurement_sensor_ids: list[str] | None = None,
) -> HostBuilder:
    """Build gateway stack: REST+SSE+WS teleop on one port, MCP on another."""
    bp = HostBuilder()

    GatewayModule = stack_module(
        "gateway",
        "fastapi",
        seed_group="gateway",
        fallback="gateway.gateway_module.GatewayModule",
    )
    gateway_config: dict[str, Any] = {
        key: value
        for key, value in {
            "port": port,
            "command_output_mode": command_output_mode,
            "hardware_control_boundary": hardware_control_boundary,
            "product": product,
            "run_plan": run_plan,
        }.items()
        if value is not None
    }
    raw_host = os.environ.get("LINGTU_GATEWAY_HOST", "").strip()
    if raw_host:
        gateway_config["host"] = raw_host
    if os.environ.get("LINGTU_AGENT_SIDECAR", "").strip() == "1":
        sidecar_host = (os.environ.get("LINGTU_AGENT_HOST") or raw_host or "127.0.0.1").strip()
        if sidecar_host not in {"127.0.0.1", "localhost", "::1"}:
            raise ValueError(f"lt-agent sidecar must bind strictly to loopback, got {sidecar_host!r}")
        raw_agent_port = (os.environ.get("LINGTU_AGENT_PORT") or "5051").strip()
        try:
            agent_port = int(raw_agent_port)
        except ValueError as exc:
            raise ValueError(f"LINGTU_AGENT_PORT must be an integer, got {raw_agent_port!r}") from exc
        if not 1 <= agent_port <= 65535:
            raise ValueError(f"LINGTU_AGENT_PORT out of range: {agent_port}")
        gateway_config["host"] = sidecar_host
        gateway_config["port"] = agent_port
    raw_grpc_port = os.environ.get("LINGTU_GATEWAY_GRPC_PORT", "").strip()
    if raw_grpc_port:
        try:
            grpc_port = int(raw_grpc_port)
        except ValueError as exc:
            raise ValueError(f"LINGTU_GATEWAY_GRPC_PORT must be an integer, got {raw_grpc_port!r}") from exc
        if not 0 <= grpc_port <= 65535:
            raise ValueError(f"LINGTU_GATEWAY_GRPC_PORT out of range: {grpc_port}")
        gateway_config["grpc_port"] = grpc_port
    if measurement_sensor_ids is not None:
        gateway_config["measurement_sensor_ids"] = measurement_sensor_ids
    if run_plan is not None and run_plan.env == "real":
        environment = run_plan.process_environment
        if environment.get("LINGTU_DRIVER_BACKEND") == "doso":
            from runtime.adapters.brainstem.source import Observations

            gateway_config["observations"] = Observations(environment)
    bp.add(GatewayModule, alias="GatewayModule", **gateway_config)

    # Ensure L4 Gateway's runtime.registry providers are registered for cold
    # RunPlan.build() / host_builder() callers before Gateway serves requests.
    optional_stack_module(
        "relocalization",
        "native_slam",
        seed_group="slam",
        fallback="localization.adapters.relocalization.NativeSlamRelocalizationService",
    )
    optional_stack_module(
        "mode_control",
        "lingtu",
        seed_group="gateway",
        fallback="lingtu.mode_controller.LingTuModeControlProvider",
    )
    optional_stack_module(
        "product_graph",
        "lingtu",
        seed_group="gateway",
        fallback="lingtu.assembly.graph.loader.LingTuProductGraphProvider",
    )

    MCPServerModule = optional_stack_module(
        "mcp",
        "server",
        seed_group="gateway",
        fallback="gateway.mcp_server.MCPServerModule",
    )
    if MCPServerModule is not None:
        bp.add(MCPServerModule, alias="MCPServerModule", port=mcp_port)
    else:
        logger.warning("MCPServerModule not available")

    if enable_teleop and enable_camera:
        CameraJpegRelayModule = optional_stack_module(
            "media",
            "jpeg_relay",
            seed_group="teleop",
            fallback="drivers.real.camera_jpeg_relay.CameraJpegRelayModule",
        )
        if CameraJpegRelayModule is not None:
            bp.add(CameraJpegRelayModule, alias="CameraJpegRelayModule")
    return bp
