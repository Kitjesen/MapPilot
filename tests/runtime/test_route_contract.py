from __future__ import annotations

from dataclasses import replace

from message.topics import TOPIC_SPECS, TOPICS, topic_spec
from runtime.host import HostBuilder
from runtime.module import Module
from runtime.route_contract import (
    RouteContract,
    RouteSpec,
    load_route_contract,
    robot,
    sim,
    validate_route_contract,
)
from runtime.stream import In, Out


class RouteModule(Module):
    pass


class CmdProducer(Module):
    cmd_vel: Out[object]


class CmdConsumer(Module):
    cmd_vel: In[object]


def test_robot_route_validates_against_typed_dds_contract() -> None:
    contract = load_route_contract(robot())

    assert validate_route_contract(contract) == []
    assert contract.route_for(TOPICS.lidar_scan) == "dds"
    assert contract.route_for(TOPICS.nav_command_request) == "dds"
    assert contract.route_for(TOPICS.semantic_instruction) == "dds"
    assert contract.route_for(TOPICS.check_obstacle) == "local"
    assert contract.route_for(TOPICS.nav_way_point) == "dds"
    assert contract.route_for(TOPICS.cmd_vel) == "dds"
    assert contract.binding_for(TOPICS.cmd_vel)["single_writer"] is True


def test_robot_route_matches_generated_dds_topics() -> None:
    contract = load_route_contract(robot())

    assert set(contract.route.routes) == set(TOPIC_SPECS)
    assert validate_route_contract(contract) == []


def test_robot_route_uses_catalog_transport_and_single_writer(monkeypatch) -> None:
    topic = "/test/new_command"
    entry = {"topic": topic, "transport": "dds", "single_writer_per_product": True}
    monkeypatch.setattr("runtime.route_contract.routes.load_topics", lambda: [entry])

    route = robot()
    assert route.backend_for(topic) == "dds"
    assert route.binding_for("dds", topic) == {"single_writer": True}

    entry["transport"] = "local"
    assert robot().backend_for(topic) == "local"


def test_robot_route_includes_native_exploration_dds_boundaries() -> None:
    contract = load_route_contract(robot())
    expected_profiles = {
        TOPICS.exploration_grid: "MapGrid",
        TOPICS.exploration_snapshot: "MapGrid",
        TOPICS.exploration_execution_snapshot: "MapGrid",
        TOPICS.exploration_segment_request: "CommandRequest",
        TOPICS.exploration_segment_ack: "CommandAck",
        TOPICS.exploration_segment_status: "CommandAck",
    }

    for topic, profile in expected_profiles.items():
        assert contract.route_for(topic) == "dds"
        assert topic_spec(topic).qos_profile == profile


def test_robot_route_exposes_module_and_endpoint_port_bindings() -> None:
    contract = load_route_contract(robot())
    odometry_bindings = {
        (binding.owner, binding.port, binding.direction, binding.boundary)
        for binding in contract.topic(TOPICS.odometry).port_bindings
    }
    cmd_vel_bindings = {
        (binding.owner, binding.port, binding.direction, binding.boundary)
        for binding in contract.topic(TOPICS.cmd_vel).port_bindings
    }

    assert ("SlamAdapterModule", "odometry", "out", "module") in odometry_bindings
    assert ("native_slam_runtime", "odometry", "out", "endpoint") in odometry_bindings
    assert ("native_nav_endpoint", "cmd_vel", "out", "native") in cmd_vel_bindings
    assert ("driver", "cmd_vel", "in", "native") in cmd_vel_bindings


def test_route_rejects_dds_topic_without_typed_spec() -> None:
    contract = load_route_contract(robot())
    route = RouteSpec(
        name="bad",
        default="local",
        routes={**dict(contract.route.routes), "/debug/not_registered": "dds"},
        bindings=contract.route.bindings,
    )
    broken = RouteContract(
        name=contract.name,
        topics={
            **dict(contract.topics),
            "/debug/not_registered": replace(
                contract.topic(TOPICS.cmd_vel),
                topic="/debug/not_registered",
                role="debug",
            ),
        },
        route=route,
        native_contract_topics=contract.native_contract_topics,
    )

    issues = validate_route_contract(broken)

    assert any(issue.code == "dds_topic_spec_missing" for issue in issues)


def test_route_rejects_dds_topic_without_port_bindings() -> None:
    contract = load_route_contract(robot())
    broken = RouteContract(
        name=contract.name,
        topics={
            **dict(contract.topics),
            TOPICS.cmd_vel: replace(
                contract.topic(TOPICS.cmd_vel),
                port_bindings=(),
            ),
        },
        route=contract.route,
        native_contract_topics=contract.native_contract_topics,
    )

    issues = validate_route_contract(broken)

    assert any(issue.code == "dds_port_bindings_missing" for issue in issues)


def test_route_rejects_invalid_command_port_direction() -> None:
    contract = load_route_contract(robot())
    command = contract.topic(TOPICS.cmd_vel)
    broken = replace(
        contract,
        topics={
            **contract.topics,
            TOPICS.cmd_vel: replace(
                command,
                port_bindings=(replace(command.port_bindings[0], direction="sideways"),),
            ),
        },
    )

    assert any(issue.code == "port_binding_direction_invalid" for issue in validate_route_contract(broken))


def test_route_allows_explicit_external_status_without_in_repo_consumer() -> None:
    contract = load_route_contract(robot())
    status = contract.topic(TOPICS.operator_motion_status)

    assert status.consumers == ()
    assert status.external_diagnostics_subscribable is True
    assert not any(
        issue.code == "topic_consumers_missing" and issue.scope == TOPICS.operator_motion_status
        for issue in validate_route_contract(contract)
    )


def test_route_allows_explicit_external_state_diagnostic_with_odometry_schema() -> None:
    contract = load_route_contract(robot())
    state_at_scan = contract.topic(TOPICS.state_estimation_at_scan)

    assert state_at_scan.consumers == ()
    assert state_at_scan.external_diagnostics_subscribable is True
    assert state_at_scan.role.endswith("_diagnostic")
    assert not any(
        issue.code == "topic_consumers_missing"
        and issue.scope == TOPICS.state_estimation_at_scan
        for issue in validate_route_contract(contract)
    )


def test_route_registers_host_bus_as_the_task_event_consumer() -> None:
    contract = load_route_contract(robot())
    event = contract.topic(TOPICS.inspection_task_event)

    assert event.consumers == ("host_bus",)
    assert event.external_diagnostics_subscribable is True
    assert not any(
        issue.code == "topic_consumers_missing" and issue.scope == TOPICS.inspection_task_event
        for issue in validate_route_contract(contract)
    )


def test_external_diagnostics_flag_cannot_hide_consumerless_control_topic() -> None:
    contract = load_route_contract(robot())
    control = contract.topic(TOPICS.operator_motion_control)
    broken = RouteContract(
        name=contract.name,
        topics={
            **dict(contract.topics),
            TOPICS.operator_motion_control: replace(
                control,
                consumers=(),
                external_diagnostics_subscribable=True,
            ),
        },
        route=contract.route,
        native_contract_topics=contract.native_contract_topics,
    )

    issues = validate_route_contract(broken)

    assert any(
        issue.code == "topic_consumers_missing" and issue.scope == TOPICS.operator_motion_control
        for issue in issues
    )


def test_host_builder_records_route_metadata() -> None:
    graph = HostBuilder().add(RouteModule).route_contract(robot()).export_graph(profile="unit")

    manifest = graph.to_manifest()

    assert "flow" not in manifest
    assert manifest["route"] == "robot"
    assert manifest["route_contract"] == "robot"


def test_host_builder_route_contract_does_not_change_internal_delivery() -> None:
    graph = (
        HostBuilder()
        .add(CmdProducer, alias="producer")
        .add(CmdConsumer, alias="consumer")
        .wire("producer", "cmd_vel", "consumer", "cmd_vel", topic=TOPICS.cmd_vel)
        .route_contract(robot())
    )

    handle = graph.build()

    assert handle.connection_metadata[("producer", "cmd_vel", "consumer", "cmd_vel")] == {
        "delivery": "callback",
        "transport": "callback",
        "topic": TOPICS.cmd_vel,
    }
def test_host_builder_merge_rejects_route_mismatch() -> None:
    left = HostBuilder().add(RouteModule, alias="left").route_contract(robot())
    right = HostBuilder().add(RouteModule, alias="right").route_contract(sim())

    try:
        left.merge(right)
    except ValueError as exc:
        assert "route contract mismatch" in str(exc)
    else:
        raise AssertionError("route mismatch should fail")


def test_route_name_loads_builtin_preset() -> None:
    contract = load_route_contract("robot")

    assert validate_route_contract(contract) == []
    assert contract.route.name == "robot"


def test_dds_route_topics_match_generated_rust_bindings() -> None:
    from pathlib import Path

    from message.topics import dds_topic_name, topic_spec

    rust_topics = (
        Path(__file__).resolve().parents[2]
        / "src"
        / "kernels"
        / "transport"
        / "zenoh_bus"
        / "src"
        / "generated"
        / "topics.rs"
    ).read_text(encoding="utf-8")
    contract = load_route_contract("robot")
    for topic in sorted(contract.topics):
        if contract.route_for(topic) != "dds":
            continue
        spec = topic_spec(topic)
        assert spec is not None
        expected_channel = dds_topic_name(topic)
        assert f'topic: "{topic}",\n    wire_key: "{expected_channel}",' in rust_topics
        assert f'idl_type: "{spec.idl_type}",' in rust_topics
