"""Contracts for the native exact saved-map activation transaction."""

from __future__ import annotations

from pathlib import Path

import yaml

from lingtu.assembly.config.maps import default_map_settings, mapd_environment
from lingtu.assembly.graph.loader import load_runtime_graph

REPO = Path(__file__).resolve().parents[2]


def _read(relative: str) -> str:
    return (REPO / relative).read_text(encoding="utf-8")


def test_map_activation_idl_is_typed_and_identity_bearing() -> None:
    idl = _read("src/message/idl/maps.idl")
    for operation in (
        "MAP_ACTIVATION_STAGE",
        "MAP_ACTIVATION_RESTORE",
        "MAP_ACTIVATION_VERIFY",
    ):
        assert operation in idl
    for type_name in (
        "struct MapArtifactIdentity",
        "struct MapIdentity",
        "struct MapActivationRequest",
        "struct MapActivationAck",
    ):
        assert type_name in idl
    for field in (
        "long long content_epoch;",
        "string frame_id;",
        "sequence<MapArtifactIdentity> artifacts;",
        "MapIdentity target;",
        "MapIdentity previous;",
        "MapIdentity active;",
    ):
        assert field in idl
    assert "string map_dir;" not in idl
    assert "version_id" not in idl
    assert "string map_id;\n  boolean strict;" not in idl


def test_map_activation_topics_and_qos_are_canonical() -> None:
    graph = load_runtime_graph()
    request = graph.topic_contracts["/maps/activation/request"]
    ack = graph.topic_contracts["/maps/activation/ack"]
    assert request["qos_profile"] == "CommandRequest"
    assert request["producer"] == "native_map_control_client"
    assert request["consumers"] == ["native_maps_runtime"]
    assert ack["qos_profile"] == "CommandAck"
    assert ack["producer"] == "native_maps_runtime"
    assert ack["consumers"] == ["native_map_control_client"]
    assert "/maps/activation/request" in graph.native_contract_topics
    assert "/maps/activation/ack" in graph.native_contract_topics

    rust_topics = _read("src/kernels/transport/zenoh_bus/src/generated/topics.rs")
    assert 'topic: "/maps/activation/request",\n    wire_key: "rt/maps/activation/request",' in rust_topics
    assert 'topic: "/maps/activation/ack",\n    wire_key: "rt/maps/activation/ack",' in rust_topics
    assert "/slam/map_activation" not in rust_topics

def test_mapd_owns_exact_stage_restore_verify_and_stale_rollback() -> None:
    assert not (REPO / "src/maps/cpp/mapd").exists()
    activation = _read("src/kernels/maps/maps_rt/src/activation.rs")
    assert "set_active_map_unlocked" in activation
    assert activation.count("check_map_activation_unlocked") == 1
    assert activation.index("check_map_activation_unlocked") < activation.index(
        "set_active_map_unlocked"
    )
    assert "(&req.target.map_id, false, Some(expected_active))" in activation
    assert "validate_artifacts" not in activation
    assert '"target_identity_mismatch:{}"' in activation
    assert '"previous_identity_mismatch:{}"' in activation
    assert 'self.reject(req, "stale_rollback")' in activation
    assert 'self.reject(req, "active_identity_mismatch")' in activation

    main = _read("src/kernels/maps/maps_rt/src/bin/mapd.rs")
    assert "MapsService::new(" in main
    assert "ActivationCoordinator::new(" in main
    assert "dispatch_query_json_shared(" in main
    assert ".execute(&req)" in main
    assert '"request_id_conflict"' in main
    assert "set_active_map(" not in main


def test_native_mapctl_is_built_for_map_activation() -> None:
    manifest = _read("src/kernels/maps/maps_rt/Cargo.toml")
    build = _read("scripts/build/build_mapd.sh")
    mapctl = _read("src/kernels/maps/maps_rt/src/bin/lingtu_mapctl.rs")
    assert 'name = "lingtu-mapctl"' in manifest
    assert 'name = "mapd"' in manifest
    assert "src/kernels/maps/maps_rt/Cargo.toml" in build
    assert 'MAPCTL="${BUILD_DIR}/lingtu-mapctl"' in build
    assert "cmake -S" not in build
    assert "--offline" not in mapctl
    assert "coord.prepare_stage(&opts.operand)" in mapctl
    assert "call_mapd(opts.domain_id, &req, opts.timeout)" in mapctl


def test_native_mapctl_is_required_in_field_releases() -> None:
    package_release = _read("scripts/deploy/package_native_release.sh")
    install_release = _read("scripts/deploy/install_native_release.sh")
    artifact = "bin/lingtu-mapctl"
    assert artifact in package_release
    assert f'${{PACKAGE_DIR}}/{artifact}' in install_release
    mapd_unit = _read("scripts/deploy/thunder/lt-maps.service")
    assert "LINGTU_MAPD_MAX_STRING_BYTES" not in mapd_unit
    assert "EnvironmentFile=-/run/lingtu/session.env" in mapd_unit
    environment = mapd_environment(default_map_settings(), {})
    assert environment["LINGTU_MAPD_MAX_STRING_BYTES"] == "4096"


def test_native_save_map_prune_is_required_in_field_releases() -> None:
    build = _read("scripts/build/build_mapd.sh")
    package_release = _read("scripts/deploy/package_native_release.sh")
    mapd_unit = _read("scripts/deploy/thunder/lt-maps.service")
    artifact = "build/prune/prune"

    assert artifact in package_release
    assert "build_prune.sh" in build
    assert "cargo test" in build
    assert "packager accepted a mapd bundle without prune" in package_release
    assert f"native-release/{artifact}" in package_release
    assert "LINGTU_PRUNE_BIN=/opt/lingtu/current/bin/prune" in mapd_unit


def test_saved_map_products_declare_activation_boundary() -> None:
    real_env = yaml.safe_load(_read("config/system/envs/real.yaml"))
    expected_boundary = {
        "request": "/maps/activation/request",
        "ack": "/maps/activation/ack",
        "client_completion": "matching_business_ack_required",
        "operations": ["stage", "restore", "verify", "clear"],
        "request_identity_fields": ["target", "previous"],
        "stale_rollback_policy": "reject_unless_active_exactly_matches_target",
    }
    assert real_env["endpoints"]["contract"]["map_activation_boundary"] == expected_boundary
    sim_env = yaml.safe_load(_read("config/system/envs/sim.yaml"))
    assert (
        sim_env["backends"]["mujoco"]["endpoints"]["contract"]["map_activation_boundary"]
        == expected_boundary
    )
    for product_name in ("nav", "inspection", "tracking"):
        product = yaml.safe_load(
            _read(f"config/system/products/{product_name}.yaml")
        )
        assert product["requires_map"] is True

    explore = yaml.safe_load(_read("config/system/products/explore.yaml"))
    assert explore["variants"]["live"]["requires_map"] is False
    assert explore["variants"]["map"]["requires_map"] is True
