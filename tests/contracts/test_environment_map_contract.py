"""Public contract checks for the unified environment-map product surface."""

from __future__ import annotations

from pathlib import Path

from lingtu.assembly.graph.loader import load_runtime_graph

REPO_ROOT = Path(__file__).resolve().parents[2]


def _read(path: str) -> str:
    return (REPO_ROOT / path).read_text(encoding="utf-8")


def test_legacy_native_traversability_is_map_frame_only() -> None:
    """The current native writer and nav reader both operate in the map frame."""

    assert load_runtime_graph().topic_contracts["/nav/traversability"]["frame"] == "map"


def test_odom_local_risk_is_a_native_volatile_planning_input() -> None:
    """Keep the local control window separate from map authority and Host UI."""

    graph = load_runtime_graph()
    local = graph.topic_contracts["/nav/local_traversability"]

    assert "/nav/local_traversability" in graph.native_contract_topics
    assert local["message_type"] == "lingtu.dds.OccupancyGrid"
    assert local["qos_profile"] == "LocalRiskGrid"
    assert local["frame"] == "odom"
    assert local["producer"] == "traversability_runtime"
    assert local["consumers"] == ["native_nav_runtime"]
    assert local["single_writer_per_product"] is True


def test_native_odom_local_risk_wiring_preserves_map_safety_authority() -> None:
    """Traversability stays in the map frame and navd keeps 3D map safety authority."""

    topics = _read("src/kernels/transport/zenoh_bus/src/generated/topics.rs")
    qos = _read("src/kernels/transport/zenoh_bus/src/qos.rs")
    producer = _read("src/kernels/nav/traversability_rt/src/daemon.rs")
    trav_lib = _read("src/kernels/nav/traversability_rt/src/traversability.rs")
    navd_lib = _read("src/kernels/nav/nav_rt/src/navd.rs")
    navd_bin = _read("src/kernels/nav/nav_rt/src/bin/navd.rs") + "\n" + _read(
        "src/kernels/nav/nav_rt/src/bin/navd/control_tick.rs"
    )

    assert 'topic: "/nav/local_traversability",' in topics
    assert 'wire_key: "rt/nav/local_traversability",' in topics
    assert "qos: QosProfile::LocalRiskGrid," in topics
    assert "Self::LocalRiskGrid => mk(false, false, 1, Priority::RealTime, true)" in qos
    assert "$t.wire_key" in producer
    assert "pub_!(topics::TRAVERSABILITY," in producer
    assert "pub_!(topics::EXPLORATION_GRID," in producer
    assert '.publish(&to_occupancy_msg(&occ_grid, c_stamp, "map"))' in producer
    assert "topics::LOCAL_TRAVERSABILITY" not in producer
    assert "project_risk_to_odom" not in producer
    assert "project_risk_to_odom" not in trav_lib
    assert '"map" => None,' in trav_lib
    assert '"odom" => Some(map_odom.ok_or("map_odom_tf_missing")?),' in trav_lib
    assert "evaluate_final_safety_with_grid" in navd_lib
    assert "self.scene.evaluate_safety_pitched(" in navd_bin
    assert "topics::LOCAL_TRAVERSABILITY" not in navd_bin
