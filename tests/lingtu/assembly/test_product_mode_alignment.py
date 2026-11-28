from __future__ import annotations

import re
from copy import deepcopy
from pathlib import Path
from typing import get_args

import pytest

from lingtu.assembly.compile_plan import compile_run_plan
from lingtu.assembly.config.native_navigation import compile_native_nav_config
from lingtu.assembly.config.product import resolve_product_host_runtime
from lingtu.assembly.graph.loader import RuntimeGraph, load_runtime_graph, resolve_product_variant_spec
from lingtu.products import (
    OPERATOR_PRODUCT_LIFECYCLES,
    ProductName,
    product_lifecycle,
)
from message.topics import TOPICS

ROOT = Path(__file__).resolve().parents[3]


def test_operator_products_come_from_the_runtime_graph() -> None:
    products = load_runtime_graph().products
    expected = {
        name
        for name, product in products.items()
        if product.get("operator_switchable") is True
    }

    assert set(OPERATOR_PRODUCT_LIFECYCLES) == expected
    assert set(get_args(ProductName)) == set(products)


def test_explore_product_declares_live_and_map_variants() -> None:
    products = load_runtime_graph().products

    assert "tare_explore" not in products
    explore = products["explore"]
    assert explore["default_variant"] == "live"
    assert set(explore["variants"]) == {"live", "map"}

    live = resolve_product_variant_spec("explore", explore)
    mapped = resolve_product_variant_spec(
        "explore",
        explore,
        product_variant="map",
    )

    assert live["product_variant"] == "live"
    assert live["slam_mode"] == "mapping"
    assert live["requires_map"] is False
    assert mapped["product_variant"] == "map"
    assert mapped["slam_mode"] == "localization"
    assert mapped["requires_map"] is True
    assert live["processes"] == mapped["processes"]
    assert live["switch_policy"] == mapped["switch_policy"] == "cold_restart"


def test_runtime_graph_is_the_operator_product_source_of_truth() -> None:
    products = load_runtime_graph().products
    switchable = {name for name, product in products.items() if product.get("operator_switchable") is True}

    assert switchable == set(OPERATOR_PRODUCT_LIFECYCLES)
    assert switchable == set(products)

    defaults = {
        contract.session_mode: profile
        for profile, contract in OPERATOR_PRODUCT_LIFECYCLES.items()
        if contract.default_for_session_mode
    }
    assert defaults == {
        "mapping": "map",
        "navigating": "nav",
        "exploring": "explore",
    }


def test_unknown_host_capability_is_rejected() -> None:
    graph = load_runtime_graph()
    products = deepcopy(graph.products)
    products["teleop"]["host"]["capabilities"].append("future_magic")
    broken = RuntimeGraph(
        root=graph.root,
        topics=graph.topics,
        products=products,
        envs=graph.envs,
    )

    with pytest.raises(ValueError, match="unknown Host capabilities"):
        resolve_product_host_runtime(
            "teleop",
            "real",
            robot="unitree/go2",
            graph=broken,
        )


def test_host_flags_cannot_bypass_capability_declaration() -> None:
    graph = load_runtime_graph()
    products = deepcopy(graph.products)
    products["teleop"]["host"]["enable_navigation"] = True
    broken = RuntimeGraph(
        root=graph.root,
        topics=graph.topics,
        products=products,
        envs=graph.envs,
    )

    with pytest.raises(ValueError, match="unknown host fields"):
        resolve_product_host_runtime(
            "teleop",
            "real",
            robot="unitree/go2",
            graph=broken,
        )


def test_explore_lifecycle_resolves_the_requested_internal_variant() -> None:
    live = product_lifecycle("explore", product_variant="live")
    mapped = product_lifecycle("explore", product_variant="map")

    assert live.product == mapped.product == "explore"
    assert live.product_variant == "live"
    assert live.slam_mode == "mapping"
    assert live.requires_map is False
    assert mapped.product_variant == "map"
    assert mapped.slam_mode == "localization"
    assert mapped.requires_map is True


def test_field_mapd_modes_do_not_mount_python_live_map_layers() -> None:
    products = load_runtime_graph().products
    python_layers = {
        "OccupancyGridModule",
        "VoxelGridModule",
        "ESDFModule",
        "ElevationMapModule",
        "TraversabilityCostModule",
    }

    for profile, product in products.items():
        if "maps" not in product.get("processes", []):
            continue
        resolved = resolve_product_host_runtime(profile, "real", robot="unitree/go2")
        modules = set(
            compile_run_plan(
                resolved.product,
                resolved.env,
                robot="unitree/go2",
                product_variant=resolved.product_variant,
            ).modules
        )
        assert not (python_layers & modules), profile


def test_field_traversability_has_one_native_control_writer() -> None:
    topics = load_runtime_graph().topic_contracts
    nav_contract = topics[TOPICS.traversability]
    mapd_rs = (
        ROOT / "src" / "kernels" / "maps" / "maps_rt" / "src" / "bin" / "mapd.rs"
    ).read_text(encoding="utf-8")
    traversability_rs = (
        ROOT
        / "src"
        / "kernels"
        / "nav"
        / "nav_rt"
        / "src"
        / "bin"
        / "lingtu_traversability_dds.rs"
    ).read_text(encoding="utf-8")

    assert nav_contract["field_producer"] == "native_traversability_endpoint"
    assert nav_contract["single_writer_per_product"] is True
    assert "/maps/traversability" not in topics
    assert "MAPS_TRAVERSABILITY" not in mapd_rs
    assert "TRAVERSABILITY" not in mapd_rs
    assert "topics::TRAVERSABILITY.wire_key" in traversability_rs
    assert "MAPS_TRAVERSABILITY" not in traversability_rs


def test_native_control_modes_match_the_cpp_endpoint_enum() -> None:
    source = (ROOT / "src" / "kernels" / "nav" / "nav_rt" / "src" / "navd.rs").read_text(
        encoding="utf-8"
    )
    block = source.split("pub fn control_mode_name(mode: i32)", 1)[1].split("}", 1)[0]
    rust_modes = set(re.findall(r'=>\s*"([^"]+)"', block)) - {"unknown"}
    products = load_runtime_graph().products
    contract_modes = {str(product["native_control_mode"]) for product in products.values()}

    assert rust_modes == contract_modes


def test_product_native_nav_contract_matches_operator_mode() -> None:
    for profile, product in load_runtime_graph().products.items():
        native_nav = compile_native_nav_config(profile, product).native_nav
        native_control_mode = product["native_control_mode"]

        assert native_nav["publish_cmd_vel"] is True
        if native_control_mode == "teleop":
            assert native_nav["check_obstacle"] is False
            assert native_nav["use_traversability_cost"] is False
            assert native_nav["teleop_local_planner"] is False
        if native_control_mode == "teleop_avoid":
            assert native_nav["check_obstacle"] is True
            assert native_nav["use_traversability_cost"] is False
            assert native_nav["teleop_local_planner"] is True


def test_operator_mode_switches_match_the_cold_restart_executor() -> None:
    for contract in OPERATOR_PRODUCT_LIFECYCLES.values():
        assert contract.switch_policy == "cold_restart", contract.product
        assert contract.online_hot_switch_supported is False, contract.product


def test_teleop_avoid_is_map_free_native_assisted_teleop() -> None:
    lifecycle = OPERATOR_PRODUCT_LIFECYCLES["teleop_avoid"]
    product = load_runtime_graph().products["teleop_avoid"]
    contract = resolve_product_variant_spec("teleop_avoid", product)

    assert lifecycle.requires_map is False
    assert lifecycle.native_control_mode == "teleop_avoid"
    assert lifecycle.slam_mode == "mapping"
    assert "/nav/local_path" in tuple(contract["topics"])
    assert "operator_assisted_local_planner_control" in tuple(contract["capabilities"])


def test_product_claims_match_enabled_features() -> None:
    products = load_runtime_graph().products
    explore = products["explore"]
    mapped_explore = resolve_product_variant_spec(
        "explore",
        explore,
        product_variant="map",
    )
    inspection = products["inspection"]
    tracking = products["tracking"]
    explore_contract = resolve_product_variant_spec("explore", explore)
    mapped_explore_contract = resolve_product_variant_spec(
        "explore",
        explore,
        product_variant="map",
    )
    inspection_contract = resolve_product_variant_spec("inspection", inspection)
    tracking_contract = resolve_product_variant_spec("tracking", tracking)

    assert "semantic_or_scheduled_goal_source" not in tuple(inspection_contract["capabilities"])
    assert "target_chain" not in inspection
    assert "target_chain" not in tracking
    assert tuple(tracking_contract["topics"]) == tuple(tracking["topics"])
    live_explore = resolve_product_variant_spec("explore", explore)
    assert live_explore["requires_map"] is False
    assert live_explore["slam_mode"] == "mapping"
    assert "rolling_map_segment_execution" in tuple(explore_contract["capabilities"])
    assert "octoplanner3d_global_planning" not in tuple(explore_contract["capabilities"])
    assert mapped_explore["requires_map"] is True
    assert mapped_explore["slam_mode"] == "localization"
    assert "octoplanner3d_global_planning" in tuple(mapped_explore_contract["capabilities"])
    assert "rolling_map_segment_execution" in tuple(mapped_explore_contract["capabilities"])
    assert TOPICS.exploration_snapshot in tuple(mapped_explore_contract["topics"])
