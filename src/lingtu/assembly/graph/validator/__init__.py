"""Validation helpers for Runtime Graph contracts."""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from typing import Any

from message.topics import TOPICS

from ..loader import (
    PRODUCT_HOST_CAPABILITIES,
    PRODUCT_HOST_FIELDS,
    RuntimeGraph,
    load_runtime_graph,
    product_requirements,
    resolve_product_variant_spec,
)
from ..processes import (
    _parse_conflict_targets,
    _parse_process_platform_variants,
    _support_process_names,
    optional_process_roles,
    resolve_stop_before_start,
)

ENV_SCHEMA_VERSION = "lingtu.runtime_graph.env.v1"
PRODUCT_SCHEMA_VERSION = "lingtu.runtime_graph.product.v3"
REQUIRED_ENVS = frozenset({"real", "sim"})
SIM_BACKENDS = frozenset({"mujoco"})
PRODUCT_MODE_REQUIRED_FIELDS = (
    "session_mode",
    "native_control_mode",
    "slam_mode",
    "requires_map",
    "switch_policy",
    "online_hot_switch_supported",
    "processes",
)
PRODUCT_SWITCH_POLICIES = frozenset({"cold_restart", "hot_switch"})
PRODUCT_SESSION_MODES = frozenset({"none", "mapping", "navigating", "exploring"})
PRODUCT_SLAM_MODES = frozenset({"none", "mapping", "localization"})
LOCAL_PLANNER_BACKENDS = frozenset({"scan"})
PRODUCT_CONTROL_MODES = frozenset({"teleop", "teleop_avoid", "autonomy"})
OPERATOR_MOTION_TOPICS = frozenset(
    {
        TOPICS.operator_motion_control,
        TOPICS.operator_motion_sample,
        TOPICS.operator_motion_ack,
        TOPICS.operator_motion_status,
    }
)
OPERATOR_MOTION_CAPABILITIES = frozenset(
    {
        "operator_motion_typed_dds_interface",
        "native_operator_motion_authority",
    }
)
OPERATOR_MOTION_CRITICAL_MODULES = frozenset({"nav.commands", "GatewayModule"})
ResolvedProductVariants = dict[
    str,
    tuple[tuple[str | None, dict[str, Any]], ...],
]


from .common import (
    RuntimeGraphIssue,
    _endpoint_topics,
    _env_endpoint_contract,
    _issue,
    _product_variant_label,
    _product_variant_scope,
    _string_tuple,
    _tag_variant_issues,
)
from .envs import (
    _validate_acceptance_catalog,
    _validate_endpoint_contract,
    _validate_env,
    _validate_env_implementation,
    _validate_managed_processes,
    _validate_native_contract_parity,
    _validate_supported_product_variants,
)
from .products import (
    _resolve_products_for_validation,
    _validate_operator_motion_contract,
    _validate_product,
    _validate_product_semantics,
    _validate_product_session_defaults,
    _validate_real_product_process_closure,
    _validate_real_product_topic_closure,
)

def validate_runtime_graph(graph: RuntimeGraph | None = None) -> list[RuntimeGraphIssue]:
    """Validate the loaded Runtime Graph contract files."""

    graph = graph or load_runtime_graph()
    issues: list[RuntimeGraphIssue] = []
    topics = graph.topic_contracts

    if not topics:
        issues.append(_issue("topics_missing", "Runtime Graph has no topics"))
        return issues

    for topic in graph.native_contract_topics:
        if topic not in topics:
            issues.append(
                _issue(
                    "native_topic_missing",
                    f"native contract topic {topic} is not declared",
                    scope="topics",
                )
            )

    resolved_products, variant_issues = _resolve_products_for_validation(graph.products)
    issues.extend(variant_issues)
    for name, variants in resolved_products.items():
        for variant, product in variants:
            issues.extend(
                _tag_variant_issues(
                    name,
                    variant,
                    _validate_product(name, product, topics),
                )
            )
    issues.extend(_validate_product_session_defaults(graph))

    actual_envs = set(graph.envs)
    if actual_envs != REQUIRED_ENVS:
        missing = sorted(REQUIRED_ENVS - actual_envs)
        unexpected = sorted(actual_envs - REQUIRED_ENVS)
        issues.append(
            _issue(
                "env_catalog_invalid",
                f"Runtime Graph Envs must be exactly real and sim; missing={missing}, unexpected={unexpected}",
                scope="envs",
            )
        )
    for name, env in graph.envs.items():
        issues.extend(
            _validate_env(
                name,
                env,
                products=graph.products,
                resolved_products=resolved_products,
                topics=topics,
                native_topics=graph.native_contract_topics,
            )
        )

    issues.extend(_validate_real_product_topic_closure(graph, resolved_products))
    issues.extend(_validate_real_product_process_closure(graph, resolved_products))
    issues.extend(_validate_native_contract_parity(graph))
    return issues


def assert_runtime_graph_valid(graph: RuntimeGraph | None = None) -> RuntimeGraph:
    """Return *graph* if valid, otherwise raise ValueError with issue details."""

    graph = graph or load_runtime_graph()
    issues = validate_runtime_graph(graph)
    if issues:
        joined = "; ".join(f"{issue.code}: {issue.message}" for issue in issues)
        raise ValueError(f"Runtime Graph validation failed: {joined}")
    return graph
