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


@dataclass(frozen=True)
class RuntimeGraphIssue:
    """A machine-readable Runtime Graph validation issue."""

    code: str
    message: str
    scope: str = "runtime_graph"
    severity: str = "error"

    def as_dict(self) -> dict[str, str]:
        """Return the stable JSON representation used by CLI and Gateway."""

        return {
            "code": self.code,
            "message": self.message,
            "scope": self.scope,
            "severity": self.severity,
        }

def _tag_variant_issues(
    product: str,
    variant: str | None,
    issues: list[RuntimeGraphIssue],
) -> list[RuntimeGraphIssue]:
    if variant is None:
        return issues
    return [
        RuntimeGraphIssue(
            code=issue.code,
            message=f"Product {product} variant {variant!r}: {issue.message}",
            scope=(_product_variant_scope(product, variant) if issue.scope == f"product:{product}" else issue.scope),
            severity=issue.severity,
        )
        for issue in issues
    ]


def _product_variant_label(product: str, variant: str | None) -> str:
    if variant is None:
        return product
    return f"{product} variant {variant!r}"


def _product_variant_scope(product: str, variant: str | None) -> str:
    if variant is None:
        return f"product:{product}"
    return f"product:{product}:variant:{variant}"

def _env_endpoint_contract(implementation: dict[str, Any]) -> dict[str, Any]:
    endpoints = implementation.get("endpoints")
    if not isinstance(endpoints, dict):
        return {}
    contract = endpoints.get("contract")
    return contract if isinstance(contract, dict) else {}


def _endpoint_topics(endpoint: dict[str, Any]) -> set[str]:
    return (
        set(_string_tuple(endpoint.get("source_topics")))
        | set(_string_tuple(endpoint.get("exposed_topics")))
        | set(_string_tuple(endpoint.get("provided_topics")))
    )


def _string_tuple(value: Any) -> tuple[str, ...]:
    if value is None:
        return ()
    if isinstance(value, str):
        return (value,)
    if isinstance(value, list | tuple | set):
        return tuple(str(item) for item in value)
    return ()


def _issue(code: str, message: str, *, scope: str = "runtime_graph") -> RuntimeGraphIssue:
    return RuntimeGraphIssue(code=code, message=message, scope=scope)
