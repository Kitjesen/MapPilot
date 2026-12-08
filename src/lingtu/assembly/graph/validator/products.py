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

def _resolve_products_for_validation(
    products: dict[str, dict[str, Any]],
) -> tuple[ResolvedProductVariants, list[RuntimeGraphIssue]]:
    """Resolve every declared Product variant for the validation passes."""

    resolved: ResolvedProductVariants = {}
    issues: list[RuntimeGraphIssue] = []
    for name, product in products.items():
        variants = product.get("variants")
        if variants is None:
            resolved[name] = ((None, product),)
            continue
        if not isinstance(variants, Mapping) or not variants:
            issues.append(
                _issue(
                    "product_variants_invalid",
                    f"Product {name} variants must be a non-empty mapping",
                    scope=f"product:{name}",
                )
            )
            resolved[name] = ()
            continue

        default_variant = str(product.get("default_variant") or "").strip()
        if not default_variant or default_variant not in variants:
            issues.append(
                _issue(
                    "product_default_variant_invalid",
                    f"Product {name} default_variant {default_variant!r} is not declared",
                    scope=f"product:{name}",
                )
            )

        selections: list[tuple[str | None, dict[str, Any]]] = []
        for raw_variant in sorted(variants, key=str):
            variant = str(raw_variant).strip()
            if not variant or variant != raw_variant:
                issues.append(
                    _issue(
                        "product_variant_name_invalid",
                        f"Product {name} has invalid variant name {raw_variant!r}",
                        scope=f"product:{name}",
                    )
                )
                continue
            variant_spec = variants[raw_variant]
            if not isinstance(variant_spec, Mapping):
                issues.append(
                    _issue(
                        "product_variant_invalid",
                        f"Product {name} variant {variant!r} must be a mapping",
                        scope=_product_variant_scope(name, variant),
                    )
                )
                continue
            try:
                spec = resolve_product_variant_spec(
                    name,
                    product,
                    product_variant=variant,
                )
            except ValueError as exc:
                issues.append(
                    _issue(
                        "product_variant_invalid",
                        f"Product {name} variant {variant!r}: {exc}",
                        scope=_product_variant_scope(name, variant),
                    )
                )
                continue
            selections.append((variant, spec))
        resolved[name] = tuple(selections)
    return resolved, issues



def _validate_product(
    name: str,
    product: dict[str, Any],
    topics: dict[str, Any],
) -> list[RuntimeGraphIssue]:
    issues: list[RuntimeGraphIssue] = []
    if product.get("schema_version") != PRODUCT_SCHEMA_VERSION:
        issues.append(
            _issue(
                "product_schema_invalid",
                f"Product {name} must use schema {PRODUCT_SCHEMA_VERSION}",
                scope=f"product:{name}",
            )
        )
    host = product.get("host")
    if not isinstance(host, Mapping):
        issues.append(
            _issue(
                "product_host_missing",
                f"Product {name} must declare host",
                scope=f"product:{name}",
            )
        )
    else:
        unknown_host_fields = sorted(set(host) - PRODUCT_HOST_FIELDS)
        if unknown_host_fields:
            issues.append(
                _issue(
                    "product_host_fields_invalid",
                    f"Product {name} has unknown host fields: {', '.join(unknown_host_fields)}",
                    scope=f"product:{name}",
                )
            )
        capabilities = host.get("capabilities")
        if not isinstance(capabilities, list) or any(
            not isinstance(value, str) or not value.strip() for value in capabilities or ()
        ):
            issues.append(
                _issue(
                    "product_host_capabilities_invalid",
                    f"Product {name} host.capabilities must be a list of names",
                    scope=f"product:{name}",
                )
            )
        else:
            unknown = sorted(set(capabilities) - PRODUCT_HOST_CAPABILITIES)
            if unknown or len(set(capabilities)) != len(capabilities):
                issues.append(
                    _issue(
                        "product_host_capabilities_invalid",
                        f"Product {name} has unknown or duplicate Host capabilities: "
                        f"{', '.join(unknown) if unknown else 'duplicates'}",
                        scope=f"product:{name}",
                    )
                )
        if not isinstance(host.get("run_startup_checks"), bool):
            issues.append(
                _issue(
                    "product_host_startup_checks_invalid",
                    f"Product {name} host.run_startup_checks must be boolean",
                    scope=f"product:{name}",
                )
            )
    try:
        required, capabilities = product_requirements(name, product)
    except ValueError as exc:
        issues.append(
            _issue(
                "product_runtime_invalid",
                str(exc),
                scope=f"product:{name}",
            )
        )
        required: tuple[str, ...] = ()
        capabilities: tuple[str, ...] = ()
    if not _string_tuple(product.get("processes")):
        issues.append(
            _issue(
                "product_processes_missing",
                f"product {name} must explicitly declare its processes",
                scope=f"product:{name}",
            )
        )
    try:
        optional_process_roles(product, product=name)
    except ValueError as exc:
        issues.append(_issue("product_optional_processes_invalid", str(exc), scope=f"product:{name}"))
    for topic in required:
        if topic not in topics:
            issues.append(
                _issue(
                    "product_required_topic_missing",
                    f"product {name} requires undeclared topic {topic}",
                    scope=f"product:{name}",
                )
            )
    issues.extend(
        _validate_operator_motion_contract(
            name,
            product,
            required,
            capabilities,
        )
    )
    for field in PRODUCT_MODE_REQUIRED_FIELDS:
        if field not in product or product.get(field) in (None, ""):
            issues.append(
                _issue(
                    "product_lifecycle_field_missing",
                    f"product {name} is missing {field}",
                    scope=f"product:{name}",
                )
            )
    switch_policy = str(product.get("switch_policy") or "")
    if switch_policy and switch_policy not in PRODUCT_SWITCH_POLICIES:
        issues.append(
            _issue(
                "product_switch_policy_invalid",
                f"product {name} has unsupported switch policy {switch_policy!r}",
                scope=f"product:{name}",
            )
        )
    online_hot_switch = bool(product.get("online_hot_switch_supported", False))
    if online_hot_switch and switch_policy != "hot_switch":
        issues.append(
            _issue(
                "product_hot_switch_policy_conflict",
                f"product {name} enables online hot switch but requires {switch_policy!r}",
                scope=f"product:{name}",
            )
        )
    issues.extend(
        _validate_product_semantics(
            name,
            product,
            required,
            capabilities,
        )
    )
    if name == "nav":
        for topic in (TOPICS.odometry, TOPICS.map_cloud, TOPICS.localization_health):
            if topic not in required:
                issues.append(
                    _issue(
                        "nav_core_topic_missing",
                        f"nav product must require {topic}",
                        scope="product:nav",
                    )
                )
    return issues


def _validate_operator_motion_contract(
    name: str,
    product: dict[str, Any],
    required_topics: tuple[str, ...],
    required_capabilities: tuple[str, ...],
) -> list[RuntimeGraphIssue]:
    """Require the typed motion boundary when native mode permits operators.

    The requirement is derived from Product control policy rather than from a
    capability flag, so deleting the capability cannot make the validation
    requirement disappear.
    """

    native_nav = product.get("native_nav") or {}
    if not isinstance(native_nav, dict):
        return []

    control_mode = str(product.get("native_control_mode") or "").strip()
    allow_takeover = native_nav.get("allow_teleop_takeover") is True
    requires_operator_motion = control_mode in {"teleop", "teleop_avoid"} or (
        control_mode == "autonomy" and allow_takeover
    )
    if not requires_operator_motion:
        return []

    issues: list[RuntimeGraphIssue] = []
    topics = set(required_topics)
    missing_topics = sorted(OPERATOR_MOTION_TOPICS - topics)
    if missing_topics:
        issues.append(
            _issue(
                "product_operator_motion_boundary_incomplete",
                f"product {name} permits operator motion but misses topics: {', '.join(missing_topics)}",
                scope=f"product:{name}",
            )
        )

    capabilities = set(required_capabilities)
    missing_capabilities = sorted(OPERATOR_MOTION_CAPABILITIES - capabilities)
    if missing_capabilities:
        issues.append(
            _issue(
                "product_operator_motion_capability_missing",
                f"product {name} permits operator motion but misses capabilities: {', '.join(missing_capabilities)}",
                scope=f"product:{name}",
            )
        )

    # Products with a managed Host expose operator motion through the Host's
    # typed native client and WebSocket adapter.  Those adapters must be
    # startup-critical; otherwise the Product can report ready while its
    # declared operator-motion ingress is absent.
    processes = set(_string_tuple(product.get("processes")))
    if "host" in processes:
        critical_modules = set(_string_tuple(product.get("critical_modules")))
        missing_modules = sorted(OPERATOR_MOTION_CRITICAL_MODULES - critical_modules)
        if missing_modules:
            issues.append(
                _issue(
                    "product_operator_motion_critical_adapter_missing",
                    f"product {name} permits Host operator motion but misses critical modules: "
                    f"{', '.join(missing_modules)}",
                    scope=f"product:{name}",
                )
            )
    return issues


def _validate_real_product_topic_closure(
    graph: RuntimeGraph,
    resolved_products: ResolvedProductVariants,
) -> list[RuntimeGraphIssue]:
    real = graph.envs.get("real")
    if real is None:
        return []
    endpoint = _env_endpoint_contract(real)
    available = _endpoint_topics(endpoint)
    issues: list[RuntimeGraphIssue] = []
    for name, variants in sorted(resolved_products.items()):
        for variant, product in variants:
            try:
                required_topics = product_requirements(name, product)[0]
            except ValueError:
                # _validate_product reports the malformed Product runtime once.
                continue
            missing = sorted(set(required_topics) - available)
            if missing:
                issues.append(
                    _issue(
                        "field_product_topic_missing",
                        f"real Product {_product_variant_label(name, variant)} "
                        f"has no Env endpoint provider for: {', '.join(missing)}",
                        scope=_product_variant_scope(name, variant),
                    )
                )
    return issues


def _validate_real_product_process_closure(
    graph: RuntimeGraph,
    resolved_products: ResolvedProductVariants,
) -> list[RuntimeGraphIssue]:
    from ..processes import resolve_processes

    real = graph.envs.get("real")
    if real is None:
        return []
    definitions = real.get("processes")
    mapped: set[str] = set()
    if isinstance(definitions, dict):
        for process_name, definition in definitions.items():
            provides = definition.get("provides") if isinstance(definition, dict) else None
            mapped.update(provides if isinstance(provides, list) else (process_name,))
    issues: list[RuntimeGraphIssue] = []
    for name, variants in sorted(resolved_products.items()):
        for variant, product in variants:
            required = set(_string_tuple(product.get("processes")))
            missing = sorted(required - mapped)
            if missing:
                issues.append(
                    _issue(
                        "field_product_process_unmapped",
                        f"real Product {_product_variant_label(name, variant)} "
                        f"has unmapped process roles: {', '.join(missing)}",
                        scope=_product_variant_scope(name, variant),
                    )
                )
                continue
            validation_graph = RuntimeGraph(
                root=graph.root,
                topics=graph.topics,
                products={**graph.products, name: product},
                envs=graph.envs,
            )
            try:
                resolve_processes(name, "real", graph=validation_graph)
            except ValueError as exc:
                issues.append(
                    _issue(
                        "product_processes_invalid",
                        f"Product {_product_variant_label(name, variant)}: {exc}",
                        scope=_product_variant_scope(name, variant),
                    )
                )
    return issues


def _validate_product_session_defaults(graph: RuntimeGraph) -> list[RuntimeGraphIssue]:
    switchable = {
        name: product for name, product in graph.products.items() if product.get("operator_switchable") is True
    }
    active_modes = {
        str(product.get("session_mode") or "")
        for product in switchable.values()
        if str(product.get("session_mode") or "") != "none"
    }
    issues: list[RuntimeGraphIssue] = []
    for mode in sorted(active_modes):
        defaults = [
            name
            for name, product in switchable.items()
            if product.get("default_for_session_mode") is True and str(product.get("session_mode") or "") == mode
        ]
        if len(defaults) != 1:
            issues.append(
                _issue(
                    "product_session_default_invalid",
                    f"session mode {mode!r} must have exactly one default product; found {defaults}",
                    scope=f"session_mode:{mode}",
                )
            )
    return issues


def _validate_product_semantics(
    name: str,
    product: dict[str, Any],
    required_topics: tuple[str, ...],
    required_capabilities: tuple[str, ...],
) -> list[RuntimeGraphIssue]:
    issues: list[RuntimeGraphIssue] = []
    topics = set(required_topics)
    capabilities = set(required_capabilities)
    session_mode = str(product.get("session_mode") or "")
    slam_mode = str(product.get("slam_mode") or "")
    control_mode = str(product.get("native_control_mode") or "")
    requires_map = bool(product.get("requires_map", False))
    processes = set(_string_tuple(product.get("processes")))
    native_nav = product.get("native_nav") or {}
    if not isinstance(native_nav, dict):
        issues.append(
            _issue(
                "product_native_nav_invalid",
                f"product {name} native_nav must be a mapping",
                scope=f"product:{name}",
            )
        )
        native_nav = {}
    selectable_local_planners = native_nav.get("local_planners")
    if selectable_local_planners is not None:
        default_local_planner = str(native_nav.get("local_planner") or "").strip()
        if (
            not isinstance(selectable_local_planners, (list, tuple))
            or not selectable_local_planners
            or any(
                not isinstance(planner, str) or planner not in LOCAL_PLANNER_BACKENDS
                for planner in selectable_local_planners
            )
            or len(set(selectable_local_planners)) != len(selectable_local_planners)
            or default_local_planner not in selectable_local_planners
        ):
            issues.append(
                _issue(
                    "product_local_planners_invalid",
                    (
                        f"product {name} native_nav.local_planners must be unique "
                        "supported backends containing its default"
                    ),
                    scope=f"product:{name}",
                )
            )

    for field, value, allowed in (
        ("session_mode", session_mode, PRODUCT_SESSION_MODES),
        ("slam_mode", slam_mode, PRODUCT_SLAM_MODES),
        ("native_control_mode", control_mode, PRODUCT_CONTROL_MODES),
    ):
        if value and value not in allowed:
            issues.append(
                _issue(
                    "product_lifecycle_value_invalid",
                    f"product {name} has unsupported {field} {value!r}",
                    scope=f"product:{name}",
                )
            )

    if requires_map != (slam_mode == "localization"):
        issues.append(
            _issue(
                "product_map_slam_conflict",
                f"product {name} requires_map={requires_map} but slam_mode={slam_mode!r}",
                scope=f"product:{name}",
            )
        )

    if name == "explore" and not requires_map:
        if "rolling_map_segment_execution" not in capabilities:
            issues.append(
                _issue(
                    "explore_live_missing",
                    f"map-free exploration product {name} must require rolling_map_segment_execution",
                    scope=f"product:{name}",
                )
            )
        if "octoplanner3d_global_planning" in capabilities:
            issues.append(
                _issue(
                    "explore_map_conflict",
                    f"map-free exploration product {name} must not require static-map global planning",
                    scope=f"product:{name}",
                )
            )
    elif name == "explore" and "octoplanner3d_global_planning" not in capabilities:
        issues.append(
            _issue(
                "explore_map_missing",
                f"saved-map exploration product {name} must require static-map global planning",
                scope=f"product:{name}",
            )
        )

    # Product process names are stable RunPlan roles declared by
    # the Runtime Graph.  The Python application role is ``host``; ``runtime``
    # is an architecture/package name and is not a deployable process target.
    expected_processes = {"nav", "driver", "host"}
    if slam_mode != "none":
        expected_processes.update(("lidar", "imu", "slam"))
    if name == "explore" or "local_planner_collision_and_traversability_scoring" in capabilities:
        # Explore segment execution consumes the traversability terrain grid.
        expected_processes.add("traversability")
    if "inspection_evidence_capture_and_result_ack" in capabilities:
        expected_processes.add("camera")
    exploration_capabilities = {
        "frontier_or_tare_goal_source",
        "tare_frontier_or_viewpoint_goal_source",
    }
    if exploration_capabilities.intersection(capabilities):
        expected_processes.add("explore")
    for process in sorted(expected_processes - processes):
        issues.append(
            _issue(
                "product_process_missing",
                f"product {name} must explicitly require process {process}",
                scope=f"product:{name}",
            )
        )

    command_topics = {TOPICS.nav_command_request, TOPICS.nav_command_ack, TOPICS.cmd_vel}
    if not command_topics <= topics:
        missing_command_topics = ", ".join(sorted(command_topics - topics))
        issues.append(
            _issue(
                "product_command_boundary_incomplete",
                f"product {name} misses command boundary topics: {missing_command_topics}",
                scope=f"product:{name}",
            )
        )
    if exploration_capabilities.intersection(capabilities):
        exploration_topics = {
            TOPICS.exploration_command,
            TOPICS.exploration_ack,
            TOPICS.exploration_snapshot,
            TOPICS.exploration_execution_snapshot,
            TOPICS.exploration_segment_request,
            TOPICS.exploration_segment_ack,
            TOPICS.exploration_segment_status,
        }
        missing_exploration_topics = exploration_topics - topics
        if missing_exploration_topics:
            issues.append(
                _issue(
                    "product_exploration_boundary_incomplete",
                    f"exploration product {name} misses topics: {', '.join(sorted(missing_exploration_topics))}",
                    scope=f"product:{name}",
                )
            )

    local_planner = bool(
        {
            "local_planner_collision_scoring",
            "local_planner_collision_and_traversability_scoring",
            "operator_assisted_local_planner_control",
        }.intersection(capabilities)
    )
    if local_planner:
        if native_nav.get("check_obstacle", control_mode != "teleop") is not True:
            issues.append(
                _issue(
                    "product_native_obstacle_check_missing",
                    f"product {name} must enable native obstacle checks",
                    scope=f"product:{name}",
                )
            )
        uses_traversability = "local_planner_collision_and_traversability_scoring" in capabilities
        if uses_traversability and native_nav.get("use_traversability_cost", control_mode != "teleop") is not True:
            issues.append(
                _issue(
                    "product_native_traversability_check_missing",
                    f"product {name} must enable native traversability checks",
                    scope=f"product:{name}",
                )
            )
        planner_topics = {TOPICS.registered_cloud, TOPICS.local_path}
        if uses_traversability:
            planner_topics.add(TOPICS.traversability)
        missing_planner_topics = sorted(planner_topics - topics)
        if missing_planner_topics:
            issues.append(
                _issue(
                    "product_local_planner_boundary_incomplete",
                    f"product {name} claims native local planning but misses: {', '.join(missing_planner_topics)}",
                    scope=f"product:{name}",
                )
            )

    if (
        "operator_assisted_local_planner_control" in capabilities
        and native_nav.get("teleop_local_planner", control_mode == "teleop_avoid") is not True
    ):
        issues.append(
            _issue(
                "product_native_teleop_local_planner_missing",
                f"product {name} must enable the native teleop local planner",
                scope=f"product:{name}",
            )
        )

    if "final_cmd_vel_single_writer" not in capabilities:
        issues.append(
            _issue(
                "product_final_writer_capability_missing",
                f"product {name} must declare final_cmd_vel_single_writer",
                scope=f"product:{name}",
            )
        )
    return issues


