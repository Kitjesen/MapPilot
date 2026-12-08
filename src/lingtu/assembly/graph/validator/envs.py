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
from .products import _resolve_products_for_validation, _validate_product

def _validate_env(
    name: str,
    env: dict[str, Any],
    *,
    products: dict[str, dict[str, Any]],
    resolved_products: ResolvedProductVariants,
    topics: dict[str, Any],
    native_topics: tuple[str, ...],
) -> list[RuntimeGraphIssue]:
    issues: list[RuntimeGraphIssue] = []
    scope = f"env:{name}"
    if env.get("schema_version") != ENV_SCHEMA_VERSION:
        issues.append(
            _issue(
                "env_schema_invalid",
                f"Env {name} must use schema {ENV_SCHEMA_VERSION}",
                scope=scope,
            )
        )
    if env.get("name") != name:
        issues.append(
            _issue(
                "env_name_mismatch",
                f"Env catalog key {name!r} does not match its declared name",
                scope=scope,
            )
        )

    if name == "real":
        if "robot_config_ref" in env:
            issues.append(
                _issue(
                    "real_robot_config_ref_invalid",
                    "real Env must not choose a RobotConfig; the selected Robot model owns it",
                    scope=scope,
                )
            )
        if "backends" in env:
            issues.append(
                _issue(
                    "real_backend_catalog_invalid",
                    "real Env has one physical implementation and must not declare backends",
                    scope=scope,
                )
            )
        issues.extend(
            _validate_env_implementation(
                "real",
                env,
                products=products,
                resolved_products=resolved_products,
                topics=topics,
                native_topics=native_topics,
                native_contract_required=True,
            )
        )
        return issues

    if name != "sim":
        return issues
    if "robot_config_ref" in env:
        issues.append(
            _issue(
                "sim_robot_config_ref_invalid",
                "sim Env must not own a physical RobotConfig reference",
                scope=scope,
            )
        )
    if any(key in env for key in ("backend", "default_backend")):
        issues.append(
            _issue(
                "sim_default_backend_forbidden",
                "sim Env must not choose an implicit backend",
                scope=scope,
            )
        )
    backends = env.get("backends")
    if not isinstance(backends, dict):
        issues.append(
            _issue(
                "sim_backends_missing",
                "sim Env must declare backend implementations",
                scope=scope,
            )
        )
        return issues
    actual_backends = set(backends)
    if actual_backends != SIM_BACKENDS:
        issues.append(
            _issue(
                "sim_backend_catalog_invalid",
                f"sim backends must be exactly {sorted(SIM_BACKENDS)}; found {sorted(actual_backends)}",
                scope=scope,
            )
        )
    for backend_name, implementation in sorted(backends.items()):
        backend_scope = f"sim backend:{backend_name}"
        if not isinstance(implementation, dict):
            issues.append(
                _issue(
                    "sim_backend_invalid",
                    f"{backend_scope} must be a mapping",
                    scope=scope,
                )
            )
            continue
        issues.extend(
            _validate_env_implementation(
                backend_scope,
                implementation,
                products=products,
                resolved_products=resolved_products,
                topics=topics,
                native_topics=native_topics,
                native_contract_required=backend_name == "mujoco",
            )
        )
    return issues


def _validate_env_implementation(
    label: str,
    implementation: dict[str, Any],
    *,
    products: dict[str, dict[str, Any]],
    resolved_products: ResolvedProductVariants,
    topics: dict[str, Any],
    native_topics: tuple[str, ...],
    native_contract_required: bool,
) -> list[RuntimeGraphIssue]:
    issues: list[RuntimeGraphIssue] = []
    scope = f"env:{label}"
    supported = _string_tuple(implementation.get("supported_products"))
    if not supported or len(set(supported)) != len(supported):
        issues.append(
            _issue(
                "env_supported_products_invalid",
                f"{label} must declare unique supported_products",
                scope=scope,
            )
        )
    unknown_products = sorted(set(supported) - set(products))
    if unknown_products:
        issues.append(
            _issue(
                "env_supported_product_unknown",
                f"{label} references unknown Products: {', '.join(unknown_products)}",
                scope=scope,
            )
        )
    variant_limits, variant_limit_issues = _validate_supported_product_variants(
        label,
        implementation,
        supported_products=set(supported),
        products=products,
        scope=scope,
    )
    issues.extend(variant_limit_issues)

    roles = _string_tuple(implementation.get("provided_roles"))
    if not roles or len(set(roles)) != len(roles):
        issues.append(
            _issue(
                "env_provided_roles_invalid",
                f"{label} must declare uniquely owned provided_roles",
                scope=scope,
            )
        )
    if not isinstance(implementation.get("host_config"), dict):
        issues.append(
            _issue(
                "env_host_config_missing",
                f"{label} must declare environment-owned host_config",
                scope=scope,
            )
        )
    if "native_services" in implementation or "mode_specific_services" in implementation:
        issues.append(
            _issue(
                "env_legacy_service_list",
                f"{label} must use role-to-process mappings only",
                scope=scope,
            )
        )

    process_control = str(implementation.get("process_control") or "").strip()
    process_definitions = implementation.get("processes")
    if process_control not in {"systemd", "subprocess"} and "support_processes" in implementation:
        issues.append(
            _issue(
                "env_support_processes_invalid",
                f"{label} support_processes are only valid for a ProductControl-managed implementation",
                scope=scope,
            )
        )
    legacy_acceptance_fields = sorted(
        {"acceptance_runner", "acceptance_runners", "acceptance_manifests"} & set(implementation)
    )
    if legacy_acceptance_fields:
        issues.append(
            _issue(
                "env_legacy_acceptance_catalog",
                f"{label} must use nested acceptance metadata; remove: {', '.join(legacy_acceptance_fields)}",
                scope=scope,
            )
        )
    issues.extend(
        _validate_acceptance_catalog(
            label,
            implementation.get("acceptance"),
            supported_products=set(supported),
            product_specs=products,
            scope=scope,
        )
    )
    if process_control in {"systemd", "subprocess"}:
        issues.extend(
            _validate_managed_processes(
                label,
                implementation,
                expected_manager=("systemd" if process_control == "systemd" else "direct"),
                provided_roles=set(roles),
                supported_products=set(supported),
                resolved_products=resolved_products,
                variant_limits=variant_limits,
                scope=scope,
            )
        )
    elif process_control == "acceptance_runner":
        if process_definitions is not None:
            issues.append(
                _issue(
                    "env_process_control_invalid",
                    f"{label} is acceptance-runner owned and must not declare ProductControl processes",
                    scope=scope,
                )
            )
        if implementation.get("acceptance") is None:
            issues.append(
                _issue(
                    "env_acceptance_catalog_missing",
                    f"{label} must declare nested acceptance metadata",
                    scope=scope,
                )
            )
    elif process_control == "external_runner":
        if process_definitions is not None:
            issues.append(
                _issue(
                    "env_process_control_invalid",
                    f"{label} is external-runner owned and must not declare ProductControl processes",
                    scope=scope,
                )
            )
        if not str(implementation.get("runner") or "").strip():
            issues.append(
                _issue(
                    "env_external_runner_missing",
                    f"{label} must declare its external runner",
                    scope=scope,
                )
            )
    else:
        issues.append(
            _issue(
                "env_process_control_invalid",
                f"{label} has invalid process_control {process_control!r}",
                scope=scope,
            )
        )

    endpoint = _env_endpoint_contract(implementation)
    if not endpoint:
        issues.append(
            _issue(
                "endpoint_contract_missing",
                f"{label} must declare endpoints.contract",
                scope=scope,
            )
        )
    else:
        issues.extend(
            _validate_endpoint_contract(
                label,
                endpoint,
                topics=topics,
                native_topics=native_topics,
                native_contract_required=native_contract_required,
                scope=scope,
            )
        )
        available_topics = _endpoint_topics(endpoint)
        for product_name in sorted(set(supported) & set(products)):
            for variant, product in resolved_products.get(product_name, ()):
                allowed_variants = variant_limits.get(product_name)
                if allowed_variants is not None and variant not in allowed_variants:
                    continue
                try:
                    required_topics = set(product_requirements(product_name, product)[0])
                except ValueError:
                    # Product-level validation reports the malformed runtime.
                    continue
                missing_topics = sorted(required_topics - available_topics)
                if missing_topics:
                    issues.append(
                        _issue(
                            "env_product_topic_missing",
                            f"{label} cannot provide Product "
                            f"{_product_variant_label(product_name, variant)} topics: "
                            f"{', '.join(missing_topics)}",
                            scope=scope,
                        )
                    )
    return issues


def _validate_supported_product_variants(
    label: str,
    implementation: dict[str, Any],
    *,
    supported_products: set[str],
    products: dict[str, dict[str, Any]],
    scope: str,
) -> tuple[dict[str, frozenset[str]], list[RuntimeGraphIssue]]:
    raw_limits = implementation.get("supported_product_variants")
    if raw_limits is None:
        return {}, []
    if not isinstance(raw_limits, Mapping):
        return {}, [
            _issue(
                "env_supported_product_variants_invalid",
                f"{label} supported_product_variants must be a mapping",
                scope=scope,
            )
        ]

    limits: dict[str, frozenset[str]] = {}
    issues: list[RuntimeGraphIssue] = []
    for raw_product, raw_variants in raw_limits.items():
        product = str(raw_product).strip()
        if product != raw_product or product not in supported_products:
            issues.append(
                _issue(
                    "env_supported_product_variants_invalid",
                    f"{label} restricts variants for unsupported Product {raw_product!r}",
                    scope=scope,
                )
            )
            continue
        product_spec = products.get(product)
        if product_spec is None:
            issues.append(
                _issue(
                    "env_supported_product_variants_invalid",
                    f"{label} restricts unknown Product {product}",
                    scope=scope,
                )
            )
            continue
        declared = product_spec.get("variants")
        if not isinstance(declared, Mapping) or not declared:
            issues.append(
                _issue(
                    "env_supported_product_variants_invalid",
                    f"{label} restricts Product {product}, which declares no variants",
                    scope=scope,
                )
            )
            continue
        if not isinstance(raw_variants, list | tuple) or not raw_variants:
            issues.append(
                _issue(
                    "env_supported_product_variants_invalid",
                    f"{label} Product {product} variant restriction must be a non-empty list",
                    scope=scope,
                )
            )
            continue
        if any(not isinstance(item, str) or not item.strip() or item != item.strip() for item in raw_variants):
            issues.append(
                _issue(
                    "env_supported_product_variants_invalid",
                    f"{label} Product {product} variant restriction contains invalid names",
                    scope=scope,
                )
            )
            continue
        variants = tuple(raw_variants)
        if len(set(variants)) != len(variants):
            issues.append(
                _issue(
                    "env_supported_product_variants_invalid",
                    f"{label} Product {product} variant restriction contains invalid or duplicate names",
                    scope=scope,
                )
            )
            continue
        unknown = sorted(set(variants) - set(declared))
        if unknown:
            issues.append(
                _issue(
                    "env_supported_product_variant_unknown",
                    f"{label} Product {product} references unknown variants: {', '.join(unknown)}",
                    scope=scope,
                )
            )
            continue
        default_variant = str(product_spec.get("default_variant") or "").strip()
        if default_variant not in variants:
            issues.append(
                _issue(
                    "env_default_product_variant_unsupported",
                    f"{label} Product {product} must support its default variant {default_variant!r}",
                    scope=scope,
                )
            )
            continue
        if set(variants) == set(declared):
            issues.append(
                _issue(
                    "env_product_variant_restriction_redundant",
                    f"{label} Product {product} supports every declared variant; "
                    "remove its supported_product_variants entry",
                    scope=scope,
                )
            )
            continue
        limits[product] = frozenset(variants)
    return limits, issues


def _validate_managed_processes(
    label: str,
    implementation: dict[str, Any],
    *,
    expected_manager: str,
    provided_roles: set[str],
    supported_products: set[str],
    resolved_products: ResolvedProductVariants,
    variant_limits: dict[str, frozenset[str]],
    scope: str,
) -> list[RuntimeGraphIssue]:
    issues: list[RuntimeGraphIssue] = []
    process_definitions = implementation.get("processes")
    if not isinstance(process_definitions, dict):
        return [
            _issue(
                "env_process_mapping_missing",
                f"ProductControl-managed {label} must declare a process mapping",
                scope=scope,
            )
        ]
    manager = implementation.get("process_manager")
    if manager != expected_manager:
        issues.append(
            _issue(
                "env_process_manager_invalid",
                f"{label} process manager must be {expected_manager!r}",
                scope=scope,
            )
        )
    targets: dict[str, str] = {}
    role_owners: dict[str, str] = {}
    resolved_processes: dict[str, Any] = {}
    for process_name, process in process_definitions.items():
        try:
            variants = _parse_process_platform_variants(
                process_name,
                process,
                owner=label,
                manager=expected_manager,
                repository_root=None,
            )
        except ValueError as exc:
            issues.append(
                _issue(
                    "env_process_invalid",
                    f"{label} process {process_name!r} is invalid: {exc}",
                    scope=scope,
                )
            )
            continue
        resolved = next(iter(variants.values()))
        resolved_processes[resolved.name] = resolved
        if resolved.target in targets:
            issues.append(
                _issue(
                    "env_process_owner_duplicate",
                    f"{label} physical owners {targets[resolved.target]} and "
                    f"{resolved.name} share target {resolved.target}",
                    scope=scope,
                )
            )
        else:
            targets[resolved.target] = resolved.name
        for role in resolved.provides:
            existing = role_owners.setdefault(role, resolved.name)
            if existing != resolved.name:
                issues.append(
                    _issue(
                        "env_process_role_duplicate",
                        f"{label} logical role {role} is owned by both {existing} and {resolved.name}",
                        scope=scope,
                    )
                )
    if set(role_owners) != provided_roles:
        issues.append(
            _issue(
                "env_role_ownership_mismatch",
                f"{label} provided_roles must exactly match the union of process provides",
                scope=scope,
            )
        )
    try:
        support_processes = _support_process_names(
            implementation.get("support_processes", []),
            owner=label,
        )
    except ValueError as exc:
        issues.append(
            _issue(
                "env_support_processes_invalid",
                f"{label} support_processes are invalid: {exc}",
                scope=scope,
            )
        )
        support_processes = ()
    missing_support = sorted(set(support_processes) - set(resolved_processes))
    invalid_support = sorted(
        process_name
        for process_name in support_processes
        if process_name in resolved_processes
        and (resolved_processes[process_name].provides or resolved_processes[process_name].lifecycle != "mode")
    )
    support_role_overlap = sorted(set(support_processes) & provided_roles)
    if missing_support or invalid_support or support_role_overlap:
        details: list[str] = []
        if missing_support:
            details.append(f"unknown={missing_support}")
        if invalid_support:
            details.append(f"not_mode_or_role_free={invalid_support}")
        if support_role_overlap:
            details.append(f"provided_roles={support_role_overlap}")
        issues.append(
            _issue(
                "env_support_processes_invalid",
                f"{label} support_processes violate the support contract ({', '.join(details)})",
                scope=scope,
            )
        )
    orphan_support = sorted(
        process.name
        for process in resolved_processes.values()
        if process.manager == "direct" and not process.provides and process.name not in support_processes
    )
    if orphan_support:
        issues.append(
            _issue(
                "env_support_processes_invalid",
                f"{label} direct processes without logical roles must be declared "
                f"as support_processes: {', '.join(orphan_support)}",
                scope=scope,
            )
        )
    conflicts: tuple[str, ...] = ()
    conflicts_valid = True
    try:
        conflicts = _parse_conflict_targets(
            implementation.get("conflicts"),
            owner=label,
            manager=expected_manager,
        )
    except ValueError as exc:
        conflicts_valid = False
        issues.append(
            _issue(
                "env_process_conflicts_invalid",
                f"{label} conflicts are invalid: {exc}",
                scope=scope,
            )
        )
    else:
        overlap = sorted(set(conflicts).intersection(targets))
        if overlap:
            issues.append(
                _issue(
                    "env_process_conflict_overlap",
                    f"{label} process targets also appear as conflicts: {', '.join(overlap)}",
                    scope=scope,
                )
            )
    if conflicts_valid and len(resolved_processes) == len(process_definitions):
        try:
            resolve_stop_before_start(
                implementation,
                tuple(resolved_processes.values()),
                conflicts,
                owner=label,
            )
        except ValueError as exc:
            issues.append(
                _issue(
                    "env_stop_before_start_invalid",
                    f"{label} stop_before_start is invalid: {exc}",
                    scope=scope,
                )
            )
    available_roles = set(role_owners)
    for product_name in sorted(supported_products):
        for variant, product in resolved_products.get(product_name, ()):
            allowed_variants = variant_limits.get(product_name)
            if allowed_variants is not None and variant not in allowed_variants:
                continue
            required_roles = set(_string_tuple(product.get("processes")))
            optional_roles = set(_string_tuple(product.get("optional_processes")))
            if expected_manager != "systemd":
                required_roles = {role for role in required_roles if role not in optional_roles or role in provided_roles}
            support_declared_as_role = sorted(required_roles & set(support_processes))
            if support_declared_as_role:
                issues.append(
                    _issue(
                        "env_support_processes_invalid",
                        f"{label} Product "
                        f"{_product_variant_label(product_name, variant)} declares "
                        "physical support process names as logical roles: "
                        f"{', '.join(support_declared_as_role)}",
                        scope=scope,
                    )
                )
            missing_roles = sorted(required_roles - available_roles)
            if missing_roles:
                issues.append(
                    _issue(
                        "env_product_process_missing",
                        f"{label} cannot provide Product "
                        f"{_product_variant_label(product_name, variant)} roles: "
                        f"{', '.join(missing_roles)}",
                        scope=scope,
                    )
                )
    return issues


def _validate_acceptance_catalog(
    label: str,
    catalog: Any,
    *,
    supported_products: set[str],
    product_specs: Mapping[str, Mapping[str, Any]],
    scope: str,
) -> list[RuntimeGraphIssue]:
    if catalog is None:
        return []
    if not isinstance(catalog, dict) or set(catalog) != {"entrypoint", "products"}:
        return [
            _issue(
                "env_acceptance_catalog_invalid",
                f"{label} acceptance must contain exactly entrypoint and products",
                scope=scope,
            )
        ]

    issues: list[RuntimeGraphIssue] = []
    if not str(catalog.get("entrypoint") or "").strip():
        issues.append(
            _issue(
                "env_acceptance_path_invalid",
                f"{label} acceptance entrypoint must be a non-empty path",
                scope=scope,
            )
        )
    products = catalog.get("products")
    if not isinstance(products, dict):
        issues.append(
            _issue(
                "env_acceptance_catalog_invalid",
                f"{label} acceptance products must be a mapping",
                scope=scope,
            )
        )
        return issues

    declared_products = {str(product) for product in products}
    if declared_products != supported_products:
        issues.append(
            _issue(
                "env_acceptance_product_coverage_invalid",
                f"{label} acceptance products must cover exactly "
                f"{sorted(supported_products)}; found {sorted(declared_products)}",
                scope=scope,
            )
        )
    for product, target in products.items():
        product_spec = product_specs.get(product)
        raw_variants = product_spec.get("variants") if isinstance(product_spec, Mapping) else None
        declared_variants = {str(variant) for variant in raw_variants} if isinstance(raw_variants, Mapping) else set()
        if declared_variants:
            if not isinstance(target, dict) or set(target) != {"variants"}:
                issues.append(
                    _issue(
                        "env_acceptance_target_invalid",
                        f"{label} acceptance target {product!r} must contain exactly variants",
                        scope=scope,
                    )
                )
                continue
            variant_targets = target["variants"]
            if not isinstance(variant_targets, dict):
                issues.append(
                    _issue(
                        "env_acceptance_target_invalid",
                        f"{label} acceptance target {product!r} variants must be a mapping",
                        scope=scope,
                    )
                )
                continue
            found_variants = {str(variant) for variant in variant_targets}
            if found_variants != declared_variants:
                issues.append(
                    _issue(
                        "env_acceptance_variant_coverage_invalid",
                        f"{label} acceptance target {product!r} variants must cover "
                        f"exactly {sorted(declared_variants)}; found "
                        f"{sorted(found_variants)}",
                        scope=scope,
                    )
                )
            acceptance_targets: Iterable[tuple[Any, Any]] = variant_targets.items()
        else:
            acceptance_targets = ((None, target),)
        for variant, variant_target in acceptance_targets:
            target_label = repr(product) if variant is None else f"{product!r} variant {variant!r}"
            selected_spec = product_spec
            if variant is not None and isinstance(product_spec, Mapping):
                try:
                    selected_spec = resolve_product_variant_spec(
                        str(product),
                        product_spec,
                        product_variant=str(variant),
                    )
                except ValueError:
                    selected_spec = product_spec
            native_nav = selected_spec.get("native_nav") if isinstance(selected_spec, Mapping) else None
            selectable = native_nav.get("local_planners") if isinstance(native_nav, Mapping) else None
            declared_local_planners = (
                {str(planner) for planner in selectable} if isinstance(selectable, (list, tuple)) else set()
            )
            leaf_targets: Iterable[tuple[str | None, Any]] = ((None, variant_target),)
            if isinstance(variant_target, dict) and set(variant_target) == {"local_planners"}:
                local_planners = variant_target["local_planners"]
                if not isinstance(local_planners, dict) or not local_planners:
                    issues.append(
                        _issue(
                            "env_acceptance_target_invalid",
                            f"{label} acceptance target {target_label} local_planners must be a non-empty mapping",
                            scope=scope,
                        )
                    )
                    continue
                planner_names = tuple(local_planners)
                if any(not isinstance(name, str) or not name.strip() or name != name.strip() for name in planner_names):
                    issues.append(
                        _issue(
                            "env_acceptance_target_invalid",
                            f"{label} acceptance target {target_label} has invalid local-planner names",
                            scope=scope,
                        )
                    )
                    continue
                if set(planner_names) != declared_local_planners:
                    issues.append(
                        _issue(
                            "env_acceptance_target_invalid",
                            (
                                f"{label} acceptance target {target_label} local_planners "
                                "must match the Product declaration"
                            ),
                            scope=scope,
                        )
                    )
                    continue
                leaf_targets = local_planners.items()
            elif len(declared_local_planners) > 1:
                issues.append(
                    _issue(
                        "env_acceptance_target_invalid",
                        f"{label} acceptance target {target_label} must select local_planners",
                        scope=scope,
                    )
                )
                continue
            for local_planner, leaf_target in leaf_targets:
                leaf_label = (
                    target_label if local_planner is None else f"{target_label} local planner {local_planner!r}"
                )
                if not isinstance(leaf_target, dict) or set(leaf_target) != {
                    "runner",
                    "manifest",
                }:
                    issues.append(
                        _issue(
                            "env_acceptance_target_invalid",
                            f"{label} acceptance target {leaf_label} must contain exactly runner and manifest",
                            scope=scope,
                        )
                    )
                    continue
                if not any(not str(leaf_target.get(field) or "").strip() for field in ("runner", "manifest")):
                    continue
                issues.append(
                    _issue(
                        "env_acceptance_path_invalid",
                        f"{label} acceptance target {leaf_label} paths must be non-empty",
                        scope=scope,
                    )
                )
    return issues


def _validate_endpoint_contract(
    label: str,
    endpoint: dict[str, Any],
    *,
    topics: dict[str, Any],
    native_topics: tuple[str, ...],
    native_contract_required: bool,
    scope: str,
) -> list[RuntimeGraphIssue]:
    issues: list[RuntimeGraphIssue] = []
    declared = _endpoint_topics(endpoint)
    for topic in sorted(declared):
        if topic not in topics:
            issues.append(
                _issue(
                    "endpoint_contract_topic_missing",
                    f"{label} endpoint contract references undeclared topic {topic}",
                    scope=scope,
                )
            )
    real_equivalent = bool(endpoint.get("real_equivalent", False))
    runtime_class = str(endpoint.get("runtime_class") or "")
    data_plane = str(endpoint.get("data_plane") or "")
    if runtime_class == "host_simulation" and real_equivalent:
        issues.append(
            _issue(
                "host_simulation_cannot_be_real_equivalent",
                f"{label} endpoint contract is Host simulation but marked real-equivalent",
                scope=scope,
            )
        )
    if real_equivalent and data_plane != "native_dds":
        issues.append(
            _issue(
                "real_equivalent_requires_native_dds",
                f"{label} endpoint contract is real-equivalent but data_plane is {data_plane!r}",
                scope=scope,
            )
        )
    if native_contract_required:
        missing = sorted(set(native_topics) - declared)
        if missing:
            issues.append(
                _issue(
                    "native_endpoint_contract_missing",
                    f"{label} endpoint contract misses native topics: {', '.join(missing)}",
                    scope=scope,
                )
            )
    return issues


def _validate_native_contract_parity(graph: RuntimeGraph) -> list[RuntimeGraphIssue]:
    real = graph.envs.get("real")
    sim = graph.envs.get("sim")
    backends = sim.get("backends") if isinstance(sim, dict) else None
    mujoco = backends.get("mujoco") if isinstance(backends, dict) else None
    if not isinstance(real, dict) or not isinstance(mujoco, dict):
        return []

    native_topics = set(graph.native_contract_topics)
    endpoints = (
        ("real", _env_endpoint_contract(real)),
        ("sim", _env_endpoint_contract(mujoco)),
    )
    issues: list[RuntimeGraphIssue] = []
    for env_name, endpoint in endpoints:
        missing_topics = sorted(native_topics - _endpoint_topics(endpoint))
        if missing_topics:
            issues.append(
                _issue(
                    "native_endpoint_parity_missing",
                    f"{env_name} Env does not expose native contract topics: {', '.join(missing_topics)}",
                    scope=f"env:{env_name}",
                )
            )
    return issues


