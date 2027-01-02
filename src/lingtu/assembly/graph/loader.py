"""Load Runtime Graph YAML contracts."""

from __future__ import annotations

import copy
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from message.catalog import CATALOG_DIR, load_topics
from runtime.registry import register
from runtime.yaml_helpers import load_yaml

from .settings import load_settings

_ORIG_LOAD_TOPICS = load_topics
_TOPICS_CACHE: tuple[tuple[tuple[str, int, int], ...], dict[str, Any]] | None = None
_GRAPH_DIR_CACHE: dict[
    Path,
    tuple[tuple[tuple[str, int, int], ...], dict[str, dict[str, Any]], dict[str, dict[str, Any]]],
] = {}


def _yaml_dir_sig(dirs: tuple[Path, ...]) -> tuple[tuple[str, int, int], ...]:
    sig: list[tuple[str, int, int]] = []
    for directory in dirs:
        if not directory.exists():
            continue
        for file_path in sorted(directory.glob("*.yaml")):
            try:
                st = file_path.stat()
            except OSError:
                continue
            sig.append((str(file_path), st.st_mtime_ns, st.st_size))
    return tuple(sig)

SYSTEM_CONFIG_DIR = Path(__file__).resolve().parents[4] / "config" / "system"
PRODUCT_HOST_CAPABILITIES = frozenset(
    {
        "gateway",
        "conversation",
        "operator_motion",
        "navigation_skills",
        "goal_commands",
        "semantic",
        "semantic_planning",
        "inspection_evidence",
        "exploration_adapter",
    }
)
PRODUCT_HOST_FIELDS = frozenset(
    {
        "capabilities",
        "run_startup_checks",
        "detector",
        "encoder",
        "llm",
        "llm_model",
        "llm_base_url",
        "llm_api_key_env",
        "llm_timeout_sec",
        "default_classes",
        "person_text_model_path",
        "person_text_device",
        "person_appearance_model",
        "person_appearance_device",
        "person_appearance_cpu_threads",
        "person_appearance_min_similarity",
        "person_appearance_margin",
        "inspection_evidence_max_rgb_odom_skew_s",
        "map_artifact_gate_required",
        "visual_search",
        "allow_live_mapless",
        "approach_distance",
        "verification_timeout_s",
        "visual_search_timeout_s",
        "visual_search_recheck_s",
        "streaming_visual_search",
        "visual_search_prefetch_m",
        "fast_vision_url",
        "vla_policy_url",
        "agent_timeout_sec",
        "scout_enabled",
    }
)


@dataclass(frozen=True)
class RuntimeGraph:
    """In-memory view of the Runtime Graph contract files."""

    root: Path
    topics: dict[str, Any]
    products: dict[str, dict[str, Any]]
    envs: dict[str, dict[str, Any]]

    @property
    def topic_contracts(self) -> dict[str, dict[str, Any]]:
        topics = self.topics.get("topics", {})
        return topics if isinstance(topics, dict) else {}

    @property
    def native_contract_topics(self) -> tuple[str, ...]:
        topics = self.topics.get("native_contract_topics", ())
        if not isinstance(topics, list | tuple):
            return ()
        return tuple(str(topic) for topic in topics)


def load_runtime_graph(root: str | Path | None = None) -> RuntimeGraph:
    """Load Runtime Graph YAML files from *root* or the repo default."""
    global _TOPICS_CACHE

    graph_root = Path(root) if root is not None else SYSTEM_CONFIG_DIR
    if load_topics is _ORIG_LOAD_TOPICS:
        topics_sig = _yaml_dir_sig((CATALOG_DIR,))
        if _TOPICS_CACHE is not None and _TOPICS_CACHE[0] == topics_sig:
            topics = copy.deepcopy(_TOPICS_CACHE[1])
        else:
            entries = load_topics()
            topics_raw = {
                "schema_version": "lingtu.runtime_graph.topics.v2",
                "topics": {spec["topic"]: spec for spec in entries},
                "native_contract_topics": [
                    spec["topic"] for spec in entries if spec.get("native_contract") is True
                ],
            }
            _TOPICS_CACHE = (topics_sig, topics_raw)
            topics = copy.deepcopy(topics_raw)
    else:
        entries = load_topics()
        topics = {
            "schema_version": "lingtu.runtime_graph.topics.v2",
            "topics": {spec["topic"]: spec for spec in entries},
            "native_contract_topics": [
                spec["topic"] for spec in entries if spec.get("native_contract") is True
            ],
        }

    dir_sig = _yaml_dir_sig(
        (graph_root / "products", graph_root / "settings", graph_root / "envs")
    )
    cached_dirs = _GRAPH_DIR_CACHE.get(graph_root)
    if cached_dirs is not None and cached_dirs[0] == dir_sig:
        products = copy.deepcopy(cached_dirs[1])
        envs = copy.deepcopy(cached_dirs[2])
    else:
        products_raw = _load_named_dir(graph_root / "products")
        for product in products_raw.values():
            load_settings(product, graph_root / "settings")
            variants = product.get("variants")
            if isinstance(variants, Mapping):
                for variant in variants.values():
                    if isinstance(variant, dict):
                        load_settings(variant, graph_root / "settings")
        envs_raw = _load_named_dir(graph_root / "envs")
        _GRAPH_DIR_CACHE[graph_root] = (dir_sig, products_raw, envs_raw)
        products = copy.deepcopy(products_raw)
        envs = copy.deepcopy(envs_raw)

    return RuntimeGraph(
        root=graph_root,
        topics=topics,
        products=products,
        envs=envs,
    )


def resolve_product_variant_spec(
    product: str,
    spec: Mapping[str, Any],
    *,
    product_variant: str | None = None,
) -> dict[str, Any]:
    """Resolve one Product variant without changing the public Product name."""

    variants = spec.get("variants")
    if variants is None:
        if product_variant is not None:
            raise ValueError(f"Product {product!r} does not declare variants")
        return dict(spec)
    if not isinstance(variants, Mapping) or not variants:
        raise ValueError(f"Product {product!r} variants must be a non-empty mapping")

    default_variant = str(spec.get("default_variant") or "").strip()
    selected_variant = default_variant if product_variant is None else str(product_variant).strip()
    if not selected_variant or selected_variant not in variants:
        available = ", ".join(sorted(str(name) for name in variants))
        raise ValueError(f"Product {product!r} has no variant {selected_variant!r}; available: {available}")
    variant = variants[selected_variant]
    if not isinstance(variant, Mapping):
        raise ValueError(f"Product {product!r} variant {selected_variant!r} must be a mapping")

    resolved = {
        str(key): value for key, value in spec.items() if key not in {"default_variant", "product_variant", "variants"}
    }
    additions = {
        "topics_add": "topics",
        "capabilities_add": "capabilities",
        "processes_add": "processes",
        "optional_processes_add": "optional_processes",
    }
    resolved.update({str(key): value for key, value in variant.items() if key not in additions})
    for key, field in additions.items():
        if key not in variant:
            continue
        values = variant[key]
        if not isinstance(values, list):
            raise ValueError(f"Product {product!r} variant {selected_variant!r} {key} must be a list")
        extra = _names(values, owner=key) if values else ()
        base = _names(resolved[field], owner=field) if field in resolved else ()
        resolved[field] = list(dict.fromkeys((*base, *extra)))
    resolved["product_variant"] = selected_variant
    return resolved


def product_variant_names(spec: Mapping[str, Any]) -> tuple[str, ...]:
    """Return the declared Product variant names in deterministic order."""

    variants = spec.get("variants")
    if variants is None:
        return ()
    if not isinstance(variants, Mapping):
        return ()
    return tuple(sorted(str(name) for name in variants))


def _load_mapping(path: Path) -> dict[str, Any]:
    data = load_yaml(path, default={})
    return data if isinstance(data, dict) else {}


def _load_named_dir(path: Path) -> dict[str, dict[str, Any]]:
    items: dict[str, dict[str, Any]] = {}
    if not path.exists():
        return items
    for file_path in sorted(path.glob("*.yaml")):
        data = _load_mapping(file_path)
        name = str(data.get("name") or file_path.stem)
        data.setdefault("name", name)
        data.setdefault("_path", str(file_path))
        items[name] = data
    return items


def product_requirements(product: str, spec: Mapping[str, Any]) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Validate topics/capabilities of an already resolved Product; never select a variant."""
    return (
        _names(spec.get("topics"), owner=f"Product {product!r} topics"),
        _names(spec.get("capabilities"), owner=f"Product {product!r} capabilities"),
    )


def _names(value: Any, *, owner: str) -> tuple[str, ...]:
    if not isinstance(value, list | tuple):
        raise ValueError(f"{owner} must be a list")
    names = tuple(value)
    if (
        not names
        or any(not isinstance(name, str) or not name or name != name.strip() for name in names)
        or len(set(names)) != len(names)
    ):
        raise ValueError(f"{owner} contains invalid or duplicate names")
    return names


@register(
    "product_graph",
    "lingtu",
    description="Runtime Graph YAML loader for Gateway product capabilities",
)
class LingTuProductGraphProvider:
    """Registry adapter exposing Runtime Graph loading to L4 Gateway."""

    load_runtime_graph = staticmethod(load_runtime_graph)
    product_variant_names = staticmethod(product_variant_names)
