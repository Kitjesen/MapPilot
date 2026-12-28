"""Load the message-owned topic catalogue for generation and runtime wiring."""

import os
from pathlib import Path
from typing import Any

import yaml

CATALOG_DIR = Path(__file__).resolve().with_name("topics")
_YAML_LOADER = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
_TOPICS_CACHE: tuple[
    tuple[Path, tuple[tuple[Path, int, int], ...]],
    tuple[dict[str, Any], ...],
] | None = None


def load_topics() -> list[dict[str, Any]]:
    """Load and validate every domain catalogue in stable order."""
    global _TOPICS_CACHE

    catalog_dir = CATALOG_DIR
    yaml_paths = sorted(catalog_dir.glob("*.yaml"))
    signature = (
        catalog_dir,
        tuple((p, (st := os.stat(p)).st_mtime_ns, st.st_size) for p in yaml_paths),
    )
    if _TOPICS_CACHE is not None and _TOPICS_CACHE[0] == signature:
        return [dict(item) for item in _TOPICS_CACHE[1]]

    topics: list[dict[str, Any]] = []
    names: set[str] = set()
    paths: set[str] = set()
    for path in yaml_paths:
        data = yaml.load(path.read_text(encoding="utf-8"), Loader=_YAML_LOADER) or {}
        for name, raw in (data.get("topics") or {}).items():
            spec = {"name": str(name), **dict(raw)}
            topic = str(spec.get("topic") or "")
            if not topic.startswith("/"):
                raise ValueError(f"{path}: {name} has invalid topic {topic!r}")
            if name in names or topic in paths:
                raise ValueError(f"{path}: duplicate topic {name!r} / {topic!r}")
            transport = str(spec.get("transport") or "dds")
            if transport == "dds":
                for field in ("dds_topic", "message_type", "qos_profile", "cpp_name"):
                    if not spec.get(field):
                        raise ValueError(f"{path}: {name} is missing {field}")
            elif transport != "local":
                raise ValueError(f"{path}: {name} has invalid transport {transport!r}")
            names.add(str(name))
            paths.add(topic)
            topics.append(spec)
    if not topics:
        raise ValueError(f"no topics found in {catalog_dir}")
    ordered = tuple(sorted(topics, key=lambda item: item["name"]))
    _TOPICS_CACHE = (signature, ordered)
    return [dict(item) for item in ordered]
