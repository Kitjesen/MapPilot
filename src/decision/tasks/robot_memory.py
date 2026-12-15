"""Durable robot memory layers exposed through the conversation tool boundary."""

import os


def robot_owner() -> str:
    return os.environ.get("LINGTU_ROBOT_ID") or os.environ.get("DOSO_DEVICE_ID") or "default"


MEMORY_LAYERS = ("operator", "spatial", "episodic", "procedural", "working")
BOT_MEMORY_LAYERS = ("operator", "procedural", "working")
ROBOT_MEMORY_LAYERS = ("spatial", "episodic")

_SIGHTING = {
    "snapshot_id": {"type": "string", "description": "With site, reference one direct detection from query_memory."},
    "site": {"type": "string", "description": "Exact subject in that photo. A review alone is not a sighting."},
}
_IDENTITY = {
    "type": "string", "enum": ["same", "different"],
    "description": "Only an explicit operator judgment about the two selected detections. Never infer it from similarity.",
}
_VISUAL_PARAMS = {
    "identity_relation": _IDENTITY,
    **_SIGHTING,
    "other_snapshot_id": {"type": "string", "description": "Optional second photo cited by the operator."},
    "other_site": {"type": "string", "description": "Exact subject in the second photo. Use only with other_snapshot_id."},
}

ROBOT_MEMORY_TOOLS: list[dict] = [
    {"type": "function", "function": {
        "name": "read_robot_memory",
        "description": "Read durable robot memory by layer or text query. Layers are operator (profile), spatial, episodic, procedural and working. This is read-only; do not treat memories as current sensor truth or motion permission.",
        "parameters": {"type": "object", "properties": {
            "layer": {"type": "string", "enum": list(MEMORY_LAYERS)},
            "domain": {"type": "string", "enum": ["bot", "robot"]},
            "owner_id": {"type": "string", "maxLength": 120},
            **_SIGHTING,
            "query": {"type": "string", "maxLength": 200},
            "limit": {"type": "integer", "minimum": 1, "maximum": 50}},
            "additionalProperties": False},
    }},
    {"type": "function", "writes": True, "function": {
        "name": "remember_robot_memory",
        "description": "Save one robot memory only when the operator explicitly asks to remember it. Provide the layer and provenance. Never store credentials, motion authorization, or an unverified observation as fact. Working memories should use a short TTL.",
        "parameters": {"type": "object", "properties": {
            "layer": {"type": "string", "enum": list(MEMORY_LAYERS)},
            "domain": {"type": "string", "enum": ["bot", "robot"]},
            "owner_id": {"type": "string", "maxLength": 120},
            **_VISUAL_PARAMS,
            "content": {"type": "string", "minLength": 1, "maxLength": 2000},
            "source": {"type": "string", "maxLength": 200},
            "confidence": {"type": "number", "minimum": 0, "maximum": 1},
            "ttl_seconds": {"type": "integer", "minimum": 60, "maximum": 31536000}},
            "required": ["layer", "content"], "additionalProperties": False},
    }},
    {"type": "function", "writes": True, "function": {
        "name": "update_robot_memory",
        "description": "Update one robot memory after reading it first. Supply the exact memory ID and old content to prevent overwriting a concurrent change.",
        "parameters": {"type": "object", "properties": {
            "memory_id": {"type": "string"},
            "old_content": {"type": "string"},
            "domain": {"type": "string", "enum": ["bot", "robot"]},
            "owner_id": {"type": "string", "maxLength": 120},
            "identity_relation": _IDENTITY,
            "content": {"type": "string", "minLength": 1, "maxLength": 2000},
            "source": {"type": "string", "maxLength": 200},
            "confidence": {"type": "number", "minimum": 0, "maximum": 1},
            "ttl_seconds": {"type": "integer", "minimum": 60, "maximum": 31536000}},
            "required": ["memory_id", "old_content", "content"], "additionalProperties": False},
    }},
    {"type": "function", "writes": True, "function": {
        "name": "forget_robot_memory",
        "description": "Forget one robot memory only after reading it and receiving an explicit operator request. This removes the memory record but does not rewrite conversation history or inspection evidence.",
        "parameters": {"type": "object", "properties": {
            "memory_id": {"type": "string"},
            "old_content": {"type": "string"},
            "domain": {"type": "string", "enum": ["bot", "robot"]},
            "owner_id": {"type": "string", "maxLength": 120}},
            "required": ["memory_id", "old_content"], "additionalProperties": False},
    }},
]

# Visual references belong to robot observations, never a Bot's profile.
def _bot_alias(tool: dict) -> dict:
    spec = tool["function"]
    schema = spec["parameters"]
    properties = {k: v for k, v in schema["properties"].items() if k not in _VISUAL_PARAMS}
    return {**tool, "function": {**spec,
        "name": spec["name"].replace("_robot_memory", "_bot_memory"),
        "description": spec["description"].replace("robot memory", "Bot memory").replace("robot_memory", "bot_memory"),
        "parameters": {**schema, "properties": properties},
    }}


BOT_MEMORY_TOOLS = [_bot_alias(tool) for tool in ROBOT_MEMORY_TOOLS]
