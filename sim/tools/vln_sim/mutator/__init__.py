"""Unified 7-axis SceneMutator engine for pure-simulation VLN data generation."""

from sim.tools.vln_sim.mutator.base_worlds import (
    BUILTIN_WORLDS,
    LoadedBaseWorld,
    SpawnZone,
    extract_solid_footprints_xy,
    list_base_worlds,
    load_base_world,
)
from sim.tools.vln_sim.mutator.engine import SceneMutator, mutate_world
from sim.tools.vln_sim.mutator.ground import (
    GROUND_PRESETS,
    MAX_MICRO_TERRAIN_H_M,
    GroundMutationResult,
    GroundMutator,
)
from sim.tools.vln_sim.mutator.lighting_doors import (
    DOOR_STATES,
    LIGHTING_PRESETS,
    MAX_ACTIVE_LIGHTS,
    DoorGlassMutationResult,
    DoorGlassMutator,
    LightingMutationResult,
    LightingMutator,
    enforce_light_limit,
)
from sim.tools.vln_sim.mutator.obstacles import (
    OBSTACLE_CATALOG,
    ObstacleMutator,
    ObstacleTemplate,
    inject_adversarial_blockers,
    inject_crowd_actors,
    obstacle_radius_xy,
)

__all__ = [
    "BUILTIN_WORLDS",
    "DOOR_STATES",
    "GROUND_PRESETS",
    "LIGHTING_PRESETS",
    "MAX_ACTIVE_LIGHTS",
    "MAX_MICRO_TERRAIN_H_M",
    "OBSTACLE_CATALOG",
    "DoorGlassMutationResult",
    "DoorGlassMutator",
    "GroundMutationResult",
    "GroundMutator",
    "LightingMutationResult",
    "LightingMutator",
    "LoadedBaseWorld",
    "ObstacleMutator",
    "ObstacleTemplate",
    "SceneMutator",
    "SpawnZone",
    "enforce_light_limit",
    "extract_solid_footprints_xy",
    "inject_adversarial_blockers",
    "inject_crowd_actors",
    "list_base_worlds",
    "load_base_world",
    "mutate_world",
    "obstacle_radius_xy",
]
