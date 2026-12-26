"""Configuration schema and constants for the DisasterWorld-style scene generator."""
from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Literal

DisasterType = Literal["earthquake", "fire", "hurricane", "tornado"]
LocalityType = Literal["urban", "suburban"]
TerrainType = Literal["flat", "gentle", "rolling", "hilly"]
OccupancyPeriod = Literal["day", "night"]

DAMAGE_LABELS = (
    "None",
    "Light",
    "Moderate",
    "Heavy",
    "Severe",
    "Destroyed",
)

DAMAGE_COLORS_HEX = (
    "#b8c0cc",  # 0 None
    "#f4de7a",  # 1 Light
    "#f2a649",  # 2 Moderate
    "#e05a33",  # 3 Heavy
    "#a81d2a",  # 4 Severe
    "#59101a",  # 5 Destroyed
)


@dataclass(frozen=True)
class SceneConfig:
    """Declarative specification matching DisasterWorld's configs/scene.json."""

    disaster: DisasterType = "earthquake"
    locality: LocalityType = "urban"
    level: int = 3  # 0=intact, 1=low, 2=medium, 3=high
    size_m: float = 1000.0
    terrain: TerrainType = "gentle"
    seed: int = 20261224
    terrain_seed: int = 101
    power_seed: int = 202
    occupancy_period: OccupancyPeriod = "day"
    survivor_count: int = 48
    variant_count: int = 5
    secondary_fire: bool = True
    wind_deg: float = 32.0
    physics_core_radius_m: float = 145.0
    physics_frames: int = 48

    def world_slug(self) -> str:
        suffix = "_fire" if (self.disaster == "earthquake" and self.secondary_fire) else ""
        return f"disaster_{self.locality}_{self.disaster}{suffix}_l{self.level}"

    def to_dict(self) -> dict:
        return asdict(self)
