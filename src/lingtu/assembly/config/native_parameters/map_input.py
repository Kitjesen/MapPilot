"""Map input freshness parameters."""

from .schema import ParameterSpec

MAP_INPUT_SPECS: tuple[ParameterSpec, ...] = (
    ParameterSpec(
        "map_input.max_age_s",
        "LINGTU_NAV_SEGMENT_MAP_MAX_AGE_S",
        float,
        0.02,
        10.0,
    ),
)
