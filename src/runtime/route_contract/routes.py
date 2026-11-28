"""Built-in route presets."""

from __future__ import annotations

from collections.abc import Callable

from message.catalog import load_topics

from .model import RouteBackend, RouteSpec


def robot() -> RouteSpec:
    """Physical robot route using typed DDS at native service boundaries."""

    bindings = {
        spec["topic"]: ({"single_writer": True} if spec.get("single_writer_per_product") else {})
        for spec in load_topics()
        if spec.get("transport") == RouteBackend.DDS.value
    }

    return RouteSpec(
        name="robot",
        description="Physical robot route. Native service boundaries use typed DDS.",
        default=RouteBackend.LOCAL.value,
        routes={topic: RouteBackend.DDS.value for topic in bindings},
        bindings={
            RouteBackend.DDS.value: bindings,
        },
    )


def sim() -> RouteSpec:
    """In-process simulation route."""

    return RouteSpec(
        name="sim",
        description=(
            "In-process simulation route. Module ports use local callback delivery unless explicitly overridden."
        ),
        default=RouteBackend.LOCAL.value,
    )


ROUTE_PRESETS: dict[str, Callable[[], RouteSpec]] = {
    "robot": robot,
    "sim": sim,
}


def route_preset(name: str) -> RouteSpec:
    """Return one built-in route preset by name."""

    key = str(name).strip().lower()
    try:
        factory = ROUTE_PRESETS[key]
    except KeyError as exc:
        available = ", ".join(sorted(ROUTE_PRESETS))
        raise KeyError(f"Unknown route preset {key!r}; available: {available}") from exc
    return factory()
