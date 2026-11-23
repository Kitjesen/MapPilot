"""Load runtime route contracts."""

from __future__ import annotations

from message.catalog import load_topics

from .model import RouteContract, RouteSpec, TopicContract
from .routes import route_preset


def load_route(name: str = "robot") -> RouteSpec:
    """Load a built-in route preset."""

    return route_preset(name)


def load_route_contract(
    route: str | RouteSpec = "robot",
    *,
    name: str = "runtime",
) -> RouteContract:
    """Load the runtime topic contract with one route selected.

    The canonical topic ownership source is the message catalogue.
    """

    entries = load_topics()
    route_spec = load_route(route) if isinstance(route, str) else route
    topics = {spec["topic"]: TopicContract.from_mapping(spec["topic"], spec) for spec in entries}
    return RouteContract(
        name=name,
        topics=topics,
        route=route_spec,
        native_contract_topics=tuple(spec["topic"] for spec in entries if spec.get("native_contract") is True),
    )
