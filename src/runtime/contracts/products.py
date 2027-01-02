"""Canonical operator Product name contracts shared across layers."""

from __future__ import annotations

from typing import Literal, cast

# Mirrors config/system/products/*.yaml so importing ProductName stays YAML-free.
ProductName = Literal[
    "explore",
    "map",
    "nav",
    "teleop",
    "teleop_avoid",
]

PRODUCT_NAMES: frozenset[str] = frozenset(
    {
        "explore",
        "map",
        "nav",
        "teleop",
        "teleop_avoid",
    }
)


def product_name(value: str) -> ProductName:
    """Validate and narrow one canonical Runtime Graph Product name."""

    if value not in PRODUCT_NAMES:
        raise ValueError(f"Unknown Product: {value}")
    return cast(ProductName, value)


__all__ = [
    "PRODUCT_NAMES",
    "ProductName",
    "product_name",
]
