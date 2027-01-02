"""Ensure isolated Gateway test runs have the built-in L6 plugin catalog installed."""

from __future__ import annotations

from lingtu.assembly.host.plugin_catalog import install_builtin_plugin_catalog

install_builtin_plugin_catalog()
