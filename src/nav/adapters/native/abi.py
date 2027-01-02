"""Backward-compatible module alias for ``transport.native_client``."""

import sys as _sys

import transport.native_client as _native_client

_sys.modules[__name__] = _native_client
