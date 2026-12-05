# transport/ - Native Zenoh transport

`zenoh_client.py` wraps the pure-Rust `lingtu_zenoh_bus` `cdylib` (Zenoh 1.x +
SHM + OMG XCDR1) for Python diagnostics and control helpers. Native Rust
services use `lingtu_zenoh_bus` directly as an `rlib`. Topic metadata and
schemas remain owned by [`message/`](../message/README.md).

This directory belongs to the adapter layer declared in
[`architecture_layers.yaml`](../../config/architecture_layers.yaml). It does
not own Product policy, process lifecycle, or navigation algorithms.
