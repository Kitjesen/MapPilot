# transport/ - Native Zenoh transport

`dds/profile.hpp` declares the named QoS profiles and `zenoh/bus.hpp` +
`zenoh/cdr.hpp` wrap the pure-Rust `lingtu_zenoh_bus` core (Zenoh 1.x + SHM +
OMG XCDR1) for C++17 services. Topic metadata and schemas remain owned by
[`message/`](../message/README.md).

This directory belongs to the adapter layer declared in
[`architecture_layers.yaml`](../../config/architecture_layers.yaml). It does
not own Product policy, process lifecycle, or navigation algorithms.
