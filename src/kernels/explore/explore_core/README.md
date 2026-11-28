# `lingtu_explore_core_rs` (`src/kernels/explore/explore_core`)

Zero-dependency (`std`-only) Rust autonomous exploration compute kernel for LingTu.

## Boundary Contract

- **Boundary**: `c_abi` (`include/lingtu_explore_core.h`), conforming to `src/kernels/CONTRACT.md`.
- **Crate types**: `staticlib`, `rlib` (`lto = "thin"`, `codegen-units = 1`).
- **Safety**:
  - `#[forbid(unsafe_code)]` on all pure algorithm modules (`frontier.rs`, `keypose_graph.rs`, `tare_policy.rs`, `semantic_views.rs`).
  - Every `extern "C"` entrypoint validates pointers/capacities/overflow at entry and wraps execution in `std::panic::catch_unwind` so no Rust panic can unwind across FFI.
  - Exposes `lt_explore_core_abi_version`, 15 struct-size probes, opaque RAII handles, and thread-local `lt_explore_last_error`.

## Modules

1. `frontier.rs`: Grid coordinate conversion (`world_to_cell` with float-metadata boundary stability, `cell_to_world`), corner-safe Bresenham free line-of-sight (`has_free_line_of_sight`), 8-connected Dijkstra reachability flood fill, 4-connected unknown-adjacent frontier extraction, and 8-connected BFS clustering with deterministic SplitMix64 cluster IDs.
2. `keypose_graph.rs`: Incremental keypose topology graph with LOS loop-closure edge insertion, resource bounds (`max_nodes`, `max_edges`, `max_neighbor_links`), adjacency-list Dijkstra `shortest_path` / `route_home`, and transactional cloning.
3. `tare_policy.rs`: Transactional hierarchical TARE exploration policy (`TarePolicy` / `LtExploreTareHandle`) covering live frontier and saved known-map exploration, FOV/LOS coverage tracking, deterministic reservoir viewpoint sampling, directed-target progress scoring, local/global TSP nearest-neighbor + 2-opt tour construction, and return-home routing.
4. `semantic_views.rs`: Stateless read-only `ProposeSemanticViews` query with terrain height NaN isolation, directional camera FOV/LOS coverage projection (`CameraFovMatcher`), bounded circular-window in-place camera-turn search, and `TarePolicy` viewpoint ranking.

## C++ Consumers

- `src/explore/cpp/frontier.cpp`
- `src/explore/cpp/keypose_graph.cpp`
- `src/explore/cpp/tare_policy.cpp`
- `src/explore/cpp/semantic_views.cpp`
- Built via `src/explore/cpp/ExploreCoreRust.cmake` into `lingtu_explore_core`, `lingtu_explore_kernel` (nanobind), `lingtu_explore_dds`, and `navd`.
