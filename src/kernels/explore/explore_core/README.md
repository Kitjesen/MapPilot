# `lingtu_explore_core_rs` (`src/kernels/explore/explore_core`)

Zero-dependency (`std`-only) Rust autonomous exploration compute kernel for LingTu.

## Boundary Contract

- **Crate type**: `rlib` (pure Rust, `#![forbid(unsafe_code)]`).

## Modules

1. `frontier.rs`: Grid coordinate conversion (`world_to_cell` with float-metadata boundary stability, `cell_to_world`), corner-safe Bresenham free line-of-sight (`has_free_line_of_sight`), 8-connected Dijkstra reachability flood fill, 4-connected unknown-adjacent frontier extraction, and 8-connected BFS clustering with deterministic SplitMix64 cluster IDs.
2. `keypose_graph.rs`: Incremental keypose topology graph with LOS loop-closure edge insertion, resource bounds (`max_nodes`, `max_edges`, `max_neighbor_links`), adjacency-list Dijkstra `shortest_path` / `route_home`, and transactional cloning.
3. `tare_policy.rs`: Transactional hierarchical TARE exploration policy (`TarePolicy`) covering live frontier and saved known-map exploration, FOV/LOS coverage tracking, deterministic reservoir viewpoint sampling, directed-target progress scoring, local/global TSP nearest-neighbor + 2-opt tour construction, and return-home routing.

## Primary Rust Consumers

- `src/kernels/nav/nav_rt` (`lingtu_explore_dds`, `navd`)
