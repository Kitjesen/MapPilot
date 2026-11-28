use std::collections::{HashMap, VecDeque};

use crate::ffi::{
    put_raw, read_cells, LtMlsArtifactHandle, LtMlsCell, LtMlsGraphConfig, LtMlsGraphEdge,
    LtMlsGraphNode, LtMlsGraphOutput, LtMlsGraphSummary,
};
use crate::{build_graph, Edge, GraphConfig, Node, PlannerState, SurfaceCell, SurfaceGraph};

pub(crate) fn graph_output(graph: SurfaceGraph, output: &mut LtMlsGraphOutput) -> Result<(), ()> {
    let SurfaceGraph {
        nodes: graph_nodes,
        edges: graph_edges,
        corridor_pool,
    } = graph;
    let nodes: Vec<LtMlsGraphNode> = graph_nodes
        .into_iter()
        .map(|node| LtMlsGraphNode {
            id: node.id,
            x: node.cell.x,
            y: node.cell.y,
            z: node.cell.z,
        })
        .collect();
    let mut corridor = Vec::with_capacity(corridor_pool.len());
    let mut edges = Vec::with_capacity(graph_edges.len());
    for edge in graph_edges {
        let offset = u64::try_from(corridor.len()).map_err(|_| ())?;
        let start = edge.corridor_offset as usize;
        let end = start + edge.corridor_len as usize;
        corridor.extend(corridor_pool[start..end].iter().map(|cell| LtMlsCell {
            x: cell.x,
            y: cell.y,
            z: cell.z,
        }));
        let length = u64::try_from(corridor.len()).map_err(|_| ())? - offset;
        edges.push(LtMlsGraphEdge {
            id: crate::stable_graph::edge_id(edge.a, edge.b),
            from: edge.a,
            to: edge.b,
            cost: edge.cost,
            corridor_offset: offset,
            corridor_len: length,
        });
    }
    put_raw(
        nodes,
        &mut output.nodes_ptr,
        &mut output.nodes_len,
        &mut output.nodes_cap,
    )?;
    if put_raw(
        edges,
        &mut output.edges_ptr,
        &mut output.edges_len,
        &mut output.edges_cap,
    )
    .is_err()
    {
        unsafe { lt_mls_free_graph(output) };
        return Err(());
    }
    if put_raw(
        corridor,
        &mut output.corridor_ptr,
        &mut output.corridor_len,
        &mut output.corridor_cap,
    )
    .is_err()
    {
        unsafe { lt_mls_free_graph(output) };
        return Err(());
    }
    Ok(())
}

pub(crate) fn graph_component_count(graph: &SurfaceGraph) -> usize {
    let mut adjacency = vec![Vec::<usize>::new(); graph.nodes.len()];
    let indices: HashMap<u32, usize> = graph
        .nodes
        .iter()
        .enumerate()
        .map(|(index, node)| (node.id, index))
        .collect();
    for edge in &graph.edges {
        let Some(&a) = indices.get(&edge.a) else {
            continue;
        };
        let Some(&b) = indices.get(&edge.b) else {
            continue;
        };
        adjacency[a].push(b);
        adjacency[b].push(a);
    }
    let mut visited = vec![false; graph.nodes.len()];
    let mut components = 0;
    for seed in 0..graph.nodes.len() {
        if visited[seed] {
            continue;
        }
        components += 1;
        let mut queue = VecDeque::from([seed]);
        visited[seed] = true;
        while let Some(node) = queue.pop_front() {
            for &next in &adjacency[node] {
                if !visited[next] {
                    visited[next] = true;
                    queue.push_back(next);
                }
            }
        }
    }
    components
}

unsafe fn read_graph(
    nodes: *const LtMlsGraphNode,
    nodes_len: u64,
    edges: *const LtMlsGraphEdge,
    edges_len: u64,
    corridor: *const LtMlsCell,
    corridor_len: u64,
) -> Result<SurfaceGraph, i32> {
    if (nodes_len > 0 && nodes.is_null())
        || (edges_len > 0 && edges.is_null())
        || (corridor_len > 0 && corridor.is_null())
    {
        return Err(-1);
    }
    let nodes_len = usize::try_from(nodes_len).map_err(|_| -3)?;
    let edges_len = usize::try_from(edges_len).map_err(|_| -3)?;
    let corridor_len = usize::try_from(corridor_len).map_err(|_| -3)?;
    let mut node_ids = std::collections::HashSet::with_capacity(nodes_len);
    let mut graph_nodes = Vec::with_capacity(nodes_len);
    let node_values = if nodes_len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(nodes, nodes_len)
    };
    for node in node_values {
        if !node_ids.insert(node.id) {
            return Err(-2);
        }
        graph_nodes.push(Node {
            id: node.id,
            cell: SurfaceCell::new(node.x, node.y, node.z),
        });
    }
    let corridor_values = if corridor_len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(corridor, corridor_len)
    };
    let mut graph_edges = Vec::with_capacity(edges_len);
    let mut corridor_pool = Vec::with_capacity(corridor_values.len());
    let edge_values = if edges_len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(edges, edges_len)
    };
    for edge in edge_values {
        let end = edge
            .corridor_offset
            .checked_add(edge.corridor_len)
            .ok_or(-2)?;
        let end = usize::try_from(end).map_err(|_| -3)?;
        let start = usize::try_from(edge.corridor_offset).map_err(|_| -3)?;
        if end > corridor_values.len()
            || start >= end
            || edge.from == edge.to
            || !node_ids.contains(&edge.from)
            || !node_ids.contains(&edge.to)
            || !edge.cost.is_finite()
            || edge.cost <= 0.0
        {
            return Err(-2);
        }
        let expected_id = crate::stable_graph::edge_id(edge.from, edge.to);
        if edge.id != 0 && edge.id != expected_id {
            return Err(-2);
        }
        let pool_offset = u32::try_from(corridor_pool.len()).map_err(|_| -3)?;
        let pool_len = u32::try_from(end - start).map_err(|_| -3)?;
        corridor_pool.extend(
            corridor_values[start..end]
                .iter()
                .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z)),
        );
        graph_edges.push(Edge {
            a: edge.from,
            b: edge.to,
            cost: edge.cost,
            corridor_offset: pool_offset,
            corridor_len: pool_len,
        });
    }
    Ok(SurfaceGraph {
        nodes: graph_nodes,
        edges: graph_edges,
        corridor_pool,
    })
}

#[no_mangle]
#[allow(clippy::too_many_arguments)]
/// # Safety
///
/// All input buffers must remain readable for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_create_from_graph(
    observed: *const LtMlsCell,
    observed_len: u64,
    inferred: *const LtMlsCell,
    inferred_len: u64,
    nodes: *const LtMlsGraphNode,
    nodes_len: u64,
    edges: *const LtMlsGraphEdge,
    edges_len: u64,
    corridor: *const LtMlsCell,
    corridor_len: u64,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let observed = read_cells(observed, observed_len)?;
        let inferred = read_cells(inferred, inferred_len)?;
        let graph = read_graph(nodes, nodes_len, edges, edges_len, corridor, corridor_len)?;
        let graph_config = *graph_config;
        if graph_config.node_spacing_cells < 1 || graph_config.max_link_cells < 1 {
            return Err(-2);
        }
        let graph_config = GraphConfig {
            node_spacing_cells: graph_config.node_spacing_cells,
            max_link_cells: graph_config.max_link_cells,
            wall_clearance_cells: graph_config.wall_clearance_cells,
            wall_buffer_cells: graph_config.wall_buffer_cells,
            wall_buffer_weight: graph_config.wall_buffer_weight,
            step_penalty_weight: graph_config.step_penalty_weight,
            max_slope: graph_config.max_slope,
            max_step_cells: graph_config.max_step_cells,
            horizontal_hop_cells: graph_config.horizontal_hop_cells,
        };
        let state = PlannerState::from_graph(observed, inferred, graph, graph_config);
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `output` must be valid pointers. The returned graph is owned by
/// the caller and must be released with `lt_mls_free_graph`.
pub unsafe extern "C" fn lt_mls_artifact_graph(
    handle: *const LtMlsArtifactHandle,
    output: *mut LtMlsGraphOutput,
) -> i32 {
    if handle.is_null() || output.is_null() {
        return -1;
    }
    *output = LtMlsGraphOutput::default();
    let graph = &*handle;
    match graph_output(graph.state.artifact().graph.clone(), &mut *output) {
        Ok(()) => 0,
        Err(()) => -3,
    }
}

#[no_mangle]
/// # Safety
///
/// `surfaces` must point to `surface_len` readable cells. `config` and
/// `summary` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_build_graph_summary(
    surfaces: *const LtMlsCell,
    surface_len: u64,
    config: *const LtMlsGraphConfig,
    summary: *mut LtMlsGraphSummary,
) -> i32 {
    if surfaces.is_null() || config.is_null() || summary.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let config = *config;
        if config.node_spacing_cells < 1 || config.max_link_cells < 1 {
            return Err(-2);
        }
        let len = usize::try_from(surface_len).map_err(|_| -3)?;
        let input = std::slice::from_raw_parts(surfaces, len);
        let cells: Vec<SurfaceCell> = input
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let graph = build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: config.node_spacing_cells,
                max_link_cells: config.max_link_cells,
                wall_clearance_cells: config.wall_clearance_cells,
                wall_buffer_cells: config.wall_buffer_cells,
                wall_buffer_weight: config.wall_buffer_weight,
                step_penalty_weight: config.step_penalty_weight,
                max_slope: config.max_slope,
                max_step_cells: config.max_step_cells,
                horizontal_hop_cells: config.horizontal_hop_cells,
            },
        );
        let mut adjacency = vec![Vec::<u32>::new(); graph.nodes.len()];
        let mut corridor_cells = 0_u64;
        let mut max_corridor_cells = 0_u64;
        for edge in &graph.edges {
            adjacency[edge.a as usize].push(edge.b);
            adjacency[edge.b as usize].push(edge.a);
            let length = u64::from(edge.corridor_len);
            corridor_cells = corridor_cells.checked_add(length).ok_or(-3)?;
            max_corridor_cells = max_corridor_cells.max(length);
        }
        let mut visited = vec![false; graph.nodes.len()];
        let mut component_count = 0_u64;
        for seed in 0..graph.nodes.len() {
            if visited[seed] {
                continue;
            }
            component_count += 1;
            let mut queue = VecDeque::from([seed]);
            visited[seed] = true;
            while let Some(node) = queue.pop_front() {
                for &next in &adjacency[node] {
                    let next = next as usize;
                    if !visited[next] {
                        visited[next] = true;
                        queue.push_back(next);
                    }
                }
            }
        }
        *summary = LtMlsGraphSummary {
            node_count: u64::try_from(graph.nodes.len()).map_err(|_| -3)?,
            edge_count: u64::try_from(graph.edges.len()).map_err(|_| -3)?,
            component_count,
            corridor_cells,
            max_corridor_cells,
        };
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `surfaces` must point to `surface_len` readable cells. `config` and
/// `output` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_build_graph(
    surfaces: *const LtMlsCell,
    surface_len: u64,
    config: *const LtMlsGraphConfig,
    output: *mut LtMlsGraphOutput,
) -> i32 {
    if (surface_len > 0 && surfaces.is_null()) || config.is_null() || output.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let config = *config;
        if config.node_spacing_cells < 1 || config.max_link_cells < 1 {
            return Err(-2);
        }
        let len = usize::try_from(surface_len).map_err(|_| -3)?;
        let input = if len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(surfaces, len)
        };
        let cells: Vec<SurfaceCell> = input
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let graph = build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: config.node_spacing_cells,
                max_link_cells: config.max_link_cells,
                wall_clearance_cells: config.wall_clearance_cells,
                wall_buffer_cells: config.wall_buffer_cells,
                wall_buffer_weight: config.wall_buffer_weight,
                step_penalty_weight: config.step_penalty_weight,
                max_slope: config.max_slope,
                max_step_cells: config.max_step_cells,
                horizontal_hop_cells: config.horizontal_hop_cells,
            },
        );
        let output = &mut *output;
        *output = LtMlsGraphOutput::default();
        graph_output(graph, output).map_err(|_| -3)?;
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `output` must be a graph returned by `lt_mls_build_graph` and must not be
/// freed more than once.
pub unsafe extern "C" fn lt_mls_free_graph(output: *mut LtMlsGraphOutput) {
    if output.is_null() {
        return;
    }
    let output = &mut *output;
    if !output.nodes_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            output.nodes_ptr,
            output.nodes_len as usize,
            output.nodes_cap as usize,
        );
    }
    if !output.edges_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            output.edges_ptr,
            output.edges_len as usize,
            output.edges_cap as usize,
        );
    }
    if !output.corridor_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            output.corridor_ptr,
            output.corridor_len as usize,
            output.corridor_cap as usize,
        );
    }
    *output = LtMlsGraphOutput::default();
}
