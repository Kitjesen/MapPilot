use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::frontier::{
    has_free_line_of_sight, has_free_line_of_sight_cells, world_to_cell, GridView, LtExplorePose2D,
};
use crate::surface3d::{LtExplorePose3D, SAME_FLOOR_DZ_M};

// Tighter than TARE's 1.0 m vertical gate so stacked 1.5-1.8 m floors never short-circuit.
pub const KEYPOSE_FLOOR_DZ_M: f64 = 0.60;
// Allow gentle continuous outdoor slopes (~8.5 deg across a 6 m span -> <= 1.5 m) while
// blocking stacked-floor vertical jumps directly above or below the robot.
const KEYPOSE_SLOPE_GRADE_MAX: f64 = 0.15;
const KEYPOSE_STACKED_FLOOR_XY_M: f64 = 1.5;
const KEYPOSE_STACKED_FLOOR_DZ_M: f64 = 1.2;
const VERTICAL_COST_WEIGHT: f64 = 1.5;
const CROSS_FLOOR_ELEV_BAND_M: f64 = 0.15;
const CROSS_FLOOR_DZ_WEIGHT: f64 = 6.0;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtExploreKeyposeConfig {
    pub min_node_distance_m: f64,
    pub connect_distance_m: f64,
    pub max_nodes: usize,
    pub max_edges: usize,
    pub max_neighbor_links: usize,
}

impl Default for LtExploreKeyposeConfig {
    fn default() -> Self {
        Self {
            min_node_distance_m: 0.75,
            connect_distance_m: 6.0,
            max_nodes: 4096,
            max_edges: 32768,
            max_neighbor_links: 6,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtExploreKeyposeStats {
    pub nodes: usize,
    pub edges: usize,
}

#[derive(Clone, Copy, Debug)]
struct Node {
    _id: u64,
    pose: LtExplorePose2D,
    z: f64,
    ground_z: f64,
    _generation: u64,
}

impl Node {
    #[inline]
    fn pose_3d(&self) -> LtExplorePose3D {
        LtExplorePose3D {
            x: self.pose.x,
            y: self.pose.y,
            z: self.z,
            yaw: self.pose.yaw,
        }
    }

    #[inline]
    fn ground_pose_3d(&self) -> LtExplorePose3D {
        LtExplorePose3D {
            x: self.pose.x,
            y: self.pose.y,
            z: self.ground_z,
            yaw: self.pose.yaw,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct AdjEdge {
    to: usize,
    cost_m: f64,
}

#[derive(Clone, Debug)]
pub struct KeyposeGraph {
    config: LtExploreKeyposeConfig,
    nodes: Vec<Node>,
    adj: Vec<Vec<AdjEdge>>,
    edge_count: usize,
    next_node_id: u64,
}

#[inline]
fn pose_distance(lhs: LtExplorePose2D, rhs: LtExplorePose2D) -> f64 {
    (lhs.x - rhs.x).hypot(lhs.y - rhs.y)
}

#[inline]
fn pose_dist_3d(lhs: LtExplorePose3D, rhs: LtExplorePose3D) -> f64 {
    (lhs.x - rhs.x).hypot(lhs.y - rhs.y).hypot(lhs.z - rhs.z)
}

// Weighted 3D travel cost inspired by EPIC (dist + vertical climb weight).
#[inline]
fn edge_cost_3d(lhs: LtExplorePose3D, rhs: LtExplorePose3D) -> f64 {
    let dz = (lhs.z - rhs.z).abs();
    pose_dist_3d(lhs, rhs) + VERTICAL_COST_WEIGHT * dz
}

#[inline]
fn finite_pose(pose: LtExplorePose2D) -> bool {
    pose.x.is_finite() && pose.y.is_finite() && pose.yaw.is_finite()
}

#[inline]
fn finite_pose_3d(pose: LtExplorePose3D) -> bool {
    pose.x.is_finite() && pose.y.is_finite() && pose.z.is_finite() && pose.yaw.is_finite()
}

#[derive(Clone, Copy)]
struct AStarEntry {
    f_bits: u64,
    g: f64,
    node: usize,
}

impl PartialEq for AStarEntry {
    fn eq(&self, other: &Self) -> bool {
        self.f_bits == other.f_bits && self.node == other.node
    }
}

impl Eq for AStarEntry {}

impl PartialOrd for AStarEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for AStarEntry {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f_bits
            .cmp(&self.f_bits)
            .then_with(|| other.node.cmp(&self.node))
    }
}

std::thread_local! {
    static TLS_KP_SCRATCH: std::cell::RefCell<(Vec<(f64, usize)>, Vec<(f64, usize)>)> =
        const { std::cell::RefCell::new((Vec::new(), Vec::new())) };
}

impl KeyposeGraph {
    pub fn validate_config(config: &LtExploreKeyposeConfig) -> Result<(), &'static str> {
        if !(config.min_node_distance_m > 0.0)
            || !(config.connect_distance_m >= config.min_node_distance_m)
            || config.max_nodes < 2
            || config.max_edges < 1
            || config.max_neighbor_links == 0
        {
            return Err("invalid keypose graph configuration");
        }
        Ok(())
    }

    pub fn new(config: LtExploreKeyposeConfig) -> Result<Self, &'static str> {
        Self::validate_config(&config)?;
        Ok(Self {
            config,
            nodes: Vec::new(),
            adj: Vec::new(),
            edge_count: 0,
            next_node_id: 1,
        })
    }

    pub fn config(&self) -> LtExploreKeyposeConfig {
        self.config
    }

    #[inline]
    pub(crate) fn would_add_node(&self, robot: LtExplorePose2D) -> bool {
        self.nodes.is_empty()
            || pose_distance(self.nodes[self.nodes.len() - 1].pose, robot)
                >= self.config.min_node_distance_m
    }

    #[inline]
    pub(crate) fn would_add_node_3d(&self, robot: LtExplorePose3D) -> bool {
        self.nodes.is_empty()
            || pose_dist_3d(self.nodes[self.nodes.len() - 1].pose_3d(), robot)
                >= self.config.min_node_distance_m
    }

    pub fn reset(&mut self) {
        self.nodes.clear();
        self.adj.clear();
        self.edge_count = 0;
        self.next_node_id = 1;
    }

    #[inline]
    fn has_edge(&self, from: usize, to: usize) -> bool {
        self.adj[from].iter().any(|edge| edge.to == to)
    }

    fn add_edge(&mut self, from: usize, to: usize, cost_m: f64) -> Result<(), &'static str> {
        if from == to
            || from >= self.nodes.len()
            || to >= self.nodes.len()
            || !cost_m.is_finite()
            || cost_m <= 0.0
        {
            return Err("invalid_keypose_edge");
        }
        if self.has_edge(from, to) {
            return Ok(());
        }
        if self.edge_count >= self.config.max_edges {
            return Err("resource_limit_keypose_edges");
        }
        self.adj[from].push(AdjEdge { to, cost_m });
        self.adj[to].push(AdjEdge { to: from, cost_m });
        self.edge_count += 1;
        Ok(())
    }

    pub fn update<F>(
        &mut self,
        robot: LtExplorePose2D,
        grid: &GridView<'_>,
        generation: u64,
        cancel: &mut F,
    ) -> Result<(), &'static str>
    where
        F: FnMut() -> bool,
    {
        if !finite_pose(robot) || generation == 0 {
            return Err("invalid_keypose_input");
        }
        if cancel() {
            return Err("cancelled");
        }
        if self.nodes.is_empty() {
            let id = self.next_node_id;
            self.next_node_id += 1;
            self.nodes.push(Node {
                _id: id,
                pose: robot,
                z: 0.0,
                ground_z: 0.0,
                _generation: generation,
            });
            self.adj.push(Vec::new());
            return Ok(());
        }
        if pose_distance(self.nodes[self.nodes.len() - 1].pose, robot)
            < self.config.min_node_distance_m
        {
            return Ok(());
        }
        if self.nodes.len() >= self.config.max_nodes {
            return Err("resource_limit_keypose_nodes");
        }
        if self.edge_count >= self.config.max_edges {
            return Err("resource_limit_keypose_edges");
        }

        let previous = self.nodes.len() - 1;
        // Reserve 1 backbone edge per remaining node slot (including this node) so optional
        // proximity cross-links never exhaust `max_edges` and prematurely abort long runs.
        let remaining_edges = self.config.max_edges - self.edge_count;
        let backbone_reserve = self.config.max_nodes.saturating_sub(self.nodes.len());
        let optional_limit = self
            .config
            .max_neighbor_links
            .min(remaining_edges.saturating_sub(backbone_reserve));

        let mut nearby_stack = [(0.0f64, 0usize); 16];
        let mut nearby_len = 0usize;
        let mut nearby_overflow: Vec<(f64, usize)> = Vec::new();
        if optional_limit > 0 {
            if let Some(robot_cell) = world_to_cell(grid, robot.x, robot.y) {
                if grid.is_free(robot_cell.row, robot_cell.col) {
                    let connect_sq = self.config.connect_distance_m * self.config.connect_distance_m;
                    let fill_res = TLS_KP_SCRATCH.with(|cell| -> Result<(), &'static str> {
                        let mut guard = cell.borrow_mut();
                        let cands = &mut guard.0;
                        cands.clear();
                        for (index, node) in self.nodes.iter().enumerate() {
                            if index == previous {
                                continue;
                            }
                            let dx = node.pose.x - robot.x;
                            let dy = node.pose.y - robot.y;
                            let dist_sq = dx * dx + dy * dy;
                            if dist_sq <= 1e-12 || dist_sq > connect_sq {
                                continue;
                            }
                            cands.push((dist_sq, index));
                            if (index & 255) == 0 && cancel() {
                                return Err("cancelled");
                            }
                        }
                        // Sort by squared distance first; compute `sqrt` + Bresenham LOS only until `optional_limit` links.
                        cands.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
                        for &(dist_sq, index) in cands.iter() {
                            let distance = dist_sq.sqrt();
                            if distance <= 1e-6 || distance > self.config.connect_distance_m {
                                continue;
                            }
                            if let Some(node_cell) =
                                world_to_cell(grid, self.nodes[index].pose.x, self.nodes[index].pose.y)
                            {
                                if has_free_line_of_sight_cells(grid, node_cell, robot_cell) {
                                    if nearby_len < nearby_stack.len() {
                                        nearby_stack[nearby_len] = (distance, index);
                                    } else {
                                        nearby_overflow.push((distance, index));
                                    }
                                    nearby_len += 1;
                                    if nearby_len >= optional_limit {
                                        break;
                                    }
                                }
                            }
                        }
                        Ok(())
                    });
                    fill_res?;
                }
            }
        }

        let id = self.next_node_id;
        self.next_node_id += 1;
        self.nodes.push(Node {
            _id: id,
            pose: robot,
            z: 0.0,
            ground_z: 0.0,
            _generation: generation,
        });
        self.adj
            .push(Vec::with_capacity(self.config.max_neighbor_links + 2));
        let current = self.nodes.len() - 1;

        let prev_dist = pose_distance(self.nodes[previous].pose, robot);
        self.add_edge(previous, current, prev_dist)?;
        let stack_n = nearby_len.min(nearby_stack.len());
        for &(dist, neighbor) in &nearby_stack[..stack_n] {
            if self.edge_count >= self.config.max_edges {
                break;
            }
            self.add_edge(neighbor, current, dist)?;
        }
        for &(dist, neighbor) in &nearby_overflow {
            if self.edge_count >= self.config.max_edges {
                break;
            }
            self.add_edge(neighbor, current, dist)?;
        }
        Ok(())
    }

    /// 3D elevation-aware IRG update: always retains sequential stairwell edges and
    /// allows gentle continuous-slope loop closures while blocking stacked-floor jumps.
    pub fn update_3d<F>(
        &mut self,
        robot: LtExplorePose3D,
        grid: &GridView<'_>,
        generation: u64,
        cancel: &mut F,
    ) -> Result<(), &'static str>
    where
        F: FnMut() -> bool,
    {
        self.update_3d_with_ground(robot, robot.z, grid, generation, cancel)
    }

    /// 3D IRG update storing body pose `robot` for return-home compatibility while recording
    /// `ground_z` (surface elevation) separately for floor matching and anchor upgrades.
    pub fn update_3d_with_ground<F>(
        &mut self,
        robot: LtExplorePose3D,
        ground_z: f64,
        grid: &GridView<'_>,
        generation: u64,
        cancel: &mut F,
    ) -> Result<(), &'static str>
    where
        F: FnMut() -> bool,
    {
        if !finite_pose_3d(robot) || !ground_z.is_finite() || generation == 0 {
            return Err("invalid_keypose_input");
        }
        if cancel() {
            return Err("cancelled");
        }
        let pose2d = robot.to_2d();
        if self.nodes.is_empty() {
            let id = self.next_node_id;
            self.next_node_id += 1;
            self.nodes.push(Node {
                _id: id,
                pose: pose2d,
                z: robot.z,
                ground_z,
                _generation: generation,
            });
            self.adj.push(Vec::new());
            return Ok(());
        }
        let previous = self.nodes.len() - 1;
        let prev_3d = self.nodes[previous].pose_3d();
        if pose_dist_3d(prev_3d, robot) < self.config.min_node_distance_m {
            return Ok(());
        }
        if self.nodes.len() >= self.config.max_nodes {
            return Err("resource_limit_keypose_nodes");
        }
        if self.edge_count >= self.config.max_edges {
            return Err("resource_limit_keypose_edges");
        }

        // Reserve 1 backbone edge per remaining node slot (including this node) so optional
        // proximity cross-links never exhaust `max_edges` and prematurely abort long runs.
        let remaining_edges = self.config.max_edges - self.edge_count;
        let backbone_reserve = self.config.max_nodes.saturating_sub(self.nodes.len());
        let optional_limit = self
            .config
            .max_neighbor_links
            .min(remaining_edges.saturating_sub(backbone_reserve));

        let mut nearby_stack = [(0.0f64, 0usize); 16];
        let mut nearby_len = 0usize;
        let mut nearby_overflow: Vec<(f64, usize)> = Vec::new();
        if optional_limit > 0 {
            if let Some(robot_cell) = world_to_cell(grid, pose2d.x, pose2d.y) {
                if grid.is_free(robot_cell.row, robot_cell.col) {
                    let connect_sq = self.config.connect_distance_m * self.config.connect_distance_m;
                    let fill_res = TLS_KP_SCRATCH.with(|cell| -> Result<(), &'static str> {
                        let mut guard = cell.borrow_mut();
                        let cands = &mut guard.0;
                        cands.clear();
                        for (index, node) in self.nodes.iter().enumerate() {
                            if index == previous {
                                continue;
                            }
                            let dx = node.pose.x - robot.x;
                            let dy = node.pose.y - robot.y;
                            let dist_sq = dx * dx + dy * dy;
                            if dist_sq <= 1e-12 || dist_sq > connect_sq {
                                continue;
                            }
                            let dist_xy = dist_sq.sqrt();
                            if dist_xy <= 1e-6 || dist_xy > self.config.connect_distance_m {
                                continue;
                            }
                            let dz = (node.ground_z - ground_z).abs();
                            let max_dz = KEYPOSE_FLOOR_DZ_M + KEYPOSE_SLOPE_GRADE_MAX * dist_xy;
                            if dz > max_dz
                                || (dist_xy < KEYPOSE_STACKED_FLOOR_XY_M
                                    && dz > KEYPOSE_STACKED_FLOOR_DZ_M)
                            {
                                continue;
                            }
                            let rdz = node.z - robot.z;
                            let cost = (dist_sq + rdz * rdz).sqrt() + VERTICAL_COST_WEIGHT * rdz.abs();
                            cands.push((cost, index));
                            if (index & 255) == 0 && cancel() {
                                return Err("cancelled");
                            }
                        }
                        cands.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
                        for &(cost, index) in cands.iter() {
                            let node = &self.nodes[index];
                            if let Some(node_cell) = world_to_cell(grid, node.pose.x, node.pose.y) {
                                if has_free_line_of_sight_cells(grid, node_cell, robot_cell) {
                                    if nearby_len < nearby_stack.len() {
                                        nearby_stack[nearby_len] = (cost, index);
                                    } else {
                                        nearby_overflow.push((cost, index));
                                    }
                                    nearby_len += 1;
                                    if nearby_len >= optional_limit {
                                        break;
                                    }
                                }
                            }
                        }
                        Ok(())
                    });
                    fill_res?;
                }
            }
        }

        let id = self.next_node_id;
        self.next_node_id += 1;
        self.nodes.push(Node {
            _id: id,
            pose: pose2d,
            z: robot.z,
            ground_z,
            _generation: generation,
        });
        self.adj
            .push(Vec::with_capacity(self.config.max_neighbor_links + 2));
        let current = self.nodes.len() - 1;

        self.add_edge(previous, current, edge_cost_3d(prev_3d, robot))?;
        let stack_n = nearby_len.min(nearby_stack.len());
        for &(cost, neighbor) in &nearby_stack[..stack_n] {
            if self.edge_count >= self.config.max_edges {
                break;
            }
            self.add_edge(neighbor, current, cost)?;
        }
        for &(cost, neighbor) in &nearby_overflow {
            if self.edge_count >= self.config.max_edges {
                break;
            }
            self.add_edge(neighbor, current, cost)?;
        }
        Ok(())
    }

    pub fn shortest_distances_from(&self, start: usize) -> Vec<f64> {
        let n = self.nodes.len();
        let mut distance = vec![f64::INFINITY; n];
        if start >= n {
            return distance;
        }
        let mut queue = BinaryHeap::with_capacity(n.min(64));
        distance[start] = 0.0;
        queue.push(AStarEntry {
            f_bits: 0.0_f64.to_bits(),
            g: 0.0,
            node: start,
        });
        while let Some(entry) = queue.pop() {
            if entry.g > distance[entry.node] + 1e-9 {
                continue;
            }
            for &edge in &self.adj[entry.node] {
                let next_cost = entry.g + edge.cost_m;
                if next_cost + 1e-9 < distance[edge.to] {
                    distance[edge.to] = next_cost;
                    queue.push(AStarEntry {
                        f_bits: next_cost.to_bits(),
                        g: next_cost,
                        node: edge.to,
                    });
                }
            }
        }
        distance
    }

    /// Nearest keypose node with unobstructed free-space line of sight to `pose`.
    pub fn nearest_visible_node(
        &self,
        pose: LtExplorePose2D,
        grid: &GridView<'_>,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty() || !finite_pose(pose) {
            return None;
        }
        let max_anchor_m = (self.config.connect_distance_m * 1.5).max(self.config.connect_distance_m);
        let max_anchor_sq = max_anchor_m * max_anchor_m;
        let mut nearby: Vec<(f64, usize)> = Vec::new();
        for (idx, node) in self.nodes.iter().enumerate() {
            let dx = node.pose.x - pose.x;
            let dy = node.pose.y - pose.y;
            let d2 = dx * dx + dy * dy;
            if d2 <= max_anchor_sq {
                nearby.push((d2, idx));
            }
        }
        nearby.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        for (d2, idx) in nearby {
            if has_free_line_of_sight(grid, self.nodes[idx].pose, pose) {
                return Some((idx, d2.sqrt()));
            }
        }
        None
    }

    #[inline]
    pub fn node_z(&self, idx: usize) -> Option<f64> {
        self.nodes.get(idx).map(|node| node.z)
    }

    #[inline]
    pub fn node_ground_z(&self, idx: usize) -> Option<f64> {
        self.nodes.get(idx).map(|node| node.ground_z)
    }

    /// Nearest keypose on the same floor (`|node.ground_z - pose.z| <= SAME_FLOOR_DZ_M`),
    /// preferring unobstructed line of sight within anchor range and never crossing floors.
    pub fn same_floor_node_3d(
        &self,
        pose: LtExplorePose3D,
        grid: &GridView<'_>,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty() || !finite_pose_3d(pose) {
            return None;
        }
        let max_anchor_m = (self.config.connect_distance_m * 1.5).max(self.config.connect_distance_m);
        let max_anchor_sq = max_anchor_m * max_anchor_m;
        let mut near: Vec<(f64, usize)> = Vec::new();
        let mut best: Option<(f64, usize)> = None;
        for (idx, node) in self.nodes.iter().enumerate() {
            if (node.ground_z - pose.z).abs() > SAME_FLOOR_DZ_M {
                continue;
            }
            let d3 = pose_dist_3d(node.ground_pose_3d(), pose);
            if best.is_none_or(|(bd, _)| d3 < bd) {
                best = Some((d3, idx));
            }
            let dx = node.pose.x - pose.x;
            let dy = node.pose.y - pose.y;
            if dx * dx + dy * dy <= max_anchor_sq {
                near.push((d3, idx));
            }
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
        let p2 = pose.to_2d();
        for &(d3, idx) in &near {
            if has_free_line_of_sight(grid, self.nodes[idx].pose, p2) {
                return Some((idx, d3));
            }
        }
        best.map(|(d3, idx)| (idx, d3))
    }

    /// Nearest elevation-consistent keypose node with stairwell elevation-priority fallback.
    /// Never crosses floors when any same-floor node exists; otherwise picks within the
    /// vertically closest elevation band so lower-floor nodes beneath a slab never beat
    /// higher staircase transition nodes.
    pub fn nearest_node_3d(
        &self,
        pose: LtExplorePose3D,
        grid: &GridView<'_>,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty() || !finite_pose_3d(pose) {
            return None;
        }
        if let Some(hit) = self.same_floor_node_3d(pose, grid) {
            return Some(hit);
        }
        let min_dz = self
            .nodes
            .iter()
            .map(|n| (n.ground_z - pose.z).abs())
            .fold(f64::INFINITY, f64::min);
        let dz_limit = min_dz + CROSS_FLOOR_ELEV_BAND_M;
        let mut best: Option<(f64, f64, usize)> = None;
        for (idx, node) in self.nodes.iter().enumerate() {
            let dz = (node.ground_z - pose.z).abs();
            if dz > dz_limit {
                continue;
            }
            let dxy = (node.pose.x - pose.x).hypot(node.pose.y - pose.y);
            let score = dxy + CROSS_FLOOR_DZ_WEIGHT * dz;
            let d3 = pose_dist_3d(node.ground_pose_3d(), pose);
            if best.is_none_or(|(bs, _, _)| score < bs) {
                best = Some((score, d3, idx));
            }
        }
        best.map(|(_, d3, idx)| (idx, d3))
    }

    fn shortest_path_indices(&self, start: usize, goal: usize) -> Vec<usize> {
        if self.nodes.is_empty() || start >= self.nodes.len() || goal >= self.nodes.len() {
            return Vec::new();
        }
        if start == goal {
            return vec![start];
        }

        let n = self.nodes.len();
        let goal_pose = self.nodes[goal].pose_3d();
        let mut distance = vec![f64::INFINITY; n];
        let mut predecessor = vec![u32::MAX; n];
        let mut queue = BinaryHeap::with_capacity(n.min(64));
        distance[start] = 0.0;
        let h_start = edge_cost_3d(self.nodes[start].pose_3d(), goal_pose);
        queue.push(AStarEntry {
            f_bits: h_start.to_bits(),
            g: 0.0,
            node: start,
        });

        while let Some(entry) = queue.pop() {
            if entry.g > distance[entry.node] + 1e-9 {
                continue;
            }
            if entry.node == goal {
                break;
            }
            for &edge in &self.adj[entry.node] {
                let next_cost = entry.g + edge.cost_m;
                if next_cost + 1e-9 < distance[edge.to] {
                    distance[edge.to] = next_cost;
                    predecessor[edge.to] = entry.node as u32;
                    // Admissible & consistent heuristic: every edge cost >= edge_cost_3d(u, v).
                    let f = next_cost + edge_cost_3d(self.nodes[edge.to].pose_3d(), goal_pose);
                    queue.push(AStarEntry {
                        f_bits: f.to_bits(),
                        g: next_cost,
                        node: edge.to,
                    });
                }
            }
        }
        if !distance[goal].is_finite() {
            return Vec::new();
        }

        let mut indices = Vec::new();
        let mut node = goal;
        while node != usize::MAX {
            indices.push(node);
            if node == start {
                break;
            }
            let pred = predecessor[node];
            node = if pred == u32::MAX {
                usize::MAX
            } else {
                pred as usize
            };
        }
        if indices.is_empty() || *indices.last().unwrap() != start {
            return Vec::new();
        }
        indices.reverse();
        indices
    }

    pub fn shortest_path(&self, start: usize, goal: usize) -> Vec<LtExplorePose2D> {
        self.shortest_path_indices(start, goal)
            .into_iter()
            .map(|i| self.nodes[i].pose)
            .collect()
    }

    pub fn shortest_path_3d(&self, start: usize, goal: usize) -> Vec<LtExplorePose3D> {
        self.shortest_path_indices(start, goal)
            .into_iter()
            .map(|i| self.nodes[i].pose_3d())
            .collect()
    }

    pub fn route_home(&self) -> Vec<LtExplorePose2D> {
        if self.nodes.is_empty() {
            return Vec::new();
        }
        if self.nodes.len() == 1 {
            return vec![self.nodes[0].pose];
        }
        self.shortest_path(self.nodes.len() - 1, 0)
    }

    pub fn route_home_3d(&self) -> Vec<LtExplorePose3D> {
        if self.nodes.is_empty() {
            return Vec::new();
        }
        if self.nodes.len() == 1 {
            return vec![self.nodes[0].pose_3d()];
        }
        self.shortest_path_3d(self.nodes.len() - 1, 0)
    }

    pub fn home(&self) -> Option<LtExplorePose2D> {
        self.nodes.first().map(|node| node.pose)
    }

    pub fn home_3d(&self) -> Option<LtExplorePose3D> {
        self.nodes.first().map(Node::pose_3d)
    }

    pub fn stats(&self) -> LtExploreKeyposeStats {
        LtExploreKeyposeStats {
            nodes: self.nodes.len(),
            edges: self.edge_count,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frontier::CELL_FREE;

    fn free_grid(w: i32, h: i32) -> Vec<i8> {
        vec![CELL_FREE; (w as usize) * (h as usize)]
    }

    // Optional proximity cross-links must stop gracefully once only the backbone edge
    // budget remains, while a cap smaller than max_nodes-1 still errors when backbone fills.
    #[test]
    fn optional_edge_cap_keeps_backbone() {
        let cells = free_grid(30, 12);
        let grid = GridView {
            width: 30,
            height: 12,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let cfg = LtExploreKeyposeConfig {
            min_node_distance_m: 1.0,
            connect_distance_m: 6.0,
            max_nodes: 12,
            max_edges: 15, // 11 backbone + 4 optional
            max_neighbor_links: 6,
        };
        let mut g2d = KeyposeGraph::new(cfg).unwrap();
        let mut g3d = KeyposeGraph::new(cfg).unwrap();
        let mut never = || false;
        for i in 0..12 {
            let x = 1.5 + (i as f64) * 1.2;
            g2d.update(
                LtExplorePose2D { x, y: 5.5, yaw: 0.0 },
                &grid,
                (i + 1) as u64,
                &mut never,
            )
            .unwrap();
            g3d.update_3d_with_ground(
                LtExplorePose3D { x, y: 5.5, z: 0.44, yaw: 0.0 },
                0.0,
                &grid,
                (i + 1) as u64,
                &mut never,
            )
            .unwrap();
        }
        assert_eq!(g2d.stats(), LtExploreKeyposeStats { nodes: 12, edges: 15 });
        assert_eq!(g3d.stats(), LtExploreKeyposeStats { nodes: 12, edges: 15 });
        assert_eq!(
            g2d.update(
                LtExplorePose2D { x: 18.0, y: 5.5, yaw: 0.0 },
                &grid,
                13,
                &mut never,
            )
            .unwrap_err(),
            "resource_limit_keypose_nodes"
        );

        // When max_edges cannot even fit the backbone, the backbone edge fails cleanly.
        let tight = LtExploreKeyposeConfig {
            max_nodes: 10,
            max_edges: 3,
            ..cfg
        };
        let mut gt = KeyposeGraph::new(tight).unwrap();
        for i in 0..4 {
            let x = 1.5 + (i as f64) * 1.2;
            gt.update(
                LtExplorePose2D { x, y: 5.5, yaw: 0.0 },
                &grid,
                (i + 1) as u64,
                &mut never,
            )
            .unwrap();
        }
        assert_eq!(gt.stats(), LtExploreKeyposeStats { nodes: 4, edges: 3 });
        assert_eq!(
            gt.update(
                LtExplorePose2D { x: 6.5, y: 5.5, yaw: 0.0 },
                &grid,
                5,
                &mut never,
            )
            .unwrap_err(),
            "resource_limit_keypose_edges"
        );
    }

    // Gentle 7 deg outdoor hill allows proximity loop closure across ~5.5 m (dz ~ 0.68 m),
    // while a stacked multi-floor jump (d_xy = 0.5 m, dz = 2.5 m) stays blocked.
    #[test]
    fn slope_link_and_floor_block() {
        let cells = free_grid(24, 24);
        let grid = GridView {
            width: 24,
            height: 24,
            resolution: 1.0,
            origin_x: 0.0,
            origin_y: 0.0,
            cells: &cells,
        };
        let cfg = LtExploreKeyposeConfig {
            min_node_distance_m: 1.0,
            connect_distance_m: 6.0,
            max_nodes: 64,
            max_edges: 256,
            max_neighbor_links: 6,
        };
        let mut never = || false;

        // 7 deg hill: loop around via a wide detour, then finish 5.5 m away from node 0
        // at dz = 5.5 * tan(7 deg) ~= 0.675 m (> 0.60 m, <= 0.60 + 0.15 * 5.5 = 1.425 m).
        let mut hill = KeyposeGraph::new(cfg).unwrap();
        let grade = 7.0_f64.to_radians().tan();
        let hill_pts = [
            (2.0, 4.0, 0.0),
            (5.0, 12.0, 3.0 * grade),
            (10.0, 12.0, 8.0 * grade),
            (7.5, 4.0, 5.5 * grade), // d_xy = 5.5 m from node 0, dz ~= 0.675 m
        ];
        for (i, &(x, y, gz)) in hill_pts.iter().enumerate() {
            hill.update_3d_with_ground(
                LtExplorePose3D { x, y, z: gz + 0.44, yaw: 0.0 },
                gz,
                &grid,
                (i + 1) as u64,
                &mut never,
            )
            .unwrap();
        }
        assert!(
            hill.has_edge(0, 3),
            "7 deg outdoor hill proximity link across 5.5 m must connect"
        );
        assert_eq!(hill.route_home_3d().len(), 2);

        // Stacked multi-floor: walk away and climb to floor 2 directly above node 0
        // (d_xy = 0.5 m < 1.5 m, dz = 2.5 m > 1.2 m) -> must NOT shortcut directly to node 0.
        let mut bldg = KeyposeGraph::new(cfg).unwrap();
        let bldg_pts = [
            (4.0, 4.0, 0.0),
            (12.0, 4.0, 0.0),
            (12.0, 12.0, 1.25),
            (4.5, 4.0, 2.5), // d_xy = 0.5 m from node 0, dz = 2.5 m
        ];
        for (i, &(x, y, gz)) in bldg_pts.iter().enumerate() {
            bldg.update_3d_with_ground(
                LtExplorePose3D { x, y, z: gz + 0.44, yaw: 0.0 },
                gz,
                &grid,
                (i + 1) as u64,
                &mut never,
            )
            .unwrap();
        }
        assert!(
            !bldg.has_edge(0, 3),
            "stacked multi-floor vertical jump (d_xy=0.5m, dz=2.5m) must stay blocked"
        );
        assert_eq!(bldg.route_home_3d().len(), 4);
    }
}
