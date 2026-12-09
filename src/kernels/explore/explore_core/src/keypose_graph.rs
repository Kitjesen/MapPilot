use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::frontier::{has_free_line_of_sight, GridView, LtExplorePose2D};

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
            max_edges: 16384,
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
    _generation: u64,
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
fn finite_pose(pose: LtExplorePose2D) -> bool {
    pose.x.is_finite() && pose.y.is_finite() && pose.yaw.is_finite()
}

#[derive(Clone, Copy)]
struct DijkstraEntry {
    cost: f64,
    node: usize,
}

impl PartialEq for DijkstraEntry {
    fn eq(&self, other: &Self) -> bool {
        self.cost.to_bits() == other.cost.to_bits() && self.node == other.node
    }
}

impl Eq for DijkstraEntry {}

impl PartialOrd for DijkstraEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for DijkstraEntry {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .total_cmp(&self.cost)
            .then_with(|| other.node.cmp(&self.node))
    }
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
        let connect_sq = self.config.connect_distance_m * self.config.connect_distance_m;
        let mut nearby =
            Vec::with_capacity(self.nodes.len().min(self.config.max_neighbor_links.saturating_mul(4)));
        for index in 0..self.nodes.len() {
            if index == previous {
                continue;
            }
            let dx = self.nodes[index].pose.x - robot.x;
            let dy = self.nodes[index].pose.y - robot.y;
            let dist_sq = dx * dx + dy * dy;
            if dist_sq <= 1e-12 || dist_sq > connect_sq {
                continue;
            }
            let distance = dx.hypot(dy);
            if distance <= 1e-6 || distance > self.config.connect_distance_m {
                continue;
            }
            if has_free_line_of_sight(grid, self.nodes[index].pose, robot) {
                nearby.push((distance, index));
            }
            if (index & 255) == 0 && cancel() {
                return Err("cancelled");
            }
        }
        nearby.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));

        let available_optional = self.config.max_edges - self.edge_count - 1;
        let optional_count = nearby
            .len()
            .min(self.config.max_neighbor_links)
            .min(available_optional);

        let id = self.next_node_id;
        self.next_node_id += 1;
        self.nodes.push(Node {
            _id: id,
            pose: robot,
            _generation: generation,
        });
        self.adj.push(Vec::new());
        let current = self.nodes.len() - 1;

        let prev_dist = pose_distance(self.nodes[previous].pose, robot);
        self.add_edge(previous, current, prev_dist)?;
        for &(dist, neighbor) in nearby.iter().take(optional_count) {
            self.add_edge(neighbor, current, dist)?;
        }
        Ok(())
    }

    pub fn shortest_path(&self, start: usize, goal: usize) -> Vec<LtExplorePose2D> {
        if self.nodes.is_empty() || start >= self.nodes.len() || goal >= self.nodes.len() {
            return Vec::new();
        }
        if start == goal {
            return vec![self.nodes[start].pose];
        }

        let n = self.nodes.len();
        let mut distance = vec![f64::INFINITY; n];
        let mut predecessor = vec![usize::MAX; n];
        let mut queue = BinaryHeap::new();
        distance[start] = 0.0;
        queue.push(DijkstraEntry {
            cost: 0.0,
            node: start,
        });

        while let Some(entry) = queue.pop() {
            if entry.cost > distance[entry.node] + 1e-9 {
                continue;
            }
            if entry.node == goal {
                break;
            }
            for &edge in &self.adj[entry.node] {
                let next_cost = entry.cost + edge.cost_m;
                if next_cost + 1e-9 < distance[edge.to] {
                    distance[edge.to] = next_cost;
                    predecessor[edge.to] = entry.node;
                    queue.push(DijkstraEntry {
                        cost: next_cost,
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
            node = predecessor[node];
        }
        if indices.is_empty() || *indices.last().unwrap() != start {
            return Vec::new();
        }
        indices.reverse();
        indices.into_iter().map(|i| self.nodes[i].pose).collect()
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

    pub fn home(&self) -> Option<LtExplorePose2D> {
        self.nodes.first().map(|node| node.pose)
    }

    pub fn stats(&self) -> LtExploreKeyposeStats {
        LtExploreKeyposeStats {
            nodes: self.nodes.len(),
            edges: self.edge_count,
        }
    }
}
