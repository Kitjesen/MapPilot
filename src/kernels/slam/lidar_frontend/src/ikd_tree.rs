//! Safe arena-indexed dynamic 3D `ikd-Tree` for incremental LiDAR SLAM mapping.
//!
//! Ported from `hku-mars/ikd-Tree` / LingTu `ltlio/detail/ikd_Tree.cpp`:
//! - Contiguous `Vec<Node>` arena with free-list slot recycling (zero raw pointers,
//!   zero dangling-pointer or use-after-free risk).
//! - Read-only `&self` k-NN, box-range, and radius queries propagate lazy flags on
//!   the traversal stack with zero mutation, allowing lock-free concurrent readers.
//! - Canonical `(dist_sq, x, y, z)` tie-breaking ensures order-independent k-NN and
//!   voxel-downsample representatives across arbitrary build/rebuild shapes.

use std::cmp::Ordering;

use crate::deskew::LtSlamPoint;

pub const IKD_EPSS: f32 = 1.0e-6;
pub const IKD_MINIMAL_UNBALANCED_TREE_SIZE: u32 = 10;

const NONE: u32 = u32::MAX;

const FLAG_POINT_DELETED: u8 = 1 << 0;
const FLAG_TREE_DELETED: u8 = 1 << 1;
const FLAG_POINT_DS_DELETED: u8 = 1 << 2;
const FLAG_TREE_DS_DELETED: u8 = 1 << 3;
const FLAG_PUSH_LEFT: u8 = 1 << 4;
const FLAG_PUSH_RIGHT: u8 = 1 << 5;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtSlamIkdBox {
    pub vertex_min: [f32; 3],
    pub vertex_max: [f32; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIkdTreeConfig {
    pub delete_criterion_param: f32,
    pub balance_criterion_param: f32,
    pub downsample_size: f32,
}

impl Default for LtSlamIkdTreeConfig {
    fn default() -> Self {
        Self {
            delete_criterion_param: 0.5,
            balance_criterion_param: 0.6,
            downsample_size: 0.2,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamIkdTreeStats {
    pub tree_size: usize,
    pub valid_num: usize,
    pub removed_points: usize,
    pub arena_len: usize,
    pub rebuild_count: u64,
}

#[derive(Clone, Copy, Debug)]
struct Node {
    point: LtSlamPoint,
    range_min: [f32; 3],
    range_max: [f32; 3],
    radius_sq: f32,
    left: u32,
    right: u32,
    tree_size: u32,
    invalid_point_num: u32,
    down_del_num: u32,
    division_axis: u8,
    flags: u8,
}

impl Node {
    #[inline]
    fn new(point: LtSlamPoint, division_axis: u8) -> Self {
        Self {
            point,
            range_min: [point.x, point.y, point.z],
            range_max: [point.x, point.y, point.z],
            radius_sq: 0.0,
            left: NONE,
            right: NONE,
            tree_size: 1,
            invalid_point_num: 0,
            down_del_num: 0,
            division_axis,
            flags: 0,
        }
    }

    #[inline]
    fn point_deleted(self) -> bool {
        (self.flags & FLAG_POINT_DELETED) != 0
    }

    #[inline]
    fn tree_deleted(self) -> bool {
        (self.flags & FLAG_TREE_DELETED) != 0
    }

    #[inline]
    fn point_ds_deleted(self) -> bool {
        (self.flags & FLAG_POINT_DS_DELETED) != 0
    }

    #[inline]
    fn tree_ds_deleted(self) -> bool {
        (self.flags & FLAG_TREE_DS_DELETED) != 0
    }

    #[inline]
    fn push_left(self) -> bool {
        (self.flags & FLAG_PUSH_LEFT) != 0
    }

    #[inline]
    fn push_right(self) -> bool {
        (self.flags & FLAG_PUSH_RIGHT) != 0
    }

    #[inline]
    fn set_flag(&mut self, mask: u8, value: bool) {
        if value {
            self.flags |= mask;
        } else {
            self.flags &= !mask;
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct InheritedPush {
    tree_deleted: bool,
    tree_ds_deleted: bool,
}

#[inline]
fn point_coord(p: &LtSlamPoint, axis: u8) -> f32 {
    match axis {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}

#[inline]
fn same_point(a: &LtSlamPoint, b: &LtSlamPoint) -> bool {
    (a.x - b.x).abs() < IKD_EPSS
        && (a.y - b.y).abs() < IKD_EPSS
        && (a.z - b.z).abs() < IKD_EPSS
}

#[inline]
fn calc_dist_sq(p: &LtSlamPoint, q: [f32; 3]) -> f32 {
    let dx = p.x - q[0];
    let dy = p.y - q[1];
    let dz = p.z - q[2];
    dx * dx + dy * dy + dz * dz
}

#[inline]
fn calc_box_dist_sq(node: &Node, q: [f32; 3]) -> f32 {
    let mut min_dist = 0.0_f32;
    if q[0] < node.range_min[0] {
        let d = q[0] - node.range_min[0];
        min_dist += d * d;
    }
    if q[0] > node.range_max[0] {
        let d = q[0] - node.range_max[0];
        min_dist += d * d;
    }
    if q[1] < node.range_min[1] {
        let d = q[1] - node.range_min[1];
        min_dist += d * d;
    }
    if q[1] > node.range_max[1] {
        let d = q[1] - node.range_max[1];
        min_dist += d * d;
    }
    if q[2] < node.range_min[2] {
        let d = q[2] - node.range_min[2];
        min_dist += d * d;
    }
    if q[2] > node.range_max[2] {
        let d = q[2] - node.range_max[2];
        min_dist += d * d;
    }
    min_dist
}

#[inline]
fn box_disjoint(bbox: &LtSlamIkdBox, node: &Node) -> bool {
    bbox.vertex_max[0] <= node.range_min[0]
        || bbox.vertex_min[0] > node.range_max[0]
        || bbox.vertex_max[1] <= node.range_min[1]
        || bbox.vertex_min[1] > node.range_max[1]
        || bbox.vertex_max[2] <= node.range_min[2]
        || bbox.vertex_min[2] > node.range_max[2]
}

#[inline]
fn box_contains_node(bbox: &LtSlamIkdBox, node: &Node) -> bool {
    bbox.vertex_min[0] <= node.range_min[0]
        && bbox.vertex_max[0] > node.range_max[0]
        && bbox.vertex_min[1] <= node.range_min[1]
        && bbox.vertex_max[1] > node.range_max[1]
        && bbox.vertex_min[2] <= node.range_min[2]
        && bbox.vertex_max[2] > node.range_max[2]
}

#[inline]
fn box_contains_point(bbox: &LtSlamIkdBox, pt: &LtSlamPoint) -> bool {
    bbox.vertex_min[0] <= pt.x
        && bbox.vertex_max[0] > pt.x
        && bbox.vertex_min[1] <= pt.y
        && bbox.vertex_max[1] > pt.y
        && bbox.vertex_min[2] <= pt.z
        && bbox.vertex_max[2] > pt.z
}

#[derive(Clone, Copy, Debug)]
struct Candidate {
    point: LtSlamPoint,
    dist: f32,
}

impl Candidate {
    #[inline]
    fn cmp_canonical(&self, other: &Self) -> Ordering {
        if self.dist != other.dist {
            return self.dist.total_cmp(&other.dist);
        }
        if self.point.x != other.point.x {
            return self.point.x.total_cmp(&other.point.x);
        }
        if self.point.y != other.point.y {
            return self.point.y.total_cmp(&other.point.y);
        }
        self.point.z.total_cmp(&other.point.z)
    }

    #[inline]
    fn is_better_than(&self, other: &Self) -> bool {
        self.cmp_canonical(other) == Ordering::Less
    }
}

/// Fixed-capacity max-heap keeping the `k` canonically best candidates.
/// Uses inline stack storage for `k <= 32` to guarantee zero heap allocations
/// on the hot LTLIO k-NN (`k = 5`) path.
struct MaxHeap {
    inline: [Candidate; 32],
    spill: Vec<Candidate>,
    len: usize,
    cap: usize,
}

impl MaxHeap {
    #[inline]
    fn new(cap: usize) -> Self {
        let dummy = Candidate {
            point: LtSlamPoint::default(),
            dist: f32::INFINITY,
        };
        let spill = if cap > 32 {
            vec![dummy; cap]
        } else {
            Vec::new()
        };
        Self {
            inline: [dummy; 32],
            spill,
            len: 0,
            cap,
        }
    }

    #[inline]
    fn buf(&self) -> &[Candidate] {
        if self.cap <= 32 {
            &self.inline[..self.cap]
        } else {
            &self.spill
        }
    }

    #[inline]
    fn buf_mut(&mut self) -> &mut [Candidate] {
        if self.cap <= 32 {
            &mut self.inline[..self.cap]
        } else {
            &mut self.spill
        }
    }

    #[inline]
    fn len(&self) -> usize {
        self.len
    }

    #[inline]
    fn top(&self) -> Candidate {
        self.buf()[0]
    }

    #[inline]
    fn push(&mut self, item: Candidate) {
        if self.cap == 0 {
            return;
        }
        if self.len < self.cap {
            let mut idx = self.len;
            self.len += 1;
            let buf = self.buf_mut();
            while idx > 0 {
                let parent = (idx - 1) >> 1;
                if buf[parent].is_better_than(&item) {
                    buf[idx] = buf[parent];
                    idx = parent;
                } else {
                    break;
                }
            }
            buf[idx] = item;
        } else if item.is_better_than(&self.buf()[0]) {
            self.replace_top(item);
        }
    }

    #[inline]
    fn replace_top(&mut self, item: Candidate) {
        let n = self.len;
        let buf = self.buf_mut();
        let mut idx = 0;
        loop {
            let mut child = (idx << 1) + 1;
            if child >= n {
                break;
            }
            if child + 1 < n && buf[child].is_better_than(&buf[child + 1]) {
                child += 1;
            }
            if item.is_better_than(&buf[child]) {
                buf[idx] = buf[child];
                idx = child;
            } else {
                break;
            }
        }
        buf[idx] = item;
    }

    #[inline]
    fn pop(&mut self) -> Candidate {
        let top = self.buf()[0];
        self.len -= 1;
        if self.len > 0 {
            let last = self.buf()[self.len];
            self.replace_top(last);
        }
        top
    }
}

/// Arena-backed dynamic 3D incremental KD-tree.
pub struct IkdTree {
    nodes: Vec<Node>,
    free_list: Vec<u32>,
    root: u32,
    delete_criterion_param: f32,
    balance_criterion_param: f32,
    downsample_size: f32,
    removed_points: usize,
    rebuild_count: u64,
    ds_scratch: Vec<LtSlamPoint>,
    rebuild_scratch: Vec<LtSlamPoint>,
}

impl IkdTree {
    pub fn new(config: LtSlamIkdTreeConfig) -> Option<Self> {
        if !config.delete_criterion_param.is_finite()
            || !(0.0..=1.0).contains(&config.delete_criterion_param)
            || !config.balance_criterion_param.is_finite()
            || !(0.5..=1.0).contains(&config.balance_criterion_param)
            || !config.downsample_size.is_finite()
            || !(config.downsample_size > 0.0)
        {
            return None;
        }
        Some(Self {
            nodes: Vec::new(),
            free_list: Vec::new(),
            root: NONE,
            delete_criterion_param: config.delete_criterion_param,
            balance_criterion_param: config.balance_criterion_param,
            downsample_size: config.downsample_size,
            removed_points: 0,
            rebuild_count: 0,
            ds_scratch: Vec::new(),
            rebuild_scratch: Vec::new(),
        })
    }

    pub fn configure(&mut self, config: LtSlamIkdTreeConfig) -> bool {
        if !config.delete_criterion_param.is_finite()
            || !(0.0..=1.0).contains(&config.delete_criterion_param)
            || !config.balance_criterion_param.is_finite()
            || !(0.5..=1.0).contains(&config.balance_criterion_param)
            || !config.downsample_size.is_finite()
            || !(config.downsample_size > 0.0)
        {
            return false;
        }
        self.delete_criterion_param = config.delete_criterion_param;
        self.balance_criterion_param = config.balance_criterion_param;
        self.downsample_size = config.downsample_size;
        true
    }

    pub fn set_balance_criterion_param(&mut self, balance_param: f32) -> bool {
        if !balance_param.is_finite() || !(0.5..=1.0).contains(&balance_param) {
            return false;
        }
        self.balance_criterion_param = balance_param;
        true
    }

    pub fn set_delete_criterion_param(&mut self, delete_param: f32) -> bool {
        if !delete_param.is_finite() || !(0.0..=1.0).contains(&delete_param) {
            return false;
        }
        self.delete_criterion_param = delete_param;
        true
    }

    pub fn set_downsample_param(&mut self, downsample_size: f32) -> bool {
        if !downsample_size.is_finite() || !(downsample_size > 0.0) {
            return false;
        }
        self.downsample_size = downsample_size;
        true
    }

    pub fn reset(&mut self) {
        self.nodes.clear();
        self.free_list.clear();
        self.root = NONE;
        self.removed_points = 0;
        self.rebuild_count = 0;
        self.ds_scratch.clear();
        self.rebuild_scratch.clear();
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.root == NONE
    }

    #[inline]
    pub fn tree_size(&self) -> usize {
        if self.root == NONE {
            0
        } else {
            self.nodes[self.root as usize].tree_size as usize
        }
    }

    #[inline]
    pub fn valid_num(&self) -> usize {
        if self.root == NONE {
            0
        } else {
            let root = &self.nodes[self.root as usize];
            root.tree_size.saturating_sub(root.invalid_point_num) as usize
        }
    }

    #[inline]
    pub fn removed_points(&self) -> usize {
        self.removed_points
    }

    #[inline]
    pub fn stats(&self) -> LtSlamIkdTreeStats {
        LtSlamIkdTreeStats {
            tree_size: self.tree_size(),
            valid_num: self.valid_num(),
            removed_points: self.removed_points,
            arena_len: self.nodes.len(),
            rebuild_count: self.rebuild_count,
        }
    }

    #[inline]
    fn alloc_node(&mut self, node: Node) -> u32 {
        if let Some(slot) = self.free_list.pop() {
            self.nodes[slot as usize] = node;
            slot
        } else {
            let idx = self.nodes.len();
            assert!(idx < (NONE as usize), "ikd-Tree arena capacity exceeded u32::MAX");
            self.nodes.push(node);
            idx as u32
        }
    }

    fn free_subtree(&mut self, root_idx: u32) {
        if root_idx == NONE {
            return;
        }
        let mut inline = [NONE; 128];
        inline[0] = root_idx;
        let mut inline_len = 1usize;
        let mut spill: Vec<u32> = Vec::new();
        while inline_len > 0 || !spill.is_empty() {
            let idx = if let Some(v) = spill.pop() {
                v
            } else {
                inline_len -= 1;
                inline[inline_len]
            };
            let left = self.nodes[idx as usize].left;
            let right = self.nodes[idx as usize].right;
            if left != NONE {
                if spill.is_empty() && inline_len < inline.len() {
                    inline[inline_len] = left;
                    inline_len += 1;
                } else {
                    spill.push(left);
                }
            }
            if right != NONE {
                if spill.is_empty() && inline_len < inline.len() {
                    inline[inline_len] = right;
                    inline_len += 1;
                } else {
                    spill.push(right);
                }
            }
            self.free_list.push(idx);
        }
    }

    /// Rebuilds the entire tree from `points`, compacting the arena in DFS order.
    pub fn build(&mut self, points: &[LtSlamPoint]) {
        self.nodes.clear();
        self.free_list.clear();
        self.root = NONE;
        self.removed_points = 0;
        if points.is_empty() {
            return;
        }
        self.nodes.reserve(points.len());
        let mut storage = std::mem::take(&mut self.rebuild_scratch);
        storage.clear();
        storage.extend_from_slice(points);
        self.root = self.build_subtree(&mut storage);
        self.rebuild_scratch = storage;
    }

    fn build_subtree(&mut self, pts: &mut [LtSlamPoint]) -> u32 {
        if pts.is_empty() {
            return NONE;
        }
        let mut min_v = [f32::INFINITY; 3];
        let mut max_v = [f32::NEG_INFINITY; 3];
        for p in pts.iter() {
            min_v[0] = min_v[0].min(p.x);
            min_v[1] = min_v[1].min(p.y);
            min_v[2] = min_v[2].min(p.z);
            max_v[0] = max_v[0].max(p.x);
            max_v[1] = max_v[1].max(p.y);
            max_v[2] = max_v[2].max(p.z);
        }
        let dim_range = [
            max_v[0] - min_v[0],
            max_v[1] - min_v[1],
            max_v[2] - min_v[2],
        ];
        let mut div_axis = 0u8;
        if dim_range[1] > dim_range[div_axis as usize] {
            div_axis = 1;
        }
        if dim_range[2] > dim_range[div_axis as usize] {
            div_axis = 2;
        }

        let mid = (pts.len() - 1) >> 1;
        pts.select_nth_unstable_by(mid, |a, b| {
            point_coord(a, div_axis).total_cmp(&point_coord(b, div_axis))
        });

        let center = pts[mid];
        let idx = self.alloc_node(Node::new(center, div_axis));
        let (left_slice, right_with_mid) = pts.split_at_mut(mid);
        let right_slice = &mut right_with_mid[1..];
        let left_idx = self.build_subtree(left_slice);
        let right_idx = self.build_subtree(right_slice);
        self.nodes[idx as usize].left = left_idx;
        self.nodes[idx as usize].right = right_idx;
        self.update_node(idx);
        idx
    }

    fn update_node(&mut self, idx: u32) {
        let node = self.nodes[idx as usize];
        let left = node.left;
        let right = node.right;
        let p_del = node.point_deleted();
        let p_ds_del = node.point_ds_deleted();
        let mut rmin = [f32::INFINITY; 3];
        let mut rmax = [f32::NEG_INFINITY; 3];

        let (tree_size, invalid_num, down_del_num, tree_ds_del, tree_del) =
            if left != NONE && right != NONE {
                let l = self.nodes[left as usize];
                let r = self.nodes[right as usize];
                let ts = l.tree_size + r.tree_size + 1;
                let inv = l.invalid_point_num + r.invalid_point_num + u32::from(p_del);
                let ddn = l.down_del_num + r.down_del_num + u32::from(p_ds_del);
                let tds = l.tree_ds_deleted() && r.tree_ds_deleted() && p_ds_del;
                let td = l.tree_deleted() && r.tree_deleted() && p_del;
                if td || (!l.tree_deleted() && !r.tree_deleted() && !p_del) {
                    rmin[0] = l.range_min[0].min(r.range_min[0]).min(node.point.x);
                    rmax[0] = l.range_max[0].max(r.range_max[0]).max(node.point.x);
                    rmin[1] = l.range_min[1].min(r.range_min[1]).min(node.point.y);
                    rmax[1] = l.range_max[1].max(r.range_max[1]).max(node.point.y);
                    rmin[2] = l.range_min[2].min(r.range_min[2]).min(node.point.z);
                    rmax[2] = l.range_max[2].max(r.range_max[2]).max(node.point.z);
                } else {
                    if !l.tree_deleted() {
                        for a in 0..3 {
                            rmin[a] = rmin[a].min(l.range_min[a]);
                            rmax[a] = rmax[a].max(l.range_max[a]);
                        }
                    }
                    if !r.tree_deleted() {
                        for a in 0..3 {
                            rmin[a] = rmin[a].min(r.range_min[a]);
                            rmax[a] = rmax[a].max(r.range_max[a]);
                        }
                    }
                    if !p_del {
                        rmin[0] = rmin[0].min(node.point.x);
                        rmax[0] = rmax[0].max(node.point.x);
                        rmin[1] = rmin[1].min(node.point.y);
                        rmax[1] = rmax[1].max(node.point.y);
                        rmin[2] = rmin[2].min(node.point.z);
                        rmax[2] = rmax[2].max(node.point.z);
                    }
                }
                (ts, inv, ddn, tds, td)
            } else if left != NONE {
                let l = self.nodes[left as usize];
                let ts = l.tree_size + 1;
                let inv = l.invalid_point_num + u32::from(p_del);
                let ddn = l.down_del_num + u32::from(p_ds_del);
                let tds = l.tree_ds_deleted() && p_ds_del;
                let td = l.tree_deleted() && p_del;
                if td || (!l.tree_deleted() && !p_del) {
                    rmin[0] = l.range_min[0].min(node.point.x);
                    rmax[0] = l.range_max[0].max(node.point.x);
                    rmin[1] = l.range_min[1].min(node.point.y);
                    rmax[1] = l.range_max[1].max(node.point.y);
                    rmin[2] = l.range_min[2].min(node.point.z);
                    rmax[2] = l.range_max[2].max(node.point.z);
                } else {
                    if !l.tree_deleted() {
                        rmin = l.range_min;
                        rmax = l.range_max;
                    }
                    if !p_del {
                        rmin[0] = rmin[0].min(node.point.x);
                        rmax[0] = rmax[0].max(node.point.x);
                        rmin[1] = rmin[1].min(node.point.y);
                        rmax[1] = rmax[1].max(node.point.y);
                        rmin[2] = rmin[2].min(node.point.z);
                        rmax[2] = rmax[2].max(node.point.z);
                    }
                }
                (ts, inv, ddn, tds, td)
            } else if right != NONE {
                let r = self.nodes[right as usize];
                let ts = r.tree_size + 1;
                let inv = r.invalid_point_num + u32::from(p_del);
                let ddn = r.down_del_num + u32::from(p_ds_del);
                let tds = r.tree_ds_deleted() && p_ds_del;
                let td = r.tree_deleted() && p_del;
                if td || (!r.tree_deleted() && !p_del) {
                    rmin[0] = r.range_min[0].min(node.point.x);
                    rmax[0] = r.range_max[0].max(node.point.x);
                    rmin[1] = r.range_min[1].min(node.point.y);
                    rmax[1] = r.range_max[1].max(node.point.y);
                    rmin[2] = r.range_min[2].min(node.point.z);
                    rmax[2] = r.range_max[2].max(node.point.z);
                } else {
                    if !r.tree_deleted() {
                        rmin = r.range_min;
                        rmax = r.range_max;
                    }
                    if !p_del {
                        rmin[0] = rmin[0].min(node.point.x);
                        rmax[0] = rmax[0].max(node.point.x);
                        rmin[1] = rmin[1].min(node.point.y);
                        rmax[1] = rmax[1].max(node.point.y);
                        rmin[2] = rmin[2].min(node.point.z);
                        rmax[2] = rmax[2].max(node.point.z);
                    }
                }
                (ts, inv, ddn, tds, td)
            } else {
                rmin = [node.point.x, node.point.y, node.point.z];
                rmax = [node.point.x, node.point.y, node.point.z];
                (
                    1,
                    u32::from(p_del),
                    u32::from(p_ds_del),
                    p_ds_del,
                    p_del,
                )
            };

        let xl = (rmax[0] - rmin[0]) * 0.5;
        let yl = (rmax[1] - rmin[1]) * 0.5;
        let zl = (rmax[2] - rmin[2]) * 0.5;

        let dst = &mut self.nodes[idx as usize];
        dst.tree_size = tree_size;
        dst.invalid_point_num = invalid_num;
        dst.down_del_num = down_del_num;
        dst.set_flag(FLAG_TREE_DS_DELETED, tree_ds_del);
        dst.set_flag(FLAG_TREE_DELETED, tree_del);
        dst.range_min = rmin;
        dst.range_max = rmax;
        dst.radius_sq = xl * xl + yl * yl + zl * zl;
    }

    #[inline]
    fn push_down(&mut self, idx: u32) {
        let parent = self.nodes[idx as usize];
        if !parent.push_left() && !parent.push_right() {
            return;
        }
        let p_tree_del = parent.tree_deleted();
        let p_tree_ds_del = parent.tree_ds_deleted();
        let left = parent.left;
        let right = parent.right;
        let do_left = parent.push_left();
        let do_right = parent.push_right();

        let apply_child = |nodes: &mut [Node], child_idx: u32| {
            let child = &mut nodes[child_idx as usize];
            let tds = child.tree_ds_deleted() || p_tree_ds_del;
            let pds = child.point_ds_deleted() || p_tree_ds_del;
            let td = p_tree_del || tds;
            let pd = td || pds;
            child.set_flag(FLAG_TREE_DS_DELETED, tds);
            child.set_flag(FLAG_POINT_DS_DELETED, pds);
            child.set_flag(FLAG_TREE_DELETED, td);
            child.set_flag(FLAG_POINT_DELETED, pd);
            if p_tree_ds_del {
                child.down_del_num = child.tree_size;
            }
            if p_tree_del {
                child.invalid_point_num = child.tree_size;
            } else {
                child.invalid_point_num = child.down_del_num;
            }
            child.set_flag(FLAG_PUSH_LEFT, child.left != NONE);
            child.set_flag(FLAG_PUSH_RIGHT, child.right != NONE);
        };

        if do_left && left != NONE {
            apply_child(&mut self.nodes, left);
        }
        if do_right && right != NONE {
            apply_child(&mut self.nodes, right);
        }
        let parent_mut = &mut self.nodes[idx as usize];
        parent_mut.flags &= !(FLAG_PUSH_LEFT | FLAG_PUSH_RIGHT);
    }

    #[inline]
    fn criterion_check(&self, idx: u32) -> bool {
        let node = self.nodes[idx as usize];
        if node.tree_size <= IKD_MINIMAL_UNBALANCED_TREE_SIZE {
            return false;
        }
        let del_eval = (node.invalid_point_num as f32) / (node.tree_size as f32);
        if del_eval > self.delete_criterion_param {
            return true;
        }
        let son = if node.left != NONE {
            node.left
        } else {
            node.right
        };
        if son == NONE {
            return false;
        }
        let bal_eval = (self.nodes[son as usize].tree_size as f32) / ((node.tree_size - 1) as f32);
        bal_eval > self.balance_criterion_param || bal_eval < (1.0 - self.balance_criterion_param)
    }

    fn flatten_live(&mut self, root_idx: u32, out: &mut Vec<LtSlamPoint>) {
        if root_idx == NONE {
            return;
        }
        let mut inline = [NONE; 128];
        inline[0] = root_idx;
        let mut inline_len = 1usize;
        let mut spill: Vec<u32> = Vec::new();
        while inline_len > 0 || !spill.is_empty() {
            let idx = if let Some(v) = spill.pop() {
                v
            } else {
                inline_len -= 1;
                inline[inline_len]
            };
            self.push_down(idx);
            let node = self.nodes[idx as usize];
            if !node.point_deleted() {
                out.push(node.point);
            }
            if node.right != NONE {
                if spill.is_empty() && inline_len < inline.len() {
                    inline[inline_len] = node.right;
                    inline_len += 1;
                } else {
                    spill.push(node.right);
                }
            }
            if node.left != NONE {
                if spill.is_empty() && inline_len < inline.len() {
                    inline[inline_len] = node.left;
                    inline_len += 1;
                } else {
                    spill.push(node.left);
                }
            }
        }
    }

    fn rebuild_subtree(&mut self, idx: u32, is_root: bool) -> u32 {
        if idx == NONE {
            return NONE;
        }
        let mut storage = std::mem::take(&mut self.rebuild_scratch);
        storage.clear();
        self.flatten_live(idx, &mut storage);
        if is_root {
            self.nodes.clear();
            self.free_list.clear();
            self.nodes.reserve(storage.len());
        } else {
            self.free_subtree(idx);
        }
        let new_root = if storage.is_empty() {
            NONE
        } else {
            self.build_subtree(&mut storage)
        };
        self.rebuild_scratch = storage;
        self.rebuild_count += 1;
        new_root
    }

    /// Incrementally adds `points` with optional voxel downsampling.
    /// Returns the number of voxel-downsampled replacements/insertions when
    /// `downsample_on == true`, or `0` when `downsample_on == false` (matching
    /// upstream `KD_TREE::Add_Points` return convention).
    pub fn add_points(&mut self, points: &[LtSlamPoint], downsample_on: bool) -> usize {
        let mut ds_counter = 0usize;
        let ds_size = self.downsample_size;
        for &pt in points {
            if downsample_on {
                let min_x = (pt.x / ds_size).floor() * ds_size;
                let min_y = (pt.y / ds_size).floor() * ds_size;
                let min_z = (pt.z / ds_size).floor() * ds_size;
                let bbox = LtSlamIkdBox {
                    vertex_min: [min_x, min_y, min_z],
                    vertex_max: [min_x + ds_size, min_y + ds_size, min_z + ds_size],
                };
                let mid = [
                    bbox.vertex_min[0] + (bbox.vertex_max[0] - bbox.vertex_min[0]) / 2.0,
                    bbox.vertex_min[1] + (bbox.vertex_max[1] - bbox.vertex_min[1]) / 2.0,
                    bbox.vertex_min[2] + (bbox.vertex_max[2] - bbox.vertex_min[2]) / 2.0,
                ];
                let mut ds_storage = std::mem::take(&mut self.ds_scratch);
                ds_storage.clear();
                self.box_search_vec(&bbox, &mut ds_storage);
                let mut best = Candidate {
                    point: pt,
                    dist: calc_dist_sq(&pt, mid),
                };
                for &existing in &ds_storage {
                    let cand = Candidate {
                        point: existing,
                        dist: calc_dist_sq(&existing, mid),
                    };
                    if cand.is_better_than(&best) {
                        best = cand;
                    }
                }
                let had_existing = !ds_storage.is_empty();
                let should_update = ds_storage.len() > 1 || same_point(&pt, &best.point);
                self.ds_scratch = ds_storage;
                if should_update {
                    if had_existing {
                        let (new_root, deleted) =
                            self.delete_by_range_node(self.root, &bbox, true, true, true);
                        self.root = new_root;
                        self.removed_points += deleted;
                    }
                    let father_axis = if self.root == NONE {
                        2
                    } else {
                        self.nodes[self.root as usize].division_axis
                    };
                    self.root =
                        self.add_by_point_node(self.root, best.point, true, father_axis, true);
                    ds_counter += 1;
                }
            } else {
                let father_axis = if self.root == NONE {
                    2
                } else {
                    self.nodes[self.root as usize].division_axis
                };
                self.root = self.add_by_point_node(self.root, pt, true, father_axis, true);
            }
        }
        ds_counter
    }

    fn add_by_point_node(
        &mut self,
        idx: u32,
        point: LtSlamPoint,
        allow_rebuild: bool,
        father_axis: u8,
        is_root: bool,
    ) -> u32 {
        if idx == NONE {
            let axis = (father_axis + 1) % 3;
            let new_idx = self.alloc_node(Node::new(point, axis));
            self.update_node(new_idx);
            return new_idx;
        }
        self.push_down(idx);
        let div_axis = self.nodes[idx as usize].division_axis;
        let go_left = point_coord(&point, div_axis) < point_coord(&self.nodes[idx as usize].point, div_axis);
        if go_left {
            let left = self.nodes[idx as usize].left;
            let new_left = self.add_by_point_node(left, point, allow_rebuild, div_axis, false);
            self.nodes[idx as usize].left = new_left;
        } else {
            let right = self.nodes[idx as usize].right;
            let new_right = self.add_by_point_node(right, point, allow_rebuild, div_axis, false);
            self.nodes[idx as usize].right = new_right;
        }
        self.update_node(idx);
        if allow_rebuild && self.criterion_check(idx) {
            return self.rebuild_subtree(idx, is_root);
        }
        idx
    }

    pub fn delete_points(&mut self, points: &[LtSlamPoint]) -> usize {
        let mut total = 0usize;
        for &pt in points {
            let (new_root, deleted) = self.delete_by_point_node(self.root, &pt, true, true);
            self.root = new_root;
            total += deleted;
        }
        self.removed_points += total;
        total
    }

    fn delete_by_point_node(
        &mut self,
        idx: u32,
        point: &LtSlamPoint,
        allow_rebuild: bool,
        is_root: bool,
    ) -> (u32, usize) {
        if idx == NONE || self.nodes[idx as usize].tree_deleted() {
            return (idx, 0);
        }
        self.push_down(idx);
        let node = self.nodes[idx as usize];
        if same_point(&node.point, point) && !node.point_deleted() {
            let n = &mut self.nodes[idx as usize];
            n.set_flag(FLAG_POINT_DELETED, true);
            n.invalid_point_num += 1;
            if n.invalid_point_num == n.tree_size {
                n.set_flag(FLAG_TREE_DELETED, true);
            }
            return (idx, 1);
        }
        let div_axis = node.division_axis;
        let p_axis = point_coord(point, div_axis);
        let r_axis = point_coord(&node.point, div_axis);
        let mut deleted = 0usize;
        if p_axis <= r_axis {
            let left = self.nodes[idx as usize].left;
            let (new_left, d) = self.delete_by_point_node(left, point, allow_rebuild, false);
            self.nodes[idx as usize].left = new_left;
            deleted += d;
        }
        if p_axis >= r_axis {
            let right = self.nodes[idx as usize].right;
            let (new_right, d) = self.delete_by_point_node(right, point, allow_rebuild, false);
            self.nodes[idx as usize].right = new_right;
            deleted += d;
        }
        self.update_node(idx);
        if allow_rebuild && self.criterion_check(idx) {
            return (self.rebuild_subtree(idx, is_root), deleted);
        }
        (idx, deleted)
    }

    pub fn delete_point_boxes(&mut self, boxes: &[LtSlamIkdBox]) -> usize {
        let mut total = 0usize;
        for bbox in boxes {
            let (new_root, deleted) =
                self.delete_by_range_node(self.root, bbox, true, false, true);
            self.root = new_root;
            total += deleted;
        }
        self.removed_points += total;
        total
    }

    fn delete_by_range_node(
        &mut self,
        idx: u32,
        bbox: &LtSlamIkdBox,
        allow_rebuild: bool,
        is_downsample: bool,
        is_root: bool,
    ) -> (u32, usize) {
        if idx == NONE || self.nodes[idx as usize].tree_deleted() {
            return (idx, 0);
        }
        self.push_down(idx);
        let node = self.nodes[idx as usize];
        if box_disjoint(bbox, &node) {
            return (idx, 0);
        }
        if box_contains_node(bbox, &node) {
            let n = &mut self.nodes[idx as usize];
            n.set_flag(FLAG_TREE_DELETED, true);
            n.set_flag(FLAG_POINT_DELETED, true);
            n.set_flag(FLAG_PUSH_LEFT, n.left != NONE);
            n.set_flag(FLAG_PUSH_RIGHT, n.right != NONE);
            let newly_deleted = n.tree_size.saturating_sub(n.invalid_point_num) as usize;
            n.invalid_point_num = n.tree_size;
            if is_downsample {
                n.set_flag(FLAG_TREE_DS_DELETED, true);
                n.set_flag(FLAG_POINT_DS_DELETED, true);
                n.down_del_num = n.tree_size;
            }
            return (idx, newly_deleted);
        }
        let mut counter = 0usize;
        if !node.point_deleted() && box_contains_point(bbox, &node.point) {
            let n = &mut self.nodes[idx as usize];
            n.set_flag(FLAG_POINT_DELETED, true);
            counter += 1;
            if is_downsample {
                n.set_flag(FLAG_POINT_DS_DELETED, true);
            }
        }
        let left = self.nodes[idx as usize].left;
        let (new_left, dl) =
            self.delete_by_range_node(left, bbox, allow_rebuild, is_downsample, false);
        self.nodes[idx as usize].left = new_left;
        counter += dl;

        let right = self.nodes[idx as usize].right;
        let (new_right, dr) =
            self.delete_by_range_node(right, bbox, allow_rebuild, is_downsample, false);
        self.nodes[idx as usize].right = new_right;
        counter += dr;

        self.update_node(idx);
        if allow_rebuild && self.criterion_check(idx) {
            return (self.rebuild_subtree(idx, is_root), counter);
        }
        (idx, counter)
    }

    pub fn add_point_boxes(&mut self, boxes: &[LtSlamIkdBox]) {
        for bbox in boxes {
            self.root = self.add_by_range_node(self.root, bbox, true, true);
        }
    }

    fn add_by_range_node(
        &mut self,
        idx: u32,
        bbox: &LtSlamIkdBox,
        allow_rebuild: bool,
        is_root: bool,
    ) -> u32 {
        if idx == NONE {
            return NONE;
        }
        self.push_down(idx);
        let node = self.nodes[idx as usize];
        if box_disjoint(bbox, &node) {
            return idx;
        }
        if box_contains_node(bbox, &node) {
            let n = &mut self.nodes[idx as usize];
            let tds = n.tree_ds_deleted();
            let pds = n.point_ds_deleted();
            n.set_flag(FLAG_TREE_DELETED, tds);
            n.set_flag(FLAG_POINT_DELETED, pds);
            n.set_flag(FLAG_PUSH_LEFT, n.left != NONE);
            n.set_flag(FLAG_PUSH_RIGHT, n.right != NONE);
            n.invalid_point_num = n.down_del_num;
            return idx;
        }
        if box_contains_point(bbox, &node.point) {
            let n = &mut self.nodes[idx as usize];
            let pds = n.point_ds_deleted();
            n.set_flag(FLAG_POINT_DELETED, pds);
        }
        let left = self.nodes[idx as usize].left;
        let new_left = self.add_by_range_node(left, bbox, allow_rebuild, false);
        self.nodes[idx as usize].left = new_left;

        let right = self.nodes[idx as usize].right;
        let new_right = self.add_by_range_node(right, bbox, allow_rebuild, false);
        self.nodes[idx as usize].right = new_right;

        self.update_node(idx);
        if allow_rebuild && self.criterion_check(idx) {
            return self.rebuild_subtree(idx, is_root);
        }
        idx
    }

    /// Resolves effective `(tree_deleted, point_deleted, left_inh, right_inh)` on `&self`
    /// without mutating arena nodes, keeping concurrent readers 100% lock-free.
    #[inline]
    fn resolve_read_flags(
        node: &Node,
        inherited: Option<InheritedPush>,
    ) -> (bool, bool, Option<InheritedPush>, Option<InheritedPush>) {
        if let Some(inh) = inherited {
            let eff_tree_ds = node.tree_ds_deleted() || inh.tree_ds_deleted;
            let eff_point_ds = node.point_ds_deleted() || inh.tree_ds_deleted;
            let eff_tree_del = inh.tree_deleted || eff_tree_ds;
            let eff_point_del = eff_tree_del || eff_point_ds;
            let child_inh = Some(InheritedPush {
                tree_deleted: eff_tree_del,
                tree_ds_deleted: eff_tree_ds,
            });
            (eff_tree_del, eff_point_del, child_inh, child_inh)
        } else {
            let eff_tree_ds = node.tree_ds_deleted();
            let eff_tree_del = node.tree_deleted();
            let eff_point_del = node.point_deleted();
            let push_inh = InheritedPush {
                tree_deleted: eff_tree_del,
                tree_ds_deleted: eff_tree_ds,
            };
            let left_inh = if node.push_left() {
                Some(push_inh)
            } else {
                None
            };
            let right_inh = if node.push_right() {
                Some(push_inh)
            } else {
                None
            };
            (eff_tree_del, eff_point_del, left_inh, right_inh)
        }
    }

    /// Exact k-NN search within `max_dist` (Euclidean radius, may be `f64::INFINITY`).
    /// Writes up to `k` neighbors sorted ascending by canonical `(dist_sq, x, y, z)`.
    /// Returns the number of neighbors found (`<= k`).
    pub fn nearest_search(
        &self,
        query: [f32; 3],
        k: usize,
        max_dist: f64,
        points_out: &mut [LtSlamPoint],
        dist_sq_out: &mut [f32],
    ) -> usize {
        if self.root == NONE
            || k == 0
            || !query[0].is_finite()
            || !query[1].is_finite()
            || !query[2].is_finite()
            || max_dist.is_nan()
            || max_dist < 0.0
        {
            return 0;
        }
        let k_clamped = k.min(points_out.len()).min(dist_sq_out.len());
        if k_clamped == 0 {
            return 0;
        }
        let max_dist_sq = if max_dist.is_infinite() {
            f64::INFINITY
        } else {
            max_dist * max_dist
        };

        let mut heap = MaxHeap::new(k_clamped);

        #[derive(Clone, Copy)]
        struct StackFrame {
            idx: u32,
            box_dist: f32,
            inh: Option<InheritedPush>,
        }

        // Fixed inline stack avoids heap allocation on all balanced trees (depth <= 128).
        let mut inline_stack = [StackFrame {
            idx: NONE,
            box_dist: 0.0,
            inh: None,
        }; 128];
        let mut inline_len = 0usize;
        let mut spill_stack: Vec<StackFrame> = Vec::new();

        let root_dist = calc_box_dist_sq(&self.nodes[self.root as usize], query);
        if (root_dist as f64) <= max_dist_sq {
            inline_stack[0] = StackFrame {
                idx: self.root,
                box_dist: root_dist,
                inh: None,
            };
            inline_len = 1;
        }

        while inline_len > 0 || !spill_stack.is_empty() {
            let frame = if let Some(f) = spill_stack.pop() {
                f
            } else {
                inline_len -= 1;
                inline_stack[inline_len]
            };

            if (frame.box_dist as f64) > max_dist_sq {
                continue;
            }
            if heap.len() >= k_clamped && frame.box_dist > heap.top().dist {
                continue;
            }

            let node = &self.nodes[frame.idx as usize];
            let (eff_tree_del, eff_point_del, left_inh, right_inh) =
                Self::resolve_read_flags(node, frame.inh);
            if eff_tree_del {
                continue;
            }

            if !eff_point_del {
                let d2 = calc_dist_sq(&node.point, query);
                if (d2 as f64) <= max_dist_sq {
                    heap.push(Candidate {
                        point: node.point,
                        dist: d2,
                    });
                }
            }

            let left = node.left;
            let right = node.right;
            let dist_l = if left != NONE {
                calc_box_dist_sq(&self.nodes[left as usize], query)
            } else {
                f32::INFINITY
            };
            let dist_r = if right != NONE {
                calc_box_dist_sq(&self.nodes[right as usize], query)
            } else {
                f32::INFINITY
            };

            let cutoff = if heap.len() >= k_clamped {
                (heap.top().dist as f64).min(max_dist_sq)
            } else {
                max_dist_sq
            };
            let visit_l = left != NONE && (dist_l as f64) <= cutoff;
            let visit_r = right != NONE && (dist_r as f64) <= cutoff;

            let mut push_frame = |f: StackFrame| {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = f;
                    inline_len += 1;
                } else {
                    spill_stack.push(f);
                }
            };

            // Push farther child first so LIFO pops and visits the nearer child first.
            if visit_l && visit_r {
                if dist_l <= dist_r {
                    push_frame(StackFrame {
                        idx: right,
                        box_dist: dist_r,
                        inh: right_inh,
                    });
                    push_frame(StackFrame {
                        idx: left,
                        box_dist: dist_l,
                        inh: left_inh,
                    });
                } else {
                    push_frame(StackFrame {
                        idx: left,
                        box_dist: dist_l,
                        inh: left_inh,
                    });
                    push_frame(StackFrame {
                        idx: right,
                        box_dist: dist_r,
                        inh: right_inh,
                    });
                }
            } else if visit_l {
                push_frame(StackFrame {
                    idx: left,
                    box_dist: dist_l,
                    inh: left_inh,
                });
            } else if visit_r {
                push_frame(StackFrame {
                    idx: right,
                    box_dist: dist_r,
                    inh: right_inh,
                });
            }
        }

        let found = heap.len();
        for i in (0..found).rev() {
            let item = heap.pop();
            points_out[i] = item.point;
            dist_sq_out[i] = item.dist;
        }
        found
    }

    pub fn box_search_vec(&self, bbox: &LtSlamIkdBox, out: &mut Vec<LtSlamPoint>) {
        out.clear();
        if self.root == NONE {
            return;
        }
        let mut inline_stack = [(NONE, None::<InheritedPush>); 128];
        inline_stack[0] = (self.root, None);
        let mut inline_len = 1usize;
        let mut spill_stack: Vec<(u32, Option<InheritedPush>)> = Vec::new();
        while inline_len > 0 || !spill_stack.is_empty() {
            let (idx, inh) = if let Some(v) = spill_stack.pop() {
                v
            } else {
                inline_len -= 1;
                inline_stack[inline_len]
            };
            let node = &self.nodes[idx as usize];
            let (eff_tree_del, eff_point_del, left_inh, right_inh) =
                Self::resolve_read_flags(node, inh);
            if eff_tree_del || box_disjoint(bbox, node) {
                continue;
            }
            if !eff_point_del && box_contains_point(bbox, &node.point) {
                out.push(node.point);
            }
            if node.right != NONE {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = (node.right, right_inh);
                    inline_len += 1;
                } else {
                    spill_stack.push((node.right, right_inh));
                }
            }
            if node.left != NONE {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = (node.left, left_inh);
                    inline_len += 1;
                } else {
                    spill_stack.push((node.left, left_inh));
                }
            }
        }
    }

    /// Writes points in `bbox` into `out_buf`. Always returns the total matching count.
    /// If `total > out_buf.len()`, the caller should reallocate to `total` and re-query.
    pub fn box_search_into(&self, bbox: &LtSlamIkdBox, out_buf: &mut [LtSlamPoint]) -> usize {
        if self.root == NONE {
            return 0;
        }
        let mut count = 0usize;
        let mut inline_stack = [(NONE, None::<InheritedPush>); 128];
        let mut inline_len = 1usize;
        inline_stack[0] = (self.root, None);
        let mut spill_stack: Vec<(u32, Option<InheritedPush>)> = Vec::new();

        while inline_len > 0 || !spill_stack.is_empty() {
            let (idx, inh) = if let Some(v) = spill_stack.pop() {
                v
            } else {
                inline_len -= 1;
                inline_stack[inline_len]
            };
            let node = &self.nodes[idx as usize];
            let (eff_tree_del, eff_point_del, left_inh, right_inh) =
                Self::resolve_read_flags(node, inh);
            if eff_tree_del || box_disjoint(bbox, node) {
                continue;
            }
            if !eff_point_del && box_contains_point(bbox, &node.point) {
                if count < out_buf.len() {
                    out_buf[count] = node.point;
                }
                count += 1;
            }
            if node.right != NONE {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = (node.right, right_inh);
                    inline_len += 1;
                } else {
                    spill_stack.push((node.right, right_inh));
                }
            }
            if node.left != NONE {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = (node.left, left_inh);
                    inline_len += 1;
                } else {
                    spill_stack.push((node.left, left_inh));
                }
            }
        }
        count
    }

    /// Writes points within Euclidean `radius` of `query` into `out_buf`.
    /// Always returns the total matching count.
    pub fn radius_search_into(
        &self,
        query: [f32; 3],
        radius: f32,
        out_buf: &mut [LtSlamPoint],
    ) -> usize {
        if self.root == NONE
            || !query[0].is_finite()
            || !query[1].is_finite()
            || !query[2].is_finite()
            || !radius.is_finite()
            || radius < 0.0
        {
            return 0;
        }
        let radius_sq = radius * radius;
        let mut count = 0usize;
        let mut inline_stack = [(NONE, None::<InheritedPush>); 128];
        let mut inline_len = 1usize;
        inline_stack[0] = (self.root, None);
        let mut spill_stack: Vec<(u32, Option<InheritedPush>)> = Vec::new();

        while inline_len > 0 || !spill_stack.is_empty() {
            let (idx, inh) = if let Some(v) = spill_stack.pop() {
                v
            } else {
                inline_len -= 1;
                inline_stack[inline_len]
            };
            let node = &self.nodes[idx as usize];
            let (eff_tree_del, eff_point_del, left_inh, right_inh) =
                Self::resolve_read_flags(node, inh);
            if eff_tree_del {
                continue;
            }
            let center = [
                (node.range_min[0] + node.range_max[0]) * 0.5,
                (node.range_min[1] + node.range_max[1]) * 0.5,
                (node.range_min[2] + node.range_max[2]) * 0.5,
            ];
            let dx = center[0] - query[0];
            let dy = center[1] - query[1];
            let dz = center[2] - query[2];
            let center_dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if center_dist > radius + node.radius_sq.sqrt() {
                continue;
            }
            if !eff_point_del && calc_dist_sq(&node.point, query) <= radius_sq {
                if count < out_buf.len() {
                    out_buf[count] = node.point;
                }
                count += 1;
            }
            if node.right != NONE {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = (node.right, right_inh);
                    inline_len += 1;
                } else {
                    spill_stack.push((node.right, right_inh));
                }
            }
            if node.left != NONE {
                if spill_stack.is_empty() && inline_len < inline_stack.len() {
                    inline_stack[inline_len] = (node.left, left_inh);
                    inline_len += 1;
                } else {
                    spill_stack.push((node.left, left_inh));
                }
            }
        }
        count
    }

    /// Writes all live (non-deleted) points into `out_buf` via lock-free read traversal.
    /// Returns the total live count (equals `valid_num()`).
    pub fn snapshot_into(&self, out_buf: &mut [LtSlamPoint]) -> usize {
        if self.root == NONE {
            return 0;
        }
        let mut count = 0usize;
        let mut stack: Vec<(u32, Option<InheritedPush>)> = Vec::with_capacity(64);
        stack.push((self.root, None));
        while let Some((idx, inh)) = stack.pop() {
            let node = &self.nodes[idx as usize];
            let (eff_tree_del, eff_point_del, left_inh, right_inh) =
                Self::resolve_read_flags(node, inh);
            if eff_tree_del {
                continue;
            }
            if !eff_point_del {
                if count < out_buf.len() {
                    out_buf[count] = node.point;
                }
                count += 1;
            }
            if node.right != NONE {
                stack.push((node.right, right_inh));
            }
            if node.left != NONE {
                stack.push((node.left, left_inh));
            }
        }
        count
    }
}
