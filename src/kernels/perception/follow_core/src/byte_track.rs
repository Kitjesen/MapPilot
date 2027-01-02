//! Self-contained pure-Rust 2D ByteTracker, YOLO person decoder, and greedy NMS.

use std::f64::consts::PI;

use crate::types::{cosine_dot, normalize_vec, normalize_vec_in_place, Detection2D, ImageBgr};

#[derive(Clone, Debug)]
pub struct TrackState {
    pub track_id: i64,
    pub bbox: [f32; 4],
    pub obs_bbox: [f32; 4],
    pub velocity: [f32; 4],
    pub score: f32,
    pub class_id: i32,
    pub det_idx: i32,
    pub unobserved_s: f64,
    pub hits: i64,
    pub is_activated: bool,
    was_missed: bool,
    obs_history: [(f64, [f32; 2]); 3],
    obs_hist_len: u8,
    appearance: Option<Vec<f32>>,
}

#[inline]
fn box_center(b: [f32; 4]) -> [f32; 2] {
    [0.5 * (b[0] + b[2]), 0.5 * (b[1] + b[3])]
}

#[inline]
fn warp_box(b: [f32; 4], t: [f32; 6]) -> [f32; 4] {
    [
        b[0] * t[0] + b[1] * t[1] + t[2],
        b[0] * t[3] + b[1] * t[4] + t[5],
        b[2] * t[0] + b[3] * t[1] + t[2],
        b[2] * t[3] + b[3] * t[4] + t[5],
    ]
}

const OCM_WEIGHT: f64 = 0.2;
const OCM_MIN_DISP_PX: f32 = 2.0;
const BOT_EMB_THRESH: f64 = 0.35;
// Relaxed vs upstream BoT-SORT (0.50) to accommodate 10-15 Hz quadruped frame gaps.
const BOT_PROX_THRESH: f64 = 0.65;
// Slightly lower than Deep OC-SORT upstream (0.95) for faster robot viewpoint adaptation.
const DA_ALPHA_BASE: f64 = 0.90;
// Round-4 post-occlusion Re-Link gates (GIoU, Rezatofighi et al. CVPR 2019 + DINO cosine).
const RELINK_EMB_THRESH: f64 = 0.28;
const RELINK_MIN_GIOU: f32 = -0.25;
const RELINK_MIN_HIOU: f32 = 0.50;
const RELINK_MAX_COST: f64 = 0.50;

#[inline]
pub fn iou_f32(a: [f32; 4], b: [f32; 4]) -> f32 {
    let ix1 = a[0].max(b[0]);
    let iy1 = a[1].max(b[1]);
    let ix2 = a[2].min(b[2]);
    let iy2 = a[3].min(b[3]);
    let inter = (ix2 - ix1).max(0.0) * (iy2 - iy1).max(0.0);
    let a1 = (a[2] - a[0]).max(0.0) * (a[3] - a[1]).max(0.0);
    let a2 = (b[2] - b[0]).max(0.0) * (b[3] - b[1]).max(0.0);
    let union = (a1 + a2 - inter).max(1e-6);
    inter / union
}

/// Vertical height IoU factor shared by Hybrid-SORT HMIoU and occlusion re-linking.
#[inline]
pub fn hiou_f32(a: [f32; 4], b: [f32; 4]) -> f32 {
    let h_inter = (a[3].min(b[3]) - a[1].max(b[1])).max(0.0);
    let h_union = (a[3].max(b[3]) - a[1].min(b[1])).max(1e-6);
    h_inter / h_union
}

/// Height-modulated IoU (Hybrid-SORT, AAAI 2024) separating foreground/background overlaps.
#[inline]
pub fn hmiou_f32(a: [f32; 4], b: [f32; 4]) -> f32 {
    iou_f32(a, b) * hiou_f32(a, b)
}

/// Generalized IoU (Rezatofighi et al., CVPR 2019) yielding graded distance when disjoint.
#[inline]
pub fn giou_f32(a: [f32; 4], b: [f32; 4]) -> f32 {
    let ix1 = a[0].max(b[0]);
    let iy1 = a[1].max(b[1]);
    let ix2 = a[2].min(b[2]);
    let iy2 = a[3].min(b[3]);
    let inter = (ix2 - ix1).max(0.0) * (iy2 - iy1).max(0.0);
    let a1 = (a[2] - a[0]).max(0.0) * (a[3] - a[1]).max(0.0);
    let a2 = (b[2] - b[0]).max(0.0) * (b[3] - b[1]).max(0.0);
    let union = (a1 + a2 - inter).max(1e-6);
    let iou = inter / union;
    let cx1 = a[0].min(b[0]);
    let cy1 = a[1].min(b[1]);
    let cx2 = a[2].max(b[2]);
    let cy2 = a[3].max(b[3]);
    let c_area = ((cx2 - cx1).max(0.0) * (cy2 - cy1).max(0.0)).max(1e-6);
    (iou - (c_area - union) / c_area).clamp(-1.0, 1.0)
}

#[inline]
fn cos_dist(a: &[f32], b: &[f32]) -> Option<f64> {
    if a.is_empty() || a.len() != b.len() {
        return None;
    }
    Some((1.0 - cosine_dot(a, b)).clamp(0.0, 1.0))
}

fn blend_unit_appearance(dst: &mut Option<Vec<f32>>, new_emb: &[f32], score: f32, low_thresh: f64) {
    let sigma = low_thresh.clamp(0.0, 0.95);
    let s = (score as f64).clamp(sigma, 1.0);
    let alpha_t =
        DA_ALPHA_BASE + (1.0 - DA_ALPHA_BASE) * (1.0 - (s - sigma) / (1.0 - sigma).max(1e-6));
    match dst {
        Some(old_emb) if old_emb.len() == new_emb.len() => {
            let a = alpha_t as f32;
            let b = (1.0 - alpha_t) as f32;
            for (o, &n) in old_emb.iter_mut().zip(new_emb.iter()) {
                *o = a * *o + b * n;
            }
            if !normalize_vec_in_place(old_emb) {
                old_emb.copy_from_slice(new_emb);
            }
        }
        _ => *dst = Some(new_emb.to_vec()),
    }
}

/// Greedy class-aware NMS returning indices in descending score order per class.
pub fn nms_by_class(
    boxes: &[[f32; 4]],
    scores: &[f32],
    classes: &[i64],
    iou_thr: f64,
) -> Vec<usize> {
    let n = boxes.len().min(scores.len()).min(classes.len());
    if n == 0 {
        return Vec::new();
    }
    if !boxes[..n].iter().all(|b| b.iter().all(|v| v.is_finite()))
        || !scores[..n].iter().all(|v| v.is_finite())
    {
        return Vec::new();
    }
    let mut by_class: Vec<(i64, usize)> = (0..n).map(|i| (classes[i], i)).collect();
    by_class.sort_unstable();
    let thr = iou_thr as f32;
    let mut keep = Vec::with_capacity(n.min(64));
    let mut pos = 0usize;
    while pos < n {
        let cid = by_class[pos].0;
        let start = pos;
        while pos < n && by_class[pos].0 == cid {
            pos += 1;
        }
        let mut order: Vec<usize> = by_class[start..pos].iter().map(|&(_, i)| i).collect();
        order.sort_by(|&a, &b| scores[b].total_cmp(&scores[a]).then_with(|| a.cmp(&b)));
        let mut suppressed = vec![false; order.len()];
        for i in 0..order.len() {
            if suppressed[i] {
                continue;
            }
            let ki = order[i];
            keep.push(ki);
            for j in (i + 1)..order.len() {
                if !suppressed[j] && iou_f32(boxes[ki], boxes[order[j]]) >= thr {
                    suppressed[j] = true;
                }
            }
        }
    }
    keep
}

/// Decode fixed `[5, 8400]` YOLO person TensorRT output into filtered `Detection2D`s.
#[allow(clippy::too_many_arguments)]
pub fn decode_yolo_person(
    output: &[f32],
    image_width: u32,
    image_height: u32,
    scale: f64,
    left: i32,
    top: i32,
    min_score: f32,
    iou_threshold: f64,
    min_box_size_px: i32,
    max_detections: usize,
) -> Vec<Detection2D> {
    const CANDIDATES: usize = 8400;
    if output.len() < 5 * CANDIDATES || image_width == 0 || image_height == 0 || scale <= 0.0 {
        return Vec::new();
    }
    let iw = image_width as f32;
    let ih = image_height as f32;
    let min_sz = min_box_size_px.max(0) as f32;
    let inv_s = (1.0 / scale) as f32;
    let l = left as f32;
    let t = top as f32;

    let mut boxes = Vec::new();
    let mut scores = Vec::new();
    let mut classes = Vec::new();
    let scores_row = &output[4 * CANDIDATES..5 * CANDIDATES];
    for (chunk_idx, sc) in scores_row.chunks_exact(8).enumerate() {
        // Vectorizable 8-lane threshold check skips ~99.8% of anchor blocks in one mask.
        let hit = (sc[0] >= min_score)
            | (sc[1] >= min_score)
            | (sc[2] >= min_score)
            | (sc[3] >= min_score)
            | (sc[4] >= min_score)
            | (sc[5] >= min_score)
            | (sc[6] >= min_score)
            | (sc[7] >= min_score);
        if !hit {
            continue;
        }
        let base = chunk_idx * 8;
        for k in 0..8 {
            let score = sc[k];
            if !(score >= min_score) || !score.is_finite() {
                continue;
            }
            let i = base + k;
            let cx = output[i];
            let cy = output[CANDIDATES + i];
            let bw = output[2 * CANDIDATES + i];
            let bh = output[3 * CANDIDATES + i];
            if !(cx.is_finite() && cy.is_finite() && bw.is_finite() && bh.is_finite()) {
                continue;
            }
            let half_w = bw * 0.5;
            let half_h = bh * 0.5;
            let x1 = ((cx - half_w - l) * inv_s).clamp(0.0, iw);
            let y1 = ((cy - half_h - t) * inv_s).clamp(0.0, ih);
            let x2 = ((cx + half_w - l) * inv_s).clamp(0.0, iw);
            let y2 = ((cy + half_h - t) * inv_s).clamp(0.0, ih);
            if (x2 - x1) < min_sz || (y2 - y1) < min_sz {
                continue;
            }
            boxes.push([x1, y1, x2, y2]);
            scores.push(score);
            classes.push(0i64);
        }
    }

    let keep = nms_by_class(&boxes, &scores, &classes, iou_threshold);
    keep.into_iter()
        .take(max_detections)
        .map(|idx| Detection2D {
            bbox: boxes[idx],
            score: scores[idx],
            label: "person".to_owned(),
            class_id: 0,
            track_id: None,
            dino_feature: None,
        })
        .collect()
}

#[derive(Debug, Default)]
struct LsapWorkspace {
    u: Vec<f64>,
    v: Vec<f64>,
    shortest_path_costs: Vec<f64>,
    path: Vec<usize>,
    col4row: Vec<usize>,
    row4col: Vec<usize>,
    sr: Vec<bool>,
    sc: Vec<bool>,
    remaining: Vec<usize>,
    assign: Vec<f64>,
    d_matched: Vec<bool>,
}

impl LsapWorkspace {
    fn solve_square(&mut self, n: usize, cost: &[f64]) -> Result<&[usize], &'static str> {
        if n == 0 {
            self.col4row.clear();
            return Ok(&self.col4row);
        }
        if cost.len() < n * n || !cost[..n * n].iter().all(|v| v.is_finite()) {
            return Err("cost matrix is infeasible");
        }
        self.u.resize(n, 0.0);
        self.u.fill(0.0);
        self.v.resize(n, 0.0);
        self.v.fill(0.0);
        self.shortest_path_costs.resize(n, 0.0);
        self.path.resize(n, usize::MAX);
        self.path.fill(usize::MAX);
        self.col4row.resize(n, usize::MAX);
        self.col4row.fill(usize::MAX);
        self.row4col.resize(n, usize::MAX);
        self.row4col.fill(usize::MAX);
        self.sr.resize(n, false);
        self.sc.resize(n, false);
        self.remaining.resize(n, 0);

        for cur_row in 0..n {
            let mut min_val = 0.0_f64;
            let mut num_remaining = n;
            for it in 0..n {
                self.remaining[it] = n - it - 1;
            }
            self.sr.fill(false);
            self.sc.fill(false);
            self.shortest_path_costs.fill(f64::INFINITY);

            let mut i = cur_row;
            let mut sink = usize::MAX;
            while sink == usize::MAX {
                self.sr[i] = true;
                let mut index = usize::MAX;
                let mut lowest = f64::INFINITY;
                let row_off = i * n;
                for it in 0..num_remaining {
                    let j = self.remaining[it];
                    let r = min_val + cost[row_off + j] - self.u[i] - self.v[j];
                    if r < self.shortest_path_costs[j] {
                        self.path[j] = i;
                        self.shortest_path_costs[j] = r;
                    }
                    if self.shortest_path_costs[j] < lowest
                        || (self.shortest_path_costs[j] == lowest && self.row4col[j] == usize::MAX)
                    {
                        lowest = self.shortest_path_costs[j];
                        index = it;
                    }
                }
                min_val = lowest;
                if !min_val.is_finite() {
                    return Err("cost matrix is infeasible");
                }
                let j = self.remaining[index];
                if self.row4col[j] == usize::MAX {
                    sink = j;
                } else {
                    i = self.row4col[j];
                }
                self.sc[j] = true;
                num_remaining -= 1;
                self.remaining[index] = self.remaining[num_remaining];
            }

            self.u[cur_row] += min_val;
            for ii in 0..n {
                if self.sr[ii] && ii != cur_row {
                    self.u[ii] += min_val - self.shortest_path_costs[self.col4row[ii]];
                }
            }
            for jj in 0..n {
                if self.sc[jj] {
                    self.v[jj] -= min_val - self.shortest_path_costs[jj];
                }
            }
            let mut j = sink;
            loop {
                let ri = self.path[j];
                self.row4col[j] = ri;
                std::mem::swap(&mut self.col4row[ri], &mut j);
                if ri == cur_row {
                    break;
                }
            }
        }
        Ok(&self.col4row)
    }
}

/// Jonker-Volgenant / Crouse shortest-augmenting-path solver on an `n x n` matrix.
pub fn solve_square_lsap(n: usize, cost: &[f64]) -> Result<Vec<usize>, &'static str> {
    let mut ws = LsapWorkspace::default();
    ws.solve_square(n, cost).map(|s| s.to_vec())
}

const CMC_CW: usize = 80;
const CMC_CH: usize = 60;
const CMC_FW: usize = 160;
const CMC_FH: usize = 120;

/// Zero-allocation coarse-to-fine 2D camera translation estimator with optional odom prior.
#[derive(Debug, Default)]
pub(crate) struct CameraShiftEstimator {
    has_prev: bool,
    prev_dims: (u32, u32),
    prev_small: Vec<u8>,
    curr_small: Vec<u8>,
    prev_mid: Vec<u8>,
    curr_mid: Vec<u8>,
}

impl CameraShiftEstimator {
    pub(crate) fn reset(&mut self) {
        self.has_prev = false;
    }

    pub(crate) fn seed(&mut self, img: &ImageBgr, detections: &[Detection2D]) {
        if !img.is_valid() || img.width < 32 || img.height < 32 {
            self.has_prev = false;
            return;
        }
        self.fill_mid_and_small(img, detections);
        std::mem::swap(&mut self.prev_small, &mut self.curr_small);
        std::mem::swap(&mut self.prev_mid, &mut self.curr_mid);
        self.prev_dims = (img.width, img.height);
        self.has_prev = true;
    }

    fn fill_mid_and_small(&mut self, img: &ImageBgr, detections: &[Detection2D]) {
        self.curr_mid.resize(CMC_FW * CMC_FH, 0);
        self.curr_small.resize(CMC_CW * CMC_CH, 0);
        let src_w = img.width as usize;
        let src_h = img.height as usize;
        let src_stride = src_w * 3;
        let mut sum: u32 = 0;

        if src_w % CMC_FW == 0 {
            let x_step = (src_w / CMC_FW) * 3;
            let block_bytes = x_step * 8;
            for y in 0..CMC_FH {
                let sy = (y * src_h) / CMC_FH;
                let row = &img.data[sy * src_stride..(sy + 1) * src_stride];
                let dst = &mut self.curr_mid[y * CMC_FW..(y + 1) * CMC_FW];
                for (dc, sc) in dst.chunks_exact_mut(8).zip(row.chunks_exact(block_bytes)) {
                    let mut b = [0u32; 8];
                    let mut g = [0u32; 8];
                    let mut r = [0u32; 8];
                    for k in 0..8 {
                        let o = k * x_step;
                        b[k] = sc[o] as u32;
                        g[k] = sc[o + 1] as u32;
                        r[k] = sc[o + 2] as u32;
                    }
                    let mut luma_sum = 0u32;
                    for k in 0..8 {
                        let v = (77 * r[k] + 150 * g[k] + 29 * b[k]) >> 8;
                        dc[k] = v as u8;
                        luma_sum += v;
                    }
                    sum += luma_sum;
                }
            }
        } else {
            let mut x_off = [0usize; CMC_FW];
            for (x, slot) in x_off.iter_mut().enumerate() {
                *slot = ((x * src_w) / CMC_FW) * 3;
            }
            for y in 0..CMC_FH {
                let sy = (y * src_h) / CMC_FH;
                let row = &img.data[sy * src_stride..(sy + 1) * src_stride];
                let dst = &mut self.curr_mid[y * CMC_FW..(y + 1) * CMC_FW];
                for (pixel, &p) in dst.iter_mut().zip(x_off.iter()) {
                    let v = (77_u32 * row[p + 2] as u32
                        + 150_u32 * row[p + 1] as u32
                        + 29_u32 * row[p] as u32)
                        >> 8;
                    *pixel = v as u8;
                    sum += v;
                }
            }
        }

        let fill = (sum / (CMC_FW * CMC_FH) as u32) as u8;
        let scale_x = CMC_FW as f32 / (src_w as f32);
        let scale_y = CMC_FH as f32 / (src_h as f32);
        for d in detections {
            let b = d.bbox;
            let x1 = ((b[0] * scale_x).floor() as isize).clamp(0, CMC_FW as isize) as usize;
            let y1 = ((b[1] * scale_y).floor() as isize).clamp(0, CMC_FH as isize) as usize;
            let x2 = ((b[2] * scale_x).ceil() as isize).clamp(0, CMC_FW as isize) as usize;
            let y2 = ((b[3] * scale_y).ceil() as isize).clamp(0, CMC_FH as isize) as usize;
            for y in y1..y2 {
                self.curr_mid[y * CMC_FW + x1..y * CMC_FW + x2].fill(fill);
            }
        }

        for cy in 0..CMC_CH {
            let r0 = &self.curr_mid[(cy * 2) * CMC_FW..(cy * 2 + 1) * CMC_FW];
            let r1 = &self.curr_mid[(cy * 2 + 1) * CMC_FW..(cy * 2 + 2) * CMC_FW];
            let dst = &mut self.curr_small[cy * CMC_CW..(cy + 1) * CMC_CW];
            for (cx, pixel) in dst.iter_mut().enumerate() {
                let x = cx * 2;
                let avg =
                    (r0[x] as u32 + r0[x + 1] as u32 + r1[x] as u32 + r1[x + 1] as u32 + 2) >> 2;
                *pixel = avg as u8;
            }
        }
    }

    #[inline(always)]
    fn row_sad(c_row: &[u8], p_row: &[u8]) -> u32 {
        let mut s = 0u32;
        let c32 = c_row.chunks_exact(32);
        let p32 = p_row.chunks_exact(32);
        let c_rem = c32.remainder();
        let p_rem = p32.remainder();
        for (cc, pc) in c32.zip(p32) {
            let mut acc = 0u32;
            for i in 0..32 {
                acc += cc[i].abs_diff(pc[i]) as u32;
            }
            s += acc;
        }
        for (&a, &b) in c_rem.iter().zip(p_rem.iter()) {
            s += a.abs_diff(b) as u32;
        }
        s
    }

    #[inline]
    fn mad_shift_bounded(
        curr: &[u8],
        prev: &[u8],
        w: usize,
        h: usize,
        dx: isize,
        dy: isize,
        stride_step: usize,
        best_mad: f32,
    ) -> f32 {
        let margin_x = (w / 10).max(2) as isize;
        let margin_y = (h / 10).max(2) as isize;
        let x_start = margin_x.max(margin_x + dx);
        let x_end = (w as isize - margin_x).min(w as isize - margin_x + dx);
        let y_start = margin_y.max(margin_y + dy);
        let y_end = (h as isize - margin_y).min(h as isize - margin_y + dy);
        if x_end - x_start < (w as isize / 4) || y_end - y_start < (h as isize / 4) {
            return f32::INFINITY;
        }
        let xs = x_start as usize;
        let xe = x_end as usize;
        let ys = y_start as usize;
        let ye = y_end as usize;
        let row_w = xe - xs;
        let rows = (ye - ys).div_ceil(stride_step);
        let cnt = (rows * row_w) as u64;
        if cnt == 0 {
            return f32::INFINITY;
        }
        let cutoff_sad = if best_mad.is_finite() {
            let lim = (best_mad as f64) * (cnt as f64);
            if lim >= u64::MAX as f64 {
                u64::MAX
            } else {
                lim.ceil() as u64
            }
        } else {
            u64::MAX
        };
        let pxs = (x_start - dx) as usize;
        let pxe = (x_end - dx) as usize;
        let mut sad = 0u64;
        for y in (ys..ye).step_by(stride_step) {
            let py = (y as isize - dy) as usize;
            let c_row = &curr[y * w + xs..y * w + xe];
            let p_row = &prev[py * w + pxs..py * w + pxe];
            sad += Self::row_sad(c_row, p_row) as u64;
            if sad >= cutoff_sad {
                return f32::INFINITY;
            }
        }
        (sad as f32) / (cnt as f32)
    }

    #[inline]
    fn mad_shift(
        curr: &[u8],
        prev: &[u8],
        w: usize,
        h: usize,
        dx: isize,
        dy: isize,
        stride_step: usize,
    ) -> f32 {
        Self::mad_shift_bounded(curr, prev, w, h, dx, dy, stride_step, f32::INFINITY)
    }

    pub(crate) fn estimate_with_prior(
        &mut self,
        img: &ImageBgr,
        detections: &[Detection2D],
        prior_shift: [f32; 2],
    ) -> [f32; 6] {
        let identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0];
        if !img.is_valid() || img.width < 32 || img.height < 32 {
            self.has_prev = false;
            return identity;
        }
        self.fill_mid_and_small(img, detections);
        let mut out = identity;
        if self.has_prev && self.prev_dims == (img.width, img.height) {
            let sx_c = img.width as f32 / CMC_CW as f32;
            let sy_c = img.height as f32 / CMC_CH as f32;
            let sx_f = img.width as f32 / CMC_FW as f32;
            let sy_f = img.height as f32 / CMC_FH as f32;

            let p_dx_c = (prior_shift[0] / sx_c).round().clamp(-30.0, 30.0) as isize;
            let p_dy_c = (prior_shift[1] / sy_c).round().clamp(-15.0, 15.0) as isize;

            // Step 1: seed best_mad at prior (exact argmin preserved) so branch-and-bound
            // aborts high-SAD shifts after a few rows; center-out order tightens cutoff early.
            let mut best_dx_c = p_dx_c;
            let mut best_dy_c = p_dy_c;
            let mut best_mad_c = Self::mad_shift(
                &self.curr_small,
                &self.prev_small,
                CMC_CW,
                CMC_CH,
                p_dx_c,
                p_dy_c,
                2,
            );
            const DY_ORDER: [isize; 9] = [0, 1, -1, 2, -2, 3, -3, 4, -4];
            const DX_ORDER: [isize; 13] = [0, 2, -2, 4, -4, 6, -6, 8, -8, 10, -10, 12, -12];
            for &dy_off in &DY_ORDER {
                let dy = p_dy_c + dy_off;
                for &dx_off in &DX_ORDER {
                    if dx_off == 0 && dy_off == 0 {
                        continue;
                    }
                    let dx = p_dx_c + dx_off;
                    let mad = Self::mad_shift_bounded(
                        &self.curr_small,
                        &self.prev_small,
                        CMC_CW,
                        CMC_CH,
                        dx,
                        dy,
                        2,
                        best_mad_c,
                    );
                    if mad < best_mad_c {
                        best_mad_c = mad;
                        best_dx_c = dx;
                        best_dy_c = dy;
                    }
                }
            }
            let (cdx0, cdy0) = (best_dx_c, best_dy_c);
            for dy in (cdy0 - 1)..=(cdy0 + 1) {
                for dx in (cdx0 - 1)..=(cdx0 + 1) {
                    if dx == cdx0 && dy >= p_dy_c - 4 && dy <= p_dy_c + 4 {
                        continue;
                    }
                    let mad = Self::mad_shift_bounded(
                        &self.curr_small,
                        &self.prev_small,
                        CMC_CW,
                        CMC_CH,
                        dx,
                        dy,
                        2,
                        best_mad_c,
                    );
                    if mad < best_mad_c {
                        best_mad_c = mad;
                        best_dx_c = dx;
                        best_dy_c = dy;
                    }
                }
            }

            // Step 2: refine on 160x120 using branch-and-bound seeded at the coarse peak.
            // Only the 4 neighbors of the final winner need exact MAD for sub-pixel interpolation.
            let prior_mag = prior_shift[0].hypot(prior_shift[1]);
            let (base_dx_f, base_dy_f) = (best_dx_c * 2, best_dy_c * 2);
            let mut best_dx_f = base_dx_f;
            let mut best_dy_f = base_dy_f;
            let mut best_mad_f = Self::mad_shift(
                &self.curr_mid,
                &self.prev_mid,
                CMC_FW,
                CMC_FH,
                base_dx_f,
                base_dy_f,
                4,
            );
            let mut fine_grid = [f32::INFINITY; 25];
            fine_grid[12] = best_mad_f;
            let mut from_primary = true;
            const FINE_ORD: [isize; 5] = [0, 1, -1, 2, -2];
            for &oy in &FINE_ORD {
                let dy = base_dy_f + oy;
                for &ox in &FINE_ORD {
                    if ox == 0 && oy == 0 {
                        continue;
                    }
                    let dx = base_dx_f + ox;
                    let mad = Self::mad_shift_bounded(
                        &self.curr_mid,
                        &self.prev_mid,
                        CMC_FW,
                        CMC_FH,
                        dx,
                        dy,
                        4,
                        best_mad_f,
                    );
                    if mad < best_mad_f {
                        fine_grid[((oy + 2) * 5 + (ox + 2)) as usize] = mad;
                        best_mad_f = mad;
                        best_dx_f = dx;
                        best_dy_f = dy;
                    }
                }
            }
            if prior_mag >= 4.0 {
                let p_dx_f = (prior_shift[0] / sx_f).round() as isize;
                let p_dy_f = (prior_shift[1] / sy_f).round() as isize;
                if (p_dx_f - base_dx_f).abs() > 1 || (p_dy_f - base_dy_f).abs() > 1 {
                    for &oy in &FINE_ORD {
                        let dy = p_dy_f + oy;
                        for &ox in &FINE_ORD {
                            let dx = p_dx_f + ox;
                            let mad = Self::mad_shift_bounded(
                                &self.curr_mid,
                                &self.prev_mid,
                                CMC_FW,
                                CMC_FH,
                                dx,
                                dy,
                                4,
                                best_mad_f,
                            );
                            if mad < best_mad_f {
                                best_mad_f = mad;
                                best_dx_f = dx;
                                best_dy_f = dy;
                                from_primary = false;
                            }
                        }
                    }
                }
            }

            let fine_lookup = |dx: isize, dy: isize| -> f32 {
                if from_primary {
                    let ox = dx - (base_dx_f - 2);
                    let oy = dy - (base_dy_f - 2);
                    if (0..5).contains(&ox) && (0..5).contains(&oy) {
                        let cached = fine_grid[(oy * 5 + ox) as usize];
                        if cached.is_finite() {
                            return cached;
                        }
                    }
                }
                Self::mad_shift(&self.curr_mid, &self.prev_mid, CMC_FW, CMC_FH, dx, dy, 4)
            };

            // Sub-pixel parabolic refinement around fine peak.
            if best_dx_f != 0 || best_dy_f != 0 {
                let zero_mad = fine_lookup(0, 0);
                if best_mad_f < zero_mad * 0.85 {
                    let m_l = fine_lookup(best_dx_f - 1, best_dy_f);
                    let m_r = fine_lookup(best_dx_f + 1, best_dy_f);
                    let denom_x = 2.0 * (m_l - 2.0 * best_mad_f + m_r);
                    let sub_x = if denom_x.is_finite()
                        && denom_x > 1e-4
                        && m_l.is_finite()
                        && m_r.is_finite()
                    {
                        ((m_l - m_r) / denom_x).clamp(-0.5, 0.5)
                    } else {
                        0.0
                    };
                    let m_u = fine_lookup(best_dx_f, best_dy_f - 1);
                    let m_d = fine_lookup(best_dx_f, best_dy_f + 1);
                    let denom_y = 2.0 * (m_u - 2.0 * best_mad_f + m_d);
                    let sub_y = if denom_y.is_finite()
                        && denom_y > 1e-4
                        && m_u.is_finite()
                        && m_d.is_finite()
                    {
                        ((m_u - m_d) / denom_y).clamp(-0.5, 0.5)
                    } else {
                        0.0
                    };
                    out[2] = (best_dx_f as f32 + sub_x) * sx_f;
                    out[5] = (best_dy_f as f32 + sub_y) * sy_f;
                } else if prior_mag >= 4.0 {
                    out[2] = prior_shift[0];
                    out[5] = prior_shift[1];
                }
            } else if prior_mag >= 4.0 {
                out[2] = prior_shift[0];
                out[5] = prior_shift[1];
            }
        }
        std::mem::swap(&mut self.prev_small, &mut self.curr_small);
        std::mem::swap(&mut self.prev_mid, &mut self.curr_mid);
        self.prev_dims = (img.width, img.height);
        self.has_prev = true;
        out
    }
}

#[derive(Debug)]
pub struct ByteTracker2D {
    pub track_high_thresh: f64,
    pub track_low_thresh: f64,
    pub new_track_thresh: f64,
    pub match_thresh: f64,
    pub low_match_thresh: f64,
    pub frame_period_s: f64,
    pub max_unobserved_s: f64,
    tracks: Vec<TrackState>,
    next_track_id: i64,
    last_timestamp: Option<f64>,
    synthetic_ts: f64,
    last_img_dims: Option<(f32, f32)>,
    camera_motion: CameraShiftEstimator,
    lsap_ws: LsapWorkspace,
}

impl Default for ByteTracker2D {
    fn default() -> Self {
        Self::new(30, 0.25, 0.1, 0.25, 30, 0.8, 0.5)
    }
}

impl ByteTracker2D {
    pub fn new(
        frame_rate: u32,
        track_high_thresh: f64,
        track_low_thresh: f64,
        new_track_thresh: f64,
        track_buffer: u32,
        match_thresh: f64,
        low_match_thresh: f64,
    ) -> Self {
        let fr = frame_rate.max(1) as f64;
        let frame_period_s = 1.0 / fr;
        let buf_frames = ((track_buffer as f64) * fr / 30.0).round().max(0.0);
        Self {
            track_high_thresh,
            track_low_thresh,
            new_track_thresh,
            match_thresh,
            low_match_thresh,
            frame_period_s,
            max_unobserved_s: buf_frames * frame_period_s,
            tracks: Vec::new(),
            next_track_id: 1,
            last_timestamp: None,
            synthetic_ts: 0.0,
            last_img_dims: None,
            camera_motion: CameraShiftEstimator::default(),
            lsap_ws: LsapWorkspace::default(),
        }
    }

    pub fn reset(&mut self) {
        self.tracks.clear();
        self.next_track_id = 1;
        self.last_timestamp = None;
        self.synthetic_ts = 0.0;
        self.last_img_dims = None;
        self.camera_motion.reset();
    }

    pub fn update_track_appearance(&mut self, track_id: i64, feat: &[f32], score: f32) {
        let low_thresh = self.track_low_thresh;
        let Some(tr) = self.tracks.iter_mut().find(|tr| tr.track_id == track_id) else {
            return;
        };
        if let Some(normed) = normalize_vec(feat) {
            blend_unit_appearance(&mut tr.appearance, &normed, score, low_thresh);
        }
    }

    pub fn has_missed_tracks_with_appearance(&self) -> bool {
        self.tracks
            .iter()
            .any(|tr| !tr.is_activated && tr.appearance.is_some())
    }

    pub fn update(
        &mut self,
        detections: &[Detection2D],
        frame: Option<&ImageBgr>,
        timestamp: Option<f64>,
    ) -> Vec<Detection2D> {
        self.update_with_camera_shift(detections, frame, timestamp, [0.0, 0.0])
    }

    pub fn update_with_yaw_delta(
        &mut self,
        detections: &[Detection2D],
        frame: Option<&ImageBgr>,
        timestamp: Option<f64>,
        yaw_delta_rad: f32,
        fx: f32,
    ) -> Vec<Detection2D> {
        self.update_with_camera_shift(
            detections,
            frame,
            timestamp,
            Self::yaw_shift(yaw_delta_rad, fx),
        )
    }

    /// Return active tracks in track-ID order with their source indices in this frame.
    pub fn update_with_yaw_delta_indexed(
        &mut self,
        detections: &[Detection2D],
        image: Option<&ImageBgr>,
        ts: Option<f64>,
        yaw_delta_rad: f32,
        fx: f32,
    ) -> Vec<(usize, Detection2D)> {
        self.track_frame(detections, image, ts, Self::yaw_shift(yaw_delta_rad, fx))
            .collect()
    }

    fn yaw_shift(yaw_delta_rad: f32, fx: f32) -> [f32; 2] {
        let dx = if yaw_delta_rad.is_finite() && fx.is_finite() && fx > 0.0 {
            fx * yaw_delta_rad
        } else {
            0.0
        };
        [dx, 0.0]
    }

    /// Minimal OC-SORT extension (OCM + OCR + ORU, cf. noahcao/OC_SORT@8462e7e) over
    /// two-stage ByteTrack + 2D CMC + optional full-attitude `[dx, dy]` optical shift prior.
    pub fn update_with_camera_shift(
        &mut self,
        detections: &[Detection2D],
        frame: Option<&ImageBgr>,
        timestamp: Option<f64>,
        prior_shift: [f32; 2],
    ) -> Vec<Detection2D> {
        self.track_frame(detections, frame, timestamp, prior_shift)
            .map(|(_, det)| det)
            .collect()
    }

    fn track_frame<'a>(
        &'a mut self,
        detections: &'a [Detection2D],
        frame: Option<&ImageBgr>,
        timestamp: Option<f64>,
        prior_shift: [f32; 2],
    ) -> impl Iterator<Item = (usize, Detection2D)> + 'a {
        let (dt, obs_ts) = match timestamp {
            Some(ts) => {
                let d = self
                    .last_timestamp
                    .map_or(self.frame_period_s, |prev| (ts - prev).max(0.0));
                self.last_timestamp = Some(ts);
                self.synthetic_ts = ts;
                (d, ts)
            }
            None => {
                self.synthetic_ts += self.frame_period_s;
                (self.frame_period_s, self.synthetic_ts)
            }
        };
        if let Some(img) = frame {
            if img.is_valid() {
                self.last_img_dims = Some((img.width as f32, img.height as f32));
            }
        }
        let prior = [
            if prior_shift[0].is_finite() {
                prior_shift[0]
            } else {
                0.0
            },
            if prior_shift[1].is_finite() {
                prior_shift[1]
            } else {
                0.0
            },
        ];
        let cam_xf = if self.tracks.is_empty() {
            if let Some(img) = frame {
                if detections
                    .iter()
                    .any(|d| (d.score as f64) >= self.new_track_thresh)
                {
                    self.camera_motion.seed(img, detections);
                } else {
                    self.camera_motion.reset();
                }
            }
            None
        } else {
            frame.map(|img| {
                self.camera_motion
                    .estimate_with_prior(img, detections, prior)
            })
        };

        let coast_damp = (-dt / 0.5).exp() as f32;
        for tr in &mut self.tracks {
            let dt_f = dt as f32;
            tr.was_missed = !tr.is_activated;
            if tr.unobserved_s > 0.0 {
                for v in &mut tr.velocity {
                    *v *= coast_damp;
                }
            }
            for k in 0..4 {
                tr.bbox[k] += tr.velocity[k] * dt_f;
            }
            tr.unobserved_s += dt;
            tr.is_activated = false;
            if let Some(t) = cam_xf {
                tr.bbox = warp_box(tr.bbox, t);
                tr.obs_bbox = warp_box(tr.obs_bbox, t);
                for h in 0..(tr.obs_hist_len as usize) {
                    let [cx, cy] = tr.obs_history[h].1;
                    tr.obs_history[h].1 =
                        [cx * t[0] + cy * t[1] + t[2], cx * t[3] + cy * t[4] + t[5]];
                }
            } else if prior[0] != 0.0 || prior[1] != 0.0 {
                tr.bbox[0] += prior[0];
                tr.bbox[2] += prior[0];
                tr.bbox[1] += prior[1];
                tr.bbox[3] += prior[1];
                tr.obs_bbox[0] += prior[0];
                tr.obs_bbox[2] += prior[0];
                tr.obs_bbox[1] += prior[1];
                tr.obs_bbox[3] += prior[1];
                for h in 0..(tr.obs_hist_len as usize) {
                    tr.obs_history[h].1[0] += prior[0];
                    tr.obs_history[h].1[1] += prior[1];
                }
            }
            if tr.unobserved_s > dt {
                if let Some((iw, ih)) = self.last_img_dims {
                    let bw = (tr.bbox[2] - tr.bbox[0]).max(1.0);
                    let bh = (tr.bbox[3] - tr.bbox[1]).max(1.0);
                    let cx = (0.5 * (tr.bbox[0] + tr.bbox[2])).clamp(-0.25 * iw, 1.25 * iw);
                    let cy = (0.5 * (tr.bbox[1] + tr.bbox[3])).clamp(-0.25 * ih, 1.25 * ih);
                    tr.bbox = [cx - 0.5 * bw, cy - 0.5 * bh, cx + 0.5 * bw, cy + 0.5 * bh];
                }
            }
        }
        let expire_limit = self.max_unobserved_s + 1e-9;
        self.tracks.retain(|tr| tr.unobserved_s <= expire_limit);

        let mut det_embeds: Vec<Option<Vec<f32>>> = if detections
            .iter()
            .any(|d| d.dino_feature.is_some())
        {
            detections
                .iter()
                .map(|d| d.dino_feature.as_deref().and_then(normalize_vec))
                .collect()
        } else {
            Vec::new()
        };

        let mut high_idx = Vec::new();
        let mut low_idx = Vec::new();
        for (i, d) in detections.iter().enumerate() {
            let s = d.score as f64;
            if s >= self.track_high_thresh {
                high_idx.push(i);
            } else if s >= self.track_low_thresh && s < self.track_high_thresh {
                low_idx.push(i);
            }
        }

        let all_tracks: Vec<usize> = (0..self.tracks.len()).collect();
        let unmatched_high = self.associate_subset(
            &all_tracks,
            &high_idx,
            detections,
            &det_embeds,
            self.match_thresh,
            obs_ts,
            true,
            false,
        );
        let remaining_for_low: Vec<usize> = self
            .tracks
            .iter()
            .enumerate()
            .filter(|(_, tr)| !tr.is_activated)
            .map(|(i, _)| i)
            .collect();
        self.associate_subset(
            &remaining_for_low,
            &low_idx,
            detections,
            &det_embeds,
            self.low_match_thresh,
            obs_ts,
            false,
            false,
        );

        // OCR: recover missed tracks against their last observed bbox before spawning new tracks.
        let ocr_tracks: Vec<usize> = self
            .tracks
            .iter()
            .enumerate()
            .filter(|(_, tr)| tr.was_missed && !tr.is_activated)
            .map(|(i, _)| i)
            .collect();
        let unmatched_after_ocr = self.associate_subset(
            &ocr_tracks,
            &unmatched_high,
            detections,
            &det_embeds,
            self.match_thresh,
            obs_ts,
            false,
            true,
        );

        // Round-4: Re-link remaining missed tracks shifted beyond 2D IoU overlap using GIoU + DINO.
        let relink_tracks: Vec<usize> = self
            .tracks
            .iter()
            .enumerate()
            .filter(|(_, tr)| tr.was_missed && !tr.is_activated && tr.appearance.is_some())
            .map(|(i, _)| i)
            .collect();
        let unmatched_final = self.relink_appearance_giou(
            &relink_tracks,
            &unmatched_after_ocr,
            detections,
            &det_embeds,
            obs_ts,
        );

        for di in unmatched_final {
            let d = &detections[di];
            if (d.score as f64) < self.new_track_thresh {
                continue;
            }
            let id = self.next_track_id;
            self.next_track_id += 1;
            self.tracks.push(TrackState {
                track_id: id,
                bbox: d.bbox,
                obs_bbox: d.bbox,
                velocity: [0.0; 4],
                score: d.score,
                class_id: d.class_id,
                det_idx: di as i32,
                unobserved_s: 0.0,
                hits: 1,
                is_activated: true,
                was_missed: false,
                obs_history: [
                    (obs_ts, box_center(d.bbox)),
                    (0.0, [0.0; 2]),
                    (0.0, [0.0; 2]),
                ],
                obs_hist_len: 1,
                appearance: det_embeds.get_mut(di).and_then(Option::take),
            });
        }

        // New tracks append in ID order and expiration preserves that order.
        self.tracks
            .iter()
            .filter(|tr| tr.is_activated)
            .map(move |tr| {
                let idx = tr.det_idx as usize;
                let src = &detections[idx];
                (
                    idx,
                    Detection2D {
                        bbox: tr.bbox,
                        score: tr.score,
                        label: src.label.clone(),
                        class_id: tr.class_id,
                        track_id: Some(tr.track_id),
                        dino_feature: src.dino_feature.clone(),
                    },
                )
            })
    }

    fn ocm_cost_adjustment(tr: &TrackState, det: &Detection2D) -> f64 {
        let len = tr.obs_hist_len as usize;
        if len < 2 {
            return 0.0;
        }
        let oldest = tr.obs_history[0].1;
        let newest = tr.obs_history[len - 1].1;
        let vtx = newest[0] - oldest[0];
        let vty = newest[1] - oldest[1];
        let nt = vtx.hypot(vty);
        if nt < OCM_MIN_DISP_PX {
            return 0.0;
        }
        let dc = box_center(det.bbox);
        let vdx = dc[0] - newest[0];
        let vdy = dc[1] - newest[1];
        let nd = vdx.hypot(vdy);
        if nd < OCM_MIN_DISP_PX {
            return 0.0;
        }
        let cos_a = (((vtx * vdx + vty * vdy) / (nt * nd)) as f64).clamp(-1.0, 1.0);
        let theta = cos_a.acos();
        OCM_WEIGHT * (det.score as f64).max(0.0) * (0.5 - theta / PI)
    }

    fn apply_match_update(
        &mut self,
        ti: usize,
        di: usize,
        det: &Detection2D,
        new_emb: Option<&[f32]>,
        obs_ts: f64,
    ) {
        let low_thresh = self.track_low_thresh;
        let tr = &mut self.tracks[ti];
        if tr.unobserved_s > 0.0 {
            let dt = tr.unobserved_s.max(0.05);
            let inv_dt = 1.0 / dt;
            let vel_alpha = 0.3 * (det.score as f64).clamp(0.15, 1.0);
            for k in 0..4 {
                let measured = ((det.bbox[k] - tr.obs_bbox[k]) as f64) * inv_dt;
                if tr.was_missed {
                    // ORU: reset velocity directly from recovered displacement instead of decaying EMA.
                    tr.velocity[k] = measured as f32;
                } else {
                    tr.velocity[k] =
                        ((1.0 - vel_alpha) * (tr.velocity[k] as f64) + vel_alpha * measured) as f32;
                }
            }
        }
        if let Some(emb) = new_emb {
            blend_unit_appearance(&mut tr.appearance, emb, det.score, low_thresh);
        }
        tr.bbox = det.bbox;
        tr.obs_bbox = det.bbox;
        tr.score = det.score;
        tr.det_idx = di as i32;
        tr.unobserved_s = 0.0;
        tr.hits += 1;
        tr.is_activated = true;
        tr.was_missed = false;
        let center = box_center(det.bbox);
        let len = tr.obs_hist_len as usize;
        if len < 3 {
            tr.obs_history[len] = (obs_ts, center);
            tr.obs_hist_len += 1;
        } else {
            tr.obs_history[0] = tr.obs_history[1];
            tr.obs_history[1] = tr.obs_history[2];
            tr.obs_history[2] = (obs_ts, center);
        }
    }

    fn solve_and_apply_matches(
        &mut self,
        track_indices: &[usize],
        det_indices: &[usize],
        detections: &[Detection2D],
        max_cost: f64,
        det_embeds: &[Option<Vec<f32>>],
        obs_ts: f64,
    ) -> Vec<usize> {
        let tc = track_indices.len();
        let dc = det_indices.len();
        let dim = tc + dc;
        for r in tc..dim {
            let base = r * dim;
            for c in dc..dim {
                self.lsap_ws.assign[base + c] = 0.0;
            }
        }
        let costs = std::mem::take(&mut self.lsap_ws.assign);
        let solved = self.lsap_ws.solve_square(dim, &costs).is_ok();
        self.lsap_ws.assign = costs;
        if !solved {
            return det_indices.to_vec();
        }

        self.lsap_ws.d_matched.resize(dc, false);
        self.lsap_ws.d_matched.fill(false);
        let matches: Vec<(usize, usize, usize)> = self
            .lsap_ws
            .col4row
            .iter()
            .take(tc)
            .enumerate()
            .filter(|&(lr, &lc)| lc < dc && self.lsap_ws.assign[lr * dim + lc] <= max_cost)
            .map(|(lr, &lc)| (track_indices[lr], lc, det_indices[lc]))
            .collect();
        for (ti, lc, di) in matches {
            self.lsap_ws.d_matched[lc] = true;
            let new_emb = det_embeds.get(di).and_then(|v| v.as_deref());
            self.apply_match_update(ti, di, &detections[di], new_emb, obs_ts);
        }
        (0..dc)
            .filter(|&c| !self.lsap_ws.d_matched[c])
            .map(|c| det_indices[c])
            .collect()
    }

    #[allow(clippy::too_many_arguments)]
    fn associate_subset(
        &mut self,
        track_indices: &[usize],
        det_indices: &[usize],
        detections: &[Detection2D],
        det_embeds: &[Option<Vec<f32>>],
        max_cost: f64,
        obs_ts: f64,
        use_ocm: bool,
        use_obs_bbox: bool,
    ) -> Vec<usize> {
        if track_indices.is_empty() || det_indices.is_empty() {
            return det_indices.to_vec();
        }
        let tc = track_indices.len();
        let dc = det_indices.len();
        let dim = tc + dc;
        self.lsap_ws.assign.resize(dim * dim, 0.0);
        self.lsap_ws.assign.fill(max_cost * 0.5_f64);
        for (r, &ti) in track_indices.iter().enumerate() {
            let tr = &self.tracks[ti];
            let tbox = if use_obs_bbox { tr.obs_bbox } else { tr.bbox };
            let base = r * dim;
            for (c, &di) in det_indices.iter().enumerate() {
                let det = &detections[di];
                if tr.class_id != det.class_id {
                    self.lsap_ws.assign[base + c] = 1_000_000.0;
                    continue;
                }
                let raw_cost = (1.0_f32 - hmiou_f32(tbox, det.bbox)) as f64;
                if raw_cost > max_cost {
                    // Reject out-of-gate edges before ReID/OCM bonuses so distant pairs stay gated.
                    self.lsap_ws.assign[base + c] = 1_000_000.0;
                } else {
                    let mut base_cost = raw_cost;
                    if let (Some(tr_emb), Some(det_emb)) = (
                        tr.appearance.as_deref(),
                        det_embeds.get(di).and_then(|v| v.as_deref()),
                    ) {
                        if let Some(d_cos) = cos_dist(tr_emb, det_emb) {
                            if d_cos < BOT_EMB_THRESH && raw_cost < BOT_PROX_THRESH {
                                base_cost = raw_cost.min(0.5 * d_cos);
                            }
                        }
                    }
                    if use_ocm {
                        let bonus = Self::ocm_cost_adjustment(tr, det);
                        self.lsap_ws.assign[base + c] = (base_cost - bonus).clamp(0.0, max_cost);
                    } else {
                        self.lsap_ws.assign[base + c] = base_cost;
                    }
                }
            }
        }
        self.solve_and_apply_matches(
            track_indices,
            det_indices,
            detections,
            max_cost,
            det_embeds,
            obs_ts,
        )
    }

    fn relink_appearance_giou(
        &mut self,
        track_indices: &[usize],
        det_indices: &[usize],
        detections: &[Detection2D],
        det_embeds: &[Option<Vec<f32>>],
        obs_ts: f64,
    ) -> Vec<usize> {
        if track_indices.is_empty() || det_indices.is_empty() || det_embeds.is_empty() {
            return det_indices.to_vec();
        }
        if !det_indices
            .iter()
            .any(|&di| det_embeds.get(di).is_some_and(Option::is_some))
        {
            return det_indices.to_vec();
        }
        let tc = track_indices.len();
        let dc = det_indices.len();
        let dim = tc + dc;
        self.lsap_ws.assign.resize(dim * dim, 0.0);
        self.lsap_ws.assign.fill(RELINK_MAX_COST * 0.5_f64);
        for (r, &ti) in track_indices.iter().enumerate() {
            let tr = &self.tracks[ti];
            let base = r * dim;
            for (c, &di) in det_indices.iter().enumerate() {
                let det = &detections[di];
                if tr.class_id != det.class_id {
                    self.lsap_ws.assign[base + c] = 1_000_000.0;
                    continue;
                }
                let (Some(tr_emb), Some(det_emb)) = (
                    tr.appearance.as_deref(),
                    det_embeds.get(di).and_then(|v| v.as_deref()),
                ) else {
                    self.lsap_ws.assign[base + c] = 1_000_000.0;
                    continue;
                };
                let Some(d_cos) = cos_dist(tr_emb, det_emb) else {
                    self.lsap_ws.assign[base + c] = 1_000_000.0;
                    continue;
                };
                let giou = giou_f32(tr.bbox, det.bbox).max(giou_f32(tr.obs_bbox, det.bbox));
                let hiou = hiou_f32(tr.bbox, det.bbox).max(hiou_f32(tr.obs_bbox, det.bbox));
                if d_cos >= RELINK_EMB_THRESH || giou < RELINK_MIN_GIOU || hiou < RELINK_MIN_HIOU {
                    self.lsap_ws.assign[base + c] = 1_000_000.0;
                    continue;
                }
                let giou_dist = ((1.0 - giou as f64) * 0.5).clamp(0.0, 1.0);
                let cost = 0.5 * d_cos + 0.5 * giou_dist;
                self.lsap_ws.assign[base + c] = if cost > RELINK_MAX_COST {
                    1_000_000.0
                } else {
                    cost
                };
            }
        }
        self.solve_and_apply_matches(
            track_indices,
            det_indices,
            detections,
            RELINK_MAX_COST,
            det_embeds,
            obs_ts,
        )
    }
}
