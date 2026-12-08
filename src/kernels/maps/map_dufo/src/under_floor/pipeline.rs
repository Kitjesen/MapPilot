use std::collections::VecDeque;

use lingtu_map_io::common::{fast_map_with_capacity, fast_set_with_capacity, FastHashMap};
use crate::dufo::{LtMapDufoPointXyzi, LtMapDufoPose, PoseTransform};

use super::floor_fit::{fit_floor, passes_through_slab, raw_sensor_height};
use super::*;

/// Marks below-floor returns that pass through an observed floor slab.
///
/// `frame_spans[i] = (start, end)` locates keyframe `i`'s transformed world
/// points inside `source`, matching `poses[i]`. Already-marked indices in
/// `mask` (e.g., from DUFOMap) are skipped so `stats.removed` reports net
/// additional removals.
pub fn mark_under_floor(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
) -> UnderFloorStats {
    mark_under_floor_threads(poses, sensor_origin, frame_spans, source, mask, 0)
}

pub(crate) fn mark_under_floor_threads(
    poses: &[LtMapDufoPose],
    sensor_origin: [f32; 3],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    num_threads: usize,
) -> UnderFloorStats {
    let mut stats = UnderFloorStats {
        frames: poses.len(),
        ..UnderFloorStats::default()
    };
    if poses.len() != frame_spans.len() || source.len() != mask.len() {
        stats.skip_reason = "map_patch_mismatch".into();
        return stats;
    }
    let mut expected_start = 0usize;
    for &(start, end) in frame_spans {
        if start != expected_start || end < start || end > source.len() {
            stats.skip_reason = "map_patch_mismatch".into();
            return stats;
        }
        expected_start = end;
    }
    if expected_start != source.len() {
        stats.skip_reason = "map_patch_mismatch".into();
        return stats;
    }
    if !sensor_origin.iter().all(|v| v.is_finite()) {
        stats.skip_reason = "invalid_sensor_origin".into();
        return stats;
    }

    let sensors: Vec<Option<[f64; 3]>> = poses
        .iter()
        .map(|pose| {
            let norm2 = pose.qw * pose.qw
                + pose.qx * pose.qx
                + pose.qy * pose.qy
                + pose.qz * pose.qz;
            if !pose.tx.is_finite()
                || !pose.ty.is_finite()
                || !pose.tz.is_finite()
                || !norm2.is_finite()
                || norm2 < 1e-12
            {
                return None;
            }
            let s = PoseTransform::from_pose(pose).apply_xyz(
                sensor_origin[0],
                sensor_origin[1],
                sensor_origin[2],
            );
            let sd = [s[0] as f64, s[1] as f64, s[2] as f64];
            sd.iter().all(|v| v.is_finite()).then_some(sd)
        })
        .collect();

    let worker_count = resolve_threads(num_threads, poses.len());
    let chunks = partition_frames(frame_spans, worker_count);

    // Pass 1: median sensor height above the local floor across all keyframes.
    let mut heights: Vec<f64> = if chunks.len() <= 1 {
        frame_spans
            .iter()
            .enumerate()
            .filter_map(|(i, &(start, end))| raw_sensor_height(sensors[i]?, &source[start..end]))
            .collect()
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = chunks
                .iter()
                .map(|&(f0, f1)| {
                    let spans_ref = &frame_spans[f0..f1];
                    let sensors_ref = &sensors[f0..f1];
                    scope.spawn(move || {
                        let mut local = Vec::with_capacity(spans_ref.len());
                        for (k, &(start, end)) in spans_ref.iter().enumerate() {
                            if let Some(s) = sensors_ref[k] {
                                if let Some(h) = raw_sensor_height(s, &source[start..end]) {
                                    local.push(h);
                                }
                            }
                        }
                        local
                    })
                })
                .collect();
            let mut all = Vec::with_capacity(poses.len());
            for h in handles {
                all.extend(h.join().unwrap());
            }
            all
        })
    };
    if heights.len() < MIN_FLOOR_FRAMES {
        stats.skip_reason = "insufficient_floor_frames".into();
        return stats;
    }
    let mid = heights.len() / 2;
    heights.select_nth_unstable_by(mid, f64::total_cmp);
    let sensor_height = heights[mid];
    if !sensor_height.is_finite() {
        stats.skip_reason = "insufficient_floor_frames".into();
        return stats;
    }
    stats.sensor_height_m = sensor_height;

    // Pass 2: seeded floor plane per keyframe and deterministic multi-view floor evidence.
    let (planes, evidence) = build_planes_and_evidence(
        &sensors,
        frame_spans,
        source,
        sensor_height,
        &chunks,
    );
    stats.floor_frames = planes.iter().filter(|p| p.is_some()).count();

    // Pass 3: test below-floor candidates of keyframes with a trusted floor.
    let (candidates, slab_removed, removed_cands, surv_cands) = eval_slab_candidates(
        &sensors,
        &planes,
        frame_spans,
        source,
        mask,
        &evidence,
        &chunks,
    );
    stats.candidates = candidates;
    stats.removed = slab_removed;

    // Pass 4: single parallel scan over `source` serving both strictly-below-floor
    // multi-view ghost cluster completion (4A) and lone deep spike cleanup (4B).
    let post_removed = mark_post_pass(&removed_cands, &surv_cands, source, mask, &chunks);
    stats.removed += post_removed;

    // Finalize temporary Pass-3/4A markers (`MASK_PENDING` -> 1).
    for m in mask.iter_mut() {
        if *m == MASK_PENDING {
            *m = 1;
        }
    }

    stats.evaluated = true;
    stats
}

fn build_planes_and_evidence(
    sensors: &[Option<[f64; 3]>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    sensor_height: f64,
    chunks: &[(usize, usize)],
) -> (Vec<Option<FloorPlane>>, FloorEvidence) {
    let run_chunk = |f0: usize, f1: usize| {
        let mut local_planes = Vec::with_capacity(f1 - f0);
        let mut local_seen = fast_set_with_capacity::<u64>(1 << 14);
        let mut local_entries: Vec<(u64, i32, i32, f32)> = Vec::with_capacity(1 << 14);
        let r_min_sq = RING_MIN_M * RING_MIN_M;
        for i in f0..f1 {
            let Some(s) = sensors[i] else {
                local_planes.push(None);
                continue;
            };
            let (start, end) = frame_spans[i];
            let world = &source[start..end];
            let plane = fit_floor(s, s[2] - sensor_height, world);
            if let Some(pl) = plane {
                let r_max = if pl.tilt <= LEVEL_TILT_RAD {
                    EVIDENCE_MAX_M
                } else {
                    RING_MAX_M
                };
                let r_max_sq = r_max * r_max;
                for p in world {
                    if !finite_pt(p) {
                        continue;
                    }
                    let (px, py, pz) = (p.x as f64, p.y as f64, p.z as f64);
                    let dx = px - s[0];
                    let dy = py - s[1];
                    let d2 = dx * dx + dy * dy;
                    if d2 > r_min_sq
                        && d2 < r_max_sq
                        && (pz - pl.z_at(px, py)).abs() < INLIER_BAND_M
                    {
                        if let (Some(ix), Some(iy), Some(iz)) = (cell(px), cell(py), cell(pz)) {
                            let vk = pack_voxel(ix, iy, iz);
                            if local_seen.insert(vk) {
                                local_entries.push((vk, ix, iy, p.z));
                            }
                        }
                    }
                }
            }
            local_planes.push(plane);
        }
        (local_planes, local_entries)
    };

    if chunks.len() <= 1 {
        let (planes, entries) = run_chunk(0, frame_spans.len());
        return (planes, FloorEvidence::from_ordered_chunks(vec![entries]));
    }

    let results: Vec<_> = std::thread::scope(|scope| {
        let handles: Vec<_> = chunks
            .iter()
            .map(|&(f0, f1)| scope.spawn(move || run_chunk(f0, f1)))
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let mut planes = Vec::with_capacity(frame_spans.len());
    let mut ordered_entries = Vec::with_capacity(results.len());
    for (pl, ent) in results {
        planes.extend(pl);
        ordered_entries.push(ent);
    }
    (planes, FloorEvidence::from_ordered_chunks(ordered_entries))
}

struct SlabCandidate {
    idx: usize,
    p: [f64; 3],
    h_ref: f64,
}

fn eval_slab_candidates(
    sensors: &[Option<[f64; 3]>],
    planes: &[Option<FloorPlane>],
    frame_spans: &[(usize, usize)],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    evidence: &FloorEvidence,
    chunks: &[(usize, usize)],
) -> (u64, u64, Vec<SlabCandidate>, Vec<SlabCandidate>) {
    let run_chunk = |f0: usize, f1: usize, mask_slice: &mut [u8], base_pt: usize| {
        let mut cands = 0u64;
        let mut removed = 0u64;
        let mut rem_list = Vec::new();
        let mut surv_list = Vec::new();
        for i in f0..f1 {
            let (Some(s), Some(pl)) = (sensors[i], planes[i]) else {
                continue;
            };
            let (start, end) = frame_spans[i];
            for (j, q) in source[start..end].iter().enumerate() {
                let idx = start + j;
                let local_idx = idx - base_pt;
                if mask_slice[local_idx] != 0 || !finite_pt(q) {
                    continue;
                }
                let p = [q.x as f64, q.y as f64, q.z as f64];
                let cand_floor = pl.candidate_floor_z(p[0], p[1]);
                if p[2] >= cand_floor - MARGIN_M {
                    continue;
                }
                cands += 1;
                let (hit, h_ref) = passes_through_slab(s, p, &pl, evidence);
                let rec = SlabCandidate { idx, p, h_ref };
                if hit {
                    mask_slice[local_idx] = MASK_PENDING;
                    removed += 1;
                    rem_list.push(rec);
                } else {
                    surv_list.push(rec);
                }
            }
        }
        (cands, removed, rem_list, surv_list)
    };

    if chunks.len() <= 1 {
        return run_chunk(0, frame_spans.len(), mask, 0);
    }

    // Split `mask` into disjoint contiguous mutable slices matching each chunk's point span.
    let mut slices: Vec<(usize, usize, usize, &mut [u8])> = Vec::with_capacity(chunks.len());
    let mut rest = mask;
    let mut cursor = 0usize;
    for &(f0, f1) in chunks {
        let pt_start = frame_spans[f0].0;
        let pt_end = frame_spans[f1 - 1].1;
        let len = pt_end - pt_start;
        debug_assert_eq!(cursor, pt_start);
        let (head, tail) = rest.split_at_mut(len);
        slices.push((f0, f1, pt_start, head));
        rest = tail;
        cursor = pt_end;
    }

    let results: Vec<_> = std::thread::scope(|scope| {
        let handles: Vec<_> = slices
            .into_iter()
            .map(|(f0, f1, base_pt, mslice)| {
                scope.spawn(move || run_chunk(f0, f1, mslice, base_pt))
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });

    let mut total_cands = 0u64;
    let mut total_removed = 0u64;
    let mut all_rem = Vec::new();
    let mut all_surv = Vec::new();
    for (c, r, rl, sl) in results {
        total_cands += c;
        total_removed += r;
        all_rem.extend(rl);
        all_surv.extend(sl);
    }
    (total_cands, total_removed, all_rem, all_surv)
}

/// Runs strictly-below-floor connected-component ghost completion (Pass 4A) and
/// lone deep outlier cleanup (Pass 4B) using one shared parallel scan of `source`.
fn mark_post_pass(
    removed_cands: &[SlabCandidate],
    surv_cands: &[SlabCandidate],
    source: &[LtMapDufoPointXyzi],
    mask: &mut [u8],
    chunks: &[(usize, usize)],
) -> u64 {
    if surv_cands.is_empty() {
        return 0;
    }

    // Build Pass-4A local floor cutoffs (`nbr_ceil`) when Pass 3 found enough seeds.
    let run_cc = removed_cands.len() >= CC_MIN_REM_VOXELS;
    let mut rem_vox10 = fast_set_with_capacity::<u64>(if run_cc {
        removed_cands.len().min(1 << 16)
    } else {
        0
    });
    let mut kept_vox10 = fast_set_with_capacity::<u64>(if run_cc {
        surv_cands.len().min(1 << 16)
    } else {
        0
    });
    let mut nbr_ceil: FastHashMap<u64, f64> = fast_map_with_capacity(if run_cc {
        (removed_cands.len() + surv_cands.len()).min(1 << 15) * 4
    } else {
        0
    });
    let mut cc_max_z = f64::NEG_INFINITY;

    if run_cc {
        let mut cell_ceil: FastHashMap<u64, f64> =
            fast_map_with_capacity((removed_cands.len() + surv_cands.len()).min(1 << 15));
        for c in removed_cands {
            if let (Some(ix), Some(iy), Some(iz)) = (cell(c.p[0]), cell(c.p[1]), cell(c.p[2])) {
                rem_vox10.insert(pack_voxel(ix, iy, iz));
            }
            if let (Some(gx), Some(gy), Some(gz)) =
                (cc_cell(c.p[0]), cc_cell(c.p[1]), cc_cell(c.p[2]))
            {
                let ck = pack_voxel(gx, gy, gz);
                let lim = c.h_ref - CC_FLOOR_GAP_M;
                cell_ceil
                    .entry(ck)
                    .and_modify(|v| *v = v.min(lim))
                    .or_insert(lim);
            }
        }
        for c in surv_cands {
            if let (Some(ix), Some(iy), Some(iz)) = (cell(c.p[0]), cell(c.p[1]), cell(c.p[2])) {
                let vk = pack_voxel(ix, iy, iz);
                if !rem_vox10.contains(&vk) {
                    kept_vox10.insert(vk);
                }
            }
            if let (Some(gx), Some(gy), Some(gz)) =
                (cc_cell(c.p[0]), cc_cell(c.p[1]), cc_cell(c.p[2]))
            {
                let ck = pack_voxel(gx, gy, gz);
                let lim = c.h_ref - CC_FLOOR_GAP_M;
                cell_ceil
                    .entry(ck)
                    .and_modify(|v| *v = v.min(lim))
                    .or_insert(lim);
            }
        }
        if rem_vox10.len() >= CC_MIN_REM_VOXELS {
            for (&ck, &lim) in &cell_ceil {
                cc_max_z = cc_max_z.max(lim);
                let (gx, gy, gz) = unpack_voxel(ck);
                for ox in -CC_RING_CELLS..=CC_RING_CELLS {
                    for oy in -CC_RING_CELLS..=CC_RING_CELLS {
                        for oz in -CC_RING_CELLS..=CC_RING_CELLS {
                            let (nx, ny, nz) = (gx + ox, gy + oy, gz + oz);
                            if nx.abs() > MAX_CELL || ny.abs() > MAX_CELL || nz.abs() > MAX_CELL {
                                continue;
                            }
                            let nb = pack_voxel(nx, ny, nz);
                            nbr_ceil
                                .entry(nb)
                                .and_modify(|v| *v = v.min(lim))
                                .or_insert(lim);
                        }
                    }
                }
            }
        }
    }

    // Build Pass-4B deep-outlier coarse neighborhood table.
    let deep: Vec<&SlabCandidate> = surv_cands
        .iter()
        .filter(|c| c.h_ref - c.p[2] > DEEP_ISOLATED_M)
        .collect();
    let mut deep_min_z = f64::INFINITY;
    let mut deep_max_z = f64::NEG_INFINITY;
    let mut center_coarse = fast_set_with_capacity::<u64>(deep.len().min(1 << 14));
    let mut needed_coarse = fast_set_with_capacity::<u64>(deep.len().min(1 << 15) * 4);
    for c in &deep {
        deep_min_z = deep_min_z.min(c.p[2]);
        deep_max_z = deep_max_z.max(c.p[2]);
        let (Some(gx), Some(gy), Some(gz)) = (
            coarse_cell(c.p[0]),
            coarse_cell(c.p[1]),
            coarse_cell(c.p[2]),
        ) else {
            continue;
        };
        if !center_coarse.insert(pack_voxel(gx, gy, gz)) {
            continue;
        }
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let (nx, ny, nz) = (gx + dx, gy + dy, gz + dz);
                    if nx.abs() <= MAX_CELL && ny.abs() <= MAX_CELL && nz.abs() <= MAX_CELL {
                        needed_coarse.insert(pack_voxel(nx, ny, nz));
                    }
                }
            }
        }
    }

    let do_cc = !nbr_ceil.is_empty();
    let do_iso = !needed_coarse.is_empty();
    if !do_cc && !do_iso {
        return 0;
    }

    let iso_z_lo = (deep_min_z - DEEP_ISOLATED_RADIUS_M) as f32;
    let iso_z_hi = (deep_max_z + DEEP_ISOLATED_RADIUS_M) as f32;
    let scan_z_hi = if do_cc && do_iso {
        (cc_max_z as f32).max(iso_z_hi)
    } else if do_cc {
        cc_max_z as f32
    } else {
        iso_z_hi
    };

    // Single parallel scan of `source` gathering pre-UF kept 0.1 m voxels for both 4A and 4B.
    let mask_ref: &[u8] = mask;
    let collect_chunk = |pt_start: usize, pt_end: usize| {
        let mut local_cc_kept = fast_set_with_capacity::<u64>(if do_cc { 1024 } else { 0 });
        let mut local_iso_seen = fast_set_with_capacity::<u64>(if do_iso { 1024 } else { 0 });
        let mut local_iso_vox: Vec<(u64, u64, [f32; 3])> = Vec::new();
        for idx in pt_start..pt_end {
            // `mask == 1` is prior DUFOMap removal; `0` is kept; `MASK_PENDING` is Pass 3.
            let m = mask_ref[idx];
            if m == 1 {
                continue;
            }
            let q = &source[idx];
            if q.z > scan_z_hi || !finite_pt(q) {
                continue;
            }
            let (px, py, pz) = (q.x as f64, q.y as f64, q.z as f64);
            let mut cached_v10: Option<u64> = None;

            if do_cc && m == 0 {
                if let (Some(gx), Some(gy), Some(gz)) = (cc_cell(px), cc_cell(py), cc_cell(pz)) {
                    if let Some(&lim) = nbr_ceil.get(&pack_voxel(gx, gy, gz)) {
                        if pz < lim {
                            if let (Some(ix), Some(iy), Some(iz)) = (cell(px), cell(py), cell(pz)) {
                                let vk = pack_voxel(ix, iy, iz);
                                cached_v10 = Some(vk);
                                if !rem_vox10.contains(&vk) {
                                    local_cc_kept.insert(vk);
                                }
                            }
                        }
                    }
                }
            }
            // Treat `MASK_PENDING` points as pre-UF neighbors for 4B so isolated
            // cleanup never cascades from Pass-3 removals.
            if do_iso && q.z >= iso_z_lo && q.z <= iso_z_hi {
                if let (Some(gx), Some(gy), Some(gz)) =
                    (coarse_cell(px), coarse_cell(py), coarse_cell(pz))
                {
                    let ck = pack_voxel(gx, gy, gz);
                    if needed_coarse.contains(&ck) {
                        let vk_opt = cached_v10.or_else(|| {
                            Some(pack_voxel(cell(px)?, cell(py)?, cell(pz)?))
                        });
                        if let Some(vk) = vk_opt {
                            if local_iso_seen.insert(vk) {
                                local_iso_vox.push((ck, vk, [q.x, q.y, q.z]));
                            }
                        }
                    }
                }
            }
        }
        (local_cc_kept, local_iso_vox)
    };

    let pt_ranges: Vec<(usize, usize)> = if chunks.len() <= 1 {
        vec![(0, source.len())]
    } else {
        let n_parts = chunks.len();
        let step = source.len().div_ceil(n_parts);
        (0..n_parts)
            .map(|k| ((k * step).min(source.len()), ((k + 1) * step).min(source.len())))
            .filter(|&(a, b)| a < b)
            .collect()
    };

    let scan_chunks: Vec<_> = if pt_ranges.len() <= 1 {
        vec![collect_chunk(0, source.len())]
    } else {
        std::thread::scope(|scope| {
            let handles: Vec<_> = pt_ranges
                .iter()
                .map(|&(a, b)| scope.spawn(move || collect_chunk(a, b)))
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        })
    };

    let mut global_iso_seen = fast_set_with_capacity::<u64>(if do_iso { 1024 } else { 0 });
    let mut coarse_vox: FastHashMap<u64, Vec<[f32; 3]>> =
        fast_map_with_capacity(if do_iso { needed_coarse.len().min(1 << 15) } else { 0 });
    for (cc_set, iso_vec) in scan_chunks {
        if do_cc {
            kept_vox10.extend(cc_set);
        }
        if do_iso {
            for (ck, vk, pt) in iso_vec {
                if global_iso_seen.insert(vk) {
                    coarse_vox.entry(ck).or_default().push(pt);
                }
            }
        }
    }

    let mut total_added = 0u64;

    // Pass 4A: 26-neighbor connected components on `CC_CELL_M` grid strictly below floor.
    if do_cc {
        let mut cell_rem: FastHashMap<u64, usize> =
            fast_map_with_capacity(rem_vox10.len().min(1 << 14));
        let mut cell_kept: FastHashMap<u64, usize> =
            fast_map_with_capacity(kept_vox10.len().min(1 << 15));
        let to_cc_key = |vk: u64| -> Option<u64> {
            let (ix, iy, iz) = unpack_voxel(vk);
            let gx = cc_cell((ix as f64 + 0.5) * VOXEL_M)?;
            let gy = cc_cell((iy as f64 + 0.5) * VOXEL_M)?;
            let gz = cc_cell((iz as f64 + 0.5) * VOXEL_M)?;
            Some(pack_voxel(gx, gy, gz))
        };
        for &vk in &rem_vox10 {
            if let Some(ck) = to_cc_key(vk) {
                *cell_rem.entry(ck).or_insert(0) += 1;
            }
        }
        for &vk in &kept_vox10 {
            if let Some(ck) = to_cc_key(vk) {
                *cell_kept.entry(ck).or_insert(0) += 1;
            }
        }

        let mut visited = fast_set_with_capacity::<u64>(cell_rem.len() + cell_kept.len());
        let mut ghost_cells = fast_set_with_capacity::<u64>(cell_rem.len());
        let mut queue = VecDeque::new();
        let mut comp = Vec::new();

        for &seed in cell_rem.keys() {
            if !visited.insert(seed) {
                continue;
            }
            queue.clear();
            comp.clear();
            queue.push_back(seed);
            let mut tot_r = 0usize;
            let mut tot_k = 0usize;
            while let Some(cur) = queue.pop_front() {
                comp.push(cur);
                tot_r += cell_rem.get(&cur).copied().unwrap_or(0);
                tot_k += cell_kept.get(&cur).copied().unwrap_or(0);
                let (gx, gy, gz) = unpack_voxel(cur);
                for ox in -1..=1 {
                    for oy in -1..=1 {
                        for oz in -1..=1 {
                            if ox == 0 && oy == 0 && oz == 0 {
                                continue;
                            }
                            let (nx, ny, nz) = (gx + ox, gy + oy, gz + oz);
                            if nx.abs() > MAX_CELL || ny.abs() > MAX_CELL || nz.abs() > MAX_CELL {
                                continue;
                            }
                            let nb = pack_voxel(nx, ny, nz);
                            if (cell_rem.contains_key(&nb) || cell_kept.contains_key(&nb))
                                && visited.insert(nb)
                            {
                                queue.push_back(nb);
                            }
                        }
                    }
                }
            }
            if tot_r >= CC_MIN_REM_VOXELS
                && (tot_r as f64) >= CC_MIN_REM_FRAC * (tot_r + tot_k) as f64
            {
                ghost_cells.extend(comp.iter().copied());
            }
        }

        if !ghost_cells.is_empty() {
            for c in surv_cands {
                if let (Some(gx), Some(gy), Some(gz)) =
                    (cc_cell(c.p[0]), cc_cell(c.p[1]), cc_cell(c.p[2]))
                {
                    if ghost_cells.contains(&pack_voxel(gx, gy, gz)) && mask[c.idx] == 0 {
                        mask[c.idx] = MASK_PENDING;
                        total_added += 1;
                    }
                }
            }
        }
    }

    // Pass 4B: lone deep single-voxel spike cleanup on remaining unmarked survivors.
    if do_iso {
        let r2 = DEEP_ISOLATED_RADIUS_M * DEEP_ISOLATED_RADIUS_M;
        let is_isolated = |c: &SlabCandidate| -> bool {
            let (Some(gx), Some(gy), Some(gz)) = (
                coarse_cell(c.p[0]),
                coarse_cell(c.p[1]),
                coarse_cell(c.p[2]),
            ) else {
                return false;
            };
            let mut count = 0usize;
            if let Some(pts) = coarse_vox.get(&pack_voxel(gx, gy, gz)) {
                for pt in pts {
                    let ddx = pt[0] as f64 - c.p[0];
                    let ddy = pt[1] as f64 - c.p[1];
                    let ddz = pt[2] as f64 - c.p[2];
                    if ddx * ddx + ddy * ddy + ddz * ddz <= r2 {
                        count += 1;
                        if count > DEEP_ISOLATED_MAX_VOXELS {
                            return false;
                        }
                    }
                }
            }
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        if let Some(pts) = coarse_vox.get(&pack_voxel(gx + dx, gy + dy, gz + dz)) {
                            for pt in pts {
                                let ddx = pt[0] as f64 - c.p[0];
                                let ddy = pt[1] as f64 - c.p[1];
                                let ddz = pt[2] as f64 - c.p[2];
                                if ddx * ddx + ddy * ddy + ddz * ddz <= r2 {
                                    count += 1;
                                    if count > DEEP_ISOLATED_MAX_VOXELS {
                                        return false;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            count <= DEEP_ISOLATED_MAX_VOXELS
        };

        let remaining_deep: Vec<&SlabCandidate> =
            deep.into_iter().filter(|c| mask[c.idx] == 0).collect();
        let to_remove: Vec<usize> = if chunks.len() <= 1 || remaining_deep.len() < 256 {
            remaining_deep
                .iter()
                .filter(|c| is_isolated(c))
                .map(|c| c.idx)
                .collect()
        } else {
            let step = remaining_deep.len().div_ceil(chunks.len());
            std::thread::scope(|scope| {
                let handles: Vec<_> = remaining_deep
                    .chunks(step)
                    .map(|sub| {
                        scope.spawn(move || {
                            sub.iter()
                                .filter(|c| is_isolated(c))
                                .map(|c| c.idx)
                                .collect::<Vec<usize>>()
                        })
                    })
                    .collect();
                let mut out = Vec::new();
                for h in handles {
                    out.extend(h.join().unwrap());
                }
                out
            })
        };

        for idx in to_remove {
            mask[idx] = 1;
            total_added += 1;
        }
    }

    total_added
}
