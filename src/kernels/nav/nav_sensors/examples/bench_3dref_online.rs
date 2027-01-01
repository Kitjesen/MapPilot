//! Online 3DRef glass/mirror detection benchmark for `GlassBarrierTracker`.
//!
//! Evaluates `ingest_lidar_scan` + `prune_and_walk_clear` with
//! `DEFAULT_SPEC_INTENSITY_MIN` on ASCII PLY frames and TUM poses from:
//! - `datasets/slam/glass-reflection-demo/demo_data/` (3 Hesai frames, stride 1)
//! - `datasets/slam/3dref-sequence/` (Hesai & Livox seq1, default `--stride 10`)
//!
//! Ground height `ground_z` per frame is the 10th percentile of world Z among
//! points with horizontal range in `0.5..3.5 m` (fallback: `pose.tz - 0.5`).

use std::collections::{HashMap, HashSet};
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use lingtu_nav_sensors::glass_barrier::{GlassBarrierTracker, DEFAULT_SPEC_INTENSITY_MIN};
use lingtu_nav_sensors::transform::RigidTransform;

struct PoseRow {
    stamp_s: f64,
    tf: RigidTransform,
}

struct PlyFrame {
    xyzh: Vec<f32>,
    intensities: Vec<f32>,
    labels: Vec<u8>,
    ground_z: f64,
}

fn parse_poses(path: &Path) -> Result<(HashMap<String, PoseRow>, Vec<(f64, PoseRow)>), String> {
    let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut by_stem = HashMap::new();
    let mut sorted = Vec::new();
    for line in text.lines() {
        let mut it = line.split_whitespace();
        let Some(ts_str) = it.next() else { continue };
        let vals: Vec<f64> = it.take(7).filter_map(|t| t.parse().ok()).collect();
        if vals.len() != 7 {
            continue;
        }
        let Ok(stamp_s) = ts_str.parse::<f64>() else { continue };
        let qn = (vals[3] * vals[3] + vals[4] * vals[4] + vals[5] * vals[5] + vals[6] * vals[6])
            .sqrt()
            .max(1e-12);
        let tf = RigidTransform {
            tx: vals[0],
            ty: vals[1],
            tz: vals[2],
            qx: vals[3] / qn,
            qy: vals[4] / qn,
            qz: vals[5] / qn,
            qw: vals[6] / qn,
            stamp_s,
        };
        by_stem.insert(ts_str.to_owned(), PoseRow { stamp_s, tf });
        sorted.push((stamp_s, PoseRow { stamp_s, tf }));
    }
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok((by_stem, sorted))
}

fn match_pose<'a>(
    stem: &str,
    by_stem: &'a HashMap<String, PoseRow>,
    sorted: &'a [(f64, PoseRow)],
) -> Option<&'a PoseRow> {
    if let Some(p) = by_stem.get(stem) {
        return Some(p);
    }
    let ts: f64 = stem.parse().ok()?;
    let idx = sorted.partition_point(|(s, _)| *s < ts);
    let mut best: Option<&PoseRow> = None;
    let mut best_dt = 0.05_f64;
    for cand in [idx.checked_sub(1), Some(idx)].into_iter().flatten() {
        if let Some((s, row)) = sorted.get(cand) {
            let dt = (s - ts).abs();
            if dt <= best_dt {
                best_dt = dt;
                best = Some(row);
            }
        }
    }
    best
}

fn load_ply_world(path: &Path, tf: &RigidTransform) -> Result<PlyFrame, String> {
    let raw = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let marker = b"end_header";
    let hdr_end = raw
        .windows(marker.len())
        .position(|w| w == marker)
        .ok_or_else(|| format!("missing end_header in {}", path.display()))?;
    let mut pos = hdr_end + marker.len();
    while pos < raw.len() && (raw[pos] == b'\r' || raw[pos] == b'\n') {
        pos += 1;
    }

    let r = tf.rot_matrix();
    let (tx, ty, tz) = (tf.tx, tf.ty, tf.tz);
    let body = std::str::from_utf8(&raw[pos..])
        .map_err(|e| format!("utf8 error in {}: {e}", path.display()))?;

    let mut xyzh = Vec::with_capacity(40_000 * 4);
    let mut intensities = Vec::with_capacity(40_000);
    let mut labels = Vec::with_capacity(40_000);
    let mut near_z = Vec::with_capacity(4096);

    for line in body.lines() {
        let mut it = line.split_ascii_whitespace();
        let (Some(sx), Some(sy), Some(sz)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        let (Ok(lx), Ok(ly), Ok(lz)) = (sx.parse::<f64>(), sy.parse::<f64>(), sz.parse::<f64>())
        else {
            continue;
        };
        // Skip nx, ny, nz.
        let (Some(_), Some(_), Some(_)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        let Some(si) = it.next() else { continue };
        let Ok(inten) = si.parse::<f32>() else { continue };
        // Skip ring, return.
        let (Some(_), Some(_)) = (it.next(), it.next()) else {
            continue;
        };
        let Some(sl) = it.next() else { continue };
        let Ok(lbl_f) = sl.parse::<f32>() else { continue };

        let wx = tx + r[0][0] * lx + r[0][1] * ly + r[0][2] * lz;
        let wy = ty + r[1][0] * lx + r[1][1] * ly + r[1][2] * lz;
        let wz = tz + r[2][0] * lx + r[2][1] * ly + r[2][2] * lz;
        if !(wx.is_finite() && wy.is_finite() && wz.is_finite()) {
            continue;
        }
        let rng = (wx - tx).hypot(wy - ty);
        if (0.5..=3.5).contains(&rng) {
            near_z.push(wz);
        }
        xyzh.extend_from_slice(&[wx as f32, wy as f32, wz as f32, 0.0]);
        intensities.push(if inten.is_finite() { inten } else { 0.0 });
        labels.push(lbl_f.round().clamp(0.0, 255.0) as u8);
    }

    let ground_z = if near_z.len() >= 20 {
        let k = near_z.len() / 10;
        near_z.select_nth_unstable_by(k, f64::total_cmp);
        near_z[k]
    } else {
        tz - 0.5
    };
    for c in xyzh.chunks_exact_mut(4) {
        c[3] = (c[2] - ground_z as f32).max(0.0);
    }
    Ok(PlyFrame {
        xyzh,
        intensities,
        labels,
        ground_z,
    })
}

fn eval_dataset(name: &str, sensor: &str, ply_dir: &Path, pose_path: &Path, stride: usize) {
    let t0 = Instant::now();
    let (by_stem, sorted) = match parse_poses(pose_path) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("[skip {name}/{sensor}] {e}");
            return;
        }
    };
    let mut files: Vec<PathBuf> = match fs::read_dir(ply_dir) {
        Ok(rd) => rd
            .filter_map(|e| e.ok().map(|x| x.path()))
            .filter(|p| p.extension().is_some_and(|e| e == "ply"))
            .collect(),
        Err(e) => {
            eprintln!("[skip {name}/{sensor}] {}: {e}", ply_dir.display());
            return;
        }
    };
    files.sort();
    let step = stride.max(1);
    let selected: Vec<PathBuf> = files.into_iter().step_by(step).collect();

    let mut tracker = GlassBarrierTracker::new([0.0; 6], DEFAULT_SPEC_INTENSITY_MIN);
    let mut t_first: Option<f64> = None;
    let mut frames_done = 0usize;
    let mut gt_frames = 0usize;
    let mut hit_gt_frames = 0usize;
    let mut conf_frames = 0usize;
    let mut fa_frames = 0usize;
    let mut total_ov = 0usize;
    let mut matched_ov = 0usize;

    for p in &selected {
        let Some(stem) = p.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(pose) = match_pose(stem, &by_stem, &sorted) else {
            continue;
        };
        let Ok(frame) = load_ply_world(p, &pose.tf) else {
            continue;
        };
        let t_rel = pose.stamp_s - *t_first.get_or_insert(pose.stamp_s);
        let origin = [pose.tf.tx, pose.tf.ty, pose.tf.tz];

        tracker.ingest_lidar_scan(origin, frame.ground_z, &frame.xyzh, &frame.intensities, t_rel);
        tracker.prune_and_walk_clear([origin[0], origin[1]], t_rel);
        let ov = tracker.overlay_points(0.08);
        frames_done += 1;

        // Ground-truth glass (2) and mirror (3) voxels at torso height within [0.30, 4.50] m.
        let z_lo = (frame.ground_z + 0.30) as f32;
        let z_hi = (frame.ground_z + 0.90) as f32;
        let mut gt_vox: HashSet<(i32, i32)> = HashSet::new();
        for (i, c) in frame.xyzh.chunks_exact(4).enumerate() {
            let lbl = frame.labels[i];
            if lbl != 2 && lbl != 3 {
                continue;
            }
            if c[2] < z_lo || c[2] > z_hi {
                continue;
            }
            let rng = ((c[0] as f64 - origin[0]).hypot(c[1] as f64 - origin[1])) as f64;
            if !(0.30..=4.50).contains(&rng) {
                continue;
            }
            gt_vox.insert(((c[0] as f64 / 0.10).floor() as i32, (c[1] as f64 / 0.10).floor() as i32));
        }

        let centers: Vec<[f64; 2]> = gt_vox
            .iter()
            .map(|&(ix, iy)| [(ix as f64 + 0.5) * 0.10, (iy as f64 + 0.5) * 0.10])
            .collect();
        let has_gt = gt_vox.len() >= 3;
        let has_any_gt = !gt_vox.is_empty();

        if !ov.is_empty() {
            conf_frames += 1;
            total_ov += ov.len();
            let mut frame_hit = false;
            for pt in ov {
                let d_min = centers
                    .iter()
                    .map(|c| (pt[0] - c[0]).hypot(pt[1] - c[1]))
                    .fold(f64::INFINITY, f64::min);
                if d_min <= 0.20 {
                    matched_ov += 1;
                }
                if d_min <= 0.15 {
                    frame_hit = true;
                }
            }
            if has_gt && frame_hit {
                hit_gt_frames += 1;
            }
            if !has_any_gt {
                fa_frames += 1;
            }
        }
        if has_gt {
            gt_frames += 1;
        }
    }

    let elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;
    let recall = if gt_frames > 0 {
        hit_gt_frames as f64 / gt_frames as f64
    } else {
        0.0
    };
    let prec = if total_ov > 0 {
        matched_ov as f64 / total_ov as f64
    } else {
        0.0
    };
    println!(
        "| {name} | {sensor} | {frames_done} | {gt_frames} | {conf_frames} | {recall:.3} | {prec:.3} | {total_ov} | {fa_frames} | {elapsed_ms:.1} |"
    );
}

fn find_repo_root() -> PathBuf {
    let cwd = env::current_dir().unwrap_or_else(|_| PathBuf::from("."));
    for anc in cwd.ancestors() {
        if anc.join("datasets/slam").is_dir() {
            return anc.to_path_buf();
        }
    }
    cwd
}

fn main() {
    let args: Vec<String> = env::args().collect();
    let mut stride = 10usize;
    let mut sensor = "all".to_owned();
    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--stride" if i + 1 < args.len() => {
                stride = args[i + 1].parse().unwrap_or(10).max(1);
                i += 2;
            }
            "--sensor" if i + 1 < args.len() => {
                sensor = args[i + 1].to_ascii_lowercase();
                i += 2;
            }
            _ => i += 1,
        }
    }

    let root = find_repo_root();
    println!("# Online 3DRef Glass/Mirror Benchmark (ground_z = p10 z in 0.5..3.5 m, fallback tz-0.5, spec_min={DEFAULT_SPEC_INTENSITY_MIN})");
    println!("| dataset | sensor | frames | gt_frames | conf_frames | frame_recall | voxel_prec | overlay_pts | fa_frames | runtime_ms |");
    println!("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");

    if sensor == "all" || sensor == "demo" {
        eval_dataset(
            "demo",
            "hesai",
            &root.join("datasets/slam/glass-reflection-demo/demo_data/3dRef_data"),
            &root.join("datasets/slam/glass-reflection-demo/demo_data/hesai_pose.txt"),
            1,
        );
    }
    if sensor == "all" || sensor == "hesai" {
        eval_dataset(
            "3dref-seq1",
            "hesai",
            &root.join("datasets/slam/3dref-sequence/pointcloud/hesai"),
            &root.join("datasets/slam/3dref-sequence/extracted/raw/seq1/hesai_pose.txt"),
            stride,
        );
    }
    if sensor == "all" || sensor == "livox" {
        eval_dataset(
            "3dref-seq1",
            "livox",
            &root.join("datasets/slam/3dref-sequence/pointcloud/livox"),
            &root.join("datasets/slam/3dref-sequence/extracted/raw/seq1/livox_pose.txt"),
            stride,
        );
    }
}
