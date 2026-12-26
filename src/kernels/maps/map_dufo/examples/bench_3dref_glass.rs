//! Real 3DRef Seq1 offline vertical glass/mirror reflection ghost benchmark.
//!
//! Loads contiguous ASCII PLY frames (`x y z nx ny nz intensity ring return label`)
//! + TUM poses from `datasets/slam/glass-reflection-demo/` and
//! `datasets/slam/3dref-sequence/`, runs `vertical_glass::mark_vertical_glass_threads`,
//! and reports ground-truth removal recall on `label 5` (virtual reflection ghosts)
//! alongside preservation rates for `label 1` (normal), `label 2/3` (glass/mirror),
//! and `label 6` (real geometry behind glass).

use std::collections::HashMap;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use lingtu_map_dufo::dufo::{LtMapDufoPointXyzi, LtMapDufoPose};
use lingtu_map_dufo::vertical_glass::mark_vertical_glass_threads;

fn rot_matrix(p: &LtMapDufoPose) -> [[f64; 3]; 3] {
    let (w, x, y, z) = (p.qw, p.qx, p.qy, p.qz);
    [
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ]
}

fn parse_poses(
    path: &Path,
) -> Result<(HashMap<String, LtMapDufoPose>, Vec<(f64, LtMapDufoPose)>), String> {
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
        let pose = LtMapDufoPose {
            tx: vals[0],
            ty: vals[1],
            tz: vals[2],
            qx: vals[3] / qn,
            qy: vals[4] / qn,
            qz: vals[5] / qn,
            qw: vals[6] / qn,
        };
        by_stem.insert(ts_str.to_owned(), pose);
        sorted.push((stamp_s, pose));
    }
    sorted.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok((by_stem, sorted))
}

fn match_pose(
    stem: &str,
    by_stem: &HashMap<String, LtMapDufoPose>,
    sorted: &[(f64, LtMapDufoPose)],
) -> Option<LtMapDufoPose> {
    if let Some(p) = by_stem.get(stem) {
        return Some(*p);
    }
    let ts: f64 = stem.parse().ok()?;
    let idx = sorted.partition_point(|(s, _)| *s < ts);
    let mut best: Option<LtMapDufoPose> = None;
    let mut best_dt = 0.05_f64;
    for cand in [idx.checked_sub(1), Some(idx)].into_iter().flatten() {
        if let Some((s, pose)) = sorted.get(cand) {
            let dt = (s - ts).abs();
            if dt <= best_dt {
                best_dt = dt;
                best = Some(*pose);
            }
        }
    }
    best
}

fn append_ply_world(
    path: &Path,
    pose: &LtMapDufoPose,
    source: &mut Vec<LtMapDufoPointXyzi>,
    labels: &mut Vec<u8>,
) -> Result<(), String> {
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
    let body = std::str::from_utf8(&raw[pos..])
        .map_err(|e| format!("utf8 error in {}: {e}", path.display()))?;
    let r = rot_matrix(pose);
    let (tx, ty, tz) = (pose.tx, pose.ty, pose.tz);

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
        source.push(LtMapDufoPointXyzi {
            x: wx as f32,
            y: wy as f32,
            z: wz as f32,
            intensity: if inten.is_finite() { inten } else { 0.0 },
        });
        labels.push(lbl_f.round().clamp(0.0, 255.0) as u8);
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn eval_window(
    name: &str,
    sensor: &str,
    ply_dir: &Path,
    pose_path: &Path,
    start: usize,
    count: usize,
    stride: usize,
    threads: usize,
) {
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
    let selected: Vec<PathBuf> = files
        .into_iter()
        .skip(start)
        .step_by(step)
        .take(count)
        .collect();

    let mut poses = Vec::with_capacity(selected.len());
    let mut spans = Vec::with_capacity(selected.len());
    let mut source = Vec::with_capacity(selected.len() * 32_000);
    let mut labels = Vec::with_capacity(selected.len() * 32_000);

    for p in &selected {
        let Some(stem) = p.file_stem().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(pose) = match_pose(stem, &by_stem, &sorted) else {
            continue;
        };
        let begin = source.len();
        if append_ply_world(p, &pose, &mut source, &mut labels).is_err() {
            source.truncate(begin);
            labels.truncate(begin);
            continue;
        }
        let end = source.len();
        if end > begin {
            poses.push(pose);
            spans.push((begin, end));
        }
    }

    let mut mask = vec![0u8; source.len()];
    let t0 = Instant::now();
    let stats = mark_vertical_glass_threads(
        &poses,
        [0.0, 0.0, 0.0],
        &spans,
        &source,
        &mut mask,
        threads,
    );
    let runtime_ms = t0.elapsed().as_secs_f64() * 1e3;

    let mut tot = [0u64; 8];
    let mut rem = [0u64; 8];
    for (&lbl, &m) in labels.iter().zip(mask.iter()) {
        let idx = (lbl as usize).min(7);
        tot[idx] += 1;
        if m != 0 {
            rem[idx] += 1;
        }
    }

    let pct_rem = |n: u64, d: u64| if d > 0 { 100.0 * n as f64 / d as f64 } else { 0.0 };
    let pct_keep = |n: u64, d: u64| if d > 0 { 100.0 * (d - n) as f64 / d as f64 } else { 100.0 };

    let l23_tot = tot[2] + tot[3];
    let l23_rem = rem[2] + rem[3];
    println!(
        "| {name} | {sensor} | {} | {} | {} | {:.1}% ({}/{}) | {:.2}% | {:.2}% | {:.2}% ({}/{}) | {:.1} |",
        poses.len(),
        stats.planes_found,
        stats.removed,
        pct_rem(rem[5], tot[5]),
        rem[5],
        tot[5],
        pct_keep(rem[1], tot[1]),
        pct_keep(l23_rem, l23_tot),
        pct_keep(rem[6], tot[6]),
        tot[6] - rem[6],
        tot[6],
        runtime_ms,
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
    let mut start = 0usize;
    let mut count = 150usize;
    let mut stride = 2usize;
    let mut threads = 0usize;
    let mut sensor = "all".to_owned();
    let mut i = 1usize;
    while i < args.len() {
        match args[i].as_str() {
            "--start" if i + 1 < args.len() => {
                start = args[i + 1].parse().unwrap_or(0);
                i += 2;
            }
            "--count" if i + 1 < args.len() => {
                count = args[i + 1].parse().unwrap_or(150).max(1);
                i += 2;
            }
            "--stride" if i + 1 < args.len() => {
                stride = args[i + 1].parse().unwrap_or(2).max(1);
                i += 2;
            }
            "--threads" if i + 1 < args.len() => {
                threads = args[i + 1].parse().unwrap_or(0);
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
    println!("# Offline 3DRef Vertical Glass/Mirror Ghost Benchmark (start={start}, count={count}, stride={stride})");
    println!("| dataset | sensor | frames | planes | removed | L5_ghost_recall | L1_keep | L2/3_keep | L6_behind_keep | runtime_ms |");
    println!("| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |");

    if sensor == "all" || sensor == "demo" {
        eval_window(
            "demo",
            "hesai",
            &root.join("datasets/slam/glass-reflection-demo/demo_data/3dRef_data"),
            &root.join("datasets/slam/glass-reflection-demo/demo_data/hesai_pose.txt"),
            0,
            10,
            1,
            threads,
        );
    }
    if sensor == "all" || sensor == "hesai" {
        eval_window(
            "3dref-seq1",
            "hesai",
            &root.join("datasets/slam/3dref-sequence/pointcloud/hesai"),
            &root.join("datasets/slam/3dref-sequence/extracted/raw/seq1/hesai_pose.txt"),
            start,
            count,
            stride,
            threads,
        );
    }
    if sensor == "all" || sensor == "livox" {
        eval_window(
            "3dref-seq1",
            "livox",
            &root.join("datasets/slam/3dref-sequence/pointcloud/livox"),
            &root.join("datasets/slam/3dref-sequence/extracted/raw/seq1/livox_pose.txt"),
            start,
            count,
            stride,
            threads,
        );
    }
}
