//! Non-destructive real-map benchmark for `lingtu_map_dufo::map_audit`.
//!
//! Usage:
//!   cargo run --release -p lingtu_map_dufo --example bench_map_audit -- <map.pcd> [poses.txt] [--max-points N]

use std::env;
use std::fs;
use std::path::Path;
use std::time::Instant;

use lingtu_map_dufo::map_audit::{audit_and_repair_saved_map, serialize_map_audit_json};
use lingtu_map_io::pcd::{load_pcd_file, load_pcd_sampled_file};

fn load_traj(path: &Path) -> Vec<[f32; 3]> {
    let Ok(text) = fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for line in text.lines() {
        let mut it = line.split_whitespace();
        let _id = it.next();
        let (Some(xs), Some(ys), Some(zs)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        if let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f32>(), ys.parse::<f32>(), zs.parse::<f32>()) {
            if x.is_finite() && y.is_finite() && z.is_finite() {
                out.push([x, y, z]);
            }
        }
    }
    out
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        eprintln!("Usage: bench_map_audit <map.pcd> [poses.txt] [--max-points N]");
        std::process::exit(2);
    }

    let mut pcd_path = None;
    let mut traj_path = None;
    let mut max_points: usize = 0;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--max-points" {
            if let Some(val) = args.get(i + 1) {
                max_points = val.parse().unwrap_or(0);
            }
            i += 2;
        } else if pcd_path.is_none() {
            pcd_path = Some(args[i].clone());
            i += 1;
        } else if traj_path.is_none() {
            traj_path = Some(args[i].clone());
            i += 1;
        } else {
            i += 1;
        }
    }

    let pcd = pcd_path.expect("pcd path");
    let t_load = Instant::now();
    let xyz = if max_points > 0 {
        load_pcd_sampled_file(Path::new(&pcd), max_points as u64)
            .expect("load sampled pcd")
            .points
    } else {
        load_pcd_file(Path::new(&pcd)).expect("load pcd")
    };
    let mut pts: Vec<[f32; 3]> = xyz.into_iter().map(|p| [p.x, p.y, p.z]).collect();
    let traj = traj_path
        .as_deref()
        .map(|p| load_traj(Path::new(p)))
        .unwrap_or_default();
    let load_ms = t_load.elapsed().as_millis();

    let before_n = pts.len();
    let report = audit_and_repair_saved_map(&mut pts, &traj);
    println!(
        "Loaded {} pts (+{} poses) in {} ms; after={} pts",
        before_n,
        traj.len(),
        load_ms,
        pts.len()
    );
    print!("{}", serialize_map_audit_json(&report));
}
