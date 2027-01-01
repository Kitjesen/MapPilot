//! Replay real UT-SRL-Glass-RGBD frames through `GlassBarrierTracker`.
//!
//! Input JSONL rows:
//! `{"stamp_s": f64, "pose": [tx,ty,tz,qx,qy,qz,qw], "ground_z": f64,
//!   "scan_xyz": [[x,y,z], ...], "obs": {<glass_observation_v1>}}`

use std::env;
use std::fs;
use std::time::Instant;

use lingtu_nav_sensors::glass_barrier::{GlassBarrierTracker, DEFAULT_SPEC_INTENSITY_MIN};
use lingtu_nav_sensors::transform::RigidTransform;
use serde_json::{json, Value};

fn main() -> Result<(), String> {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        return Err("usage: bench_real_ut_srl <replay.jsonl> [--trace-out <trace.jsonl>]".to_owned());
    }
    let trace_out = args
        .windows(2)
        .find(|w| w[0] == "--trace-out")
        .map(|w| w[1].clone());
    let text = fs::read_to_string(&args[1]).map_err(|e| format!("{}: {e}", args[1]))?;
    let mut tracker = GlassBarrierTracker::new([0.0; 6], DEFAULT_SPEC_INTENSITY_MIN);

    let mut frames = 0usize;
    let mut total_matched = 0usize;
    let mut max_confirmed = 0usize;
    let mut timings_us: Vec<u64> = Vec::new();
    let mut trace_lines: Vec<String> = Vec::new();

    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let row: Value = serde_json::from_str(trimmed).map_err(|e| format!("bad jsonl: {e}"))?;
        let stamp_s = row["stamp_s"].as_f64().unwrap_or(0.0);
        let ground_z = row["ground_z"].as_f64().unwrap_or(0.0);
        let p = row["pose"]
            .as_array()
            .ok_or_else(|| "missing pose array".to_owned())?;
        if p.len() != 7 {
            return Err("pose must have 7 floats".to_owned());
        }
        let vals: Vec<f64> = p.iter().map(|v| v.as_f64().unwrap_or(0.0)).collect();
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
        let mut xyzh = Vec::new();
        if let Some(pts) = row["scan_xyz"].as_array() {
            xyzh.reserve(pts.len() * 4);
            for pt in pts {
                if let Some(arr) = pt.as_array() {
                    if arr.len() == 3 {
                        let x = arr[0].as_f64().unwrap_or(0.0) as f32;
                        let y = arr[1].as_f64().unwrap_or(0.0) as f32;
                        let z = arr[2].as_f64().unwrap_or(0.0) as f32;
                        xyzh.extend_from_slice(&[x, y, z, z]);
                    }
                }
            }
        }
        let obs_bytes = serde_json::to_vec(&row["obs"]).map_err(|e| format!("obs encode: {e}"))?;

        let t0 = Instant::now();
        tracker.ingest_lidar_scan([tf.tx, tf.ty, tf.tz], ground_z, &xyzh, &[], stamp_s);
        let matched = tracker.ingest_camera_observation_json(&obs_bytes, None, tf, stamp_s);
        tracker.prune_and_walk_clear([tf.tx, tf.ty], stamp_s);
        let dt_us = t0.elapsed().as_micros() as u64;
        timings_us.push(dt_us);

        if trace_out.is_some() {
            let cur_spans: Vec<Value> = tracker
                .confirmed_segment_spans()
                .into_iter()
                .map(|(a, b, gz)| json!([a[0], a[1], b[0], b[1], gz]))
                .collect();
            let cur_pts = tracker.overlay_points(0.10).len();
            trace_lines.push(
                json!({
                    "frame": frames,
                    "stamp_s": stamp_s,
                    "us": dt_us,
                    "matched": matched,
                    "confirmed": cur_spans.len(),
                    "overlay_pts": cur_pts,
                    "segments": cur_spans,
                })
                .to_string(),
            );
        }

        frames += 1;
        total_matched += matched;
        max_confirmed = max_confirmed.max(tracker.confirmed_count());
    }
    if let Some(ref out_path) = trace_out {
        fs::write(out_path, trace_lines.join("\n") + "\n")
            .map_err(|e| format!("write {out_path}: {e}"))?;
    }

    timings_us.sort_unstable();
    let p99_us = if timings_us.is_empty() {
        0
    } else {
        timings_us[((timings_us.len() - 1) * 99) / 100]
    };
    let mean_us = if timings_us.is_empty() {
        0.0
    } else {
        timings_us.iter().sum::<u64>() as f64 / timings_us.len() as f64
    };
    let spans = tracker.confirmed_segment_spans();
    let final_confirmed = spans.len();
    let overlay_pts = tracker.overlay_points(0.10).len();
    let segs_json: Vec<Value> = spans
        .into_iter()
        .map(|(a, b, gz)| json!([a[0], a[1], b[0], b[1], gz]))
        .collect();

    println!(
        "{}",
        json!({
            "input": args[1],
            "frames": frames,
            "total_matched": total_matched,
            "max_confirmed": max_confirmed,
            "final_confirmed": final_confirmed,
            "final_overlay_pts": overlay_pts,
            "mean_us": mean_us,
            "p99_us": p99_us,
            "segments": segs_json,
        })
    );
    Ok(())
}
