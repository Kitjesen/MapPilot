use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use lingtu_map_opt_core::cloud_io::{read_poses, sorted_point_cloud_files};
use lingtu_map_opt_core::constraints::read_constraints;
use lingtu_map_opt_core::loop_icp::LtMapOptLoopOptions;
use lingtu_map_opt_core::map as opt_map;
use lingtu_map_opt_core::pipeline::{assemble_pose_graph_constraints, pgo};
use serde_json::{json, Value};

use crate::store::{copy_dir_recursive, write_text_atomic};

pub(super) struct PgoOutcome {
    pub(super) source_dir: PathBuf,
    pub(super) performed: bool,
    pub(super) code: String,
    pub(super) pose_count: usize,
    pub(super) sequential_count: usize,
    pub(super) loop_count: usize,
}

impl PgoOutcome {
    pub(super) fn skipped(source_dir: &Path, code: &str, pose_count: usize) -> Self {
        Self {
            source_dir: source_dir.to_path_buf(),
            performed: false,
            code: code.to_owned(),
            pose_count,
            sequential_count: 0,
            loop_count: 0,
        }
    }
}

pub(super) fn write_pgo_skip_report(
    dir: &Path,
    code: &str,
    message: &str,
    pose_count: usize,
    sequential_count: usize,
    loop_count: usize,
) -> Result<(), String> {
    let report = json!({
        "schema": "lingtu.map_optimization.v1",
        "success": true,
        "performed": false,
        "code": code,
        "message": message,
        "pose_count": pose_count,
        "factor_count": sequential_count + loop_count,
        "sequential_count": sequential_count,
        "loop_count": loop_count,
    });
    write_text_atomic(&dir.join("map_optimization.json"), &format!("{report}\n"))
}

pub(super) fn write_synthetic_manifest(dir: &Path, patch_count: usize) -> Result<(), String> {
    let last_seq = patch_count.saturating_sub(1);
    let body = format!(
        "LINGTU_PATCH_BUNDLE_V1\ncomplete 1\ndropped_count 0\nfirst_sequence 0\nlast_sequence {last_seq}\npatch_count {patch_count}\n"
    );
    write_text_atomic(&dir.join("patch_bundle.manifest"), &body)
}

pub(super) fn is_empty_poses_file(path: &Path) -> Result<bool, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("failed to read poses.txt: {e}"))?;
    Ok(text.lines().all(|line| {
        let content = match line.find('#') {
            Some(pos) => &line[..pos],
            None => line,
        };
        content.trim().is_empty()
    }))
}

pub(super) fn run_pgo_stage(
    source_work: &Path,
    optimized_work: &Path,
    force_reoptimize: bool,
) -> Result<PgoOutcome, String> {
    let patches_dir = source_work.join("patches");
    let poses_path = source_work.join("poses.txt");
    if !patches_dir.is_dir() || !poses_path.is_file() {
        if force_reoptimize {
            return Err("reoptimization requires saved poses and scan patches".into());
        }
        return Ok(PgoOutcome::skipped(source_work, "no_patch_bundle", 0));
    }

    let report_path = source_work.join("map_optimization.json");
    let existing_report = if report_path.is_file() {
        let raw = fs::read_to_string(&report_path)
            .map_err(|e| format!("failed to read map_optimization.json: {e}"))?;
        let val: Value = serde_json::from_str(&raw)
            .map_err(|e| format!("corrupt map_optimization.json: {e}"))?;
        if !val.is_object() {
            return Err("corrupt map_optimization.json: expected JSON object".into());
        }
        Some(val)
    } else {
        None
    };

    let constraints_path = source_work.join("pose_graph.constraints");
    let has_explicit_constraints = !force_reoptimize && constraints_path.is_file();
    let manifest_path = source_work.join("patch_bundle.manifest");

    if let Some(ref rep) = existing_report {
        let backend = rep.get("backend").and_then(Value::as_str);
        let success = rep.get("success").and_then(Value::as_bool) == Some(true);
        let performed = rep.get("performed").and_then(Value::as_bool) == Some(true);
        let code = rep.get("code").and_then(Value::as_str);
        if backend == Some("lio_sam_isam2") && !force_reoptimize {
            if has_explicit_constraints || !success {
                return Err(
                    "online LIO-SAM snapshot is invalid or conflicts with offline constraints"
                        .into(),
                );
            }
            if manifest_path.exists() {
                let m = opt_map::read_patch_bundle_manifest(&manifest_path)
                    .map_err(|c| format!("invalid patch_bundle.manifest: {c}"))?;
                if !m.complete || m.dropped_count != 0 {
                    return Err("online LIO-SAM snapshot patch bundle is incomplete".into());
                }
                if let Some(rep_poses) = rep.get("pose_count").and_then(Value::as_u64) {
                    if rep_poses as usize != m.patch_count {
                        return Err(
                            "online LIO-SAM snapshot pose_count does not match patch_bundle.manifest"
                                .into(),
                        );
                    }
                }
            }
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            let loop_count = rep.get("loop_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            return Ok(PgoOutcome {
                source_dir: source_work.to_path_buf(),
                performed: false,
                code: "online_isam2_preserved".into(),
                pose_count,
                sequential_count: 0,
                loop_count,
            });
        }
        if success && performed && code == Some("optimized") && !force_reoptimize && !has_explicit_constraints {
            let pose_count = rep.get("pose_count").and_then(Value::as_u64).unwrap_or(0) as usize;
            return Ok(PgoOutcome::skipped(source_work, "already_optimized", pose_count));
        }
    }

    if manifest_path.exists() {
        let m = opt_map::read_patch_bundle_manifest(&manifest_path)
            .map_err(|c| format!("corrupt patch_bundle.manifest: {c}"))?;
        if !m.complete || m.dropped_count != 0 {
            if force_reoptimize || has_explicit_constraints {
                return Err("patch_bundle_incomplete: PGO requires a complete patch bundle".into());
            }
            write_pgo_skip_report(
                source_work,
                "patch_bundle_incomplete",
                "automatic pose graph optimization requires a complete patch bundle",
                m.patch_count,
                0,
                0,
            )?;
            return Ok(PgoOutcome::skipped(
                source_work,
                "patch_bundle_incomplete",
                m.patch_count,
            ));
        }
    }

    let patches = sorted_point_cloud_files(&patches_dir);
    if has_explicit_constraints {
        let constraints = read_constraints(&constraints_path)
            .map_err(|e| format!("invalid pose_graph.constraints: {e}"))?;
        if constraints.is_empty() {
            return Err("pose_graph.constraints contains no graph factors".into());
        }
        let keyframes = read_poses(&poses_path).map_err(|e| format!("invalid poses.txt: {e}"))?;
        if patches.len() != keyframes.len() {
            return Err(format!(
                "patch/pose count mismatch: {} patches vs {} poses",
                patches.len(),
                keyframes.len()
            ));
        }
        if !manifest_path.exists() {
            write_synthetic_manifest(source_work, keyframes.len())?;
        }
        let mut sequential_count = 0usize;
        let mut loop_count = 0usize;
        for edge in &constraints {
            if edge.to_index == edge.from_index + 1 {
                sequential_count += 1;
            } else {
                loop_count += 1;
            }
        }
        let map_files = opt_map::files(source_work, Some(optimized_work));
        let res = pgo(&map_files, constraints);
        if !res.ok || !res.changed {
            return Err(format!("PGO optimization failed ({}): {}", res.code, res.message));
        }
        if !optimized_work.join("map.pcd").is_file() || !optimized_work.join("poses.txt").is_file() {
            return Err("PGO did not produce map.pcd and poses.txt".into());
        }
        return Ok(PgoOutcome {
            source_dir: optimized_work.to_path_buf(),
            performed: true,
            code: res.code,
            pose_count: res.pose_count,
            sequential_count,
            loop_count,
        });
    }

    if patches.is_empty() && is_empty_poses_file(&poses_path)? {
        if force_reoptimize {
            return Err("reoptimization requires at least two keyframes".into());
        }
        write_pgo_skip_report(
            source_work,
            "insufficient_keyframes",
            "automatic PGO requires at least two keyframes",
            0,
            0,
            0,
        )?;
        return Ok(PgoOutcome::skipped(source_work, "insufficient_keyframes", 0));
    }

    let keyframes = read_poses(&poses_path).map_err(|e| format!("invalid poses.txt: {e}"))?;
    if patches.len() != keyframes.len() {
        return Err(format!(
            "patch/pose count mismatch: {} patches vs {} poses",
            patches.len(),
            keyframes.len()
        ));
    }
    if keyframes.len() < 2 {
        if force_reoptimize {
            return Err("reoptimization requires at least two keyframes".into());
        }
        write_pgo_skip_report(
            source_work,
            "insufficient_keyframes",
            "automatic PGO requires at least two keyframes",
            keyframes.len(),
            0,
            0,
        )?;
        return Ok(PgoOutcome::skipped(
            source_work,
            "insufficient_keyframes",
            keyframes.len(),
        ));
    }

    let map_files = opt_map::files(source_work, Some(optimized_work));
    let assembly = assemble_pose_graph_constraints(&map_files, &LtMapOptLoopOptions::default());
    if !assembly.ready {
        if assembly.evidence_insufficient && !force_reoptimize {
            write_pgo_skip_report(
                source_work,
                &assembly.code,
                &assembly.message,
                assembly.pose_count,
                assembly.sequential_count,
                assembly.loop_count,
            )?;
            return Ok(PgoOutcome {
                source_dir: source_work.to_path_buf(),
                performed: false,
                code: assembly.code,
                pose_count: assembly.pose_count,
                sequential_count: assembly.sequential_count,
                loop_count: assembly.loop_count,
            });
        }
        return Err(format!(
            "PGO constraint assembly failed ({}): {}",
            assembly.code, assembly.message
        ));
    }

    // `optimize_map` requires `patch_bundle.manifest`; synthesize one only inside the isolated work copy
    // when the capture omitted it (explicitly incomplete manifests were already honored above).
    if !manifest_path.exists() {
        write_synthetic_manifest(source_work, keyframes.len())?;
    }
    let res = pgo(&map_files, assembly.constraints);
    if !res.ok || !res.changed {
        return Err(format!("PGO optimization failed ({}): {}", res.code, res.message));
    }
    if !optimized_work.join("map.pcd").is_file() || !optimized_work.join("poses.txt").is_file() {
        return Err("PGO did not produce map.pcd and poses.txt".into());
    }
    Ok(PgoOutcome {
        source_dir: optimized_work.to_path_buf(),
        performed: true,
        code: res.code,
        pose_count: res.pose_count,
        sequential_count: assembly.sequential_count,
        loop_count: assembly.loop_count,
    })
}

pub(super) fn copy_saved_aux_artifacts(
    processed_dir: &Path,
    source_work: &Path,
    staging_dir: &Path,
    pgo_performed: bool,
) -> Result<(), String> {
    for name in [
        "poses.txt",
        "poses.raw.txt",
        "trajectory.raw.txt",
        "patch_bundle.manifest",
        "scan_origin.txt",
        "map_optimization.json",
        "map.removed.pcd",
    ] {
        let src = processed_dir.join(name);
        if src.is_file() {
            fs::copy(&src, staging_dir.join(name))
                .map_err(|e| format!("failed to stage {name}: {e}"))?;
        }
    }

    let before_clean = processed_dir.join("map.before_clean.pcd");
    let preclean_fallback = processed_dir.join("map.pcd.preclean");
    if before_clean.is_file() {
        fs::copy(&before_clean, staging_dir.join("map.before_clean.pcd"))
            .map_err(|e| format!("failed to stage map.before_clean.pcd: {e}"))?;
    } else if preclean_fallback.is_file() {
        fs::copy(&preclean_fallback, staging_dir.join("map.before_clean.pcd"))
            .map_err(|e| format!("failed to stage map.before_clean.pcd: {e}"))?;
    }

    let patches_src = processed_dir.join("patches");
    if patches_src.is_dir() {
        copy_dir_recursive(&patches_src, &staging_dir.join("patches"))?;
    }

    for name in [
        "keyframes.timestamps.txt",
        "sam_loops.json",
        "mapping_state.yaml",
        "semantic_map.bin",
    ] {
        let dst = staging_dir.join(name);
        if dst.exists() {
            continue;
        }
        let primary = processed_dir.join(name);
        let fallback = source_work.join(name);
        if primary.is_file() {
            fs::copy(&primary, &dst).map_err(|e| format!("failed to stage {name}: {e}"))?;
        } else if fallback.is_file() {
            fs::copy(&fallback, &dst).map_err(|e| format!("failed to stage {name}: {e}"))?;
        }
    }

    if !pgo_performed {
        let traj = processed_dir.join("trajectory.txt");
        if traj.is_file() {
            fs::copy(&traj, staging_dir.join("trajectory.txt"))
                .map_err(|e| format!("failed to stage trajectory.txt: {e}"))?;
        }
    } else {
        write_trajectory_from_poses(staging_dir)?;
    }
    Ok(())
}

pub(super) fn write_trajectory_from_poses(dir: &Path) -> Result<(), String> {
    let poses_path = dir.join("poses.txt");
    let ts_path = dir.join("keyframes.timestamps.txt");
    if !poses_path.is_file() || !ts_path.is_file() {
        return Ok(());
    }
    let ts_raw = fs::read_to_string(&ts_path)
        .map_err(|e| format!("failed to read keyframes.timestamps.txt: {e}"))?;
    let mut stamps = HashMap::new();
    for line in ts_raw.lines() {
        let mut parts = line.split_whitespace();
        if let (Some(name), Some(stamp_tok)) = (parts.next(), parts.next()) {
            if let Ok(ts) = stamp_tok.parse::<f64>() {
                if ts.is_finite() {
                    stamps.insert(name.to_owned(), ts);
                }
            }
        }
    }
    let keyframes = read_poses(&poses_path).map_err(|e| format!("invalid poses.txt: {e}"))?;
    let mut out = String::new();
    for kf in keyframes {
        let Some(&ts) = stamps.get(&kf.patch_name) else {
            continue;
        };
        let p = kf.pose;
        out.push_str(&format!(
            "{ts:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9} {:.9}\n",
            p.x, p.y, p.z, p.qx, p.qy, p.qz, p.qw
        ));
    }
    if !out.is_empty() {
        write_text_atomic(&dir.join("trajectory.txt"), &out)?;
    }
    Ok(())
}
