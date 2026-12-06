use crate::dufo::{LtMapDufoPose, PoseTransform};

use super::*;

const SENSOR_Z: f64 = 0.55;

fn pt(p: [f64; 3]) -> LtMapDufoPointXyzi {
    LtMapDufoPointXyzi {
        x: p[0] as f32,
        y: p[1] as f32,
        z: p[2] as f32,
        intensity: 1.0,
    }
}

fn pose(x: f64, y: f64) -> LtMapDufoPose {
    LtMapDufoPose {
        tx: x,
        ty: y,
        ..LtMapDufoPose::default()
    }
}

/// Dense floor samples (5 cm grid) within `r_max` where `floor` holds.
fn floor_ring(robot: [f64; 2], floor: &dyn Fn(f64, f64) -> Option<f64>) -> Vec<[f64; 3]> {
    let mut out = Vec::new();
    let n = (RING_MAX_M / 0.05) as i32;
    for ix in -n..=n {
        for iy in -n..=n {
            let (x, y) = (robot[0] + ix as f64 * 0.05, robot[1] + iy as f64 * 0.05);
            let d = (x - robot[0]).hypot(y - robot[1]);
            if d > RING_MIN_M + 0.01 && d < RING_MAX_M - 0.01 {
                if let Some(z) = floor(x, y) {
                    out.push([x, y, z]);
                }
            }
        }
    }
    out
}

type SynthFrame = ([f64; 2], Vec<[f64; 3]>, Vec<[f64; 3]>);

fn run_with_sensor(
    sensor_z: f64,
    frames: Vec<SynthFrame>,
) -> (UnderFloorStats, Vec<Vec<bool>>) {
    let poses: Vec<LtMapDufoPose> = frames.iter().map(|f| pose(f.0[0], f.0[1])).collect();
    let mut source = Vec::new();
    let mut spans = Vec::with_capacity(frames.len());
    for (_, floor, extra) in &frames {
        let start = source.len();
        source.extend(floor.iter().chain(extra.iter()).map(|p| pt(*p)));
        spans.push((start, source.len()));
    }
    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, [0.0, 0.0, sensor_z as f32], &spans, &source, &mut mask);
    let mut removed = Vec::new();
    for (i, (_, floor, extra)) in frames.iter().enumerate() {
        let start = spans[i].0 + floor.len();
        removed.push((0..extra.len()).map(|k| mask[start + k] == 1).collect());
    }
    (stats, removed)
}

fn run(frames: Vec<SynthFrame>) -> (UnderFloorStats, Vec<Vec<bool>>) {
    run_with_sensor(SENSOR_Z, frames)
}

fn robots(x0: f64, x1: f64, y: f64) -> Vec<[f64; 2]> {
    let n = ((x1 - x0) / 0.5).round() as i32;
    (0..=n).map(|k| [x0 + k as f64 * 0.5, y]).collect()
}

fn removed_count(removed: Vec<Vec<bool>>) -> (usize, usize) {
    let flat: Vec<bool> = removed.into_iter().flatten().collect();
    (flat.iter().filter(|&&b| b).count(), flat.len())
}

#[test]
fn mirror_ghosts_behind_floor_are_removed() {
    let floor = |x: f64, _: f64| (x < 12.0).then_some(0.0);
    let frames = robots(0.0, 10.0, 0.0)
        .into_iter()
        .map(|r| {
            let s = [r[0], r[1], SENSOR_Z];
            let mut ghosts = Vec::new();
            for az in -6..=6 {
                for el in 3..=10 {
                    let (a, e) = ((az as f64 * 4.0).to_radians(), -(el as f64).to_radians());
                    let d = [e.cos() * a.cos(), e.cos() * a.sin(), e.sin()];
                    let t_floor = -s[2] / d[2];
                    let fx = s[0] + t_floor * d[0];
                    if fx >= 12.0 {
                        continue;
                    }
                    let len = t_floor + (12.0 - fx) / d[0];
                    let g = [s[0] + len * d[0], s[1] + len * d[1], s[2] + len * d[2]];
                    if g[2] < -(MARGIN_M + 0.05) {
                        ghosts.push(g);
                    }
                }
            }
            (r, floor_ring(r, &floor), ghosts)
        })
        .collect();
    let (stats, removed) = run(frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let (hit, total) = removed_count(removed);
    assert!(total > 200, "only {total} ghosts generated");
    assert!(hit as f64 >= 0.9 * total as f64, "removed {hit}/{total}");
}

#[test]
fn steep_mirror_ghosts_from_elevated_sensor_are_removed() {
    // Elevated sensor (1.55 m, like test6): steep -15..-35 deg rays have slab
    // stretches shorter than SAMPLE_START_M and rely on the 5x5 interior check.
    let sensor_z = 1.55;
    let floor = |x: f64, _: f64| (x < 12.0).then_some(0.0);
    let frames = robots(0.0, 10.0, 0.0)
        .into_iter()
        .map(|r| {
            let s = [r[0], r[1], sensor_z];
            let mut ghosts = Vec::new();
            for az in -4..=4 {
                for el in [15, 20, 25, 30, 35] {
                    let (a, e) = ((az as f64 * 5.0).to_radians(), -(el as f64).to_radians());
                    let d = [e.cos() * a.cos(), e.cos() * a.sin(), e.sin()];
                    let t_floor = -s[2] / d[2];
                    let fx = s[0] + t_floor * d[0];
                    if fx >= 9.5 || fx <= 1.0 {
                        continue;
                    }
                    let len = t_floor + 2.5;
                    ghosts.push([s[0] + len * d[0], s[1] + len * d[1], s[2] + len * d[2]]);
                }
            }
            (r, floor_ring(r, &floor), ghosts)
        })
        .collect();
    let (stats, removed) = run_with_sensor(sensor_z, frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let (hit, total) = removed_count(removed);
    assert!(total > 100, "only {total} steep ghosts generated");
    assert!(hit as f64 >= 0.9 * total as f64, "removed {hit}/{total}");
}

#[test]
fn steep_rays_skimming_balcony_edge_are_kept() {
    // Upper slab covers y <= 0; open atrium for y > 0 with lower floor at z = -1.8.
    // Steep rays from the upper floor pass 5..25 cm past y = 0 into the atrium.
    let floor = |_: f64, y: f64| (y <= 0.0).then_some(0.0);
    let frames = robots(0.0, 6.0, -0.8)
        .into_iter()
        .map(|r| {
            let s = [r[0], r[1], SENSOR_Z];
            let mut real = Vec::new();
            for ix in -10..=10 {
                for iy in 1..=25 {
                    // Crossing sits 0.05..1.25 m past the balcony edge y = 0.
                    let fy = iy as f64 * 0.05;
                    let fx = r[0] + ix as f64 * 0.15;
                    let t = s[2] / (s[2] + 1.8);
                    let px = s[0] + (fx - s[0]) / t;
                    let py = s[1] + (fy - s[1]) / t;
                    real.push([px, py, -1.8]);
                }
            }
            (r, floor_ring(r, &floor), real)
        })
        .collect();
    let (stats, removed) = run(frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let (hit, total) = removed_count(removed);
    assert!(total > 1000);
    assert_eq!(hit, 0, "removed {hit}/{total} real lower-floor points past balcony edge");
}

#[test]
fn pit_returns_are_kept() {
    let in_pit = |x: f64, y: f64| x > 4.5 && x < 7.5 && y.abs() < 1.5;
    let floor = move |x: f64, y: f64| (!in_pit(x, y)).then_some(0.0);
    for depth in [0.3f64, 0.6] {
        let frames = robots(0.0, 4.0, 0.0)
            .into_iter()
            .chain(robots(4.0, 8.0, -2.0))
            .map(|r| {
                let s = [r[0], r[1], SENSOR_Z];
                let mut real = Vec::new();
                for ix in 1..60 {
                    for iy in -29..=29 {
                        let p = [4.5 + ix as f64 * 0.05, iy as f64 * 0.05, -depth];
                        let t = s[2] / (s[2] - p[2]);
                        if in_pit(s[0] + t * (p[0] - s[0]), s[1] + t * (p[1] - s[1])) {
                            real.push(p);
                        }
                    }
                }
                (r, floor_ring(r, &floor), real)
            })
            .collect();
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total > 500, "{depth} m pit: only {total} points");
        assert_eq!(hit, 0, "{depth} m pit: removed {hit}/{total} real points");
    }
}

#[test]
fn ramp_down_returns_are_kept() {
    for deg in [5.0f64, 15.0] {
        let ramp_z = move |x: f64| -((x - 9.0).max(0.0) * deg.to_radians().tan()).min(1.5);
        let floor = move |x: f64, _: f64| Some(ramp_z(x));
        let frames = robots(4.5, 8.5, 0.0)
            .into_iter()
            .map(|r| {
                let s = [r[0], r[1], SENSOR_Z];
                let mut real = Vec::new();
                for ix in 0..=300 {
                    for iy in -10..=10 {
                        let (x, y) = (9.0 + ix as f64 * 0.05, iy as f64 * 0.1);
                        let p = [x, y, ramp_z(x)];
                        let z_edge = s[2] + (9.0 - s[0]) / (x - s[0]) * (p[2] - s[2]);
                        if p[2] < -MARGIN_M && z_edge > 0.0 {
                            real.push(p);
                        }
                    }
                }
                (r, floor_ring(r, &floor), real)
            })
            .collect();
        let (stats, removed) = run(frames);
        assert!(stats.evaluated, "{}", stats.skip_reason);
        let (hit, total) = removed_count(removed);
        assert!(total > 500, "{deg} deg: only {total} points");
        assert_eq!(hit, 0, "{deg} deg ramp: removed {hit}/{total} real points");
    }
}

#[test]
fn view_under_thin_overhang_is_kept() {
    let in_open = |x: f64, y: f64| x > 4.5 && x < 7.5 && y.abs() < 1.5;
    let floor = move |x: f64, y: f64| (!in_open(x, y)).then_some(0.0);
    let frames = robots(0.0, 4.0, 0.0)
        .into_iter()
        .map(|r| {
            let s = [r[0], r[1], SENSOR_Z];
            let mut real = Vec::new();
            for ix in 0..=200 {
                for iy in -40..=40 {
                    let p = [4.0 + ix as f64 * 0.05, iy as f64 * 0.05, -0.5];
                    let at = |z: f64| {
                        let t = (s[2] - z) / (s[2] - p[2]);
                        (s[0] + t * (p[0] - s[0]), s[1] + t * (p[1] - s[1]))
                    };
                    let (a, b) = (at(0.0), at(-0.10));
                    if in_open(a.0, a.1) && in_open(b.0, b.1) {
                        real.push(p);
                    }
                }
            }
            (r, floor_ring(r, &floor), real)
        })
        .collect();
    let (stats, removed) = run(frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let (hit, total) = removed_count(removed);
    assert!(total > 500);
    assert_eq!(hit, 0, "removed {hit}/{total} real points under the overhang");
}

#[test]
fn mismatched_spans_are_left_untouched() {
    let poses = vec![pose(0.0, 0.0); 6];
    let source = vec![pt([9.0, 9.0, 9.0]); 12];
    let spans = vec![(0, 1); 6];
    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, [0.0, 0.0, 0.55], &spans, &source, &mut mask);
    assert!(!stats.evaluated);
    assert_eq!(stats.skip_reason, "map_patch_mismatch");
    assert!(mask.iter().all(|&m| m == 0));
}

// Yaw-rotated poses with non-zero calibrated sensor offset remove mirror ghosts
// identically while keeping real pit returns.
#[test]
fn rotated_poses_match_identity() {
    let sensor_origin = [0.24_f32, -0.05, SENSOR_Z as f32];
    let in_pit = |x: f64, y: f64| x > 5.0 && x < 7.0 && y.abs() < 1.2;
    let floor = move |x: f64, y: f64| (!in_pit(x, y) && x < 12.0).then_some(0.0);
    let mut poses = Vec::new();
    let mut source = Vec::new();
    let mut spans = Vec::new();
    let mut ghost_idx = Vec::new();
    let mut pit_idx = Vec::new();
    for (k, r) in robots(0.0, 4.5, 0.0).into_iter().enumerate() {
        let yaw = (k as f64 * 0.45).sin() * 1.4;
        let p = LtMapDufoPose {
            tx: r[0],
            ty: r[1],
            tz: 0.0,
            qw: (yaw * 0.5).cos(),
            qx: 0.0,
            qy: 0.0,
            qz: (yaw * 0.5).sin(),
        };
        let s32 = PoseTransform::from_pose(&p).apply_xyz(
            sensor_origin[0],
            sensor_origin[1],
            sensor_origin[2],
        );
        let s = [s32[0] as f64, s32[1] as f64, s32[2] as f64];
        let start = source.len();
        for fp in floor_ring([s[0], s[1]], &floor) {
            source.push(pt(fp));
        }
        // Mirror ghosts reflected across solid floor at y = 2.0 (outside pit).
        for el in [5, 7, 9] {
            let e = -(el as f64).to_radians();
            let (dx, dy, dz) = (e.cos() * 0.85, e.cos() * 0.52, e.sin());
            let t_f = -s[2] / dz;
            let fx = s[0] + t_f * dx;
            let fy = s[1] + t_f * dy;
            if fx < 4.0 && fy > 1.5 {
                let len = t_f + 3.5;
                let g = [s[0] + len * dx, s[1] + len * dy, s[2] + len * dz];
                if g[2] < -(MARGIN_M + 0.1) {
                    ghost_idx.push(source.len());
                    source.push(pt(g));
                }
            }
        }
        // Real pit points at z = -0.5.
        for ix in 1..39 {
            for iy in -22..=22 {
                let q = [5.0 + ix as f64 * 0.05, iy as f64 * 0.05, -0.5];
                let t = s[2] / (s[2] - q[2]);
                if in_pit(s[0] + t * (q[0] - s[0]), s[1] + t * (q[1] - s[1])) {
                    pit_idx.push(source.len());
                    source.push(pt(q));
                }
            }
        }
        spans.push((start, source.len()));
        poses.push(p);
    }
    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, sensor_origin, &spans, &source, &mut mask);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let g_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
    let p_hit = pit_idx.iter().filter(|&&i| mask[i] == 1).count();
    assert!(!ghost_idx.is_empty());
    assert_eq!(g_hit, ghost_idx.len(), "removed {g_hit}/{}", ghost_idx.len());
    assert!(!pit_idx.is_empty());
    assert_eq!(p_hit, 0, "removed {p_hit}/{} real pit points", pit_idx.len());
}

// NaN/Inf/huge coordinates and invalid poses or sensor_origin never panic,
// never produce non-finite stats, and leave non-finite points unmarked.
#[test]
fn non_finite_points_and_poses_safe() {
    let floor = |_: f64, _: f64| Some(0.0);
    let mut poses = Vec::new();
    let mut source = Vec::new();
    let mut spans = Vec::new();
    let mut bad_idx = Vec::new();
    let mut ghost_idx = Vec::new();
    for (i, r) in robots(0.0, 5.0, 0.0).into_iter().enumerate() {
        let start = source.len();
        for fp in floor_ring(r, &floor) {
            source.push(pt(fp));
        }
        // Inject NaN, +Inf, -Inf, and huge coordinates that would overflow i32 cells.
        for bad in [
            LtMapDufoPointXyzi { x: r[0] as f32 + 1.0, y: 0.0, z: f32::NAN, intensity: 1.0 },
            LtMapDufoPointXyzi { x: r[0] as f32 + 1.0, y: 0.0, z: f32::NEG_INFINITY, intensity: 1.0 },
            LtMapDufoPointXyzi { x: f32::INFINITY, y: 0.0, z: -1.0, intensity: 1.0 },
            LtMapDufoPointXyzi { x: 1e12, y: -1e12, z: -5.0, intensity: 1.0 },
        ] {
            bad_idx.push(source.len());
            source.push(bad);
        }
        if (2..=6).contains(&i) {
            let s = [r[0], r[1], SENSOR_Z];
            let e = -8.0_f64.to_radians();
            let len = -s[2] / e.sin() + 3.0;
            let g = [s[0] + len * e.cos(), s[1], s[2] + len * e.sin()];
            ghost_idx.push(source.len());
            source.push(pt(g));
        }
        spans.push((start, source.len()));
        // Make frame 0 carry a non-finite pose and frame 1 a zero-norm quaternion.
        let p = if i == 0 {
            LtMapDufoPose { tx: f64::NAN, ..pose(r[0], r[1]) }
        } else if i == 1 {
            LtMapDufoPose { qw: 0.0, ..pose(r[0], r[1]) }
        } else {
            pose(r[0], r[1])
        };
        poses.push(p);
    }

    // Invalid sensor origin must fail cleanly without panicking.
    let mut bad_origin_mask = vec![0u8; source.len()];
    let s_bad = mark_under_floor(
        &poses,
        [f32::NAN, 0.0, 0.55],
        &spans,
        &source,
        &mut bad_origin_mask,
    );
    assert!(!s_bad.evaluated);
    assert_eq!(s_bad.skip_reason, "invalid_sensor_origin");
    assert!(s_bad.sensor_height_m.is_finite());

    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    assert!(stats.sensor_height_m.is_finite());
    for &i in &bad_idx {
        assert_eq!(mask[i], 0, "non-finite/overflow point at {i} was marked");
    }
    let g_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
    assert_eq!(g_hit, ghost_idx.len(), "removed {g_hit}/{}", ghost_idx.len());
}

// Gently sloped hall (+/-2 deg): real floor points stay untouched while
// specular ghosts behind the sloped floor are removed via plane fallback.
#[test]
fn sloped_hall_ghosts_removed() {
    for slope_deg in [2.0_f64, -2.0_f64] {
        let k = slope_deg.to_radians().tan();
        let floor = move |x: f64, _: f64| (x < 16.0).then_some(x * k);
        let mut poses = Vec::new();
        let mut source = Vec::new();
        let mut spans = Vec::new();
        let mut floor_indices = Vec::new();
        let mut ghost_indices = Vec::new();
        let mut plane_fallback_ghosts = Vec::new();
        for r in robots(0.0, 10.0, 0.0) {
            let rz = r[0] * k;
            let s = [r[0], r[1], rz + SENSOR_Z];
            let start = source.len();
            // Floor samples on 0.10 m grid (realistic ring density) + corridor ceiling
            // at +2.5 m so raw_sensor_height's lowest fifth targets the floor near robot.
            let n = (RING_MAX_M / 0.10) as i32;
            for ix in -n..=n {
                for iy in -n..=n {
                    let (x, y) = (
                        r[0] + (ix as f64 + 0.5) * 0.10,
                        r[1] + (iy as f64 + 0.5) * 0.10,
                    );
                    let d = (x - r[0]).hypot(y - r[1]);
                    if d > RING_MIN_M + 0.01 && d < RING_MAX_M - 0.01 {
                        if let Some(z) = floor(x, y) {
                            floor_indices.push(source.len());
                            source.push(pt([x, y, z]));
                            // Ceiling + mid-wall clutter above floor (~67% non-floor points).
                            source.push(pt([x, y, z + 2.5]));
                            source.push(pt([x, y, z + 1.5]));
                        }
                    }
                }
            }
            // Extra real distant floor samples along the slope (out to x = 14 m).
            for ix in 0..=80 {
                let x = r[0] + 4.0 + ix as f64 * 0.05;
                if x < 14.0 {
                    floor_indices.push(source.len());
                    source.push(pt([x, 0.0, x * k]));
                }
            }
            // Mirror ghosts 0.35..0.90 m below the sloped floor ahead of the robot.
            for az in -3..=3 {
                for el in [5, 7, 9] {
                    let (a, e) = ((az as f64 * 4.0).to_radians(), -(el as f64).to_radians());
                    let d = [e.cos() * a.cos(), e.cos() * a.sin(), e.sin()];
                    let denom = -d[2] + k * d[0];
                    if denom <= 1e-4 {
                        continue;
                    }
                    let t_f = (s[2] - r[0] * k) / denom;
                    let fx = s[0] + t_f * d[0];
                    if fx <= r[0] + 1.0 || fx >= 11.5 {
                        continue;
                    }
                    let len = t_f + 4.5;
                    let g = [s[0] + len * d[0], s[1] + len * d[1], s[2] + len * d[2]];
                    if g[2] < g[0] * k - (MARGIN_M + 0.1) {
                        ghost_indices.push(source.len());
                        source.push(pt(g));
                    }
                }
            }
            // Upward-slope ghosts with `p.z > pl.c` force `plane_crossing` fallback
            // (flat `crossing(s, p, pl.c)` returns `None`) and verify secant is skipped.
            if slope_deg > 0.0 && r[0] <= 3.0 {
                let e = -2.0_f64.to_radians();
                let d = [e.cos(), 0.0, e.sin()];
                let t_f = (s[2] - rz) / (-d[2] + k * d[0]);
                let len = t_f + 6.0;
                let g = [s[0] + len * d[0], s[1], s[2] + len * d[2]];
                assert!(g[2] > rz, "expected ghost above local pl.c={rz}, got {}", g[2]);
                plane_fallback_ghosts.push(source.len());
                source.push(pt(g));
            }
            spans.push((start, source.len()));
            poses.push(LtMapDufoPose { tz: rz, ..pose(r[0], r[1]) });
        }
        let mut mask = vec![0u8; source.len()];
        let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
        assert!(stats.evaluated, "{slope_deg} deg: {}", stats.skip_reason);
        assert_eq!(stats.floor_frames, poses.len(), "{slope_deg} deg: sh={}", stats.sensor_height_m);
        let fp = floor_indices.iter().filter(|&&i| mask[i] == 1).count();
        let hit = ghost_indices.iter().filter(|&&i| mask[i] == 1).count();
        assert_eq!(fp, 0, "{slope_deg} deg: removed {fp} real sloped floor points");
        assert!(ghost_indices.len() > 100);
        assert!(
            hit as f64 >= 0.9 * ghost_indices.len() as f64,
            "{slope_deg} deg: removed {hit}/{}",
            ghost_indices.len()
        );
        if slope_deg > 0.0 {
            let pf_hit = plane_fallback_ghosts.iter().filter(|&&i| mask[i] == 1).count();
            assert!(!plane_fallback_ghosts.is_empty());
            assert_eq!(
                pf_hit,
                plane_fallback_ghosts.len(),
                "plane_crossing ghosts removed {pf_hit}/{}",
                plane_fallback_ghosts.len()
            );
        }
    }
}

// Equally-spaced 3-story building (z = 0, 1.8, 3.6 m) where floor 1 is the
// exact mirror reflection of floor 3 across floor 2: real lower-floor points
// seen through the stairwell opening must never be removed.
#[test]
fn three_story_building_kept() {
    let in_opening = |x: f64, y: f64| x > 4.0 && x < 7.0 && y > 0.5 && y < 3.5;
    let mut poses = Vec::new();
    let mut source = Vec::new();
    let mut spans = Vec::new();
    let mut real_lower_idx = Vec::new();

    for &fz in &[0.0_f64, 1.8, 3.6] {
        let floor_fn = move |x: f64, y: f64| {
            if fz > 0.0 && in_opening(x, y) {
                None
            } else {
                Some(fz)
            }
        };
        for r in robots(0.5, 3.5, 2.0) {
            let s = [r[0], r[1], fz + SENSOR_Z];
            let start = source.len();
            for fp in floor_ring(r, &floor_fn) {
                source.push(pt(fp));
            }
            // From floors 2 & 3, cast real rays through the opening onto lower floors.
            if fz > 0.0 {
                for &lz in &[0.0_f64, 1.8] {
                    if lz >= fz {
                        continue;
                    }
                    for ix in 2..58 {
                        for iy in 2..58 {
                            let p = [4.0 + ix as f64 * 0.05, 0.5 + iy as f64 * 0.05, lz];
                            let t = (s[2] - fz) / (s[2] - p[2]);
                            let fx = s[0] + t * (p[0] - s[0]);
                            let fy = s[1] + t * (p[1] - s[1]);
                            let t_bot = (s[2] - (fz - 0.10)) / (s[2] - p[2]);
                            let bx = s[0] + t_bot * (p[0] - s[0]);
                            let by = s[1] + t_bot * (p[1] - s[1]);
                            if in_opening(fx, fy) && in_opening(bx, by) {
                                real_lower_idx.push(source.len());
                                source.push(pt(p));
                            }
                        }
                    }
                }
            }
            spans.push((start, source.len()));
            poses.push(LtMapDufoPose { tz: fz, ..pose(r[0], r[1]) });
        }
    }
    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let fp = real_lower_idx.iter().filter(|&&i| mask[i] == 1).count();
    assert!(real_lower_idx.len() > 1000);
    assert_eq!(fp, 0, "removed {fp}/{} real multi-story points", real_lower_idx.len());
}

// Steep ghost crossing a solid 5x5 floor patch with an isolated surrounded
// 1-voxel scanline hole is removed; crossing a balcony edge is kept.
#[test]
fn surrounded_hole_removes_steep() {
    let sensor_z = 1.55;
    // Single 0.1 m missing voxel strictly surrounded by solid floor at (5.05, 0.05).
    let floor = |x: f64, y: f64| {
        let in_hole = (x - 5.05).abs() < 0.05 && (y - 0.05).abs() < 0.05;
        (!in_hole && x < 12.0).then_some(0.0)
    };
    let frames = robots(1.0, 8.0, 0.0)
        .into_iter()
        .map(|r| {
            let s = [r[0], r[1], sensor_z];
            let mut ghosts = Vec::new();
            // Steep ray crossing right through the surrounded 10 cm scanline hole.
            if r[0] < 3.5 {
                let (fx, fy) = (5.05, 0.05);
                let dx = fx - s[0];
                let dy = fy - s[1];
                let t_ext = 1.5;
                ghosts.push([s[0] + t_ext * dx, s[1] + t_ext * dy, s[2] - t_ext * sensor_z]);
            }
            (r, floor_ring(r, &floor), ghosts)
        })
        .collect();
    let (stats, removed) = run_with_sensor(sensor_z, frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let (hit, total) = removed_count(removed);
    assert!(total >= 5);
    assert_eq!(hit, total, "removed {hit}/{total} steep ghosts through surrounded hole");
}

// Lone deep outlier (>1 m below floor, 0 neighbors within 0.35 m) is removed
// even outside floor evidence, while a sparse real lower surface is kept.
#[test]
fn isolated_deep_spike_removed() {
    // Floor terminates at x = 4.5; robot drives x = 0..4.
    let floor = |x: f64, _: f64| (x < 4.5).then_some(0.0);
    let mut frames = Vec::new();
    for (k, r) in robots(0.0, 4.0, 0.0).into_iter().enumerate() {
        let mut extra = Vec::new();
        if k == 8 {
            // Robot at x = 4.0: ray to x = 14.0, z = -2.5 crosses z = 0 at x = 5.8 > 4.5
            // (outside floor evidence), isolating Pass 4 from Pass 3.
            extra.push([14.0, 0.0, -2.5]);
            // Sparse real lower surface (3 voxels spaced 0.15 m apart at z = -2.5).
            extra.push([14.0, 3.0, -2.5]);
            extra.push([14.15, 3.0, -2.5]);
            extra.push([14.0, 3.15, -2.5]);
        }
        frames.push((r, floor_ring(r, &floor), extra));
    }
    let (stats, removed) = run(frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let flags = &removed[8];
    assert_eq!(flags, &vec![true, false, false, false]);
}

// Multi-thread execution produces bit-exact identical mask and stats for 1/2/4/8 threads.
#[test]
fn multithread_matches_single() {
    let floor = |x: f64, y: f64| (!(x > 6.0 && x < 8.0 && y.abs() < 1.0) && x < 12.0).then_some(0.0);
    let mut poses = Vec::new();
    let mut source = Vec::new();
    let mut spans = Vec::new();
    for (k, r) in robots(0.0, 8.0, 0.0).into_iter().enumerate() {
        let s = [r[0], r[1], SENSOR_Z];
        let start = source.len();
        for fp in floor_ring(r, &floor) {
            source.push(pt(fp));
        }
        for el in [4, 7, 18] {
            let e = -(el as f64).to_radians();
            let len = -s[2] / e.sin() + 3.0;
            source.push(pt([s[0] + len * e.cos(), s[1] + 1.5, s[2] + len * e.sin()]));
        }
        if k == 3 {
            source.push(pt([15.0, 4.0, -3.0]));
        }
        spans.push((start, source.len()));
        poses.push(pose(r[0], r[1]));
    }

    let mut base_mask = vec![0u8; source.len()];
    // Pre-mark some indices (simulating prior DUFOMap removals).
    for i in (0..base_mask.len()).step_by(97) {
        base_mask[i] = 1;
    }
    let mut mask_1 = base_mask.clone();
    let stats_1 = mark_under_floor_threads(
        &poses,
        [0.0, 0.0, SENSOR_Z as f32],
        &spans,
        &source,
        &mut mask_1,
        1,
    );
    assert!(stats_1.evaluated && stats_1.removed > 0);
    for threads in [2usize, 4, 8] {
        let mut mask_t = base_mask.clone();
        let stats_t = mark_under_floor_threads(
            &poses,
            [0.0, 0.0, SENSOR_Z as f32],
            &spans,
            &source,
            &mut mask_t,
            threads,
        );
        assert_eq!(stats_t, stats_1, "stats mismatch for threads={threads}");
        assert_eq!(mask_t, mask_1, "mask mismatch for threads={threads}");
    }
}

// Moderate-steep (~19 deg) specular rays crossing 20 cm beside a glossy void
// (1 non-surrounded edge hole in 5x5, solid 3x3 center & forward corridor) are removed.
#[test]
fn steep_forward_beside_void_removes() {
    let sensor_z = 1.55;
    // Solid floor for y <= 0.20; glossy void for y > 0.20 (10-20 cm north of crossings).
    let floor = |x: f64, y: f64| (x < 12.0 && y <= 0.20).then_some(0.0);
    let frames = robots(0.0, 6.0, 0.0)
        .into_iter()
        .map(|r| {
            let s = [r[0], r[1], sensor_z];
            let mut ghosts = Vec::new();
            // ~19 deg ray heading +X along y = 0.05 (so y = 0.25 at dy = +2 is empty).
            if r[0] <= 3.0 {
                let e = -19.0_f64.to_radians();
                let t_f = -s[2] / e.sin();
                let len = t_f + 1.5;
                ghosts.push([s[0] + len * e.cos(), 0.05, s[2] + len * e.sin()]);
            }
            (r, floor_ring(r, &floor), ghosts)
        })
        .collect();
    let (stats, removed) = run_with_sensor(sensor_z, frames);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let (hit, total) = removed_count(removed);
    assert!(total >= 5);
    assert_eq!(hit, total, "removed {hit}/{total} moderate-steep ghosts beside void");
}

// Hanging mirror-wall cluster where some views cross solid floor (Pass 3) and
// other views cross a glossy no-return floor patch (Pass 4A) is completed cleanly.
#[test]
fn ghost_cluster_propagates_across_void() {
    // Glossy void in x in [4.0, 7.0], y in [-1.5, 1.5]; solid floor around it.
    let in_void = |x: f64, y: f64| x > 4.0 && x < 7.0 && y.abs() < 1.5;
    let floor = move |x: f64, y: f64| (!in_void(x, y) && x < 12.0).then_some(0.0);
    let mut poses = Vec::new();
    let mut source = Vec::new();
    let mut spans = Vec::new();
    let mut void_ghost_idx = Vec::new();
    let mut solid_ghost_idx = Vec::new();

    // Views from y = 0 (rays cross the glossy void) and y = 2.6 (rays cross solid floor)
    // both observe the same hanging mirror-wall column at x = 9.0, y = 0.0, z in [-1.0, -0.4].
    let path: Vec<[f64; 2]> = robots(0.0, 3.0, 0.0)
        .into_iter()
        .chain(robots(0.0, 3.0, 2.6))
        .collect();
    for r in path {
        let s = [r[0], r[1], SENSOR_Z];
        let start = source.len();
        for fp in floor_ring(r, &floor) {
            source.push(pt(fp));
        }
        for iz in 0..7 {
            for iy in -2..=2 {
                let g = [9.0, iy as f64 * 0.08, -0.45 - iz as f64 * 0.09];
                let t = s[2] / (s[2] - g[2]);
                let fx = s[0] + t * (g[0] - s[0]);
                let fy = s[1] + t * (g[1] - s[1]);
                if in_void(fx, fy) {
                    void_ghost_idx.push(source.len());
                } else if fy > 1.7 {
                    solid_ghost_idx.push(source.len());
                }
                source.push(pt(g));
            }
        }
        spans.push((start, source.len()));
        poses.push(pose(r[0], r[1]));
    }
    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    assert!(!solid_ghost_idx.is_empty() && !void_ghost_idx.is_empty());
    let void_hit = void_ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
    assert_eq!(
        void_hit,
        void_ghost_idx.len(),
        "Pass 4A completed {void_hit}/{} void-crossing mirror ghosts",
        void_ghost_idx.len()
    );
}

// Real open pit sitting near a Pass-3-proven mirror ghost cluster must stay 100% intact.
#[test]
fn real_pit_near_ghost_cluster_kept() {
    let in_pit = |x: f64, y: f64| x > 4.5 && x < 7.0 && y > -1.2 && y < 1.2;
    let floor = move |x: f64, y: f64| (!in_pit(x, y) && x < 12.0).then_some(0.0);
    let mut poses = Vec::new();
    let mut source = Vec::new();
    let mut spans = Vec::new();
    let mut pit_idx = Vec::new();
    let mut ghost_idx = Vec::new();

    for r in robots(0.0, 4.0, 0.0) {
        let s = [r[0], r[1], SENSOR_Z];
        let start = source.len();
        for fp in floor_ring(r, &floor) {
            source.push(pt(fp));
        }
        // Real pit returns at z = -0.6 m through the opening.
        for ix in 2..46 {
            for iy in -20..=20 {
                let q = [4.5 + ix as f64 * 0.05, iy as f64 * 0.05, -0.6];
                let t = s[2] / (s[2] - q[2]);
                if in_pit(s[0] + t * (q[0] - s[0]), s[1] + t * (q[1] - s[1])) {
                    pit_idx.push(source.len());
                    source.push(pt(q));
                }
            }
        }
        // Mirror ghost sheet behind solid floor at y = 2.5 m (1.3 m away from pit).
        for iz in 0..6 {
            let g = [6.0, 2.5, -0.40 - iz as f64 * 0.10];
            ghost_idx.push(source.len());
            source.push(pt(g));
        }
        spans.push((start, source.len()));
        poses.push(pose(r[0], r[1]));
    }
    let mut mask = vec![0u8; source.len()];
    let stats = mark_under_floor(&poses, [0.0, 0.0, SENSOR_Z as f32], &spans, &source, &mut mask);
    assert!(stats.evaluated, "{}", stats.skip_reason);
    let pit_fp = pit_idx.iter().filter(|&&i| mask[i] == 1).count();
    let g_hit = ghost_idx.iter().filter(|&&i| mask[i] == 1).count();
    assert!(!pit_idx.is_empty());
    assert_eq!(pit_fp, 0, "removed {pit_fp}/{} real pit points", pit_idx.len());
    assert!(g_hit as f64 >= 0.8 * ghost_idx.len() as f64, "removed {g_hit}/{}", ghost_idx.len());
}
