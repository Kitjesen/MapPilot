//! LingTu unified navigation core (`lingtu_nav_core`, ABI v7).
//!
//! Pure safe Rust compute kernels (`#[forbid(unsafe_code)]`, `std`-only).

#[forbid(unsafe_code)]
pub mod body;
#[forbid(unsafe_code)]
pub mod bspline;
#[forbid(unsafe_code)]
pub mod bspline_opt;
#[forbid(unsafe_code)]
pub mod control;
#[forbid(unsafe_code)]
pub mod dyn_astar;
#[forbid(unsafe_code)]
pub mod dynamic_clear;
#[forbid(unsafe_code)]
pub mod esdf_3d;
#[forbid(unsafe_code)]
pub mod lbfgs;
#[forbid(unsafe_code)]
pub mod local_map;
#[forbid(unsafe_code)]
pub mod motion_layer;
#[forbid(unsafe_code)]
pub mod mppi_3d;
#[forbid(unsafe_code)]
pub mod nav_fsm;
#[forbid(unsafe_code)]
pub mod nav_gates;
#[forbid(unsafe_code)]
pub mod plan_manage;
#[forbid(unsafe_code)]
pub mod poly_traj;
#[forbid(unsafe_code)]
pub mod recovery;
#[forbid(unsafe_code)]
pub mod scan_grid;
#[forbid(unsafe_code)]
pub mod terrain;

pub(crate) mod worker_pool;

pub const LT_NAV_CORE_ABI_VERSION: u32 = 7;

#[cfg(test)]
mod w6_bench {
    use std::hint::black_box;
    use std::time::Instant;

    use crate::control::LtNavTwist;
    use crate::dynamic_clear::{DynamicClearCore, DynamicClearParams};
    use crate::esdf_3d::LocalEsdf3d;
    use crate::local_map::{LocalMapConfig, LocalObstacleMap};
    use crate::mppi_3d::{Mppi3dConfig, Mppi3dController};
    use crate::scan_grid::{LtScanGridConfig, LtScanPrediction, ScanBitmaps, ScanGrid};

    fn median_us<F: FnMut()>(warmup: usize, samples: usize, inner_iters: usize, mut f: F) -> f64 {
        for _ in 0..warmup {
            f();
        }
        let mut times = Vec::with_capacity(samples);
        for _ in 0..samples {
            let t0 = Instant::now();
            for _ in 0..inner_iters {
                f();
            }
            times.push(t0.elapsed().as_secs_f64() * 1e6 / (inner_iters as f64));
        }
        times.sort_by(|a, b| a.total_cmp(b));
        times[samples / 2]
    }

    #[test]
    #[ignore]
    fn bench_w6_nav_core() {
        // Synthesize 20k Livox MID-360 indoor corridor scan
        const N_PTS: usize = 20_000;
        let mut scan_xyzh = Vec::with_capacity(N_PTS * 4);
        let mut scan_xyz = Vec::with_capacity(N_PTS * 3);
        let mut rng = 0xABCD_1234_5678_90EFu64;
        let mut next_f32 = || -> f32 {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 40) as f32) / ((1u32 << 24) as f32)
        };
        for i in 0..N_PTS {
            let az = (i as f32) * (std::f32::consts::TAU / 1000.0) + next_f32() * 0.005;
            let el = -0.25 + ((i % 40) as f32 / 40.0) * 0.70;
            let r = 1.0 + (i % 9) as f32 * 0.45 + next_f32() * 0.1;
            let x = r * el.cos() * az.cos();
            let y = r * el.cos() * az.sin();
            let z = (0.35 + r * el.sin()).clamp(-0.02, 2.2);
            scan_xyzh.extend_from_slice(&[x, y, z, 1.0]);
            scan_xyz.extend_from_slice(&[x, y, z]);
        }

        let mut lm = LocalObstacleMap::new(LocalMapConfig::default()).unwrap();
        let meta = lm.update([0.0, 0.0, 0.35], &scan_xyzh);
        let mut inf_buf = vec![0u8; meta.bitmap_bytes];
        let mut meas_buf = vec![0u8; meta.bitmap_bytes];
        let mut free_buf = vec![0u8; meta.bitmap_bytes];

        let lm_update_us = median_us(2, 7, 5, || {
            let m = lm.update([0.0, 0.0, 0.35], black_box(&scan_xyzh));
            lm.pack_inflated(&mut inf_buf);
            lm.pack_measured(&mut meas_buf);
            lm.pack_known_free(&mut free_buf);
            black_box(m.occupied_cells);
        });

        let clear_cols_us = median_us(2, 7, 5, || {
            let cols = lm.extract_observed_clear_columns(0.20, [0.0, 0.0, 0.35], 4.5, 0.0, 0.75);
            black_box(cols.len());
        });

        let live_obs_us = median_us(2, 7, 10, || {
            let cols = lm.extract_live_obstacle_columns(0.20, [0.0, 0.0, 0.35], 4.5, 0.0, 0.75);
            black_box(cols.len());
        });

        // DynamicClearCore 20k rolling + 20k current scan
        let mut dc = DynamicClearCore::new(DynamicClearParams::default());
        let _ = dc.filter(&scan_xyzh, &scan_xyz, Some([0.0, 0.0, 0.35]), 1.0);
        let mut stamp = 1.1;
        let dc_us = median_us(2, 7, 5, || {
            stamp += 0.1;
            let r = dc.filter(
                black_box(&scan_xyzh),
                black_box(&scan_xyz),
                Some([0.0, 0.0, 0.35]),
                stamp,
            );
            black_box(r.stats.kept_points);
        });

        // MPPI 3D step with dynamic predictions + corridor obstacles
        let mut obs_pts = Vec::new();
        for ix in 0..80 {
            let x = -1.0 + ix as f32 * 0.06;
            for iz in 0..16 {
                let z = 0.05 + iz as f32 * 0.05;
                obs_pts.extend_from_slice(&[x, -1.2, z, 1.0]);
                obs_pts.extend_from_slice(&[x, 1.2, z, 1.0]);
            }
        }
        for iz in 0..16 {
            let z = 0.05 + iz as f32 * 0.05;
            obs_pts.extend_from_slice(&[1.6, 0.10, z, 1.0]);
            obs_pts.extend_from_slice(&[1.6, 0.25, z, 1.0]);
        }
        let mut lm2 = LocalObstacleMap::new(LocalMapConfig {
            size_x: 160,
            size_y: 160,
            size_z: 40,
            inflation_radius_m: 0.31,
            ..LocalMapConfig::default()
        })
        .unwrap();
        let m2 = lm2.update([0.0, 0.0, 0.35], &obs_pts);
        let mut inf2 = vec![0u8; m2.bitmap_bytes];
        let mut meas2 = vec![0u8; m2.bitmap_bytes];
        lm2.pack_inflated(&mut inf2);
        lm2.pack_measured(&mut meas2);
        let preds = vec![
            LtScanPrediction {
                start_x: 2.4,
                start_y: 0.4,
                end_x: 1.0,
                end_y: 0.2,
                radius: 0.30,
                min_z: 0.0,
                max_z: 1.5,
            },
            LtScanPrediction {
                start_x: 3.0,
                start_y: -0.5,
                end_x: 1.8,
                end_y: -0.1,
                radius: 0.30,
                min_z: 0.0,
                max_z: 1.5,
            },
        ];
        let gcfg = LtScanGridConfig {
            valid: 1,
            check_obstacle: 1,
            collision_valid: 1,
            allow_boundary_departure: 1,
            configured_resolution: m2.resolution_m,
            cylinder_offset: 0.17,
            cylinder_radius: 0.31,
            clearance_below: 0.20,
            clearance_above: 0.80,
            heading_align_threshold_rad: 0.9,
            max_departure_yaw_rate_rad_s: 1.2,
            heading_sweep_padding: 0.0,
            robot_yaw: 0.0,
            robot_pos: [0.0, 0.0, 0.35],
            prediction_age_s: 0.02,
            prediction_horizon_s: 1.8,
            size_x: m2.size_x as i32,
            size_y: m2.size_y as i32,
            size_z: m2.size_z as i32,
            resolution: m2.resolution_m,
            aabb_min: m2.min_xyz,
            aabb_max: m2.max_xyz,
            grid_from_planning_translation: [0.0; 3],
            grid_from_planning_yaw: 0.0,
            grid_from_planning_cos: 1.0,
            grid_from_planning_sin: 0.0,
            inflated_bits: std::ptr::null(),
            inflated_bytes: 0,
            measured_bits: std::ptr::null(),
            measured_bytes: 0,
            body_headings: std::ptr::null(),
            body_headings_count: 0,
            no_go_boxes: std::ptr::null(),
            no_go_count: 0,
            predictions: std::ptr::null(),
            prediction_count: 0,
        };
        let grid = ScanGrid::from_parts(&gcfg, Vec::new(), Vec::new(), preds, None, None);
        let view = grid.view(ScanBitmaps {
            inflated: &inf2,
            measured: &meas2,
        });
        let mut esdf = LocalEsdf3d::default();
        esdf.rebuild(&view, [0.0, 0.0, 0.35], m2.generation, 0);
        let ref_path: Vec<[f64; 3]> = (0..25).map(|i| [i as f64 * 0.2, 0.0, 0.35]).collect();
        let mut mppi = Mppi3dController::new();
        let mcfg = Mppi3dConfig::default();
        let mut now_s = 1.0;
        let mppi_us = median_us(5, 7, 20, || {
            now_s += 0.02;
            let out = mppi.step(
                [0.0, 0.0, 0.35],
                0.0,
                LtNavTwist {
                    vx: 0.4,
                    vy: 0.0,
                    wz: 0.0,
                },
                &ref_path,
                [4.8, 0.0, 0.35],
                None,
                false,
                now_s,
                &mcfg,
                &view,
                &esdf,
            );
            black_box(out);
        });

        println!(
            "[W6_BENCH nav_core] local_map_20k_update_pack={lm_update_us:.1}us | extract_clear_cols={clear_cols_us:.1}us | extract_live_obs={live_obs_us:.1}us | dynamic_clear_20k={dc_us:.1}us | mppi_3d_dyn_step={mppi_us:.1}us"
        );
    }

    // Adversarial moving-robot benchmark: translates robot origin every frame to trigger
    // ring rolling, unsaturated raycasting, and real 3D inflation rebuilds.
    #[test]
    #[ignore]
    fn bench_falsify_moving_nav_core() {
        const N_PTS: usize = 20_000;
        let mut base_rel = Vec::with_capacity(N_PTS * 3);
        let mut rng = 0xABCD_1234_5678_90EFu64;
        let mut next_f32 = || -> f32 {
            rng = rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((rng >> 40) as f32) / ((1u32 << 24) as f32)
        };
        for i in 0..N_PTS {
            let az = (i as f32) * (std::f32::consts::TAU / 1000.0) + next_f32() * 0.005;
            let el = -0.25 + ((i % 40) as f32 / 40.0) * 0.70;
            let r = 1.0 + (i % 9) as f32 * 0.45 + next_f32() * 0.1;
            let x = r * el.cos() * az.cos();
            let y = r * el.cos() * az.sin();
            let z = (0.35 + r * el.sin()).clamp(-0.02, 2.2);
            base_rel.push([x, y, z]);
        }

        let mut lm = LocalObstacleMap::new(LocalMapConfig::default()).unwrap();
        let meta0 = lm.update([0.0, 0.0, 0.35], &[0.0, 0.0, 0.35, 1.0]);
        let mut inf_buf = vec![0u8; meta0.bitmap_bytes];
        let mut meas_buf = vec![0u8; meta0.bitmap_bytes];
        let mut free_buf = vec![0u8; meta0.bitmap_bytes];
        let mut frame_xyzh = vec![0.0f32; N_PTS * 4];
        let mut frame_xyz = vec![0.0f32; N_PTS * 3];

        let mut step = 0usize;
        let mut last_inflated = 0usize;
        let mut t_upd = 0.0f64;
        let mut t_pinf = 0.0f64;
        let mut t_pmeas = 0.0f64;
        let mut t_pfree = 0.0f64;
        let mut n_calls = 0usize;
        let lm_moving_us = median_us(2, 7, 3, || {
            step += 1;
            let rx = step as f32 * 0.25;
            let jitter = ((step % 7) as f32 - 3.0) * 0.06;
            for (i, &[bx, by, bz]) in base_rel.iter().enumerate() {
                let wx = rx + bx + if i % 19 == 0 { jitter } else { 0.0 };
                let wy = by + if i % 23 == 0 { jitter } else { 0.0 };
                frame_xyzh[i * 4] = wx;
                frame_xyzh[i * 4 + 1] = wy;
                frame_xyzh[i * 4 + 2] = bz;
                frame_xyzh[i * 4 + 3] = 1.0;
            }
            let a = Instant::now();
            let m = lm.update([rx as f64, 0.0, 0.35], black_box(&frame_xyzh));
            let b = Instant::now();
            lm.pack_inflated(&mut inf_buf);
            let c = Instant::now();
            lm.pack_measured(&mut meas_buf);
            let d = Instant::now();
            lm.pack_known_free(&mut free_buf);
            let e = Instant::now();
            if step > 2 {
                t_upd += (b - a).as_secs_f64() * 1e6;
                t_pinf += (c - b).as_secs_f64() * 1e6;
                t_pmeas += (d - c).as_secs_f64() * 1e6;
                t_pfree += (e - d).as_secs_f64() * 1e6;
                n_calls += 1;
            }
            last_inflated = m.inflated_cells;
            black_box(m.occupied_cells);
        });
        let nc = n_calls.max(1) as f64;
        println!(
            "[FALSIFY_SPLIT nav_core] update={:.1}us | pack_inf={:.1}us | pack_meas={:.1}us | pack_free={:.1}us | hit_bounds={}",
            t_upd / nc, t_pinf / nc, t_pmeas / nc, t_pfree / nc, lm.hit_bounds_count()
        );

        let mut dc = DynamicClearCore::new(DynamicClearParams::default());
        let mut dstep = 0usize;
        let dc_moving_us = median_us(2, 7, 3, || {
            dstep += 1;
            let rx = dstep as f32 * 0.25;
            let ped_y = -1.0 + (dstep as f32 * 0.15).sin();
            for (i, &[bx, by, bz]) in base_rel.iter().enumerate() {
                let (wx, wy) = if i < 600 {
                    (rx + 2.0 + (i % 15) as f32 * 0.03, ped_y + ((i / 15) % 15) as f32 * 0.03)
                } else {
                    (rx + bx, by)
                };
                frame_xyzh[i * 4] = wx;
                frame_xyzh[i * 4 + 1] = wy;
                frame_xyzh[i * 4 + 2] = bz;
                frame_xyzh[i * 4 + 3] = 1.0;
                frame_xyz[i * 3] = wx;
                frame_xyz[i * 3 + 1] = wy;
                frame_xyz[i * 3 + 2] = bz;
            }
            let r = dc.filter(
                black_box(&frame_xyzh),
                black_box(&frame_xyz),
                Some([rx as f64, 0.0, 0.35]),
                1.0 + dstep as f64 * 0.1,
            );
            black_box(r.stats.kept_points);
        });

        println!(
            "[FALSIFY_MOVING nav_core] moving_local_map_20k_update_pack={lm_moving_us:.1}us | moving_dynamic_clear_20k={dc_moving_us:.1}us | inflated_cells={last_inflated}"
        );
    }
}
