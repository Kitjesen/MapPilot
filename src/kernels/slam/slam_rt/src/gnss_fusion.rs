#![forbid(unsafe_code)]

//! Dual-antenna RTK GNSS fusion engine for `lingtu_slam_rt` (tuned for Unicore UM982).
//!
//! Preserves LTLIO's smooth `odom -> body` odometry for downstream 3D obstacle avoidance
//! (`navd` / SCAN) while fusing dual-antenna RTK position and True-North heading into:
//! - `map <-> ENU` georeferencing (`georef.json`) and mapping keyframe priors (`gnss_priors.txt`),
//! - instant RTK-seeded relocalization and false-lock veto on georeferenced maps,
//! - 15-epoch Cauchy-IRLS 4-DoF `map -> odom` sliding-window smoothing for mapless outdoor
//!   RTK-LIO and LiDAR geometric-degeneracy rescue.

use std::collections::VecDeque;
use std::f64::consts::PI;
use std::fs;
use std::path::Path;

use lingtu_map_opt_core::georef::{
    estimate_4dof_enu_to_map, lla_to_enu, read_georef_json, read_gnss_priors_txt,
    write_georef_json, write_gnss_priors_txt, GnssKeyframePrior, MapGeoRef, GEOREF_FILENAME,
    GNSS_PRIORS_FILENAME,
};
use lingtu_map_opt_core::se3::{quat_from_rot, LtMapOptPose};
use lingtu_slam_core::math::quat_wxyz_to_rot;

use crate::map_chunks::ChunkPoint;
use crate::types::{
    GnssFixSample, GnssFusionHealth, GnssHeadingSample, Pose3d,
};

pub const FIX_TYPE_NO_FIX: i32 = 0;
pub const FIX_TYPE_SINGLE: i32 = 1;
pub const FIX_TYPE_DGPS: i32 = 2;
pub const FIX_TYPE_RTK_FIXED: i32 = 4;
pub const FIX_TYPE_RTK_FLOAT: i32 = 5;

const MAX_RECORDED_OBS: usize = 36_000;
const MAX_TRAJ_LOCK_SAMPLES: usize = 256;
const MAX_ODOM_HISTORY: usize = 32;
const SKY_SECTORS: usize = 12;

#[derive(Clone, Debug, PartialEq)]
pub struct GnssFusionConfig {
    pub enabled: bool,
    /// Primary GNSS antenna (ANT1) position in the robot `body` frame (meters).
    pub antenna_offset_body_m: [f64; 3],
    /// Rigid dual-antenna baseline length (`ANT1 -> ANT2`, meters). `0.0` disables baseline gating.
    pub baseline_length_nominal_m: f64,
    /// Maximum allowed deviation from `baseline_length_nominal_m` (meters).
    pub baseline_length_tol_m: f64,
    /// RTCM correction age beyond which `RTK_FIXED` is demoted to `RTK_FLOAT` (seconds).
    pub max_rtcm_age_s: f64,
    /// Maximum age of dual-antenna heading relative to fix/scan timestamp (seconds).
    pub max_heading_age_s: f64,
    /// Maximum age of GNSS fix before considered stale (seconds).
    pub max_fix_age_s: f64,
    /// Gap duration considered an outage/tunnel requiring consecutive relock confirmation (seconds).
    pub outage_gap_s: f64,
    /// Number of consecutive kinematically consistent Fixed epochs required after an outage.
    pub tunnel_relock_confirm_epochs: u32,
    /// Base inter-epoch position delta tolerance against LTLIO (meters).
    pub max_delta_pos_err_m: f64,
    /// Base inter-epoch yaw delta tolerance against LTLIO (radians).
    pub max_delta_yaw_err_rad: f64,
    /// Additional variance multiplier on vertical GNSS Z (LiDAR+IMU owns local elevation).
    pub z_variance_scale: f64,
    /// Elevation threshold for 3DLA-GNSS sky-occlusion detection (degrees).
    pub sky_occlusion_elevation_deg: f64,
    /// Maximum covariance inflation multiplier under 100% sky occlusion.
    pub max_sky_occlusion_variance_scale: f64,
    /// Hard-gate GNSS fusion under detected indoor ceilings or severe overhead occlusion.
    pub indoor_ceiling_guard: bool,
    /// Sky-occlusion ratio at or above which GNSS is treated as indoor-occluded (`[0, 1]`).
    pub indoor_occlusion_threshold: f64,
    /// Number of gated epochs retained in the 4-DoF sliding-window smoother.
    pub sliding_window_size: usize,
    /// Cauchy robust scale for sliding-window position residuals (meters).
    pub cauchy_delta_m: f64,
    /// Maximum smooth translation step applied to `map -> odom` per scan (meters).
    pub max_smooth_trans_step_m: f64,
    /// Maximum smooth yaw step applied to `map -> odom` per scan (radians).
    pub max_smooth_yaw_step_rad: f64,
    /// Maximum smooth translation step per scan during LiDAR degeneracy rescue (meters).
    pub max_degeneracy_trans_step_m: f64,
    /// Maximum smooth yaw step per scan during LiDAR degeneracy rescue (radians).
    pub max_degeneracy_yaw_step_rad: f64,
    /// Automatically anchor `map = ENU` on first confirmed RTK Fixed epoch when no map is loaded.
    pub mapless_auto_anchor: bool,
    /// Reject LiDAR relocalization candidates diverging farther than this from fresh RTK Fixed (m).
    pub reloc_false_lock_veto_m: f64,
    /// Minimum trajectory span (meters) required to lock `georef` without dual-antenna heading.
    pub min_traj_lock_distance_m: f64,
}

impl Default for GnssFusionConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            antenna_offset_body_m: [0.0, 0.0, 0.0],
            baseline_length_nominal_m: 0.0,
            baseline_length_tol_m: 0.05,
            max_rtcm_age_s: 5.0,
            max_heading_age_s: 1.0,
            max_fix_age_s: 1.5,
            outage_gap_s: 3.0,
            tunnel_relock_confirm_epochs: 2,
            max_delta_pos_err_m: 0.35,
            max_delta_yaw_err_rad: 8.0_f64.to_radians(),
            z_variance_scale: 4.0,
            sky_occlusion_elevation_deg: 30.0,
            max_sky_occlusion_variance_scale: 16.0,
            indoor_ceiling_guard: true,
            indoor_occlusion_threshold: 0.80,
            sliding_window_size: 15,
            cauchy_delta_m: 0.50,
            max_smooth_trans_step_m: 0.15,
            max_smooth_yaw_step_rad: 3.0_f64.to_radians(),
            max_degeneracy_trans_step_m: 0.40,
            max_degeneracy_yaw_step_rad: 6.0_f64.to_radians(),
            mapless_auto_anchor: true,
            reloc_false_lock_veto_m: 3.5,
            min_traj_lock_distance_m: 10.0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssRelocSeed {
    pub map_body: Pose3d,
    pub horizontal_std_m: f64,
    pub has_fixed_heading: bool,
    pub yaw_std_rad: f64,
    pub effective_fix_type: i32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct GnssScanContext<'a> {
    pub stamp_s: f64,
    pub odom_body: Pose3d,
    pub current_map_odom: Option<Pose3d>,
    pub scan_body: &'a [ChunkPoint],
    pub map_loaded: bool,
    pub active_mapping: bool,
    pub lidar_degenerate: bool,
    pub map_tracking_degraded: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssMapOdomUpdate {
    pub map_odom: Pose3d,
    pub jump: bool,
    pub residual_m: f64,
    pub reason: &'static str,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct GatedHeading {
    stamp_s: f64,
    yaw_enu_rad: f64,
    yaw_std_rad: f64,
    baseline_m: f64,
    fixed: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct AcceptedEpoch {
    stamp_s: f64,
    odom_body: Pose3d,
    body_enu: [f64; 3],
    enu_yaw: Option<f64>,
    fix_type: i32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct WindowSample {
    odom_pos: [f64; 3],
    odom_yaw: f64,
    body_enu: [f64; 3],
    target_map_pos: [f64; 3],
    target_map_yaw: Option<f64>,
    var_xy: f64,
    var_z: f64,
    var_yaw: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct TrajLockSample {
    ant_enu: [f64; 3],
    roll: f64,
    pitch: f64,
    odom_yaw: f64,
    map_pos: [f64; 3],
}

/// Verified RTK/GNSS unary prior in `map` frame passed to `OnlineLoopBackend` during mapping.
#[derive(Clone, Copy, Debug)]
pub struct OnlineGnssPrior {
    pub map_pos: [f64; 3],
    pub pos_std_xy_m: f64,
    pub pos_std_z_m: f64,
    pub map_yaw: Option<(f64, f64)>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RecordedGnssObservation {
    pub stamp_s: f64,
    pub enu_pos: [f64; 3],
    pub pos_std_m: f64,
    pub enu_yaw_rad: Option<f64>,
    pub yaw_std_rad: f64,
    pub fix_type: i32,
}

/// Snapshot of mapping GNSS state passed cleanly into sync/async SaveMap threads.
#[derive(Clone, Debug, Default)]
pub struct GnssSaveSnapshot {
    pub georef: Option<MapGeoRef>,
    pub observations: Vec<RecordedGnssObservation>,
    pub restored_priors: Vec<GnssKeyframePrior>,
}

impl GnssSaveSnapshot {
    pub fn is_empty(&self) -> bool {
        self.georef.is_none() && self.observations.is_empty() && self.restored_priors.is_empty()
    }

    /// Match recorded GNSS observations against saved `keyframes.timestamps.txt` and write
    /// `gnss_priors.txt` and `georef.json` into `stage_dir`.
    pub fn write_for_saved_map(&self, stage_dir: &Path) -> Result<usize, String> {
        if self.is_empty() {
            return Ok(0);
        }
        let ts_path = stage_dir.join("keyframes.timestamps.txt");
        let mut matched: Vec<GnssKeyframePrior> = Vec::new();
        if ts_path.is_file() {
            let content = fs::read_to_string(&ts_path)
                .map_err(|e| format!("failed reading {}: {e}", ts_path.display()))?;
            for (kf_idx, line) in content.lines().enumerate() {
                let parts: Vec<&str> = line.split_whitespace().collect();
                if parts.len() < 2 {
                    continue;
                }
                let Ok(ts) = parts[1].parse::<f64>() else {
                    continue;
                };
                if let Some(obs) = match_observation(&self.observations, ts) {
                    let info_xy = 1.0 / (obs.pos_std_m * obs.pos_std_m).max(1.0e-4);
                    let info_z = info_xy * 0.25;
                    let (has_yaw, yaw_enu_rad, yaw_info) = match obs.enu_yaw_rad {
                        Some(y) if obs.yaw_std_rad.is_finite() && obs.yaw_std_rad > 0.0 => {
                            (true, y, 1.0 / (obs.yaw_std_rad * obs.yaw_std_rad).max(1.0e-4))
                        }
                        _ => (false, 0.0, 0.0),
                    };
                    matched.push(GnssKeyframePrior {
                        node_index: kf_idx,
                        enu_xyz: obs.enu_pos,
                        pos_info: [info_xy, info_xy, info_z],
                        has_yaw,
                        yaw_enu_rad,
                        yaw_info,
                        fix_type: obs.fix_type,
                    });
                } else if let Some(prev) = self
                    .restored_priors
                    .iter()
                    .find(|p| p.node_index == kf_idx)
                {
                    matched.push(*prev);
                }
            }
        }
        if !matched.is_empty() {
            write_gnss_priors_txt(&stage_dir.join(GNSS_PRIORS_FILENAME), &matched)?;
        }
        if let Some(georef) = self.georef.as_ref() {
            write_georef_json(&stage_dir.join(GEOREF_FILENAME), georef)?;
        }
        Ok(matched.len())
    }
}

pub struct GnssFusionEngine {
    cfg: GnssFusionConfig,
    latest_fix: Option<GnssFixSample>,
    latest_fix_consumed_stamp_s: f64,
    latest_heading: Option<GatedHeading>,
    enu_origin: Option<[f64; 3]>,
    georef: Option<MapGeoRef>,
    georef_from_map: bool,
    last_accepted: Option<AcceptedEpoch>,
    last_verified_fixed: Option<AcceptedEpoch>,
    in_outage_recovery: bool,
    relock_streak: u32,
    relock_count: i32,
    last_sky_occlusion: f64,
    last_indoor_detected: bool,
    last_residual_m: f64,
    last_fix_type_label: String,
    last_gnss_stamp_s: f64,
    window: VecDeque<WindowSample>,
    odom_history: VecDeque<(f64, Pose3d)>,
    traj_lock_samples: Vec<TrajLockSample>,
    traj_lock_span_m: f64,
    recorded_obs: Vec<RecordedGnssObservation>,
    /// Raw `(ant_enu, roll, pitch, odom_yaw)` for single-antenna observations recorded before
    /// `georef` yaw is locked/refined, so horizontal lever-arm compensation stays step-free.
    recorded_raw_lever: Vec<Option<([f64; 3], f64, f64, f64)>>,
    recorded_stride: usize,
    recorded_seen: usize,
    restored_priors: Vec<GnssKeyframePrior>,
}

impl Default for GnssFusionEngine {
    fn default() -> Self {
        Self::new(GnssFusionConfig::default())
    }
}

impl GnssFusionEngine {
    pub fn new(cfg: GnssFusionConfig) -> Self {
        Self {
            cfg,
            latest_fix: None,
            latest_fix_consumed_stamp_s: f64::NEG_INFINITY,
            latest_heading: None,
            enu_origin: None,
            georef: None,
            georef_from_map: false,
            last_accepted: None,
            last_verified_fixed: None,
            in_outage_recovery: false,
            relock_streak: 0,
            relock_count: 0,
            last_sky_occlusion: 0.0,
            last_indoor_detected: false,
            last_residual_m: 0.0,
            last_fix_type_label: "NONE".to_owned(),
            last_gnss_stamp_s: f64::NEG_INFINITY,
            window: VecDeque::new(),
            odom_history: VecDeque::new(),
            traj_lock_samples: Vec::new(),
            traj_lock_span_m: 0.0,
            recorded_obs: Vec::new(),
            recorded_raw_lever: Vec::new(),
            recorded_stride: 1,
            recorded_seen: 0,
            restored_priors: Vec::new(),
        }
    }

    pub fn config(&self) -> &GnssFusionConfig {
        &self.cfg
    }

    pub fn configure(&mut self, cfg: GnssFusionConfig) {
        self.cfg = cfg;
    }

    pub fn georef(&self) -> Option<&MapGeoRef> {
        self.georef.as_ref()
    }

    pub fn sky_occlusion_ratio(&self) -> f64 {
        self.last_sky_occlusion
    }

    pub fn is_indoor_occluded(&self) -> bool {
        self.last_indoor_detected
    }

    pub fn recorded_observation_count(&self) -> usize {
        self.recorded_obs.len()
    }

    /// Records a verified RTK_FIXED observation while bounding memory over multi-hour runs
    /// by halving retained history evenly (preserving first & latest coverage) and doubling stride.
    fn push_recorded_obs_capped(
        &mut self,
        obs: RecordedGnssObservation,
        raw_lever: Option<([f64; 3], f64, f64, f64)>,
        cap: usize,
    ) {
        let seen = self.recorded_seen;
        self.recorded_seen = self.recorded_seen.saturating_add(1);
        let stride = self.recorded_stride.max(1);
        if seen % stride != 0 {
            return;
        }
        if self.recorded_obs.len() >= cap.max(4) {
            let n = self.recorded_obs.len();
            let mut keep_obs = Vec::with_capacity(n / 2 + 2);
            let mut keep_raw = Vec::with_capacity(n / 2 + 2);
            for i in (0..n).step_by(2) {
                keep_obs.push(self.recorded_obs[i].clone());
                keep_raw.push(self.recorded_raw_lever[i]);
            }
            if n % 2 == 0 {
                keep_obs.push(self.recorded_obs[n - 1].clone());
                keep_raw.push(self.recorded_raw_lever[n - 1]);
            }
            self.recorded_obs = keep_obs;
            self.recorded_raw_lever = keep_raw;
            self.recorded_stride = stride.saturating_mul(2);
        }
        self.recorded_obs.push(obs);
        self.recorded_raw_lever.push(raw_lever);
    }

    /// Reset transient session tracking while optionally keeping a loaded map's `georef.json`.
    pub fn reset_session(&mut self, keep_map_georef: bool) {
        self.latest_fix = None;
        self.latest_fix_consumed_stamp_s = f64::NEG_INFINITY;
        self.latest_heading = None;
        self.last_accepted = None;
        self.last_verified_fixed = None;
        self.in_outage_recovery = false;
        self.relock_streak = 0;
        self.last_sky_occlusion = 0.0;
        self.last_indoor_detected = false;
        self.last_residual_m = 0.0;
        self.window.clear();
        self.odom_history.clear();
        self.traj_lock_samples.clear();
        self.traj_lock_span_m = 0.0;
        self.recorded_obs.clear();
        self.recorded_raw_lever.clear();
        self.recorded_stride = 1;
        self.recorded_seen = 0;
        self.restored_priors.clear();
        if !keep_map_georef || !self.georef_from_map {
            self.georef = None;
            self.georef_from_map = false;
            self.enu_origin = None;
        } else if let Some(g) = self.georef.as_ref() {
            self.enu_origin = Some([g.origin_lat_deg, g.origin_lon_deg, g.origin_alt_m]);
        }
    }

    /// Clear any loaded map georeference (e.g. when switching to fresh mapping).
    pub fn clear_map_georef(&mut self) {
        self.georef = None;
        self.georef_from_map = false;
        self.enu_origin = None;
        self.window.clear();
        self.traj_lock_samples.clear();
        self.traj_lock_span_m = 0.0;
    }

    /// Load sibling `georef.json` (and optional `gnss_priors.txt`) from a map directory or `.pcd` path.
    pub fn load_map_georef(&mut self, map_path: &Path, load_priors: bool) -> bool {
        let map_dir = if map_path.is_dir() {
            map_path
        } else {
            map_path.parent().unwrap_or_else(|| Path::new("."))
        };
        let georef_path = map_dir.join(GEOREF_FILENAME);
        self.restored_priors.clear();
        if load_priors {
            let priors_path = map_dir.join(GNSS_PRIORS_FILENAME);
            if priors_path.is_file() {
                if let Ok(priors) = read_gnss_priors_txt(&priors_path) {
                    self.restored_priors = priors;
                }
            }
        }
        if georef_path.is_file() {
            if let Ok(georef) = read_georef_json(&georef_path) {
                self.enu_origin = Some([
                    georef.origin_lat_deg,
                    georef.origin_lon_deg,
                    georef.origin_alt_m,
                ]);
                self.georef = Some(georef);
                self.georef_from_map = true;
                self.window.clear();
                self.traj_lock_samples.clear();
                self.traj_lock_span_m = 0.0;
                return true;
            }
        }
        self.georef = None;
        self.georef_from_map = false;
        self.enu_origin = None;
        false
    }

    pub fn snapshot_for_save(&self) -> GnssSaveSnapshot {
        GnssSaveSnapshot {
            georef: self.georef.clone(),
            observations: self.recorded_obs.clone(),
            restored_priors: self.restored_priors.clone(),
        }
    }

    /// Ingest a raw GNSS fix sample (`/gnss/fix`).
    pub fn feed_fix(&mut self, sample: &GnssFixSample) -> bool {
        if !self.cfg.enabled {
            return false;
        }
        if !sample.stamp_s.is_finite()
            || !sample.latitude.is_finite()
            || !sample.longitude.is_finite()
            || !sample.altitude.is_finite()
            || sample.latitude.abs() > 90.0
            || sample.longitude.abs() > 180.0
        {
            return false;
        }
        let eff_fix = self.effective_fix_type(sample);
        self.last_fix_type_label = fix_type_label(eff_fix).to_owned();
        if sample.stamp_s > self.last_gnss_stamp_s {
            self.last_gnss_stamp_s = sample.stamp_s;
        }
        if eff_fix <= FIX_TYPE_NO_FIX {
            self.in_outage_recovery = true;
            self.relock_streak = 0;
            return false;
        }
        self.latest_fix = Some(sample.clone());
        true
    }

    /// Ingest a dual-antenna UM982 heading sample (`/gnss/heading`) with baseline-length gating.
    pub fn feed_heading(&mut self, sample: &GnssHeadingSample) -> bool {
        if !self.cfg.enabled {
            return false;
        }
        if !sample.valid
            || !sample.stamp_s.is_finite()
            || !sample.yaw_enu_rad.is_finite()
            || sample.heading_fix_type <= FIX_TYPE_NO_FIX
        {
            return false;
        }
        // Layer 1 UM982 dual-antenna physical baseline-length gate:
        // multipath cycle slips deform the computed ANT1->ANT2 baseline vector length.
        if self.cfg.baseline_length_nominal_m > 0.0
            && (!sample.baseline_m.is_finite()
                || (sample.baseline_m - self.cfg.baseline_length_nominal_m).abs()
                    > self.cfg.baseline_length_tol_m)
        {
            return false;
        }
        let fixed = sample.heading_fix_type == FIX_TYPE_RTK_FIXED;
        let min_std = if fixed {
            0.3_f64.to_radians()
        } else {
            5.0_f64.to_radians()
        };
        let yaw_std_rad = if sample.yaw_std_rad.is_finite() && sample.yaw_std_rad > 0.0 {
            sample.yaw_std_rad.max(min_std)
        } else if fixed {
            1.0_f64.to_radians()
        } else {
            10.0_f64.to_radians()
        };
        self.latest_heading = Some(GatedHeading {
            stamp_s: sample.stamp_s,
            yaw_enu_rad: wrap_pi(sample.yaw_enu_rad),
            yaw_std_rad,
            baseline_m: sample.baseline_m,
            fixed,
        });
        true
    }

    /// Process the latest GNSS fix/heading synchronously with an accepted LiDAR scan.
    ///
    /// Returns a smooth `map -> odom` update only when appropriate (mapless auto-anchor,
    /// mapless RTK-LIO sliding window, or localization degeneracy/drift rescue). Never
    /// emits `map -> odom` updates that would fight `online_loop` during active mapping.
    pub fn on_lidar_scan(&mut self, ctx: &GnssScanContext<'_>) -> Option<GnssMapOdomUpdate> {
        if !self.cfg.enabled {
            return None;
        }
        // Buffer recent LTLIO scan poses so each GNSS fix is matched to the exact
        // interpolated body pose at `fix.stamp_s` (eliminating 30-50 ms along-track lag).
        if ctx.stamp_s.is_finite() {
            if self
                .odom_history
                .back()
                .map_or(true, |(t, _)| ctx.stamp_s > *t + 1.0e-6)
            {
                if self.odom_history.len() >= MAX_ODOM_HISTORY {
                    self.odom_history.pop_front();
                }
                self.odom_history.push_back((ctx.stamp_s, ctx.odom_body));
            }
        }
        self.last_sky_occlusion =
            compute_sky_occlusion_ratio(ctx.scan_body, self.cfg.sky_occlusion_elevation_deg);
        self.last_indoor_detected = self.cfg.indoor_ceiling_guard
            && (detect_indoor_ceiling(ctx.scan_body)
                || self.last_sky_occlusion >= self.cfg.indoor_occlusion_threshold);

        let Some(fix) = self.latest_fix.clone() else {
            return None;
        };
        if (fix.stamp_s - self.latest_fix_consumed_stamp_s).abs() <= 1.0e-6 {
            return None;
        }
        if (ctx.stamp_s - fix.stamp_s).abs() > self.cfg.max_fix_age_s {
            return None;
        }
        self.latest_fix_consumed_stamp_s = fix.stamp_s;

        let eff_fix = self.effective_fix_type(&fix);
        self.last_fix_type_label = fix_type_label(eff_fix).to_owned();
        if self.last_indoor_detected {
            // Overhead roof/ceiling or severe indoor occlusion: ignore window-side multipath
            // fixes completely and require fresh open-sky relock confirmation upon exiting.
            self.in_outage_recovery = true;
            self.relock_streak = 0;
            return None;
        }
        // When LiDAR is healthy (`!lidar_degenerate`), never let degraded/canopy `RTK_FLOAT`
        // (often 0.5-1.5 m correlated bias) drag centimeter-accurate LTLIO or poison SaveMap
        // priors; reserve `RTK_FLOAT` strictly for active LiDAR-degeneracy rescue.
        let allow_float = ctx.lidar_degenerate && !ctx.active_mapping;
        if eff_fix != FIX_TYPE_RTK_FIXED && !(allow_float && eff_fix == FIX_TYPE_RTK_FLOAT) {
            self.in_outage_recovery = true;
            self.relock_streak = 0;
            return None;
        }

        // Establish ENU origin on the first usable RTK fix if not set by a loaded map.
        let origin = *self
            .enu_origin
            .get_or_insert([fix.latitude, fix.longitude, fix.altitude]);
        let ant_enu = lla_to_enu(
            fix.latitude,
            fix.longitude,
            fix.altitude,
            origin[0],
            origin[1],
            origin[2],
        );

        let odom_at_fix = interpolate_odom(&self.odom_history, fix.stamp_s).unwrap_or(ctx.odom_body);
        let heading = self.fresh_heading(fix.stamp_s);
        let (roll, pitch, odom_yaw) = pose_rpy(&odom_at_fix);
        // Before `georef` locks without dual-antenna heading, ENU yaw is unknown: compensate
        // vertical Z via gravity roll/pitch only so horizontal lever-arm is not rotated by
        // an arbitrary unaligned `odom_yaw`.
        let body_enu = if let Some(enu_yaw) = heading
            .map(|h| h.yaw_enu_rad)
            .or_else(|| self.predicted_enu_yaw(&odom_at_fix, ctx.current_map_odom.as_ref()))
            .or_else(|| self.georef.as_ref().map(|g| g.map_to_enu_yaw(odom_yaw)))
        {
            compensate_lever_arm_enu(
                ant_enu,
                roll,
                pitch,
                enu_yaw,
                self.cfg.antenna_offset_body_m,
            )
        } else {
            compensate_lever_arm_enu(
                ant_enu,
                roll,
                pitch,
                0.0,
                [0.0, 0.0, self.cfg.antenna_offset_body_m[2]],
            )
        };

        // Layer 3: inter-epoch kinematic consistency vs LTLIO & tunnel recovery confirmation.
        let mut accepted_heading = heading;
        if let Some(prev) = self.last_accepted {
            let dt = (fix.stamp_s - prev.stamp_s).max(0.0);
            if dt > self.cfg.outage_gap_s {
                self.in_outage_recovery = true;
                self.relock_streak = 0;
            } else if dt > 1.0e-3 {
                let d_rtk_xy =
                    (body_enu[0] - prev.body_enu[0]).hypot(body_enu[1] - prev.body_enu[1]);
                let d_lio_xy = (odom_at_fix.x - prev.odom_body.x)
                    .hypot(odom_at_fix.y - prev.odom_body.y);
                let tol = self.cfg.max_delta_pos_err_m + 0.05 * d_lio_xy + 0.02 * dt;
                if ctx.lidar_degenerate {
                    // LiDAR odometry is actively slipping/stalled: bound RTK step against a
                    // physical quadruped speed envelope so real motion rescues degeneracy while
                    // gross multipath jumps are still rejected.
                    let max_degen_step = self.cfg.max_delta_pos_err_m + 4.5 * dt;
                    if d_rtk_xy > max_degen_step {
                        self.in_outage_recovery = true;
                        self.relock_streak = 0;
                        return None;
                    }
                } else {
                    let d_rtk_z = body_enu[2] - prev.body_enu[2];
                    let d_lio_z = odom_at_fix.z - prev.odom_body.z;
                    let z_tol =
                        self.cfg.max_delta_pos_err_m * 0.75 + 0.05 * d_lio_z.abs() + 0.02 * dt;
                    if (d_rtk_xy - d_lio_xy).abs() > tol || (d_rtk_z - d_lio_z).abs() > z_tol {
                        // Horizontal or vertical multipath jump detected: reject and require relock.
                        self.in_outage_recovery = true;
                        self.relock_streak = 0;
                        return None;
                    }
                    // Skip rotated vector check while `in_outage_recovery` because `map_odom`
                    // still carries pre-outage yaw until relock completes; scalar step check above
                    // remains yaw-drift invariant.
                    if !self.in_outage_recovery {
                        if let (Some(georef), Some(map_odom)) =
                            (self.georef.as_ref(), ctx.current_map_odom.as_ref())
                        {
                            let map_curr = georef.enu_to_map_point(body_enu);
                            let map_prev = georef.enu_to_map_point(prev.body_enu);
                            let lio_curr = compose_pose(&map_odom, &odom_at_fix);
                            let lio_prev = compose_pose(&map_odom, &prev.odom_body);
                            let vec_err = ((map_curr[0] - map_prev[0]) - (lio_curr.x - lio_prev.x))
                                .hypot((map_curr[1] - map_prev[1]) - (lio_curr.y - lio_prev.y));
                            if vec_err > tol * 1.25 {
                                self.in_outage_recovery = true;
                                self.relock_streak = 0;
                                return None;
                            }
                        }
                    }
                    if let (Some(curr_h), Some(prev_yaw)) = (accepted_heading, prev.enu_yaw) {
                        let prev_odom_yaw = pose_rpy(&prev.odom_body).2;
                        let dyaw_rtk = wrap_pi(curr_h.yaw_enu_rad - prev_yaw);
                        let dyaw_lio = wrap_pi(odom_yaw - prev_odom_yaw);
                        let yaw_tol = self.cfg.max_delta_yaw_err_rad + 0.05 * dt;
                        if wrap_pi(dyaw_rtk - dyaw_lio).abs() > yaw_tol {
                            accepted_heading = None;
                        }
                    }
                }
            }
        }

        let epoch = AcceptedEpoch {
            stamp_s: fix.stamp_s,
            odom_body: odom_at_fix,
            body_enu,
            enu_yaw: accepted_heading.filter(|h| h.fixed).map(|h| h.yaw_enu_rad),
            fix_type: eff_fix,
        };
        self.last_accepted = Some(epoch);

        if eff_fix == FIX_TYPE_RTK_FIXED {
            if self.in_outage_recovery {
                self.relock_streak = self.relock_streak.saturating_add(1);
                if self.relock_streak < self.cfg.tunnel_relock_confirm_epochs.max(1) {
                    return None;
                }
                self.in_outage_recovery = false;
                self.relock_count = self.relock_count.saturating_add(1);
                // Drop stale pre-outage samples so post-tunnel RTK is not outvoted by pre-tunnel drift.
                self.window.clear();
            }
            self.last_verified_fixed = Some(epoch);
        } else if self.in_outage_recovery {
            // Do not exit outage recovery on Float alone.
            return None;
        }

        // Layer 4: covariance computation + sky-occlusion inflation.
        let (base_var_xy, base_var_z) = fix_variances(&fix, eff_fix);
        let sky_scale = 1.0
            + (self.cfg.max_sky_occlusion_variance_scale.max(1.0) - 1.0)
                * self.last_sky_occlusion
                * self.last_sky_occlusion;
        let var_xy = base_var_xy * sky_scale;
        let var_z = base_var_z * self.cfg.z_variance_scale.max(1.0) * sky_scale;

        // Record mapping observations whenever actively mapping on non-degenerate scans.
        // Only record verified RTK_FIXED observations so tree-canopy / doorway Float fixes
        // (1-5 m multipath bias) cannot poison offline georeferencing or pose-graph optimization.
        if ctx.active_mapping && !ctx.lidar_degenerate && eff_fix == FIX_TYPE_RTK_FIXED {
            let pos_std_m = var_xy.sqrt().max(0.015);
            let (enu_yaw_rad, yaw_std_rad) = match accepted_heading {
                Some(h) if h.fixed => (Some(h.yaw_enu_rad), h.yaw_std_rad),
                _ => (None, 1.0),
            };
            let raw_lever = if accepted_heading.is_none() {
                Some((ant_enu, roll, pitch, odom_yaw))
            } else {
                None
            };
            self.push_recorded_obs_capped(
                RecordedGnssObservation {
                    stamp_s: fix.stamp_s,
                    enu_pos: body_enu,
                    pos_std_m,
                    enu_yaw_rad,
                    yaw_std_rad,
                    fix_type: eff_fix,
                },
                raw_lever,
                MAX_RECORDED_OBS,
            );
        }

        // Lock `georef` automatically when no map georef was loaded, and progressively refine
        // single-antenna `rtk_trajectory_svd` as the outdoor RTK baseline expands.
        let mut anchored_now = false;
        let mut georef_updated = false;
        if self.georef.is_none() && (ctx.active_mapping || (!ctx.map_loaded && self.cfg.mapless_auto_anchor)) {
            anchored_now = self.try_auto_lock_georef(
                origin,
                ant_enu,
                body_enu,
                roll,
                pitch,
                odom_yaw,
                accepted_heading,
                eff_fix,
                &odom_at_fix,
                ctx.current_map_odom.as_ref(),
            );
            georef_updated = anchored_now;
        } else if !self.georef_from_map
            && eff_fix == FIX_TYPE_RTK_FIXED
            && accepted_heading.filter(|h| h.fixed).is_none()
            && self
                .georef
                .as_ref()
                .is_some_and(|g| g.source == "rtk_trajectory_svd")
        {
            let prev_yaw = self.georef.as_ref().map(|g| g.yaw_enu_to_map_rad);
            self.try_refine_single_antenna_georef(
                origin,
                ant_enu,
                roll,
                pitch,
                odom_yaw,
                &odom_at_fix,
                ctx.active_mapping,
                ctx.current_map_odom.as_ref(),
            );
            georef_updated = self.georef.as_ref().map(|g| g.yaw_enu_to_map_rad) != prev_yaw;
        }

        if georef_updated {
            if let Some(g) = self.georef.as_ref() {
                let off = self.cfg.antenna_offset_body_m;
                if off[0].hypot(off[1]) > 1.0e-4 {
                    for (obs, raw_opt) in self
                        .recorded_obs
                        .iter_mut()
                        .zip(self.recorded_raw_lever.iter())
                    {
                        if let Some(&(r_ant, r_roll, r_pitch, r_oyaw)) = raw_opt.as_ref() {
                            obs.enu_pos = compensate_lever_arm_enu(
                                r_ant,
                                r_roll,
                                r_pitch,
                                g.map_to_enu_yaw(r_oyaw),
                                off,
                            );
                        }
                    }
                }
            }
        }

        let Some(georef) = self.georef.as_ref() else {
            return None;
        };

        // Recompute body_enu with the now-known ENU yaw if `georef` just locked on this epoch,
        // and keep `last_accepted` / `last_verified_fixed` consistent so the next epoch does not
        // see a step discontinuity equal to the horizontal lever arm.
        let body_enu = if anchored_now && accepted_heading.is_none() {
            let enu_yaw = georef.map_to_enu_yaw(odom_yaw);
            let full = compensate_lever_arm_enu(
                ant_enu,
                roll,
                pitch,
                enu_yaw,
                self.cfg.antenna_offset_body_m,
            );
            if let Some(last) = self.last_accepted.as_mut() {
                last.body_enu = full;
            }
            if let Some(last) = self.last_verified_fixed.as_mut() {
                last.body_enu = full;
            }
            full
        } else {
            body_enu
        };

        // When LTLIO is healthy, only fuse verified RTK_FIXED into the online sliding window;
        // tree-canopy / urban-canyon RTK_FLOAT carries 1-5 m multipath bias that drags crisp LIO.
        // Retain Float only when LiDAR is actively degenerate and needs coarse rescue.
        if eff_fix != FIX_TYPE_RTK_FIXED && !ctx.lidar_degenerate {
            return None;
        }

        let target_map_pos = georef.enu_to_map_point(body_enu);
        let target_map_yaw = accepted_heading
            .filter(|h| h.fixed)
            .map(|h| georef.enu_to_map_yaw(h.yaw_enu_rad));
        let var_yaw = accepted_heading
            .filter(|h| h.fixed)
            .map_or(1.0, |h| h.yaw_std_rad * h.yaw_std_rad);

        if let Some(map_odom) = ctx.current_map_odom.as_ref() {
            let cur_map_body = compose_pose(map_odom, &odom_at_fix);
            self.last_residual_m = (cur_map_body.x - target_map_pos[0])
                .hypot(cur_map_body.y - target_map_pos[1]);
        } else {
            self.last_residual_m = 0.0;
        }

        let win_cap = if ctx.lidar_degenerate && eff_fix == FIX_TYPE_RTK_FIXED {
            // During active LiDAR slip `T_map_odom` is time-varying; track the newest verified
            // Fixed epoch directly (still rate-limited smoothly by `clamp_map_odom_step`).
            1
        } else if ctx.lidar_degenerate {
            2
        } else {
            self.cfg.sliding_window_size.max(3)
        };
        while self.window.len() >= win_cap {
            self.window.pop_front();
        }
        self.window.push_back(WindowSample {
            odom_pos: [odom_at_fix.x, odom_at_fix.y, odom_at_fix.z],
            odom_yaw,
            body_enu,
            target_map_pos,
            target_map_yaw,
            var_xy,
            var_z,
            var_yaw,
        });

        // Never fight `online_loop` over `map_odom_tf` during active mapping.
        if ctx.active_mapping {
            return None;
        }

        // Mapless auto-anchor initializes `map -> odom` immediately with zero jump.
        if !ctx.map_loaded && ctx.current_map_odom.is_none() && (anchored_now || eff_fix == FIX_TYPE_RTK_FIXED) {
            let init_tf = build_single_epoch_map_odom(
                &odom_at_fix,
                target_map_pos,
                target_map_yaw,
            );
            return Some(GnssMapOdomUpdate {
                map_odom: init_tf,
                jump: true,
                residual_m: 0.0,
                reason: "gnss_mapless_anchor",
            });
        }

        // Decide whether sliding-window fusion should steer `map -> odom` on this scan.
        let current_tf = ctx.current_map_odom?;
        let (should_update, prior_weight, max_trans_step, max_yaw_step, reason) = if !ctx.map_loaded {
            // Mapless outdoor RTK-LIO: continuously keep `map -> odom` drift-free.
            let pw = if ctx.lidar_degenerate { 0.5 } else { 4.0 };
            (
                true,
                pw,
                if ctx.lidar_degenerate {
                    self.cfg.max_degeneracy_trans_step_m
                } else {
                    self.cfg.max_smooth_trans_step_m
                },
                if ctx.lidar_degenerate {
                    self.cfg.max_degeneracy_yaw_step_rad
                } else {
                    self.cfg.max_smooth_yaw_step_rad
                },
                if ctx.lidar_degenerate {
                    "gnss_mapless_degeneracy_rescue"
                } else {
                    "gnss_mapless_smooth"
                },
            )
        } else if ctx.lidar_degenerate || ctx.map_tracking_degraded {
            // Loaded map, but LiDAR is geometrically degenerate or map tracking is degraded.
            let pw = if eff_fix == FIX_TYPE_RTK_FIXED { 1.0 } else { 8.0 };
            (
                true,
                pw,
                self.cfg.max_degeneracy_trans_step_m,
                self.cfg.max_degeneracy_yaw_step_rad,
                "gnss_degeneracy_rescue",
            )
        } else if eff_fix == FIX_TYPE_RTK_FIXED && self.last_residual_m > 0.35 && self.last_sky_occlusion < 0.6 {
            // Loaded map with healthy tracking, but persistent multi-decimeter drift detected: gentle nudge.
            (
                true,
                16.0,
                self.cfg.max_smooth_trans_step_m * 0.5,
                self.cfg.max_smooth_yaw_step_rad * 0.5,
                "gnss_map_supervision",
            )
        } else {
            (false, 0.0, 0.0, 0.0, "gnss_passive")
        };

        if !should_update {
            return None;
        }

        let pivot_odom = [ctx.odom_body.x, ctx.odom_body.y, ctx.odom_body.z];
        let solved = solve_sliding_window_map_odom(
            &self.window,
            &current_tf,
            pivot_odom,
            prior_weight,
            self.cfg.cauchy_delta_m,
        );
        let clamped = clamp_map_odom_step(
            &current_tf,
            &solved,
            pivot_odom,
            max_trans_step,
            max_yaw_step,
        );
        Some(GnssMapOdomUpdate {
            map_odom: clamped,
            jump: false,
            residual_m: self.last_residual_m,
            reason,
        })
    }

    /// Returns the latest verified `RTK_FIXED` unary prior transformed into `map` frame for
    /// online pose-graph fusion during active mapping (returns `None` when indoor, unlocked,
    /// in outage recovery, or stale beyond `max_age_s`).
    pub fn latest_mapping_prior(&self, now_s: f64, max_age_s: f64) -> Option<OnlineGnssPrior> {
        if !self.cfg.enabled || self.last_indoor_detected || self.in_outage_recovery {
            return None;
        }
        let georef = self.georef.as_ref()?;
        let verified = self.last_verified_fixed.as_ref()?;
        if (now_s - verified.stamp_s).abs() > max_age_s.max(0.05) {
            return None;
        }
        let fix = self.latest_fix.as_ref()?;
        if (verified.stamp_s - fix.stamp_s).abs() > 0.5 {
            return None;
        }
        let (base_var_xy, base_var_z) = fix_variances(fix, FIX_TYPE_RTK_FIXED);
        let sky_scale = 1.0
            + (self.cfg.max_sky_occlusion_variance_scale.max(1.0) - 1.0)
                * self.last_sky_occlusion
                * self.last_sky_occlusion;
        let pos_std_xy_m = (base_var_xy * sky_scale).sqrt().max(0.02);
        let pos_std_z_m =
            (base_var_z * self.cfg.z_variance_scale.max(1.0) * sky_scale)
                .sqrt()
                .max(0.04);
        let map_yaw = self
            .fresh_heading(verified.stamp_s)
            .filter(|h| h.fixed)
            .map(|h| (georef.enu_to_map_yaw(h.yaw_enu_rad), h.yaw_std_rad));
        Some(OnlineGnssPrior {
            map_pos: georef.enu_to_map_point(verified.body_enu),
            pos_std_xy_m,
            pos_std_z_m,
            map_yaw,
        })
    }

    /// Generate a 6-DoF `map`-frame relocalization seed from the loaded `georef.json`
    /// plus fresh gated UM982 RTK position/heading and LTLIO IMU gravity roll/pitch.
    pub fn reloc_seed(&self, now_s: f64, odom_body: &Pose3d) -> Option<GnssRelocSeed> {
        if !self.cfg.enabled || !self.georef_from_map || self.last_indoor_detected {
            return None;
        }
        let georef = self.georef.as_ref()?;
        let fix = self.latest_fix.as_ref()?;
        if (now_s - fix.stamp_s).abs() > self.cfg.max_fix_age_s {
            return None;
        }
        let eff_fix = self.effective_fix_type(fix);
        if eff_fix != FIX_TYPE_RTK_FIXED && eff_fix != FIX_TYPE_RTK_FLOAT {
            return None;
        }
        if self.in_outage_recovery {
            return None;
        }
        let heading = self.fresh_heading(fix.stamp_s);
        let (roll, pitch, odom_yaw) = pose_rpy(odom_body);
        let ant_enu = lla_to_enu(
            fix.latitude,
            fix.longitude,
            fix.altitude,
            georef.origin_lat_deg,
            georef.origin_lon_deg,
            georef.origin_alt_m,
        );
        let enu_yaw = heading
            .map(|h| h.yaw_enu_rad)
            .unwrap_or_else(|| georef.map_to_enu_yaw(odom_yaw));
        let body_enu = compensate_lever_arm_enu(
            ant_enu,
            roll,
            pitch,
            enu_yaw,
            self.cfg.antenna_offset_body_m,
        );
        let map_pos = georef.enu_to_map_point(body_enu);
        let (has_fixed_heading, map_yaw, yaw_std_rad) = match heading {
            Some(h) if h.fixed => (true, georef.enu_to_map_yaw(h.yaw_enu_rad), h.yaw_std_rad),
            Some(h) => (
                false,
                georef.enu_to_map_yaw(h.yaw_enu_rad),
                h.yaw_std_rad.max(10.0_f64.to_radians()),
            ),
            None => (false, odom_yaw, PI),
        };
        let (var_xy, _) = fix_variances(fix, eff_fix);
        let rot = rot_from_rpy(roll, pitch, map_yaw);
        let q = quat_from_rot(&rot);
        Some(GnssRelocSeed {
            map_body: Pose3d {
                x: map_pos[0],
                y: map_pos[1],
                z: map_pos[2],
                qx: q[1],
                qy: q[2],
                qz: q[3],
                qw: q[0],
            },
            horizontal_std_m: var_xy.sqrt(),
            has_fixed_heading,
            yaw_std_rad,
            effective_fix_type: eff_fix,
        })
    }

    /// Reject a LiDAR relocalization false-lock if a fresh, confirmed RTK Fixed measurement
    /// disagrees horizontally by more than `reloc_false_lock_veto_m`.
    pub fn veto_false_reloc(&self, candidate_map_body: &Pose3d, now_s: f64) -> Option<String> {
        if !self.cfg.enabled || !self.georef_from_map || self.cfg.reloc_false_lock_veto_m <= 0.0 {
            return None;
        }
        let georef = self.georef.as_ref()?;
        let verified = self.last_verified_fixed.as_ref()?;
        if (now_s - verified.stamp_s).abs() > self.cfg.max_fix_age_s * 1.5 {
            return None;
        }
        if self.last_indoor_detected || self.last_sky_occlusion >= 0.75 {
            // Indoor roof or heavy sky occlusion: do not let GNSS veto a crisp LiDAR lock.
            return None;
        }
        let rtk_map = georef.enu_to_map_point(verified.body_enu);
        let err_xy = (candidate_map_body.x - rtk_map[0]).hypot(candidate_map_body.y - rtk_map[1]);
        if err_xy > self.cfg.reloc_false_lock_veto_m {
            return Some(format!("gnss_relocalization_veto_err_{err_xy:.2}m"));
        }
        None
    }

    pub fn health(&self, now_s: f64) -> GnssFusionHealth {
        let age = if self.last_gnss_stamp_s.is_finite() && now_s.is_finite() {
            (now_s - self.last_gnss_stamp_s).max(0.0)
        } else {
            0.0
        };
        GnssFusionHealth {
            enabled: self.cfg.enabled && self.last_gnss_stamp_s.is_finite(),
            alignment_locked: self.georef.is_some(),
            last_fix_type: self.last_fix_type_label.clone(),
            last_gnss_age_s: age,
            last_residual_m: self.last_residual_m,
            relock_count: self.relock_count,
        }
    }

    fn effective_fix_type(&self, sample: &GnssFixSample) -> i32 {
        if sample.fix_type == FIX_TYPE_RTK_FIXED {
            if sample.rtcm_age_s.is_finite() && sample.rtcm_age_s > self.cfg.max_rtcm_age_s {
                return FIX_TYPE_RTK_FLOAT;
            }
            // Receiver-reported degraded horizontal std (> 5 cm) or severe satellite loss
            // (< 10 sats) flags doorway/canopy multipath false-Fix; demote to Float so it
            // inflates variance and cannot anchor georef or exit outage recovery prematurely.
            let cov_e = sample.position_covariance[0];
            let cov_n = sample.position_covariance[4];
            let degraded_cov = cov_e.is_finite()
                && cov_n.is_finite()
                && (cov_e > 0.0 || cov_n > 0.0)
                && 0.5 * (cov_e.max(0.0) + cov_n.max(0.0)) > 0.05 * 0.05;
            let degraded_sats = sample.num_sat_used > 0 && sample.num_sat_used < 10;
            if degraded_cov || degraded_sats {
                return FIX_TYPE_RTK_FLOAT;
            }
        }
        sample.fix_type
    }

    fn fresh_heading(&self, stamp_s: f64) -> Option<GatedHeading> {
        self.latest_heading
            .filter(|h| (stamp_s - h.stamp_s).abs() <= self.cfg.max_heading_age_s)
    }

    fn predicted_enu_yaw(&self, odom_body: &Pose3d, current_map_odom: Option<&Pose3d>) -> Option<f64> {
        let georef = self.georef.as_ref()?;
        let map_odom = current_map_odom?;
        let map_body = compose_pose(map_odom, odom_body);
        let map_yaw = pose_rpy(&map_body).2;
        Some(georef.map_to_enu_yaw(map_yaw))
    }

    #[allow(clippy::too_many_arguments)]
    fn try_auto_lock_georef(
        &mut self,
        origin: [f64; 3],
        ant_enu: [f64; 3],
        body_enu: [f64; 3],
        roll: f64,
        pitch: f64,
        odom_yaw: f64,
        heading: Option<GatedHeading>,
        eff_fix: i32,
        odom_body: &Pose3d,
        current_map_odom: Option<&Pose3d>,
    ) -> bool {
        if eff_fix != FIX_TYPE_RTK_FIXED {
            return false;
        }
        let map_body = match current_map_odom {
            Some(tf) => compose_pose(tf, odom_body),
            None => *odom_body,
        };
        // Fast path: dual-antenna UM982 Fixed heading locks 4-DoF ENU->map instantaneously at 0 m!
        if let Some(h) = heading.filter(|h| h.fixed) {
            let map_yaw = pose_rpy(&map_body).2;
            let yaw_enu_to_map = wrap_pi(map_yaw - h.yaw_enu_rad);
            let (s, c) = yaw_enu_to_map.sin_cos();
            let rx = c * body_enu[0] - s * body_enu[1];
            let ry = s * body_enu[0] + c * body_enu[1];
            self.georef = Some(MapGeoRef {
                origin_lat_deg: origin[0],
                origin_lon_deg: origin[1],
                origin_alt_m: origin[2],
                t_enu_to_map_m: [
                    map_body.x - rx,
                    map_body.y - ry,
                    map_body.z - body_enu[2],
                ],
                yaw_enu_to_map_rad: yaw_enu_to_map,
                source: "dual_antenna_rtk".to_owned(),
                rms_m: 0.0,
                sample_count: 1,
                locked: true,
                ..MapGeoRef::default()
            });
            self.georef_from_map = false;
            return true;
        }

        // Fallback path (no dual-antenna heading): accumulate trajectory and lock via 2-pass 4-DoF SVD.
        let p_map = [map_body.x, map_body.y, map_body.z];
        let far_enough = self.traj_lock_samples.last().map_or(true, |last| {
            (ant_enu[0] - last.ant_enu[0]).hypot(ant_enu[1] - last.ant_enu[1]) >= 0.4
        });
        if far_enough && self.traj_lock_samples.len() < MAX_TRAJ_LOCK_SAMPLES {
            self.traj_lock_samples.push(TrajLockSample {
                ant_enu,
                roll,
                pitch,
                odom_yaw,
                map_pos: p_map,
            });
        }
        if self.traj_lock_samples.len() >= 8 {
            let max_span = trajectory_span_xy(&self.traj_lock_samples);
            if max_span >= self.cfg.min_traj_lock_distance_m {
                if let Some((yaw, trans, rms)) =
                    solve_two_pass_svd(&self.traj_lock_samples, self.cfg.antenna_offset_body_m)
                {
                    if rms <= 1.0 {
                        self.georef = Some(MapGeoRef {
                            origin_lat_deg: origin[0],
                            origin_lon_deg: origin[1],
                            origin_alt_m: origin[2],
                            t_enu_to_map_m: trans,
                            yaw_enu_to_map_rad: yaw,
                            source: "rtk_trajectory_svd".to_owned(),
                            rms_m: rms,
                            sample_count: self.traj_lock_samples.len(),
                            locked: true,
                            ..MapGeoRef::default()
                        });
                        self.georef_from_map = false;
                        self.traj_lock_span_m = max_span;
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Progressively refine single-antenna `rtk_trajectory_svd` as the outdoor RTK baseline
    /// expands (`10 m -> 15 m -> ... <= 300 m`). Beyond 60 m, single-step yaw updates are
    /// bounded to <= 0.5 deg so late long-baseline refinement improves heading without jerks.
    #[allow(clippy::too_many_arguments)]
    fn try_refine_single_antenna_georef(
        &mut self,
        origin: [f64; 3],
        ant_enu: [f64; 3],
        roll: f64,
        pitch: f64,
        odom_yaw: f64,
        odom_body: &Pose3d,
        active_mapping: bool,
        current_map_odom: Option<&Pose3d>,
    ) {
        if self.traj_lock_span_m >= 300.0 {
            return;
        }
        // In mapless online mode `map_odom` is steered by the previous `georef`, so regress
        // against un-warped `odom_body`; during active mapping `map_odom` is GNSS-independent.
        let ref_body = if active_mapping {
            match current_map_odom {
                Some(tf) => compose_pose(tf, odom_body),
                None => *odom_body,
            }
        } else {
            *odom_body
        };
        let far_enough = self.traj_lock_samples.last().map_or(true, |last| {
            (ant_enu[0] - last.ant_enu[0]).hypot(ant_enu[1] - last.ant_enu[1]) >= 1.0
        });
        if far_enough && self.traj_lock_samples.len() < MAX_TRAJ_LOCK_SAMPLES {
            self.traj_lock_samples.push(TrajLockSample {
                ant_enu,
                roll,
                pitch,
                odom_yaw,
                map_pos: [ref_body.x, ref_body.y, ref_body.z],
            });
        }
        let max_span = trajectory_span_xy(&self.traj_lock_samples);
        let next_span_gate = if self.traj_lock_span_m < 60.0 {
            self.traj_lock_span_m * 1.5
        } else {
            self.traj_lock_span_m + 35.0
        };
        if max_span < next_span_gate
            || max_span > 320.0
            || self.traj_lock_samples.len() < 12
        {
            return;
        }
        let Some((mut yaw, trans, rms)) =
            solve_two_pass_svd(&self.traj_lock_samples, self.cfg.antenna_offset_body_m)
        else {
            return;
        };
        if rms <= 0.35 {
            if self.traj_lock_span_m >= 60.0 {
                if let Some(prev) = self.georef.as_ref() {
                    let dyaw = wrap_pi(yaw - prev.yaw_enu_to_map_rad);
                    let max_step = 0.5_f64.to_radians();
                    if dyaw.abs() > max_step {
                        yaw = wrap_pi(prev.yaw_enu_to_map_rad + dyaw.clamp(-max_step, max_step));
                    }
                }
            }
            let updated = MapGeoRef {
                origin_lat_deg: origin[0],
                origin_lon_deg: origin[1],
                origin_alt_m: origin[2],
                t_enu_to_map_m: trans,
                yaw_enu_to_map_rad: yaw,
                source: "rtk_trajectory_svd".to_owned(),
                rms_m: rms,
                sample_count: self.traj_lock_samples.len(),
                locked: true,
                ..MapGeoRef::default()
            };
            for s in &mut self.window {
                s.target_map_pos = updated.enu_to_map_point(s.body_enu);
            }
            self.georef = Some(updated);
            self.traj_lock_span_m = max_span;
        }
    }
}

fn trajectory_span_xy(samples: &[TrajLockSample]) -> f64 {
    let Some(first) = samples.first() else {
        return 0.0;
    };
    samples
        .iter()
        .map(|s| (s.ant_enu[0] - first.ant_enu[0]).hypot(s.ant_enu[1] - first.ant_enu[1]))
        .fold(0.0_f64, f64::max)
}

/// 2-pass 4-DoF SVD alignment for single-antenna RTK: Pass 1 solves coarse yaw using
/// gravity-compensated Z lever arm only; Pass 2 applies full 3D lever arm with the solved
/// ENU yaw so horizontal antenna offsets `[x, y]` never bias initial alignment.
fn solve_two_pass_svd(
    samples: &[TrajLockSample],
    antenna_offset_body_m: [f64; 3],
) -> Option<(f64, [f64; 3], f64)> {
    let map_poses: Vec<LtMapOptPose> = samples
        .iter()
        .map(|s| LtMapOptPose {
            x: s.map_pos[0],
            y: s.map_pos[1],
            z: s.map_pos[2],
            ..LtMapOptPose::identity()
        })
        .collect();
    let pass1_priors: Vec<GnssKeyframePrior> = samples
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let z_only = compensate_lever_arm_enu(
                s.ant_enu,
                s.roll,
                s.pitch,
                0.0,
                [0.0, 0.0, antenna_offset_body_m[2]],
            );
            GnssKeyframePrior {
                node_index: i,
                enu_xyz: z_only,
                pos_info: [400.0, 400.0, 100.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: FIX_TYPE_RTK_FIXED,
            }
        })
        .collect();
    let (yaw1, t1, rms1) = estimate_4dof_enu_to_map(&map_poses, &pass1_priors)?;
    if antenna_offset_body_m[0].abs() < 1e-4 && antenna_offset_body_m[1].abs() < 1e-4 {
        return Some((yaw1, t1, rms1));
    }
    let pass2_priors: Vec<GnssKeyframePrior> = samples
        .iter()
        .enumerate()
        .map(|(i, s)| {
            let enu_yaw = wrap_pi(s.odom_yaw - yaw1);
            let full = compensate_lever_arm_enu(
                s.ant_enu,
                s.roll,
                s.pitch,
                enu_yaw,
                antenna_offset_body_m,
            );
            GnssKeyframePrior {
                node_index: i,
                enu_xyz: full,
                pos_info: [400.0, 400.0, 100.0],
                has_yaw: false,
                yaw_enu_rad: 0.0,
                yaw_info: 0.0,
                fix_type: FIX_TYPE_RTK_FIXED,
            }
        })
        .collect();
    estimate_4dof_enu_to_map(&map_poses, &pass2_priors).or(Some((yaw1, t1, rms1)))
}

/// Linearly interpolate `(x, y, z)` and shortest-arc normalized quaternion in `history`
/// at `target_stamp_s` when cleanly bracketed within 0.35 s.
fn interpolate_odom(history: &VecDeque<(f64, Pose3d)>, target_stamp_s: f64) -> Option<Pose3d> {
    if history.len() < 2 || !target_stamp_s.is_finite() {
        return None;
    }
    // Search backward from the newest scan (GNSS fix typically lags current scan by 10-50 ms).
    for i in (1..history.len()).rev() {
        let (t0, p0) = history[i - 1];
        let (t1, p1) = history[i];
        if target_stamp_s >= t0 && target_stamp_s <= t1 {
            let dt = t1 - t0;
            if dt <= 1.0e-6 || dt > 0.35 {
                return None;
            }
            let a = ((target_stamp_s - t0) / dt).clamp(0.0, 1.0);
            let mut q1 = [p1.qw, p1.qx, p1.qy, p1.qz];
            let dot = p0.qw * q1[0] + p0.qx * q1[1] + p0.qy * q1[2] + p0.qz * q1[3];
            if dot < 0.0 {
                for v in &mut q1 {
                    *v = -*v;
                }
            }
            let qw = p0.qw + a * (q1[0] - p0.qw);
            let qx = p0.qx + a * (q1[1] - p0.qx);
            let qy = p0.qy + a * (q1[2] - p0.qy);
            let qz = p0.qz + a * (q1[3] - p0.qz);
            let qn = (qw * qw + qx * qx + qy * qy + qz * qz).sqrt();
            if !(qn > 1.0e-9) {
                return Some(p1);
            }
            return Some(Pose3d {
                x: p0.x + a * (p1.x - p0.x),
                y: p0.y + a * (p1.y - p0.y),
                z: p0.z + a * (p1.z - p0.z),
                qx: qx / qn,
                qy: qy / qn,
                qz: qz / qn,
                qw: qw / qn,
            });
        }
    }
    None
}

/// Count contiguous circular runs of inactive (`count == 0`) azimuth sectors so a single
/// contiguous chassis/operator rear shadow (<= 120 deg) can be distinguished from a
/// two-ended open street canyon (2 separate open gaps along the street axis).
fn effective_sector_denominator(active_hits: &[u16; SKY_SECTORS]) -> usize {
    let active_count = active_hits.iter().filter(|&&c| c >= 2).count();
    let inactive_count = SKY_SECTORS - active_count;
    if inactive_count == 0 || inactive_count > 4 || active_count < 6 {
        return SKY_SECTORS;
    }
    let mut inactive_runs = 0usize;
    for i in 0..SKY_SECTORS {
        let cur_inactive = active_hits[i] < 2;
        let prev_inactive = active_hits[(i + SKY_SECTORS - 1) % SKY_SECTORS] < 2;
        if cur_inactive && !prev_inactive {
            inactive_runs += 1;
        }
    }
    if inactive_runs == 1 {
        active_count
    } else {
        SKY_SECTORS
    }
}

/// Lightweight 3DLA-GNSS sky-occlusion estimator over 12 azimuth sectors.
/// Normalizes over active sectors when a single contiguous rear chassis/operator shadow
/// (<= 120 deg) is present, while keeping full 360-deg denominator for two-ended open canyons.
pub fn compute_sky_occlusion_ratio(scan_body: &[ChunkPoint], min_elev_deg: f64) -> f64 {
    if scan_body.is_empty() {
        return 0.0;
    }
    let min_elev_rad = min_elev_deg.clamp(5.0, 80.0).to_radians();
    let tan_thresh = min_elev_rad.tan();
    let mut active_hits = [0u16; SKY_SECTORS];
    let mut sector_hits = [0u16; SKY_SECTORS];
    for pt in scan_body {
        let x = pt.x as f64;
        let y = pt.y as f64;
        let z = pt.z as f64;
        let r_xy = x.hypot(y);
        if !(0.5..=45.0).contains(&r_xy) {
            continue;
        }
        let az = y.atan2(x); // [-pi, pi]
        let idx = (((az + PI) / (2.0 * PI)) * SKY_SECTORS as f64).floor() as isize;
        let sector = idx.rem_euclid(SKY_SECTORS as isize) as usize;
        active_hits[sector] = active_hits[sector].saturating_add(1);
        if z > 0.3 && r_xy >= 1.5 && z / r_xy >= tan_thresh {
            sector_hits[sector] = sector_hits[sector].saturating_add(1);
        }
    }
    let denom = effective_sector_denominator(&active_hits);
    let occluded = sector_hits.iter().filter(|&&c| c >= 4).count();
    (occluded as f64 / denom as f64).min(1.0)
}

/// Return the longest contiguous circular run of `true` flags across `SKY_SECTORS`.
fn max_contiguous_sectors(flags: &[bool; SKY_SECTORS]) -> usize {
    if flags.iter().all(|&f| f) {
        return SKY_SECTORS;
    }
    let mut best = 0usize;
    for i in 0..SKY_SECTORS {
        if !flags[i] {
            continue;
        }
        let mut run = 0usize;
        while run < SKY_SECTORS && flags[(i + run) % SKY_SECTORS] {
            run += 1;
        }
        best = best.max(run);
    }
    best
}

/// Detect an overhead indoor ceiling/roof slab or unbroken >= 240-deg overhead enclosure
/// across upright Mid-360 (`[-7°, +52°]`), 45°-tilted Mid-360, and wide-FOV LiDAR mounts
/// without false-triggering on open urban street canyons (two-ended open street axis).
pub fn detect_indoor_ceiling(scan_body: &[ChunkPoint]) -> bool {
    if scan_body.is_empty() {
        return false;
    }
    const TAN_55_DEG: f64 = 1.428_148_006_742_114_4;
    const TAN_62_DEG: f64 = 1.880_726_465_346_332;
    const TAN_38_DEG: f64 = 0.781_285_626_506_717_4;
    const TAN_35_DEG: f64 = 0.700_207_538_209_709_7;

    let mut quad_hits_55 = [0u16; 4];
    let mut total_55 = 0u32;

    let mut quad_hits_62 = [0u16; 4];
    let mut total_62 = 0u32;
    let mut min_x62 = f64::INFINITY;
    let mut max_x62 = f64::NEG_INFINITY;
    let mut min_y62 = f64::INFINITY;
    let mut max_y62 = f64::NEG_INFINITY;

    let mut active_hits = [0u16; SKY_SECTORS];
    let mut overhead_35_hits = [0u16; SKY_SECTORS];
    let mut ring_sector_hits = [0u16; SKY_SECTORS];
    let mut ring_z: Vec<f64> = Vec::new();
    let mut ring_r_min = f64::INFINITY;
    let mut ring_r_max = 0.0_f64;

    for pt in scan_body {
        let x = pt.x as f64;
        let y = pt.y as f64;
        let z = pt.z as f64;
        let r_xy = x.hypot(y);
        if (0.5..=45.0).contains(&r_xy) {
            let az = y.atan2(x);
            let idx = (((az + PI) / (2.0 * PI)) * SKY_SECTORS as f64).floor() as isize;
            let sector = idx.rem_euclid(SKY_SECTORS as isize) as usize;
            active_hits[sector] = active_hits[sector].saturating_add(1);
            if (1.5..=25.0).contains(&r_xy) && z > 1.2 && z >= r_xy * TAN_35_DEG {
                overhead_35_hits[sector] = overhead_35_hits[sector].saturating_add(1);
            }
        }
        if !(1.0..=12.0).contains(&z) {
            continue;
        }
        let q = match (x >= 0.0, y >= 0.0) {
            (true, true) => 0,
            (false, true) => 1,
            (false, false) => 2,
            (true, false) => 3,
        };
        if r_xy <= 3.0 && z >= r_xy * TAN_55_DEG {
            quad_hits_55[q] = quad_hits_55[q].saturating_add(1);
            total_55 += 1;
        }
        if r_xy <= 2.2 && z >= r_xy * TAN_62_DEG {
            quad_hits_62[q] = quad_hits_62[q].saturating_add(1);
            total_62 += 1;
            min_x62 = min_x62.min(x);
            max_x62 = max_x62.max(x);
            min_y62 = min_y62.min(y);
            max_y62 = max_y62.max(y);
        }
        if (1.5..=10.0).contains(&z) && r_xy <= 7.5 && z >= r_xy * TAN_38_DEG {
            let az = y.atan2(x);
            let idx = (((az + PI) / (2.0 * PI)) * SKY_SECTORS as f64).floor() as isize;
            let sector = idx.rem_euclid(SKY_SECTORS as isize) as usize;
            ring_sector_hits[sector] = ring_sector_hits[sector].saturating_add(1);
            ring_z.push(z);
            ring_r_min = ring_r_min.min(r_xy);
            ring_r_max = ring_r_max.max(r_xy);
        }
    }

    // Signature 1: symmetric zenith roof (`r_xy <= 3 m`, `elev >= 55 deg`, `>= 3` quadrants).
    if total_55 >= 12 && quad_hits_55.iter().filter(|&&c| c >= 3).count() >= 3 {
        return true;
    }
    // Signature 2: 45-deg tilted Mid-360 sees direct overhead roof in 2 forward/rear quadrants.
    let span_62 = (max_x62 - min_x62).hypot(max_y62 - min_y62);
    if total_62 >= 12
        && quad_hits_62.iter().filter(|&&c| c >= 3).count() >= 2
        && span_62 >= 0.8
    {
        return true;
    }
    // Signature 3: upright Mid-360 (`max_elev = 52 deg`) flat horizontal ceiling ring
    // spanning >= 75% of unmasked sectors with tight vertical flatness and radial extent.
    let denom = effective_sector_denominator(&active_hits);
    let min_sectors = ((denom * 3) + 3) / 4;
    let covered_sectors = ring_sector_hits.iter().filter(|&&c| c >= 2).count();
    if ring_z.len() >= 20 && covered_sectors >= min_sectors && (ring_r_max - ring_r_min) >= 0.8 {
        ring_z.sort_by(|a, b| a.total_cmp(b));
        let z_med = ring_z[ring_z.len() / 2];
        let in_slab = ring_z.iter().filter(|&&z| (z - z_med).abs() <= 0.55).count();
        if in_slab * 4 >= ring_z.len() * 3 {
            return true;
        }
    }
    // Signature 4: unbroken >= 240-deg contiguous overhead enclosure (`elev >= 35 deg`,
    // `r <= 25 m`, `z > 1.2 m`). Tolerates up to a 120-deg rear operator/chassis upper-FOV
    // shadow while rejecting single walls (<= 150 deg) and two-ended open street canyons.
    let mut overhead_flags = [false; SKY_SECTORS];
    for i in 0..SKY_SECTORS {
        overhead_flags[i] = overhead_35_hits[i] >= 4;
    }
    if max_contiguous_sectors(&overhead_flags) >= 8 {
        return true;
    }
    false
}

/// Compensate 3D lever arm from primary antenna (`ANT1`) to robot `body` origin in ENU:
/// `p_body_enu = p_ant_enu - R_enu_body(roll, pitch, yaw_enu) * antenna_offset_body_m`.
pub fn compensate_lever_arm_enu(
    ant_enu: [f64; 3],
    roll_rad: f64,
    pitch_rad: f64,
    yaw_enu_rad: f64,
    antenna_offset_body_m: [f64; 3],
) -> [f64; 3] {
    if antenna_offset_body_m == [0.0, 0.0, 0.0] {
        return ant_enu;
    }
    let r = rot_from_rpy(roll_rad, pitch_rad, yaw_enu_rad);
    let ox = r[0][0] * antenna_offset_body_m[0]
        + r[0][1] * antenna_offset_body_m[1]
        + r[0][2] * antenna_offset_body_m[2];
    let oy = r[1][0] * antenna_offset_body_m[0]
        + r[1][1] * antenna_offset_body_m[1]
        + r[1][2] * antenna_offset_body_m[2];
    let oz = r[2][0] * antenna_offset_body_m[0]
        + r[2][1] * antenna_offset_body_m[1]
        + r[2][2] * antenna_offset_body_m[2];
    [ant_enu[0] - ox, ant_enu[1] - oy, ant_enu[2] - oz]
}

fn fix_type_label(fix_type: i32) -> &'static str {
    match fix_type {
        FIX_TYPE_RTK_FIXED => "RTK_FIXED",
        FIX_TYPE_RTK_FLOAT => "RTK_FLOAT",
        FIX_TYPE_DGPS => "DGPS",
        FIX_TYPE_SINGLE => "SINGLE",
        _ => "NO_FIX",
    }
}

fn fix_variances(sample: &GnssFixSample, eff_fix: i32) -> (f64, f64) {
    let min_xy = match eff_fix {
        FIX_TYPE_RTK_FIXED => 0.0004, // (2 cm)^2
        FIX_TYPE_RTK_FLOAT => 0.09,   // (30 cm)^2
        FIX_TYPE_DGPS => 0.64,
        _ => 4.0,
    };
    let cov_e = sample.position_covariance[0];
    let cov_n = sample.position_covariance[4];
    let cov_u = sample.position_covariance[8];
    let var_xy = if cov_e.is_finite() && cov_n.is_finite() && (cov_e > 0.0 || cov_n > 0.0) {
        (0.5 * (cov_e.max(0.0) + cov_n.max(0.0))).max(min_xy)
    } else if sample.hdop.is_finite() && sample.hdop > 0.0 {
        (sample.hdop * sample.hdop * 0.04).max(min_xy)
    } else {
        min_xy
    };
    let var_z = if cov_u.is_finite() && cov_u > 0.0 {
        cov_u.max(min_xy * 2.0)
    } else {
        var_xy * 2.0
    };
    (var_xy, var_z)
}

fn match_observation(
    observations: &[RecordedGnssObservation],
    ts: f64,
) -> Option<RecordedGnssObservation> {
    if observations.is_empty() {
        return None;
    }
    let idx = observations.partition_point(|o| o.stamp_s < ts);
    let before = idx.checked_sub(1).map(|i| observations[i]);
    let after = observations.get(idx).copied();
    match (before, after) {
        (Some(a), Some(b)) => {
            let dt = b.stamp_s - a.stamp_s;
            if dt > 1.0e-6 && dt <= 0.35 && a.fix_type == b.fix_type {
                let alpha = ((ts - a.stamp_s) / dt).clamp(0.0, 1.0);
                let enu_pos = [
                    a.enu_pos[0] + alpha * (b.enu_pos[0] - a.enu_pos[0]),
                    a.enu_pos[1] + alpha * (b.enu_pos[1] - a.enu_pos[1]),
                    a.enu_pos[2] + alpha * (b.enu_pos[2] - a.enu_pos[2]),
                ];
                let enu_yaw_rad = match (a.enu_yaw_rad, b.enu_yaw_rad) {
                    (Some(ya), Some(yb)) => Some(wrap_pi(ya + alpha * wrap_pi(yb - ya))),
                    (Some(ya), None) if (ts - a.stamp_s) <= 0.15 => Some(ya),
                    (None, Some(yb)) if (b.stamp_s - ts) <= 0.15 => Some(yb),
                    _ => None,
                };
                return Some(RecordedGnssObservation {
                    stamp_s: ts,
                    enu_pos,
                    pos_std_m: a.pos_std_m.max(b.pos_std_m),
                    enu_yaw_rad,
                    yaw_std_rad: a.yaw_std_rad.max(b.yaw_std_rad),
                    fix_type: a.fix_type,
                });
            }
            let da = (ts - a.stamp_s).abs();
            let db = (b.stamp_s - ts).abs();
            let best = if da <= db { a } else { b };
            ((ts - best.stamp_s).abs() <= 0.25).then_some(best)
        }
        (Some(a), None) => ((ts - a.stamp_s).abs() <= 0.25).then_some(a),
        (None, Some(b)) => ((ts - b.stamp_s).abs() <= 0.25).then_some(b),
        (None, None) => None,
    }
}

/// Build an exact 4-DoF `map -> odom` transform placing `odom_body` at `(target_map_pos, target_map_yaw)`.
fn build_single_epoch_map_odom(
    odom_body: &Pose3d,
    target_map_pos: [f64; 3],
    target_map_yaw: Option<f64>,
) -> Pose3d {
    let odom_yaw = pose_rpy(odom_body).2;
    let dyaw = target_map_yaw.map_or(0.0, |ty| wrap_pi(ty - odom_yaw));
    let (s, c) = dyaw.sin_cos();
    let rx = c * odom_body.x - s * odom_body.y;
    let ry = s * odom_body.x + c * odom_body.y;
    pose_from_xyzyaw(
        target_map_pos[0] - rx,
        target_map_pos[1] - ry,
        target_map_pos[2] - odom_body.z,
        dyaw,
    )
}

/// 15-epoch Cauchy-IRLS 4-DoF solver for `T_map_odom`, parameterized around the current
/// robot body pivot `pivot_odom` so yaw updates stay well-conditioned and decoupled from
/// origin lever-arm distance even hundreds of meters from the map origin.
fn solve_sliding_window_map_odom(
    window: &VecDeque<WindowSample>,
    current: &Pose3d,
    pivot_odom: [f64; 3],
    prior_weight: f64,
    cauchy_delta_m: f64,
) -> Pose3d {
    let cur_yaw = pose_rpy(current).2;
    let (cs, cc) = cur_yaw.sin_cos();
    let cur_mx = current.x + cc * pivot_odom[0] - cs * pivot_odom[1];
    let cur_my = current.y + cs * pivot_odom[0] + cc * pivot_odom[1];
    let cur_mz = current.z + pivot_odom[2];

    let mut mx = cur_mx;
    let mut my = cur_my;
    let mut mz = cur_mz;
    let mut dyaw = cur_yaw;
    let delta2 = (cauchy_delta_m.max(0.05)).powi(2);
    let delta_z2 = (1.5 * cauchy_delta_m).max(0.15).powi(2);

    let has_yaw_obs = window.iter().any(|s| s.target_map_yaw.is_some());
    let mut win_span_sq = 0.0_f64;
    for s in window {
        let dx = s.odom_pos[0] - pivot_odom[0];
        let dy = s.odom_pos[1] - pivot_odom[1];
        win_span_sq = win_span_sq.max(dx * dx + dy * dy);
    }
    // Without dual-antenna heading, a short sliding window (< 6 m lever arm) cannot separate
    // yaw from doorway multipath; hold yaw fixed to LTLIO and apply translation-only correction.
    let solve_yaw = has_yaw_obs || win_span_sq >= 36.0;

    // 6 damped Gauss-Newton IRLS iterations on `[mx, my, mz, dyaw]` at `pivot_odom`.
    for _ in 0..6 {
        let mut h = [[0.0_f64; 4]; 4];
        let mut g = [0.0_f64; 4];

        let pw_xy = prior_weight.max(0.05);
        let pw_z = (prior_weight * 4.0).max(0.5);
        let pw_yaw = if has_yaw_obs {
            (prior_weight * 25.0).max(1.0)
        } else {
            (prior_weight * 250.0).max(250.0)
        };
        h[0][0] += pw_xy;
        h[1][1] += pw_xy;
        h[2][2] += pw_z;
        h[3][3] += pw_yaw;
        g[0] += pw_xy * (mx - cur_mx);
        g[1] += pw_xy * (my - cur_my);
        g[2] += pw_z * (mz - cur_mz);
        g[3] += pw_yaw * wrap_pi(dyaw - cur_yaw);

        let (s, c) = dyaw.sin_cos();
        for sample in window {
            let px = sample.odom_pos[0] - pivot_odom[0];
            let py = sample.odom_pos[1] - pivot_odom[1];
            let pz = sample.odom_pos[2] - pivot_odom[2];
            let rx = c * px - s * py;
            let ry = s * px + c * py;

            let ex = (mx + rx) - sample.target_map_pos[0];
            let ey = (my + ry) - sample.target_map_pos[1];
            let ez = (mz + pz) - sample.target_map_pos[2];

            let w_cauchy = 1.0 / (1.0 + (ex * ex + ey * ey) / delta2);
            let w_cauchy_z = 1.0 / (1.0 + (ez * ez) / delta_z2);
            let w_xy = w_cauchy / sample.var_xy.max(1.0e-4);
            let w_z = (w_cauchy * w_cauchy_z) / sample.var_z.max(1.0e-3);

            h[0][0] += w_xy;
            g[0] += w_xy * ex;
            h[1][1] += w_xy;
            g[1] += w_xy * ey;
            h[2][2] += w_z;
            g[2] += w_z * ez;

            if solve_yaw {
                // d(ex)/d(dyaw) = -s*px - c*py = -ry; d(ey)/d(dyaw) = c*px - s*py = rx
                let jx_yaw = -ry;
                let jy_yaw = rx;

                h[0][3] += w_xy * jx_yaw;
                h[3][0] += w_xy * jx_yaw;
                h[3][3] += w_xy * jx_yaw * jx_yaw;
                g[3] += w_xy * jx_yaw * ex;

                h[1][3] += w_xy * jy_yaw;
                h[3][1] += w_xy * jy_yaw;
                h[3][3] += w_xy * jy_yaw * jy_yaw;
                g[3] += w_xy * jy_yaw * ey;

                if let Some(target_yaw) = sample.target_map_yaw {
                    let eyaw = wrap_pi((sample.odom_yaw + dyaw) - target_yaw);
                    let yaw_delta = 10.0_f64.to_radians();
                    let wy_cauchy = 1.0 / (1.0 + (eyaw / yaw_delta).powi(2));
                    let wy = wy_cauchy / sample.var_yaw.max(1.0e-4);
                    h[3][3] += wy;
                    g[3] += wy * eyaw;
                }
            }
        }

        for i in 0..4 {
            h[i][i] += 1.0e-6;
        }
        let Some(dx) = solve_4x4(h, [-g[0], -g[1], -g[2], -g[3]]) else {
            break;
        };
        mx += dx[0];
        my += dx[1];
        mz += dx[2];
        dyaw = wrap_pi(dyaw + dx[3]);
        if dx[0].abs() + dx[1].abs() + dx[2].abs() + dx[3].abs() < 1.0e-6 {
            break;
        }
    }
    let (s, c) = dyaw.sin_cos();
    let tx = mx - (c * pivot_odom[0] - s * pivot_odom[1]);
    let ty = my - (s * pivot_odom[0] + c * pivot_odom[1]);
    let tz = mz - pivot_odom[2];
    pose_from_xyzyaw(tx, ty, tz, dyaw)
}

/// Rate-limit `map -> odom` updates around the robot's current body position `pivot_odom`
/// so a yaw adjustment never induces an `r * sin(dyaw)` lateral teleport at large distances.
fn clamp_map_odom_step(
    current: &Pose3d,
    target: &Pose3d,
    pivot_odom: [f64; 3],
    max_trans_m: f64,
    max_yaw_rad: f64,
) -> Pose3d {
    let cur_yaw = pose_rpy(current).2;
    let tgt_yaw = pose_rpy(target).2;
    let (cs, cc) = cur_yaw.sin_cos();
    let (ts, tc) = tgt_yaw.sin_cos();

    let cur_mx = current.x + cc * pivot_odom[0] - cs * pivot_odom[1];
    let cur_my = current.y + cs * pivot_odom[0] + cc * pivot_odom[1];
    let cur_mz = current.z + pivot_odom[2];

    let tgt_mx = target.x + tc * pivot_odom[0] - ts * pivot_odom[1];
    let tgt_my = target.y + ts * pivot_odom[0] + tc * pivot_odom[1];
    let tgt_mz = target.z + pivot_odom[2];

    let dx = tgt_mx - cur_mx;
    let dy = tgt_my - cur_my;
    let dz = tgt_mz - cur_mz;
    let d_xy = dx.hypot(dy);
    let scale_xy = if d_xy > max_trans_m && d_xy > 1.0e-9 {
        max_trans_m / d_xy
    } else {
        1.0
    };
    let max_dz = (max_trans_m * 0.5).max(0.02);
    let dz_clamped = dz.clamp(-max_dz, max_dz);

    let clamped_mx = cur_mx + dx * scale_xy;
    let clamped_my = cur_my + dy * scale_xy;
    let clamped_mz = cur_mz + dz_clamped;
    let clamped_yaw = wrap_pi(cur_yaw + wrap_pi(tgt_yaw - cur_yaw).clamp(-max_yaw_rad, max_yaw_rad));

    let (ns, nc) = clamped_yaw.sin_cos();
    pose_from_xyzyaw(
        clamped_mx - (nc * pivot_odom[0] - ns * pivot_odom[1]),
        clamped_my - (ns * pivot_odom[0] + nc * pivot_odom[1]),
        clamped_mz - pivot_odom[2],
        clamped_yaw,
    )
}

fn solve_4x4(mut a: [[f64; 4]; 4], mut b: [f64; 4]) -> Option<[f64; 4]> {
    for col in 0..4 {
        let mut pivot_row = col;
        let mut pivot_abs = a[col][col].abs();
        for row in (col + 1)..4 {
            let v = a[row][col].abs();
            if v > pivot_abs {
                pivot_abs = v;
                pivot_row = row;
            }
        }
        if pivot_abs < 1.0e-12 || !pivot_abs.is_finite() {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let diag = a[col][col];
        for row in (col + 1)..4 {
            let factor = a[row][col] / diag;
            for k in col..4 {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }
    let mut x = [0.0_f64; 4];
    for row in (0..4).rev() {
        let mut sum = b[row];
        for col in (row + 1)..4 {
            sum -= a[row][col] * x[col];
        }
        x[row] = sum / a[row][row];
        if !x[row].is_finite() {
            return None;
        }
    }
    Some(x)
}

fn pose_from_xyzyaw(x: f64, y: f64, z: f64, yaw: f64) -> Pose3d {
    let half = 0.5 * yaw;
    Pose3d {
        x,
        y,
        z,
        qx: 0.0,
        qy: 0.0,
        qz: half.sin(),
        qw: half.cos(),
    }
}

fn pose_rpy(pose: &Pose3d) -> (f64, f64, f64) {
    let r = quat_wxyz_to_rot([pose.qw, pose.qx, pose.qy, pose.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let pitch = (-r[2][0]).clamp(-1.0, 1.0).asin();
    let roll = r[2][1].atan2(r[2][2]);
    let yaw = r[1][0].atan2(r[0][0]);
    (roll, pitch, yaw)
}

fn rot_from_rpy(roll: f64, pitch: f64, yaw: f64) -> [[f64; 3]; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
}

fn compose_pose(a: &Pose3d, b: &Pose3d) -> Pose3d {
    let ra = quat_wxyz_to_rot([a.qw, a.qx, a.qy, a.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let rb = quat_wxyz_to_rot([b.qw, b.qx, b.qy, b.qz]).unwrap_or([
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]);
    let mut r = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            r[i][j] = ra[i][0] * rb[0][j] + ra[i][1] * rb[1][j] + ra[i][2] * rb[2][j];
        }
    }
    let t = [
        a.x + ra[0][0] * b.x + ra[0][1] * b.y + ra[0][2] * b.z,
        a.y + ra[1][0] * b.x + ra[1][1] * b.y + ra[1][2] * b.z,
        a.z + ra[2][0] * b.x + ra[2][1] * b.y + ra[2][2] * b.z,
    ];
    let q = quat_from_rot(&r);
    Pose3d {
        x: t[0],
        y: t[1],
        z: t[2],
        qx: q[1],
        qy: q[2],
        qz: q[3],
        qw: q[0],
    }
}

fn wrap_pi(mut angle: f64) -> f64 {
    angle = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if angle <= -PI {
        angle + 2.0 * PI
    } else {
        angle
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_map_opt_core::georef::enu_to_lla;

    fn make_fix(
        stamp_s: f64,
        origin: [f64; 3],
        enu: [f64; 3],
        fix_type: i32,
        rtcm_age_s: f64,
    ) -> GnssFixSample {
        let (lat, lon, alt) = enu_to_lla(enu, origin[0], origin[1], origin[2]);
        let v = if fix_type == FIX_TYPE_RTK_FIXED {
            0.0004
        } else {
            0.09
        };
        GnssFixSample {
            stamp_s,
            latitude: lat,
            longitude: lon,
            altitude: alt,
            fix_type,
            position_covariance: [v, 0.0, 0.0, 0.0, v, 0.0, 0.0, 0.0, v * 2.0],
            num_sat: 28,
            num_sat_used: 22,
            hdop: 0.7,
            rtcm_age_s,
        }
    }

    fn make_heading(
        stamp_s: f64,
        yaw_enu_rad: f64,
        baseline_m: f64,
        fix_type: i32,
    ) -> GnssHeadingSample {
        GnssHeadingSample {
            stamp_s,
            yaw_enu_rad,
            yaw_std_rad: 0.5_f64.to_radians(),
            heading_deg: 0.0,
            pitch_rad: 0.0,
            baseline_m,
            heading_fix_type: fix_type,
            num_sat: 24,
            num_sat_used: 20,
            rtcm_age_s: 0.5,
            valid: true,
        }
    }

    #[test]
    fn lever_arm_compensates_15_deg_pitch() {
        let pitch = 15.0_f64.to_radians();
        let body_true = [10.0, 5.0, 1.0];
        let offset = [0.0, 0.0, 0.35]; // 35 cm roof mast
        let r = rot_from_rpy(0.0, pitch, 0.0);
        let ant = [
            body_true[0] + r[0][2] * offset[2],
            body_true[1] + r[1][2] * offset[2],
            body_true[2] + r[2][2] * offset[2],
        ];
        // Uncompensated horizontal shift is 0.35 * sin(15 deg) ~= 9.06 cm.
        assert!((ant[0] - body_true[0]).abs() > 0.085);
        let recovered = compensate_lever_arm_enu(ant, 0.0, pitch, 0.0, offset);
        assert!((recovered[0] - body_true[0]).abs() < 1e-9);
        assert!((recovered[1] - body_true[1]).abs() < 1e-9);
        assert!((recovered[2] - body_true[2]).abs() < 1e-9);
    }

    #[test]
    fn um982_baseline_length_gate_rejects_multipath_cycle_slip() {
        let mut cfg = GnssFusionConfig::default();
        cfg.baseline_length_nominal_m = 0.50;
        cfg.baseline_length_tol_m = 0.04;
        let mut eng = GnssFusionEngine::new(cfg);

        // Good physical baseline (0.51 m within 0.50 +- 0.04 m) accepted.
        assert!(eng.feed_heading(&make_heading(1.0, 0.4, 0.51, FIX_TYPE_RTK_FIXED)));
        // Cycle-slip corrupted baseline (0.62 m) rejected!
        assert!(!eng.feed_heading(&make_heading(1.1, 2.1, 0.62, FIX_TYPE_RTK_FIXED)));
        assert!((eng.latest_heading.unwrap().yaw_enu_rad - 0.4).abs() < 1e-9);
    }

    #[test]
    fn sky_occlusion_detects_urban_canyon_vs_open_sky() {
        // Open sky: only low ground/curb points.
        let open_scan: Vec<ChunkPoint> = (0..120)
            .map(|i| {
                let a = (i as f32) * std::f32::consts::TAU / 120.0;
                ChunkPoint {
                    x: 10.0 * a.cos(),
                    y: 10.0 * a.sin(),
                    z: 0.5,
                    intensity: 10.0,
                }
            })
            .collect();
        assert_eq!(compute_sky_occlusion_ratio(&open_scan, 30.0), 0.0);

        // Canyon walls on left (+Y) and right (-Y) towering 12 m high at 5 m distance (> 65 deg).
        let mut canyon = open_scan;
        for i in 0..80 {
            let x = -8.0 + (i as f32) * 0.2;
            canyon.push(ChunkPoint { x, y: 5.0, z: 12.0, intensity: 20.0 });
            canyon.push(ChunkPoint { x, y: -5.0, z: 12.0, intensity: 20.0 });
        }
        let occ = compute_sky_occlusion_ratio(&canyon, 30.0);
        assert!(occ >= 0.5, "expected high canyon occlusion, got {occ}");
    }

    #[test]
    fn multipath_spike_and_tunnel_outage_require_confirmed_relock() {
        let origin = [31.3025, 121.5092, 6.0];
        let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());

        // Step 1: anchor outdoors at t=1.0
        eng.feed_heading(&make_heading(1.0, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(1.0, origin, [0.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.5));
        let u0 = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 1.0,
            odom_body: Pose3d::default(),
            current_map_odom: None,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(u0.is_some());
        let mut map_odom = u0.unwrap().map_odom;

        // Step 2: normal motion 1 m east
        let odom1 = Pose3d { x: 1.0, ..Pose3d::default() };
        eng.feed_fix(&make_fix(2.0, origin, [1.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.5));
        let u1 = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 2.0,
            odom_body: odom1,
            current_map_odom: Some(map_odom),
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(u1.is_some());
        map_odom = u1.unwrap().map_odom;

        // Step 3: 6 m multipath spike -> MUST be rejected immediately.
        let odom2 = Pose3d { x: 2.0, ..Pose3d::default() };
        eng.feed_fix(&make_fix(3.0, origin, [8.0, 4.0, 0.0], FIX_TYPE_RTK_FIXED, 0.5));
        let u_spike = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 3.0,
            odom_body: odom2,
            current_map_odom: Some(map_odom),
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(u_spike.is_none(), "6 m multipath spike must be rejected");

        // Step 4: tunnel exit after 8 s gap: first clean epoch primes relock streak (returns None),
        // second consecutive consistent epoch completes relock and increments relock_count!
        let odom_exit1 = Pose3d { x: 10.0, ..Pose3d::default() };
        eng.feed_fix(&make_fix(11.0, origin, [10.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.5));
        let u_relock1 = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 11.0,
            odom_body: odom_exit1,
            current_map_odom: Some(map_odom),
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(u_relock1.is_none(), "first post-outage epoch must await 2nd confirmation");

        let odom_exit2 = Pose3d { x: 11.0, ..Pose3d::default() };
        eng.feed_fix(&make_fix(12.0, origin, [11.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.5));
        let u_relock2 = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 12.0,
            odom_body: odom_exit2,
            current_map_odom: Some(map_odom),
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(u_relock2.is_some(), "second consistent post-outage epoch must confirm relock");
        assert_eq!(eng.health(12.0).relock_count, 1);
    }

    #[test]
    fn sliding_window_rescues_lidar_degeneracy_smoothly() {
        let origin = [31.3025, 121.5092, 6.0];
        let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());
        eng.georef = Some(MapGeoRef {
            origin_lat_deg: origin[0],
            origin_lon_deg: origin[1],
            origin_alt_m: origin[2],
            t_enu_to_map_m: [0.0, 0.0, 0.0],
            yaw_enu_to_map_rad: 0.0,
            source: "test".to_owned(),
            rms_m: 0.02,
            sample_count: 10,
            locked: true,
            ..MapGeoRef::default()
        });
        eng.georef_from_map = true;
        eng.enu_origin = Some(origin);

        // Simulate 1.2 m drifted map_odom during LiDAR geometric degeneracy on an open plaza.
        let mut map_odom = Pose3d { x: -1.2, y: 0.8, ..Pose3d::default() };
        let mut max_step_seen = 0.0_f64;
        for step in 0..12 {
            let t = 1.0 + step as f64 * 0.5;
            let true_x = step as f64 * 0.5;
            let odom_body = Pose3d { x: true_x, y: 0.0, ..Pose3d::default() };
            eng.feed_heading(&make_heading(t, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
            eng.feed_fix(&make_fix(t, origin, [true_x, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
            if let Some(upd) = eng.on_lidar_scan(&GnssScanContext {
                stamp_s: t,
                odom_body,
                current_map_odom: Some(map_odom),
                scan_body: &[],
                map_loaded: true,
                active_mapping: false,
                lidar_degenerate: true,
                map_tracking_degraded: false,
            }) {
                let step_d = (upd.map_odom.x - map_odom.x).hypot(upd.map_odom.y - map_odom.y);
                max_step_seen = max_step_seen.max(step_d);
                map_odom = upd.map_odom;
            }
        }
        // Every individual step was smoothly rate-limited <= 0.40 m, yet final residual converged < 0.08 m!
        assert!(max_step_seen <= 0.401, "step jump exceeded smooth clamp: {max_step_seen}");
        let final_err = map_odom.x.hypot(map_odom.y);
        assert!(final_err < 0.08, "expected degeneracy convergence < 8 cm, got {final_err}");
    }

    #[test]
    fn reloc_seed_and_false_lock_veto_work_on_georeferenced_map() {
        let origin = [31.3025, 121.5092, 6.0];
        let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());
        eng.georef = Some(MapGeoRef {
            origin_lat_deg: origin[0],
            origin_lon_deg: origin[1],
            origin_alt_m: origin[2],
            t_enu_to_map_m: [10.0, -5.0, 0.0],
            yaw_enu_to_map_rad: 0.5,
            source: "test".to_owned(),
            rms_m: 0.02,
            sample_count: 50,
            locked: true,
            ..MapGeoRef::default()
        });
        eng.georef_from_map = true;
        eng.enu_origin = Some(origin);

        let body_enu = [20.0, 15.0, 0.2];
        let true_map = eng.georef.as_ref().unwrap().enu_to_map_point(body_enu);
        eng.feed_heading(&make_heading(5.0, 0.3, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(5.0, origin, body_enu, FIX_TYPE_RTK_FIXED, 0.4));
        eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 5.0,
            odom_body: Pose3d::default(),
            current_map_odom: None,
            scan_body: &[],
            map_loaded: true,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });

        let seed = eng.reloc_seed(5.1, &Pose3d::default()).expect("expected reloc seed");
        assert!(seed.has_fixed_heading);
        assert!((seed.map_body.x - true_map[0]).abs() < 1e-4);
        assert!((seed.map_body.y - true_map[1]).abs() < 1e-4);
        assert!((pose_rpy(&seed.map_body).2 - 0.8).abs() < 1e-4);

        // Candidate close to RTK passes veto; 12 m false-corridor lock is vetoed!
        let good_cand = Pose3d { x: true_map[0] + 0.3, y: true_map[1] - 0.2, ..Pose3d::default() };
        assert!(eng.veto_false_reloc(&good_cand, 5.2).is_none());

        let bad_cand = Pose3d { x: true_map[0] + 12.0, y: true_map[1], ..Pose3d::default() };
        let veto = eng.veto_false_reloc(&bad_cand, 5.2);
        assert!(veto.is_some(), "12 m false corridor lock must be vetoed");
    }

    #[test]
    fn indoor_ceiling_blocks_window_multipath_fixed_and_recovers_outdoors() {
        let origin = [31.3025, 121.5092, 6.0];
        let mut eng = GnssFusionEngine::new(GnssFusionConfig::default());

        // Indoor ceiling at z = 3.0 m directly above the robot (4 quadrants covered).
        let mut indoor_scan = Vec::new();
        for ix in -4..=4 {
            for iy in -4..=4 {
                indoor_scan.push(ChunkPoint {
                    x: ix as f32 * 0.6,
                    y: iy as f32 * 0.6,
                    z: 3.0,
                    intensity: 10.0,
                });
            }
        }
        assert!(detect_indoor_ceiling(&indoor_scan));

        // Open street canyon (tall walls at y = +-5.5 m, open sky overhead) must NOT trigger ceiling.
        let mut street_canyon = Vec::new();
        for i in -10..=10 {
            for iz in 1..=8 {
                let x = i as f32 * 0.5;
                let z = iz as f32 * 1.2;
                street_canyon.push(ChunkPoint { x, y: 5.5, z, intensity: 10.0 });
                street_canyon.push(ChunkPoint { x, y: -5.5, z, intensity: 10.0 });
            }
        }
        assert!(!detect_indoor_ceiling(&street_canyon));

        // Window-side false RTK_FIXED indoors must be blocked: no georef lock, no priors, no TF.
        eng.feed_heading(&make_heading(1.0, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(1.0, origin, [0.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
        let u_in = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 1.0,
            odom_body: Pose3d::default(),
            current_map_odom: None,
            scan_body: &indoor_scan,
            map_loaded: false,
            active_mapping: true,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(u_in.is_none());
        assert!(eng.is_indoor_occluded());
        assert!(eng.georef().is_none(), "indoor ceiling must block georef lock");
        assert_eq!(eng.recorded_observation_count(), 0);

        // Exiting outdoors requires 2 consecutive open-sky verified RTK_FIXED epochs to engage.
        eng.feed_heading(&make_heading(2.0, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(2.0, origin, [1.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
        let _ = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 2.0,
            odom_body: Pose3d { x: 1.0, ..Pose3d::default() },
            current_map_odom: None,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(eng.georef().is_none(), "1st outdoor epoch after indoor must wait confirmation");

        eng.feed_heading(&make_heading(3.0, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(3.0, origin, [2.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
        let u_out2 = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 3.0,
            odom_body: Pose3d { x: 2.0, ..Pose3d::default() },
            current_map_odom: None,
            scan_body: &[],
            map_loaded: false,
            active_mapping: false,
            lidar_degenerate: false,
            map_tracking_degraded: false,
        });
        assert!(!eng.is_indoor_occluded());
        assert!(eng.georef().is_some(), "2nd open-sky epoch must lock georef");
        assert!(u_out2.is_some());
    }

    // Active mapping on a degenerate scan must neither hijack map_odom_tf nor record a bad observation.
    #[test]
    fn mapping_degenerate_no_hijack() {
        let mut cfg = GnssFusionConfig::default();
        cfg.enabled = true;
        cfg.indoor_ceiling_guard = false;
        let mut eng = GnssFusionEngine::new(cfg);
        let origin = [31.23, 121.47, 10.0];

        eng.feed_heading(&make_heading(1.0, 0.0, 0.50, FIX_TYPE_RTK_FIXED));
        eng.feed_fix(&make_fix(1.0, origin, [0.0, 0.0, 0.0], FIX_TYPE_RTK_FIXED, 0.4));
        let u = eng.on_lidar_scan(&GnssScanContext {
            stamp_s: 1.0,
            odom_body: Pose3d::default(),
            current_map_odom: None,
            scan_body: &[],
            map_loaded: false,
            active_mapping: true,
            lidar_degenerate: true,
            map_tracking_degraded: true,
        });
        assert!(u.is_none(), "active mapping must not overwrite map_odom_tf on degenerate scan");
        assert_eq!(
            eng.recorded_observation_count(),
            0,
            "degenerate mapping scan must not record a GNSS prior"
        );
    }

    // Multi-hour GNSS runs must thin evenly instead of silently dropping observations after cap.
    #[test]
    fn long_run_gnss_thins_evenly() {
        let mut eng = GnssFusionEngine::default();
        let cap = 20usize;
        for i in 0..85usize {
            eng.push_recorded_obs_capped(
                RecordedGnssObservation {
                    stamp_s: i as f64,
                    enu_pos: [i as f64, 0.0, 0.0],
                    pos_std_m: 0.02,
                    enu_yaw_rad: None,
                    yaw_std_rad: 1.0,
                    fix_type: FIX_TYPE_RTK_FIXED,
                },
                None,
                cap,
            );
        }
        assert!(eng.recorded_obs.len() <= cap);
        assert_eq!(eng.recorded_obs.len(), eng.recorded_raw_lever.len());
        assert_eq!(eng.recorded_obs.first().unwrap().stamp_s, 0.0);
        assert!(
            eng.recorded_obs.last().unwrap().stamp_s >= 80.0,
            "expected tail coverage >=80s, got {}",
            eng.recorded_obs.last().unwrap().stamp_s
        );
        assert!(eng.recorded_stride >= 4);
    }
}
