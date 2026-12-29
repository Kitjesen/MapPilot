//! Offline MCAP v0 dataset exporter (`lingtu_dds_player --export`).
//!
//! Decodes native CDR1 messages from `sensors.mcap` into standard external formats:
//! - Binary PCD v0.7 frames (`lidar/*.pcd` + `lidar_index.csv`)
//! - `imu.csv`, `gnss.csv`, `gnss_heading.csv`, `gnss_status.csv`
//! - Standard TUM trajectories (`traj_slam_tum.txt`, `traj_gnss_tum.txt`, `traj_driver_tum.txt`)
//! - `export_manifest.json` summary.

use std::collections::HashMap;
use std::fs::{self, File};
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};

use lingtu_recording_core_rs::mcap::read_mcap_file;
use lingtu_recording_core_rs::mcap_session::MCAP_PROFILE;
use lingtu_zenoh_bus::generated::messages as msg;
use lingtu_zenoh_bus::generated::topics::TopicContract;
use lingtu_zenoh_bus::CdrDecode;

use crate::{find_topic_contract, json_escape};

#[derive(Clone, Debug, Default)]
pub struct ExportOptions {
    pub input: PathBuf,
    pub output_dir: PathBuf,
    pub start_s: Option<f64>,
    pub end_s: Option<f64>,
    pub cloud_topic: String,
    pub pose_topic: String,
}

#[derive(Clone, Debug, Default)]
pub struct ExportSummary {
    pub input_path: PathBuf,
    pub output_dir: PathBuf,
    pub cloud_topic: Option<String>,
    pub imu_topic: Option<String>,
    pub pose_topic: Option<String>,
    pub lidar_frames: u64,
    pub lidar_points: u64,
    pub imu_samples: u64,
    pub gnss_fix_samples: u64,
    pub gnss_heading_samples: u64,
    pub gnss_status_samples: u64,
    pub slam_poses: u64,
    pub gnss_poses: u64,
    pub driver_poses: u64,
}

impl ExportSummary {
    pub fn to_json(&self) -> String {
        let opt_str = |v: &Option<String>| match v {
            Some(s) => json_escape(s),
            None => "null".to_owned(),
        };
        format!(
            concat!(
                "{{\"version\":1,\"ok\":true,",
                "\"input\":{},\"output_dir\":{},",
                "\"cloud_topic\":{},\"imu_topic\":{},\"pose_topic\":{},",
                "\"lidar_frames\":{},\"lidar_points\":{},",
                "\"imu_samples\":{},\"gnss_fix_samples\":{},",
                "\"gnss_heading_samples\":{},\"gnss_status_samples\":{},",
                "\"slam_poses\":{},\"gnss_poses\":{},\"driver_poses\":{}}}"
            ),
            json_escape(&self.input_path.display().to_string()),
            json_escape(&self.output_dir.display().to_string()),
            opt_str(&self.cloud_topic),
            opt_str(&self.imu_topic),
            opt_str(&self.pose_topic),
            self.lidar_frames,
            self.lidar_points,
            self.imu_samples,
            self.gnss_fix_samples,
            self.gnss_heading_samples,
            self.gnss_status_samples,
            self.slam_poses,
            self.gnss_poses,
            self.driver_poses,
        )
    }
}

#[inline]
fn header_stamp_ns(header: &msg::Header, publish_time: u64, log_time: u64) -> u64 {
    if header.stamp.sec > 0 || header.stamp.nanosec > 0 {
        (header.stamp.sec.max(0) as u64)
            .saturating_mul(1_000_000_000)
            .saturating_add(u64::from(header.stamp.nanosec))
    } else if publish_time > 0 {
        publish_time
    } else {
        log_time
    }
}

fn create_writer(path: &Path, header_line: &str) -> Result<BufWriter<File>, String> {
    let file = File::create(path)
        .map_err(|e| format!("failed to create {}: {e}", path.display()))?;
    let mut w = BufWriter::with_capacity(64 * 1024, file);
    if !header_line.is_empty() {
        writeln!(w, "{header_line}")
            .map_err(|e| format!("failed to write header to {}: {e}", path.display()))?;
    }
    Ok(w)
}

fn write_livox_pcd(path: &Path, frame: &msg::LivoxFrame) -> Result<u64, String> {
    let mut valid_count = 0usize;
    for p in &frame.points {
        if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
            valid_count += 1;
        }
    }
    let file = File::create(path)
        .map_err(|e| format!("failed to create {}: {e}", path.display()))?;
    let mut w = BufWriter::with_capacity(64 * 1024, file);
    write!(
        w,
        concat!(
            "# .PCD v0.7 - Point Cloud Data file format\n",
            "VERSION 0.7\n",
            "FIELDS x y z intensity offset_time tag line\n",
            "SIZE 4 4 4 4 4 1 1\n",
            "TYPE F F F F U U U\n",
            "COUNT 1 1 1 1 1 1 1\n",
            "WIDTH {n}\n",
            "HEIGHT 1\n",
            "VIEWPOINT 0 0 0 1 0 0 0\n",
            "POINTS {n}\n",
            "DATA binary\n",
        ),
        n = valid_count
    )
    .map_err(|e| format!("failed to write PCD header {}: {e}", path.display()))?;

    let mut rec = [0u8; 22];
    for p in &frame.points {
        if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
            continue;
        }
        rec[0..4].copy_from_slice(&p.x.to_le_bytes());
        rec[4..8].copy_from_slice(&p.y.to_le_bytes());
        rec[8..12].copy_from_slice(&p.z.to_le_bytes());
        rec[12..16].copy_from_slice(&f32::from(p.reflectivity).to_le_bytes());
        rec[16..20].copy_from_slice(&p.offset_time.to_le_bytes());
        rec[20] = p.tag;
        rec[21] = p.line;
        w.write_all(&rec)
            .map_err(|e| format!("failed to write PCD body {}: {e}", path.display()))?;
    }
    w.flush()
        .map_err(|e| format!("failed to flush {}: {e}", path.display()))?;
    Ok(valid_count as u64)
}

fn read_pc2_scalar(data: &[u8], offset: usize, datatype: u8, big_endian: bool) -> Option<f32> {
    match datatype {
        // FLOAT32 (7)
        7 => {
            let b: [u8; 4] = data.get(offset..offset + 4)?.try_into().ok()?;
            Some(if big_endian { f32::from_be_bytes(b) } else { f32::from_le_bytes(b) })
        }
        // FLOAT64 (8)
        8 => {
            let b: [u8; 8] = data.get(offset..offset + 8)?.try_into().ok()?;
            Some((if big_endian { f64::from_be_bytes(b) } else { f64::from_le_bytes(b) }) as f32)
        }
        // UINT8 (2)
        2 => data.get(offset).map(|&v| f32::from(v)),
        // UINT16 (4)
        4 => {
            let b: [u8; 2] = data.get(offset..offset + 2)?.try_into().ok()?;
            Some(f32::from(if big_endian { u16::from_be_bytes(b) } else { u16::from_le_bytes(b) }))
        }
        _ => None,
    }
}

fn write_pc2_pcd(path: &Path, cloud: &msg::PointCloud2) -> Result<u64, String> {
    let find_field = |names: &[&str]| -> Option<(usize, u8)> {
        cloud
            .fields
            .iter()
            .find(|f| f.count == 1 && names.contains(&f.name.as_str()))
            .map(|f| (f.offset as usize, f.datatype))
    };
    let (xo, xt) = find_field(&["x"]).ok_or("PointCloud2 missing x field")?;
    let (yo, yt) = find_field(&["y"]).ok_or("PointCloud2 missing y field")?;
    let (zo, zt) = find_field(&["z"]).ok_or("PointCloud2 missing z field")?;
    let intensity_f = find_field(&["intensity", "reflectivity"]);

    let (width, height) = (u64::from(cloud.width), u64::from(cloud.height));
    let (point_step, row_step) = (u64::from(cloud.point_step), u64::from(cloud.row_step));
    if point_step == 0
        || width.saturating_mul(point_step) > row_step
        || row_step.saturating_mul(height) > cloud.data.len() as u64
    {
        return Err("PointCloud2 row layout is incomplete".into());
    }

    let total = (width * height) as usize;
    let mut pts: Vec<[f32; 4]> = Vec::with_capacity(total);
    for row in 0..height {
        let row_base = (row * row_step) as usize;
        for col in 0..width {
            let base = row_base + (col * point_step) as usize;
            let (Some(x), Some(y), Some(z)) = (
                read_pc2_scalar(&cloud.data, base + xo, xt, cloud.is_bigendian),
                read_pc2_scalar(&cloud.data, base + yo, yt, cloud.is_bigendian),
                read_pc2_scalar(&cloud.data, base + zo, zt, cloud.is_bigendian),
            ) else {
                continue;
            };
            if !(x.is_finite() && y.is_finite() && z.is_finite()) {
                continue;
            }
            let inten = intensity_f
                .and_then(|(io, it)| read_pc2_scalar(&cloud.data, base + io, it, cloud.is_bigendian))
                .filter(|v| v.is_finite())
                .unwrap_or(0.0);
            pts.push([x, y, z, inten]);
        }
    }

    let file = File::create(path)
        .map_err(|e| format!("failed to create {}: {e}", path.display()))?;
    let mut w = BufWriter::with_capacity(64 * 1024, file);
    write!(
        w,
        concat!(
            "# .PCD v0.7 - Point Cloud Data file format\n",
            "VERSION 0.7\n",
            "FIELDS x y z intensity\n",
            "SIZE 4 4 4 4\n",
            "TYPE F F F F\n",
            "COUNT 1 1 1 1\n",
            "WIDTH {n}\n",
            "HEIGHT 1\n",
            "VIEWPOINT 0 0 0 1 0 0 0\n",
            "POINTS {n}\n",
            "DATA binary\n",
        ),
        n = pts.len()
    )
    .map_err(|e| format!("failed to write PCD header {}: {e}", path.display()))?;
    let mut rec = [0u8; 16];
    for p in &pts {
        rec[0..4].copy_from_slice(&p[0].to_le_bytes());
        rec[4..8].copy_from_slice(&p[1].to_le_bytes());
        rec[8..12].copy_from_slice(&p[2].to_le_bytes());
        rec[12..16].copy_from_slice(&p[3].to_le_bytes());
        w.write_all(&rec)
            .map_err(|e| format!("failed to write PCD body {}: {e}", path.display()))?;
    }
    w.flush()
        .map_err(|e| format!("failed to flush {}: {e}", path.display()))?;
    Ok(pts.len() as u64)
}

fn write_tum_pose(
    writer: &mut BufWriter<File>,
    stamp_ns: u64,
    odom: &msg::Odometry,
) -> Result<bool, String> {
    let p = &odom.pose.pose.position;
    let q = &odom.pose.pose.orientation;
    if !(p.x.is_finite()
        && p.y.is_finite()
        && p.z.is_finite()
        && q.x.is_finite()
        && q.y.is_finite()
        && q.z.is_finite()
        && q.w.is_finite())
    {
        return Ok(false);
    }
    let ts_s = (stamp_ns as f64) * 1e-9;
    writeln!(
        writer,
        "{ts_s:.9} {:.6} {:.6} {:.6} {:.9} {:.9} {:.9} {:.9}",
        p.x, p.y, p.z, q.x, q.y, q.z, q.w
    )
    .map_err(|e| format!("failed to write TUM pose: {e}"))?;
    Ok(true)
}

fn select_channel_topic(
    present: &HashMap<u16, &'static TopicContract>,
    explicit: &str,
    fallbacks: &[&'static str],
    allowed_idl: &[&str],
) -> Result<Option<&'static str>, String> {
    if !explicit.is_empty() {
        let c = find_topic_contract(explicit)
            .ok_or_else(|| format!("unknown topic in catalog: {explicit}"))?;
        if !allowed_idl.contains(&c.idl_type) {
            return Err(format!(
                "topic {} has unsupported IDL type {} for this stream",
                c.topic, c.idl_type
            ));
        }
        if present.values().any(|p| p.topic == c.topic) {
            return Ok(Some(c.topic));
        }
        return Err(format!("topic {} is not present in MCAP", c.topic));
    }
    for &cand in fallbacks {
        if present.values().any(|p| p.topic == cand) {
            return Ok(Some(cand));
        }
    }
    Ok(None)
}

pub fn export_mcap(options: &ExportOptions) -> Result<ExportSummary, String> {
    if options.output_dir.as_os_str().is_empty() {
        return Err("--output-dir is required for --export".into());
    }
    if let Some(s) = options.start_s {
        if !s.is_finite() || s < 0.0 {
            return Err("--start must be finite and non-negative".into());
        }
    }
    if let Some(e) = options.end_s {
        if !e.is_finite() || e < 0.0 {
            return Err("--end must be finite and non-negative".into());
        }
    }
    if let (Some(s), Some(e)) = (options.start_s, options.end_s) {
        if e < s {
            return Err("--end must be greater than or equal to --start".into());
        }
    }

    let mut parsed = read_mcap_file(&options.input)?;
    if parsed.header.profile != MCAP_PROFILE {
        return Err(format!(
            "unexpected MCAP profile '{}' (expected '{MCAP_PROFILE}')",
            parsed.header.profile
        ));
    }
    parsed.messages.sort_by_key(|m| m.log_time);

    let mut ch_contracts: HashMap<u16, &'static TopicContract> = HashMap::new();
    for (&id, ch) in &parsed.channels {
        if ch.message_encoding == "cdr" {
            if let Some(c) = find_topic_contract(&ch.topic) {
                ch_contracts.insert(id, c);
            }
        }
    }

    let cloud_topic = select_channel_topic(
        &ch_contracts,
        &options.cloud_topic,
        &["/lidar/raw_frame", "/slam/registered_cloud"],
        &["lingtu.dds.LivoxFrame", "lingtu.dds.PointCloud2"],
    )?;
    let imu_topic = select_channel_topic(
        &ch_contracts,
        "",
        &["/imu/raw", "/imu/body"],
        &["lingtu.dds.Imu"],
    )?;
    let slam_pose_topic = select_channel_topic(
        &ch_contracts,
        &options.pose_topic,
        &["/slam/odometry"],
        &["lingtu.dds.Odometry"],
    )?;

    fs::create_dir_all(&options.output_dir).map_err(|e| {
        format!(
            "failed to create export directory {}: {e}",
            options.output_dir.display()
        )
    })?;

    let t0 = parsed.messages.first().map_or(0, |m| m.log_time);
    let min_ns = options
        .start_s
        .map_or(0, |s| t0.saturating_add((s * 1e9).round() as u64));
    let max_ns = options
        .end_s
        .map_or(u64::MAX, |e| t0.saturating_add((e * 1e9).round() as u64));

    let mut summary = ExportSummary {
        input_path: options.input.clone(),
        output_dir: options.output_dir.clone(),
        cloud_topic: cloud_topic.map(str::to_owned),
        imu_topic: imu_topic.map(str::to_owned),
        pose_topic: slam_pose_topic.map(str::to_owned),
        ..ExportSummary::default()
    };

    let lidar_dir = options.output_dir.join("lidar");
    let mut lidar_idx_w: Option<BufWriter<File>> = None;
    let mut imu_w: Option<BufWriter<File>> = None;
    let mut gnss_fix_w: Option<BufWriter<File>> = None;
    let mut gnss_hdg_w: Option<BufWriter<File>> = None;
    let mut gnss_st_w: Option<BufWriter<File>> = None;
    let mut slam_tum_w: Option<BufWriter<File>> = None;
    let mut gnss_tum_w: Option<BufWriter<File>> = None;
    let mut drv_tum_w: Option<BufWriter<File>> = None;

    for m in &parsed.messages {
        if m.log_time < min_ns || m.log_time > max_ns {
            continue;
        }
        let Some(&contract) = ch_contracts.get(&m.channel_id) else {
            continue;
        };

        if Some(contract.topic) == cloud_topic {
            if lidar_idx_w.is_none() {
                fs::create_dir_all(&lidar_dir).map_err(|e| {
                    format!("failed to create {}: {e}", lidar_dir.display())
                })?;
                lidar_idx_w = Some(create_writer(
                    &options.output_dir.join("lidar_index.csv"),
                    "index,log_time_ns,stamp_ns,timebase_ns,frame_id,point_count,file",
                )?);
            }
            let frame_idx = summary.lidar_frames;
            let (stamp_ns, timebase_ns, frame_id, pcd_name, pts) = match contract.idl_type {
                "lingtu.dds.LivoxFrame" => {
                    let frame = msg::LivoxFrame::decode_cdr(&m.data)
                        .map_err(|e| format!("LivoxFrame decode failed: {e}"))?;
                    let ts = header_stamp_ns(&frame.header, m.publish_time, m.log_time);
                    let name = format!("{frame_idx:06}_{ts}.pcd");
                    let n = write_livox_pcd(&lidar_dir.join(&name), &frame)?;
                    (ts, frame.timebase, frame.header.frame_id, name, n)
                }
                "lingtu.dds.PointCloud2" => {
                    let cloud = msg::PointCloud2::decode_cdr(&m.data)
                        .map_err(|e| format!("PointCloud2 decode failed: {e}"))?;
                    let ts = header_stamp_ns(&cloud.header, m.publish_time, m.log_time);
                    let name = format!("{frame_idx:06}_{ts}.pcd");
                    let n = write_pc2_pcd(&lidar_dir.join(&name), &cloud)?;
                    (ts, 0u64, cloud.header.frame_id, name, n)
                }
                other => return Err(format!("unsupported cloud IDL type: {other}")),
            };
            if let Some(w) = lidar_idx_w.as_mut() {
                writeln!(
                    w,
                    "{frame_idx},{},{stamp_ns},{timebase_ns},{},{pts},lidar/{pcd_name}",
                    m.log_time,
                    frame_id.replace(',', "_")
                )
                .map_err(|e| format!("failed to write lidar_index.csv: {e}"))?;
            }
            summary.lidar_frames += 1;
            summary.lidar_points += pts;
            continue;
        }

        if Some(contract.topic) == imu_topic {
            let s = msg::Imu::decode_cdr(&m.data)
                .map_err(|e| format!("Imu decode failed: {e}"))?;
            let ts = header_stamp_ns(&s.header, m.publish_time, m.log_time);
            let w = match imu_w.as_mut() {
                Some(w) => w,
                None => imu_w.insert(create_writer(
                    &options.output_dir.join("imu.csv"),
                    "timestamp_s,log_time_ns,stamp_ns,gx_rad_s,gy_rad_s,gz_rad_s,ax_m_s2,ay_m_s2,az_m_s2,qx,qy,qz,qw",
                )?),
            };
            let ts_s = (ts as f64) * 1e-9;
            writeln!(
                w,
                "{ts_s:.9},{},{ts},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9},{:.9}",
                m.log_time,
                s.angular_velocity.x,
                s.angular_velocity.y,
                s.angular_velocity.z,
                s.linear_acceleration.x,
                s.linear_acceleration.y,
                s.linear_acceleration.z,
                s.orientation.x,
                s.orientation.y,
                s.orientation.z,
                s.orientation.w,
            )
            .map_err(|e| format!("failed to write imu.csv: {e}"))?;
            summary.imu_samples += 1;
            continue;
        }

        match contract.topic {
            "/gnss/fix" => {
                let s = msg::GnssFix::decode_cdr(&m.data)
                    .map_err(|e| format!("GnssFix decode failed: {e}"))?;
                let ts = header_stamp_ns(&s.header, m.publish_time, m.log_time);
                let w = match gnss_fix_w.as_mut() {
                    Some(w) => w,
                    None => gnss_fix_w.insert(create_writer(
                        &options.output_dir.join("gnss.csv"),
                        "timestamp_s,log_time_ns,stamp_ns,lat_deg,lon_deg,alt_m,fix_type,num_sat,num_sat_used,hdop,rtcm_age_s,cov_xx,cov_yy,cov_zz",
                    )?),
                };
                let ts_s = (ts as f64) * 1e-9;
                writeln!(
                    w,
                    "{ts_s:.9},{},{ts},{:.9},{:.9},{:.4},{},{},{},{:.4},{:.4},{:.6},{:.6},{:.6}",
                    m.log_time,
                    s.latitude,
                    s.longitude,
                    s.altitude,
                    s.fix_type,
                    s.num_sat,
                    s.num_sat_used,
                    s.hdop,
                    s.rtcm_age_s,
                    s.position_covariance[0],
                    s.position_covariance[4],
                    s.position_covariance[8],
                )
                .map_err(|e| format!("failed to write gnss.csv: {e}"))?;
                summary.gnss_fix_samples += 1;
            }
            "/gnss/heading" => {
                let s = msg::GnssHeading::decode_cdr(&m.data)
                    .map_err(|e| format!("GnssHeading decode failed: {e}"))?;
                let ts = header_stamp_ns(&s.header, m.publish_time, m.log_time);
                let w = match gnss_hdg_w.as_mut() {
                    Some(w) => w,
                    None => gnss_hdg_w.insert(create_writer(
                        &options.output_dir.join("gnss_heading.csv"),
                        "timestamp_s,log_time_ns,stamp_ns,yaw_enu_rad,yaw_std_rad,heading_deg,pitch_rad,baseline_m,heading_fix_type,num_sat,num_sat_used,rtcm_age_s,valid",
                    )?),
                };
                let ts_s = (ts as f64) * 1e-9;
                writeln!(
                    w,
                    "{ts_s:.9},{},{ts},{:.9},{:.9},{:.6},{:.9},{:.4},{},{},{},{:.4},{}",
                    m.log_time,
                    s.yaw_enu_rad,
                    s.yaw_std_rad,
                    s.heading_deg,
                    s.pitch_rad,
                    s.baseline_m,
                    s.heading_fix_type,
                    s.num_sat,
                    s.num_sat_used,
                    s.rtcm_age_s,
                    u8::from(s.valid),
                )
                .map_err(|e| format!("failed to write gnss_heading.csv: {e}"))?;
                summary.gnss_heading_samples += 1;
            }
            "/gnss/status" => {
                let s = msg::GnssStatus::decode_cdr(&m.data)
                    .map_err(|e| format!("GnssStatus decode failed: {e}"))?;
                let ts = header_stamp_ns(&s.header, m.publish_time, m.log_time);
                let w = match gnss_st_w.as_mut() {
                    Some(w) => w,
                    None => gnss_st_w.insert(create_writer(
                        &options.output_dir.join("gnss_status.csv"),
                        "timestamp_s,log_time_ns,stamp_ns,fix_type,link_ok,rtk,num_sat,num_sat_used,hdop,rtcm_age_s",
                    )?),
                };
                let ts_s = (ts as f64) * 1e-9;
                writeln!(
                    w,
                    "{ts_s:.9},{},{ts},{},{},{},{},{},{:.4},{:.4}",
                    m.log_time,
                    s.fix_type,
                    u8::from(s.link_ok),
                    u8::from(s.rtk),
                    s.num_sat,
                    s.num_sat_used,
                    s.hdop,
                    s.rtcm_age_s,
                )
                .map_err(|e| format!("failed to write gnss_status.csv: {e}"))?;
                summary.gnss_status_samples += 1;
            }
            _ if contract.idl_type == "lingtu.dds.Odometry" => {
                let want_gnss = contract.topic == "/gnss/odom";
                let want_drv = contract.topic == "/driver/odometry";
                let want_slam = Some(contract.topic) == slam_pose_topic;
                if want_gnss || want_drv || want_slam {
                    let s = msg::Odometry::decode_cdr(&m.data)
                        .map_err(|e| format!("Odometry decode failed on {}: {e}", contract.topic))?;
                    let ts = header_stamp_ns(&s.header, m.publish_time, m.log_time);
                    if want_gnss {
                        let w = match gnss_tum_w.as_mut() {
                            Some(w) => w,
                            None => gnss_tum_w.insert(create_writer(
                                &options.output_dir.join("traj_gnss_tum.txt"),
                                "",
                            )?),
                        };
                        if write_tum_pose(w, ts, &s)? {
                            summary.gnss_poses += 1;
                        }
                    }
                    if want_drv {
                        let w = match drv_tum_w.as_mut() {
                            Some(w) => w,
                            None => drv_tum_w.insert(create_writer(
                                &options.output_dir.join("traj_driver_tum.txt"),
                                "",
                            )?),
                        };
                        if write_tum_pose(w, ts, &s)? {
                            summary.driver_poses += 1;
                        }
                    }
                    if want_slam {
                        let w = match slam_tum_w.as_mut() {
                            Some(w) => w,
                            None => slam_tum_w.insert(create_writer(
                                &options.output_dir.join("traj_slam_tum.txt"),
                                "",
                            )?),
                        };
                        if write_tum_pose(w, ts, &s)? {
                            summary.slam_poses += 1;
                        }
                    }
                }
            }
            _ => {}
        }
    }

    for w in [
        &mut lidar_idx_w,
        &mut imu_w,
        &mut gnss_fix_w,
        &mut gnss_hdg_w,
        &mut gnss_st_w,
        &mut slam_tum_w,
        &mut gnss_tum_w,
        &mut drv_tum_w,
    ] {
        if let Some(writer) = w.as_mut() {
            writer
                .flush()
                .map_err(|e| format!("failed to flush export output: {e}"))?;
        }
    }

    let manifest_path = options.output_dir.join("export_manifest.json");
    fs::write(&manifest_path, format!("{}\n", summary.to_json()))
        .map_err(|e| format!("failed to write {}: {e}", manifest_path.display()))?;

    Ok(summary)
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_recording_core_rs::mcap_session::{ChannelDefinition, McapSessionWriter};
    use lingtu_recording_core_rs::recording_core::RecordedMessage;
    use lingtu_zenoh_bus::CdrEncode;

    fn make_channel(topic: &str) -> ChannelDefinition {
        let c = find_topic_contract(topic).expect(topic);
        ChannelDefinition {
            canonical_topic: c.topic.to_owned(),
            wire_topic: c.wire_key.to_owned(),
            idl_type: c.idl_type.to_owned(),
            qos_profile: format!("{:?}", c.qos),
        }
    }

    fn temp_dir(tag: &str) -> PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos())
            .unwrap_or(0);
        let dir = std::env::temp_dir().join(format!(
            "lt_export_{tag}_{}_{}",
            std::process::id(),
            nanos
        ));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    // Export LivoxFrame (filtering 1 NaN point), IMU, GNSS fix/heading/status, and
    // SLAM + GNSS odometry into binary PCD v0.7, CSVs, TUM files, and manifest JSON.
    #[test]
    fn export_livox_imu_gnss_and_tum() {
        let root = temp_dir("livox");
        let mcap_path = root.join("sensors.mcap");
        let out_dir = root.join("dataset");

        let topics = [
            "/lidar/raw_frame",
            "/imu/raw",
            "/gnss/fix",
            "/gnss/heading",
            "/gnss/status",
            "/slam/odometry",
            "/gnss/odom",
        ];
        let channels: Vec<ChannelDefinition> = topics.iter().map(|t| make_channel(t)).collect();
        let idl = "module lingtu { module dds {}; };".to_owned();

        let livox = msg::LivoxFrame {
            header: msg::Header {
                stamp: msg::Time { sec: 1_700_000_000, nanosec: 100_000_000 },
                frame_id: "livox_frame".into(),
            },
            timebase: 1_700_000_000_100_000_000,
            points: vec![
                msg::LivoxPoint {
                    offset_time: 1000,
                    x: 1.5,
                    y: -2.0,
                    z: 0.5,
                    reflectivity: 120,
                    tag: 16,
                    line: 2,
                },
                msg::LivoxPoint {
                    offset_time: 2000,
                    x: f32::NAN,
                    y: 0.0,
                    z: 0.0,
                    reflectivity: 0,
                    tag: 0,
                    line: 0,
                },
                msg::LivoxPoint {
                    offset_time: 3000,
                    x: 3.0,
                    y: 4.0,
                    z: -0.25,
                    reflectivity: 200,
                    tag: 0,
                    line: 3,
                },
            ],
            ..Default::default()
        }
        .encode_cdr();

        let imu = msg::Imu {
            header: msg::Header {
                stamp: msg::Time { sec: 1_700_000_000, nanosec: 105_000_000 },
                frame_id: "imu_link".into(),
            },
            angular_velocity: msg::Vector3 { x: 0.01, y: -0.02, z: 0.03 },
            linear_acceleration: msg::Vector3 { x: 0.1, y: 0.2, z: 9.81 },
            orientation: msg::Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
            ..Default::default()
        }
        .encode_cdr();

        let fix = msg::GnssFix {
            header: msg::Header {
                stamp: msg::Time { sec: 1_700_000_000, nanosec: 200_000_000 },
                frame_id: "gnss_link".into(),
            },
            latitude: 31.230416,
            longitude: 121.473701,
            altitude: 14.25,
            fix_type: 4,
            num_sat: 26,
            num_sat_used: 20,
            hdop: 0.65,
            rtcm_age_s: 0.3,
            position_covariance: [0.02, 0.0, 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.05],
            ..Default::default()
        }
        .encode_cdr();

        let heading = msg::GnssHeading {
            header: msg::Header {
                stamp: msg::Time { sec: 1_700_000_000, nanosec: 200_000_000 },
                frame_id: "gnss_link".into(),
            },
            yaw_enu_rad: 1.570796,
            yaw_std_rad: 0.01,
            heading_deg: 0.0,
            pitch_rad: 0.02,
            baseline_m: 0.48,
            heading_fix_type: 4,
            num_sat: 22,
            num_sat_used: 18,
            rtcm_age_s: 0.3,
            valid: true,
        }
        .encode_cdr();

        let status = msg::GnssStatus {
            header: msg::Header {
                stamp: msg::Time { sec: 1_700_000_000, nanosec: 200_000_000 },
                frame_id: "gnss_link".into(),
            },
            device: "/dev/ttyUSB0".into(),
            fix_type: 4,
            link_ok: true,
            rtk: true,
            num_sat: 26,
            num_sat_used: 20,
            hdop: 0.65,
            rtcm_age_s: 0.3,
            ..Default::default()
        }
        .encode_cdr();

        let make_odom = |sec: i32, x: f64, y: f64| {
            let mut o = msg::Odometry::default();
            o.header.stamp.sec = sec;
            o.pose.pose.position.x = x;
            o.pose.pose.position.y = y;
            o.pose.pose.orientation.w = 1.0;
            o.encode_cdr()
        };

        let mut writer = McapSessionWriter::open(mcap_path.clone(), idl, channels, 64 * 1024).unwrap();
        let records = [
            ("rt/lidar/raw_frame", 1_000_000_000u64, livox),
            ("rt/imu/raw", 1_005_000_000, imu),
            ("rt/gnss/fix", 1_200_000_000, fix),
            ("rt/gnss/heading", 1_200_000_000, heading),
            ("rt/gnss/status", 1_200_000_000, status),
            ("rt/slam/odometry", 1_250_000_000, make_odom(1_700_000_000, 1.25, -0.5)),
            ("rt/gnss/odom", 1_260_000_000, make_odom(1_700_000_000, 1.30, -0.45)),
        ];
        for (i, (wire, ts, payload)) in records.into_iter().enumerate() {
            writer
                .write(&RecordedMessage {
                    wire_topic: wire.to_owned(),
                    log_time_ns: ts,
                    publish_time_ns: ts,
                    sequence: (i + 1) as u32,
                    payload,
                })
                .unwrap();
        }
        writer.commit().unwrap();

        let summary = export_mcap(&ExportOptions {
            input: mcap_path,
            output_dir: out_dir.clone(),
            ..ExportOptions::default()
        })
        .unwrap();

        assert_eq!(summary.lidar_frames, 1);
        assert_eq!(summary.lidar_points, 2);
        assert_eq!(summary.imu_samples, 1);
        assert_eq!(summary.gnss_fix_samples, 1);
        assert_eq!(summary.gnss_heading_samples, 1);
        assert_eq!(summary.gnss_status_samples, 1);
        assert_eq!(summary.slam_poses, 1);
        assert_eq!(summary.gnss_poses, 1);
        assert_eq!(summary.driver_poses, 0);

        // Verify binary PCD v0.7 header and exact 22-byte/point payload.
        let pcd_path = out_dir.join("lidar/000000_1700000000100000000.pcd");
        let pcd_bytes = fs::read(&pcd_path).unwrap();
        let marker = b"DATA binary\n";
        let split = pcd_bytes
            .windows(marker.len())
            .position(|w| w == marker)
            .expect("DATA binary header");
        let header = std::str::from_utf8(&pcd_bytes[..split + marker.len()]).unwrap();
        assert!(header.contains("FIELDS x y z intensity offset_time tag line\n"));
        assert!(header.contains("POINTS 2\n"));
        let body = &pcd_bytes[split + marker.len()..];
        assert_eq!(body.len(), 2 * 22);
        assert_eq!(f32::from_le_bytes(body[0..4].try_into().unwrap()), 1.5);
        assert_eq!(f32::from_le_bytes(body[12..16].try_into().unwrap()), 120.0);
        assert_eq!(u32::from_le_bytes(body[16..20].try_into().unwrap()), 1000);
        assert_eq!(body[20], 16);
        assert_eq!(body[21], 2);

        // Verify CSVs, TUM trajectories, manifest, and unused files are omitted.
        assert!(fs::read_to_string(out_dir.join("imu.csv")).unwrap().contains("9.810000000"));
        assert!(fs::read_to_string(out_dir.join("gnss.csv")).unwrap().contains("31.230416000"));
        assert!(fs::read_to_string(out_dir.join("gnss_heading.csv")).unwrap().contains("0.4800"));
        assert!(fs::read_to_string(out_dir.join("gnss_status.csv")).unwrap().contains(",4,1,1,26,20,"));
        assert!(fs::read_to_string(out_dir.join("traj_slam_tum.txt")).unwrap().contains("1.250000 -0.500000"));
        assert!(fs::read_to_string(out_dir.join("traj_gnss_tum.txt")).unwrap().contains("1.300000 -0.450000"));
        assert!(!out_dir.join("traj_driver_tum.txt").exists());
        assert!(fs::read_to_string(out_dir.join("export_manifest.json")).unwrap().contains("\"lidar_points\":2"));

        let _ = fs::remove_dir_all(&root);
    }

    // Export PointCloud2 with --start/--end windowing into 16-byte/point binary PCD.
    #[test]
    fn export_pc2_and_time_window() {
        let root = temp_dir("pc2");
        let mcap_path = root.join("sensors.mcap");
        let out_dir = root.join("dataset");
        let channels = vec![make_channel("/slam/registered_cloud")];
        let idl = "module lingtu { module dds {}; };".to_owned();

        let make_cloud = |sec: i32, x: f32, intensity: f32| {
            let mut data = Vec::with_capacity(16);
            data.extend_from_slice(&x.to_le_bytes());
            data.extend_from_slice(&2.0f32.to_le_bytes());
            data.extend_from_slice(&0.5f32.to_le_bytes());
            data.extend_from_slice(&intensity.to_le_bytes());
            msg::PointCloud2 {
                header: msg::Header {
                    stamp: msg::Time { sec, nanosec: 0 },
                    frame_id: "map".into(),
                },
                height: 1,
                width: 1,
                fields: vec![
                    msg::PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                    msg::PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                    msg::PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
                    msg::PointField { name: "intensity".into(), offset: 12, datatype: 7, count: 1 },
                ],
                is_bigendian: false,
                point_step: 16,
                row_step: 16,
                data,
                is_dense: true,
            }
            .encode_cdr()
        };

        let mut writer = McapSessionWriter::open(mcap_path.clone(), idl, channels, 64 * 1024).unwrap();
        for (idx, (ts, sec, x)) in [
            (10_000_000_000u64, 10i32, 1.0f32),
            (12_000_000_000u64, 12i32, 5.5f32),
        ]
        .into_iter()
        .enumerate()
        {
            writer
                .write(&RecordedMessage {
                    wire_topic: "rt/slam/registered_cloud".into(),
                    log_time_ns: ts,
                    publish_time_ns: ts,
                    sequence: (idx + 1) as u32,
                    payload: make_cloud(sec, x, 42.0),
                })
                .unwrap();
        }
        writer.commit().unwrap();

        let summary = export_mcap(&ExportOptions {
            input: mcap_path,
            output_dir: out_dir.clone(),
            start_s: Some(1.0),
            end_s: Some(3.0),
            ..ExportOptions::default()
        })
        .unwrap();

        assert_eq!(summary.lidar_frames, 1);
        assert_eq!(summary.lidar_points, 1);
        let pcd_bytes = fs::read(out_dir.join("lidar/000000_12000000000.pcd")).unwrap();
        let marker = b"DATA binary\n";
        let split = pcd_bytes
            .windows(marker.len())
            .position(|w| w == marker)
            .expect("DATA binary header");
        let body = &pcd_bytes[split + marker.len()..];
        assert_eq!(body.len(), 16);
        assert_eq!(f32::from_le_bytes(body[0..4].try_into().unwrap()), 5.5);
        assert_eq!(f32::from_le_bytes(body[12..16].try_into().unwrap()), 42.0);

        let _ = fs::remove_dir_all(&root);
    }
}
