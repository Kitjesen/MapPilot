use std::collections::VecDeque;

use lingtu_zenoh_bus::generated::messages as msg;

use crate::pipeline::SyncedFrame;
use crate::png_codec::RgbImage;
use crate::project::{CameraModel, RigidTransform};

const MAX_COLOR_FRAMES: usize = 8;
const MAX_DEPTH_FRAMES: usize = 8;
const MAX_ODOM_FRAMES: usize = 64;
const MAX_TF_FRAMES: usize = 32;
const MAX_LIDAR_POINTS: usize = 8192;

#[derive(Clone)]
struct StampedOdom {
    ts_ns: i64,
    frame_id: String,
    pose: RigidTransform,
}

#[derive(Clone)]
struct StampedTf {
    ts_ns: i64,
    map_from_odom: RigidTransform,
}

#[derive(Clone)]
struct StampedColor {
    ts_ns: i64,
    frame_id: String,
    rgb: RgbImage,
}

#[derive(Clone)]
struct StampedDepth {
    ts_ns: i64,
    frame_id: String,
    width: u32,
    height: u32,
    depth_m: Vec<f32>,
}

struct StampedLidar {
    ts_ns: i64,
    xyz: Vec<[f32; 3]>,
}

pub struct SensorSynchronizer {
    camera_to_body: RigidTransform,
    u16_depth_scale_fallback: f64,
    max_rgbd_skew_ns: i64,
    max_odom_age_ns: i64,
    max_map_odom_age_ns: i64,
    camera_info: Option<(CameraModel, f64, String)>,
    colors: VecDeque<StampedColor>,
    depths: VecDeque<StampedDepth>,
    odoms: VecDeque<StampedOdom>,
    map_odoms: VecDeque<StampedTf>,
    lidar: Option<StampedLidar>,
}

impl SensorSynchronizer {
    pub fn new(
        camera_to_body: RigidTransform,
        u16_depth_scale_fallback: f64,
        max_rgbd_skew_s: f64,
        max_odom_age_s: f64,
        max_map_odom_age_s: f64,
    ) -> Self {
        Self {
            camera_to_body,
            u16_depth_scale_fallback: if u16_depth_scale_fallback.is_finite()
                && u16_depth_scale_fallback > 0.0
            {
                u16_depth_scale_fallback
            } else {
                0.001
            },
            max_rgbd_skew_ns: (max_rgbd_skew_s.max(0.01) * 1e9) as i64,
            max_odom_age_ns: (max_odom_age_s.max(0.05) * 1e9) as i64,
            max_map_odom_age_ns: (max_map_odom_age_s.max(0.1) * 1e9) as i64,
            camera_info: None,
            colors: VecDeque::with_capacity(MAX_COLOR_FRAMES),
            depths: VecDeque::with_capacity(MAX_DEPTH_FRAMES),
            odoms: VecDeque::with_capacity(MAX_ODOM_FRAMES),
            map_odoms: VecDeque::with_capacity(MAX_TF_FRAMES),
            lidar: None,
        }
    }

    pub fn push_camera_info(&mut self, info: &msg::CameraInfo) {
        if info.width == 0 || info.height == 0 {
            return;
        }
        let cam = CameraModel {
            fx: info.k[0],
            fy: info.k[4],
            cx: info.k[2],
            cy: info.k[5],
            width: info.width,
            height: info.height,
        };
        if cam.validate().is_err() {
            return;
        }
        let scale = if info.depth_scale.is_finite() && info.depth_scale > 0.0 && info.depth_scale <= 0.1 {
            info.depth_scale
        } else {
            self.u16_depth_scale_fallback
        };
        self.camera_info = Some((cam, scale, info.header.frame_id.clone()));
    }

    pub fn push_odometry(&mut self, odom: &msg::Odometry) {
        let ts_ns = stamp_ns(&odom.header.stamp);
        let p = &odom.pose.pose.position;
        let q = &odom.pose.pose.orientation;
        let Ok(pose) = RigidTransform::from_quat_trans([q.x, q.y, q.z, q.w], [p.x, p.y, p.z]) else {
            return;
        };
        if self.odoms.len() >= MAX_ODOM_FRAMES {
            self.odoms.pop_front();
        }
        self.odoms.push_back(StampedOdom {
            ts_ns,
            frame_id: odom.header.frame_id.trim().to_owned(),
            pose,
        });
    }

    pub fn push_tf(&mut self, tf_msg: &msg::TFMessage) {
        for tf in &tf_msg.transforms {
            let parent = tf.header.frame_id.trim().trim_start_matches('/');
            let child = tf.child_frame_id.trim().trim_start_matches('/');
            if parent != "map" || (child != "odom" && child != "odom_frame") {
                continue;
            }
            let t = &tf.transform.translation;
            let q = &tf.transform.rotation;
            let Ok(mat) = RigidTransform::from_quat_trans([q.x, q.y, q.z, q.w], [t.x, t.y, t.z]) else {
                continue;
            };
            if self.map_odoms.len() >= MAX_TF_FRAMES {
                self.map_odoms.pop_front();
            }
            self.map_odoms.push_back(StampedTf {
                ts_ns: stamp_ns(&tf.header.stamp),
                map_from_odom: mat,
            });
        }
    }

    pub fn push_lidar_cloud(&mut self, cloud: &msg::PointCloud2) {
        let Some(mut pts) = decode_cloud_xyz(cloud) else {
            return;
        };
        if pts.len() > MAX_LIDAR_POINTS {
            let stride = (pts.len() / MAX_LIDAR_POINTS).max(1);
            pts = pts.into_iter().step_by(stride).take(MAX_LIDAR_POINTS).collect();
        }
        self.lidar = Some(StampedLidar {
            ts_ns: stamp_ns(&cloud.header.stamp),
            xyz: pts,
        });
    }

    pub fn push_color(&mut self, img: &msg::Image) -> Option<SyncedFrame> {
        let rgb = decode_color_image(img)?;
        let ts_ns = stamp_ns(&img.header.stamp);
        if self.colors.len() >= MAX_COLOR_FRAMES {
            self.colors.pop_front();
        }
        self.colors.push_back(StampedColor {
            ts_ns,
            frame_id: img.header.frame_id.trim().to_owned(),
            rgb,
        });
        self.try_sync_latest()
    }

    pub fn push_depth(&mut self, img: &msg::Image) -> Option<SyncedFrame> {
        let scale = self
            .camera_info
            .as_ref()
            .map_or(self.u16_depth_scale_fallback, |(_, s, _)| *s);
        let depth_m = decode_depth_image(img, scale)?;
        let ts_ns = stamp_ns(&img.header.stamp);
        if self.depths.len() >= MAX_DEPTH_FRAMES {
            self.depths.pop_front();
        }
        self.depths.push_back(StampedDepth {
            ts_ns,
            frame_id: img.header.frame_id.trim().to_owned(),
            width: img.width,
            height: img.height,
            depth_m,
        });
        self.try_sync_latest()
    }

    fn try_sync_latest(&mut self) -> Option<SyncedFrame> {
        let (cam, _, ref info_frame) = *self.camera_info.as_ref()?;
        let color = self.colors.back()?.clone();
        if color.rgb.width != cam.width || color.rgb.height != cam.height {
            return None;
        }
        if !info_frame.is_empty() && !color.frame_id.is_empty() && color.frame_id != *info_frame {
            return None;
        }

        let depth = self
            .depths
            .iter()
            .filter(|d| d.width == cam.width && d.height == cam.height)
            .filter(|d| {
                d.frame_id.is_empty()
                    || color.frame_id.is_empty()
                    || d.frame_id == color.frame_id
            })
            .min_by_key(|d| (d.ts_ns - color.ts_ns).abs())?
            .clone();
        if (depth.ts_ns - color.ts_ns).abs() > self.max_rgbd_skew_ns {
            return None;
        }

        let odom = self
            .odoms
            .iter()
            .min_by_key(|o| (o.ts_ns - color.ts_ns).abs())?
            .clone();
        if (odom.ts_ns - color.ts_ns).abs() > self.max_odom_age_ns {
            return None;
        }

        let map_from_body = if odom.frame_id == "map" || odom.frame_id.is_empty() {
            odom.pose
        } else if odom.frame_id == "odom" || odom.frame_id == "odom_frame" {
            let tf = self
                .map_odoms
                .iter()
                .min_by_key(|t| (t.ts_ns - color.ts_ns).abs())?;
            if (tf.ts_ns - color.ts_ns).abs() > self.max_map_odom_age_ns {
                return None;
            }
            tf.map_from_odom.compose(&odom.pose)
        } else {
            return None;
        };

        let body_z = map_from_body.trans[2];
        let map_from_camera = map_from_body.compose(&self.camera_to_body);
        self.colors.retain(|c| c.ts_ns > color.ts_ns);

        // Expire paused LiDAR clouds using the same age bound as odometry so stale
        // points are never re-projected onto fresh RGB-D masks.
        let lidar_ground_xyz = match self.lidar.as_ref() {
            Some(lidar) if lidar.ts_ns.abs_diff(color.ts_ns) <= self.max_odom_age_ns as u64 => {
                lidar.xyz.clone()
            }
            Some(lidar) if color.ts_ns.saturating_sub(lidar.ts_ns) > self.max_odom_age_ns => {
                self.lidar = None;
                Vec::new()
            }
            _ => Vec::new(),
        };

        Some(SyncedFrame {
            rgb: color.rgb,
            depth_m: depth.depth_m,
            camera: cam,
            map_from_camera,
            body_z,
            stamp_ns: color.ts_ns,
            lidar_ground_xyz,
        })
    }
}

fn stamp_ns(t: &msg::Time) -> i64 {
    (t.sec as i64)
        .saturating_mul(1_000_000_000)
        .saturating_add(t.nanosec as i64)
}

fn decode_color_image(img: &msg::Image) -> Option<RgbImage> {
    let w = img.width as usize;
    let h = img.height as usize;
    let n = w.checked_mul(h)?;
    if n == 0 {
        return None;
    }
    let enc = img.encoding.trim().to_ascii_lowercase();
    let mut rgb = Vec::with_capacity(n * 3);
    match enc.as_str() {
        "rgb8" | "rgb" => {
            if img.data.len() < n * 3 {
                return None;
            }
            rgb.extend_from_slice(&img.data[..n * 3]);
        }
        "bgr8" | "bgr" => {
            if img.data.len() < n * 3 {
                return None;
            }
            for px in img.data[..n * 3].chunks_exact(3) {
                rgb.push(px[2]);
                rgb.push(px[1]);
                rgb.push(px[0]);
            }
        }
        "rgba8" | "rgba" => {
            if img.data.len() < n * 4 {
                return None;
            }
            for px in img.data[..n * 4].chunks_exact(4) {
                rgb.extend_from_slice(&px[..3]);
            }
        }
        "bgra8" | "bgra" => {
            if img.data.len() < n * 4 {
                return None;
            }
            for px in img.data[..n * 4].chunks_exact(4) {
                rgb.push(px[2]);
                rgb.push(px[1]);
                rgb.push(px[0]);
            }
        }
        "mono8" | "gray" => {
            if img.data.len() < n {
                return None;
            }
            for &g in &img.data[..n] {
                rgb.extend_from_slice(&[g, g, g]);
            }
        }
        _ => return None,
    }
    RgbImage::new(img.width, img.height, rgb).ok()
}

fn decode_depth_image(img: &msg::Image, u16_scale: f64) -> Option<Vec<f32>> {
    let n = (img.width as usize).checked_mul(img.height as usize)?;
    if n == 0 {
        return None;
    }
    let enc = img.encoding.trim().to_ascii_lowercase();
    match enc.as_str() {
        "32fc1" | "depth_f32" => {
            if img.data.len() < n * 4 {
                return None;
            }
            Some(
                img.data[..n * 4]
                    .chunks_exact(4)
                    .map(|c| {
                        let bits = c.try_into().unwrap();
                        if img.is_bigendian {
                            f32::from_be_bytes(bits)
                        } else {
                            f32::from_le_bytes(bits)
                        }
                    })
                    .collect(),
            )
        }
        "16uc1" | "mono16" | "depth_u16" => {
            if img.data.len() < n * 2 {
                return None;
            }
            let scale = u16_scale as f32;
            Some(
                img.data[..n * 2]
                    .chunks_exact(2)
                    .map(|c| {
                        let raw = if img.is_bigendian {
                            u16::from_be_bytes(c.try_into().unwrap())
                        } else {
                            u16::from_le_bytes(c.try_into().unwrap())
                        };
                        (raw as f32) * scale
                    })
                    .collect(),
            )
        }
        _ => None,
    }
}

fn decode_cloud_xyz(cloud: &msg::PointCloud2) -> Option<Vec<[f32; 3]>> {
    const FLOAT32: u8 = 7;
    let step = cloud.point_step as usize;
    if step < 12 || cloud.is_bigendian {
        return None;
    }
    let off = |name: &str| -> Option<usize> {
        cloud
            .fields
            .iter()
            .find(|f| f.name == name && f.datatype == FLOAT32)
            .map(|f| f.offset as usize)
    };
    let (ox, oy, oz) = (off("x")?, off("y")?, off("z")?);
    let max_off = ox.max(oy).max(oz);
    if max_off + 4 > step {
        return None;
    }
    let count = ((cloud.width as usize).saturating_mul(cloud.height as usize))
        .min(cloud.data.len() / step);
    let mut pts = Vec::with_capacity(count);
    for i in 0..count {
        let base = i * step;
        let x = f32::from_le_bytes(cloud.data[base + ox..base + ox + 4].try_into().unwrap());
        let y = f32::from_le_bytes(cloud.data[base + oy..base + oy + 4].try_into().unwrap());
        let z = f32::from_le_bytes(cloud.data[base + oz..base + oz + 4].try_into().unwrap());
        if x.is_finite() && y.is_finite() && z.is_finite() {
            pts.push([x, y, z]);
        }
    }
    Some(pts)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_sync() -> SensorSynchronizer {
        let cam_to_body = RigidTransform {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            trans: [0.0, 0.0, 0.0],
        };
        let mut sync = SensorSynchronizer::new(cam_to_body, 0.001, 0.15, 0.50, 2.0);
        let mut info = msg::CameraInfo::default();
        info.width = 2;
        info.height = 2;
        info.k[0] = 100.0;
        info.k[2] = 1.0;
        info.k[4] = 100.0;
        info.k[5] = 1.0;
        info.depth_scale = 0.001;
        sync.push_camera_info(&info);
        sync
    }

    fn mk_odom(sec: i32, nanosec: u32) -> msg::Odometry {
        let mut odom = msg::Odometry::default();
        odom.header.stamp = msg::Time { sec, nanosec };
        odom.header.frame_id = "map".to_owned();
        odom.pose.pose.orientation.w = 1.0;
        odom
    }

    fn mk_depth(sec: i32, nanosec: u32) -> msg::Image {
        let mut img = msg::Image::default();
        img.header.stamp = msg::Time { sec, nanosec };
        img.width = 2;
        img.height = 2;
        img.encoding = "16uc1".to_owned();
        img.data = vec![0u8; 8];
        img
    }

    fn mk_color(sec: i32, nanosec: u32) -> msg::Image {
        let mut img = msg::Image::default();
        img.header.stamp = msg::Time { sec, nanosec };
        img.width = 2;
        img.height = 2;
        img.encoding = "rgb8".to_owned();
        img.data = vec![128u8; 12];
        img
    }

    fn mk_cloud(sec: i32, nanosec: u32, pt: [f32; 3]) -> msg::PointCloud2 {
        let mut data = Vec::with_capacity(12);
        for v in pt {
            data.extend_from_slice(&v.to_le_bytes());
        }
        let mut cloud = msg::PointCloud2::default();
        cloud.header.stamp = msg::Time { sec, nanosec };
        cloud.height = 1;
        cloud.width = 1;
        cloud.point_step = 12;
        cloud.fields = vec![
            msg::PointField {
                name: "x".to_owned(),
                offset: 0,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "y".to_owned(),
                offset: 4,
                datatype: 7,
                count: 1,
            },
            msg::PointField {
                name: "z".to_owned(),
                offset: 8,
                datatype: 7,
                count: 1,
            },
        ];
        cloud.data = data;
        cloud
    }

    // Fresh and zero-stamp LiDAR attaches cleanly, while paused LiDAR expires after max_odom_age.
    #[test]
    fn lidar_cloud_expires_when_stale() {
        let mut sync = mk_sync();
        sync.push_lidar_cloud(&mk_cloud(0, 0, [1.0, 0.0, 0.1]));
        sync.push_odometry(&mk_odom(0, 0));
        sync.push_depth(&mk_depth(0, 0));
        let zero_frame = sync.push_color(&mk_color(0, 0)).expect("zero-stamp sync");
        assert_eq!(zero_frame.lidar_ground_xyz, vec![[1.0, 0.0, 0.1]]);

        sync.push_lidar_cloud(&mk_cloud(10, 0, [2.0, 0.0, 0.1]));
        sync.push_odometry(&mk_odom(10, 200_000_000));
        sync.push_depth(&mk_depth(10, 200_000_000));
        let fresh = sync
            .push_color(&mk_color(10, 200_000_000))
            .expect("fresh lidar sync");
        assert_eq!(fresh.lidar_ground_xyz, vec![[2.0, 0.0, 0.1]]);

        // LiDAR pauses at t=10s while RGB-D + odom advance to t=11s (> 0.50s max age).
        sync.push_odometry(&mk_odom(11, 0));
        sync.push_depth(&mk_depth(11, 0));
        let stale = sync.push_color(&mk_color(11, 0)).expect("stale lidar sync");
        assert!(stale.lidar_ground_xyz.is_empty());
        assert!(sync.lidar.is_none());
    }
}
