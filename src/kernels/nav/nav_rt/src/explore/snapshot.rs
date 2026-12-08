
use lingtu_zenoh_bus::generated::messages as msg;

use super::*;

#[derive(Clone, Debug)]
pub struct OwnedGrid2D {
    pub width: i32,
    pub height: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub cells: Vec<i8>,
}

impl OwnedGrid2D {
    pub fn view(&self) -> GridView<'_> {
        GridView {
            width: self.width,
            height: self.height,
            resolution: self.resolution,
            origin_x: self.origin_x,
            origin_y: self.origin_y,
            cells: &self.cells,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Rigid2D {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub stamp_s: f64,
}

#[derive(Clone, Debug)]
pub struct ExplorationSnapshot {
    pub grid: OwnedGrid2D,
    pub identity: ExploreMapIdentity,
    pub stamp_s: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct InputGateConfig {
    pub odometry_max_age_s: f64,
    pub snapshot_max_age_s: f64,
    pub transform_max_age_s: f64,
    pub future_tolerance_s: f64,
    pub max_grid_cells: usize,
}

impl Default for InputGateConfig {
    fn default() -> Self {
        Self {
            odometry_max_age_s: 1.5,
            snapshot_max_age_s: 5.0,
            transform_max_age_s: 2.0,
            future_tolerance_s: 0.5,
            max_grid_cells: 1_000_000,
        }
    }
}

pub fn stamp_seconds(stamp: &msg::Time) -> f64 {
    (stamp.sec as f64) + (stamp.nanosec as f64) * 1e-9
}

pub fn stamp_fresh(stamp_s: f64, now_s: f64, max_age_s: f64, future_tol_s: f64) -> bool {
    if !stamp_s.is_finite()
        || stamp_s <= 0.0
        || !now_s.is_finite()
        || now_s <= 0.0
        || !max_age_s.is_finite()
        || max_age_s < 0.0
        || !future_tol_s.is_finite()
        || future_tol_s < 0.0
    {
        return false;
    }
    let age = now_s - stamp_s;
    age >= -future_tol_s && age <= max_age_s
}

fn quat_yaw(q: &msg::Quaternion) -> Option<f64> {
    if !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() || !q.w.is_finite() {
        return None;
    }
    let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    if !(norm > 1e-9) {
        return None;
    }
    let (x, y, z, w) = (q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    Some((2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z)))
}

fn identity_quat(q: &msg::Quaternion) -> bool {
    if !q.x.is_finite() || !q.y.is_finite() || !q.z.is_finite() || !q.w.is_finite() {
        return false;
    }
    let norm = (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w).sqrt();
    if !(norm > 1e-9) {
        return false;
    }
    let (x, y, z, w) = (q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    x.abs() <= 1e-6 && y.abs() <= 1e-6 && z.abs() <= 1e-6 && (w.abs() - 1.0).abs() <= 1e-6
}

pub fn extract_map_odom_tf(tf: &msg::TFMessage) -> Option<Rigid2D> {
    for t in &tf.transforms {
        if t.header.frame_id == "map" && t.child_frame_id == "odom" {
            let yaw = quat_yaw(&t.transform.rotation)?;
            let tx = t.transform.translation.x;
            let ty = t.transform.translation.y;
            if tx.is_finite() && ty.is_finite() {
                return Some(Rigid2D {
                    x: tx,
                    y: ty,
                    yaw,
                    stamp_s: stamp_seconds(&t.header.stamp),
                });
            }
        }
    }
    None
}

// Freshness uses local monotonic receipt time (matching navd) so NTP wall-clock steps
// against LiDAR FallbackTimestampClock do not permanently reject live odometry or TF.
pub fn map_pose_from_odometry(
    odom: &msg::Odometry,
    odom_recv_s: f64,
    map_odom: Option<Rigid2D>,
    map_odom_recv_s: f64,
    now_mono_s: f64,
    cfg: &InputGateConfig,
) -> Result<(LtExplorePose2D, f64), &'static str> {
    let frame = odom.header.frame_id.as_str();
    if frame != "map" && frame != "odom" {
        return Err("odometry_frame_unsupported");
    }
    let pos = &odom.pose.pose.position;
    if !pos.x.is_finite() || !pos.y.is_finite() || !pos.z.is_finite() {
        return Err("odometry_pose_invalid");
    }
    let yaw = quat_yaw(&odom.pose.pose.orientation).ok_or("odometry_pose_invalid")?;
    let stamp_s = stamp_seconds(&odom.header.stamp);
    if !stamp_s.is_finite() || stamp_s <= 0.0 {
        return Err("odometry_stale");
    }
    if !stamp_fresh(odom_recv_s, now_mono_s, cfg.odometry_max_age_s, cfg.future_tolerance_s) {
        return Err("odometry_stale");
    }
    if frame == "map" {
        return Ok((LtExplorePose2D { x: pos.x, y: pos.y, yaw }, odom_recv_s));
    }
    let tf = map_odom.ok_or("map_odom_transform_missing")?;
    if !tf.stamp_s.is_finite()
        || tf.stamp_s <= 0.0
        || !stamp_fresh(map_odom_recv_s, now_mono_s, cfg.transform_max_age_s, cfg.future_tolerance_s)
    {
        return Err("map_odom_transform_stale");
    }
    let (s, c) = tf.yaw.sin_cos();
    let mx = tf.x + c * pos.x - s * pos.y;
    let my = tf.y + s * pos.x + c * pos.y;
    Ok((
        LtExplorePose2D {
            x: mx,
            y: my,
            yaw: tf.yaw + yaw,
        },
        odom_recv_s,
    ))
}

pub fn parse_exploration_snapshot(
    raw: &msg::ExplorationGrid,
    cfg: &InputGateConfig,
) -> Result<ExplorationSnapshot, &'static str> {
    let stamp_s = stamp_seconds(&raw.header.stamp);
    let identity = ExploreMapIdentity {
        frame_id: raw.header.frame_id.clone(),
        session_id: raw.session_id.clone(),
        map_id: raw.map_id.clone(),
        map_content_epoch: raw.map_content_epoch,
        reset_epoch: raw.reset_epoch,
        generation: raw.generation,
        live: raw.live,
    };
    if identity.frame_id != "map" {
        return Err("snapshot_frame_not_map");
    }
    if !identity.valid() {
        return Err("snapshot_identity_invalid");
    }
    let route = if identity.live { Route::Live } else { Route::Map };
    if !canonical_route_map_id(route, &identity.map_id, identity.map_content_epoch) {
        return Err("snapshot_route_map_identity_invalid");
    }
    if !stamp_s.is_finite() || stamp_s <= 0.0 {
        return Err("snapshot_stamp_invalid");
    }
    if !raw.info.resolution.is_finite()
        || raw.info.resolution <= 0.0
        || raw.info.width == 0
        || raw.info.height == 0
    {
        return Err("snapshot_geometry_invalid");
    }
    if !raw.info.origin.position.x.is_finite()
        || !raw.info.origin.position.y.is_finite()
        || !identity_quat(&raw.info.origin.orientation)
    {
        return Err("snapshot_origin_unsupported");
    }
    let w = raw.info.width as usize;
    let h = raw.info.height as usize;
    if cfg.max_grid_cells == 0 || w > cfg.max_grid_cells / h {
        return Err("snapshot_grid_resource_limit");
    }
    let cells_len = w * h;
    if cells_len > cfg.max_grid_cells {
        return Err("snapshot_grid_resource_limit");
    }
    if raw.data.len() != cells_len {
        return Err("snapshot_data_size_mismatch");
    }
    let mut cells = Vec::with_capacity(cells_len);
    for &b in &raw.data {
        match b {
            0 => cells.push(CELL_FREE),
            100 => cells.push(CELL_OCCUPIED),
            255 => cells.push(CELL_UNKNOWN),
            _ => return Err("snapshot_not_trinary"),
        }
    }
    Ok(ExplorationSnapshot {
        grid: OwnedGrid2D {
            width: raw.info.width as i32,
            height: raw.info.height as i32,
            resolution: raw.info.resolution as f64,
            origin_x: raw.info.origin.position.x,
            origin_y: raw.info.origin.position.y,
            cells,
        },
        identity,
        stamp_s,
    })
}

pub fn load_saved_coverage_grid(
    occupancy_path: &Path,
    max_grid_cells: usize,
) -> Result<OwnedGrid2D, String> {
    let bytes = fs::read(occupancy_path)
        .map_err(|e| format!("failed to read {}: {e}", occupancy_path.display()))?;
    let artifact = decode_occupancy_npz(&bytes).map_err(|e| e.message)?;
    if artifact.grid.len() > max_grid_cells {
        return Err("saved_map_occupancy_exceeds_max_grid_cells".into());
    }
    // Map arbitrary occupancy probabilities [0..100] to trinary contract expected by TarePolicy.
    let mut cells = Vec::with_capacity(artifact.grid.len());
    for &v in &artifact.grid {
        if v < 0 {
            cells.push(CELL_UNKNOWN);
        } else if v >= 50 {
            cells.push(CELL_OCCUPIED);
        } else {
            cells.push(CELL_FREE);
        }
    }
    Ok(OwnedGrid2D {
        width: artifact.meta.cols,
        height: artifact.meta.rows,
        resolution: artifact.meta.resolution,
        origin_x: artifact.meta.origin_x,
        origin_y: artifact.meta.origin_y,
        cells,
    })
}

// ============================================================================
// Directed Exploration Intent Store
// ============================================================================

#[derive(Clone, Debug)]
pub struct DirectedIntent {
    pub x: f64,
    pub y: f64,
    pub map: ExploreMapIdentity,
    pub product_session_id: String,
    pub revision: u64,
    pub expires_at_s: f64,
}

#[derive(Default)]
pub struct DirectedIntentStore {
    current: Option<DirectedIntent>,
    revision: u64,
}

impl DirectedIntentStore {
    pub fn revision(&self) -> u64 {
        self.revision
    }

    fn advance_rev(&mut self) -> u64 {
        self.revision = self.revision.wrapping_add(1).max(1);
        self.revision
    }

    pub fn set(
        &mut self,
        session_id: &str,
        map: &ExploreMapIdentity,
        x: f64,
        y: f64,
        ttl_s: f64,
        now_s: f64,
    ) -> Result<u64, &'static str> {
        if session_id.is_empty() {
            return Err("directed_target_product_session_empty");
        }
        if !map.valid() {
            return Err("directed_target_map_identity_invalid");
        }
        if !x.is_finite() || !y.is_finite() || x.abs() > MAX_COORD_M || y.abs() > MAX_COORD_M {
            return Err("directed_target_coordinate_invalid");
        }
        if !ttl_s.is_finite() || ttl_s <= 0.0 || ttl_s > MAX_DIRECTED_TTL_S {
            return Err("directed_target_ttl_invalid");
        }
        if !now_s.is_finite() {
            return Err("directed_target_clock_invalid");
        }
        let rev = self.advance_rev();
        self.current = Some(DirectedIntent {
            x,
            y,
            map: map.clone(),
            product_session_id: session_id.to_owned(),
            revision: rev,
            expires_at_s: now_s + ttl_s,
        });
        Ok(rev)
    }

    pub fn clear(&mut self) -> (bool, u64, &'static str) {
        if self.current.is_none() {
            return (false, self.revision, "directed_exploration_target_already_clear");
        }
        self.current = None;
        let rev = self.advance_rev();
        (true, rev, "directed_exploration_target_cleared")
    }

    pub fn expire(&mut self, now_s: f64) -> bool {
        let Some(ref cur) = self.current else {
            return false;
        };
        if !now_s.is_finite() || now_s < cur.expires_at_s {
            return false;
        }
        self.current = None;
        self.advance_rev();
        true
    }

    pub fn reset(&mut self) {
        self.current = None;
        self.revision = 0;
    }

    pub fn current(
        &self,
        session_id: &str,
        map: &ExploreMapIdentity,
        now_s: f64,
    ) -> Option<&DirectedIntent> {
        let cur = self.current.as_ref()?;
        if !now_s.is_finite()
            || now_s >= cur.expires_at_s
            || cur.product_session_id != session_id
            || !same_map_epoch(&cur.map, map)
        {
            return None;
        }
        Some(cur)
    }
}

// ============================================================================
// ExploreControl (Idempotent Command State Machine)
// ============================================================================

