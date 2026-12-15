//! Policy, lost-target search, person counting, candidate geometry, and review PyO3 wrappers.

use std::collections::BTreeMap;

use lingtu_follow_core::candidates::{
    candidate_geometry_with_dims as core_candidate_geometry_with_dims, linspace_truncated_usize,
    parse_person_review as core_parse_review, percentile_sorted, point_cloud_plane_rms,
};
use lingtu_follow_core::counting::PersonTrackCounter as CorePersonTrackCounter;
use lingtu_follow_core::motion::{
    wrap_angle as core_wrap_angle, FollowGoalPolicy as CoreFollowGoalPolicy,
    LostTargetSearch as CoreLostTargetSearch, SearchAction,
};
use lingtu_follow_core::projection::undistort_normalized_ray;
use lingtu_follow_core::{
    CameraIntrinsics, DepthBuffer, DepthPixels, ObservationStatus, SemanticObservation,
};
use pyo3::buffer::{ElementType, PyUntypedBuffer, ReadOnlyCell};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyBytes;
use serde_json::{json, Value};

use crate::py_array::{numpy, read_f32_vec};

#[pyfunction]
pub fn wrap_angle(angle: f64) -> f64 {
    core_wrap_angle(angle)
}

#[pyclass(name = "FollowGoalPolicy")]
pub struct PyFollowGoalPolicy {
    inner: CoreFollowGoalPolicy,
}

#[pymethods]
impl PyFollowGoalPolicy {
    #[new]
    #[pyo3(signature = (*, goal_interval_s, deadband_m, yaw_deadband_rad))]
    fn new(goal_interval_s: f64, deadband_m: f64, yaw_deadband_rad: f64) -> Self {
        Self {
            inner: CoreFollowGoalPolicy::new(goal_interval_s, deadband_m, yaw_deadband_rad),
        }
    }

    #[getter]
    fn goal_interval_s(&self) -> f64 {
        self.inner.goal_interval_s
    }

    #[getter]
    fn deadband_m(&self) -> f64 {
        self.inner.deadband_m
    }

    #[getter]
    fn yaw_deadband_rad(&self) -> f64 {
        self.inner.yaw_deadband_rad
    }

    #[getter]
    fn last_position(&self) -> Option<(f64, f64, f64)> {
        self.inner.last_position.map(|p| (p[0], p[1], p[2]))
    }

    #[setter]
    fn set_last_position(&mut self, value: Option<(f64, f64, f64)>) {
        self.inner.last_position = value.map(|p| [p.0, p.1, p.2]);
    }

    #[getter]
    fn last_yaw(&self) -> Option<f64> {
        self.inner.last_yaw
    }

    #[setter]
    fn set_last_yaw(&mut self, value: Option<f64>) {
        self.inner.last_yaw = value;
    }

    #[getter]
    fn last_time(&self) -> f64 {
        self.inner.last_time
    }

    #[setter]
    fn set_last_time(&mut self, value: f64) {
        self.inner.last_time = value;
    }

    #[staticmethod]
    fn standoff_position(
        py: Python<'_>,
        robot_pose: (f64, f64, f64),
        robot_ground_z: f64,
        target: (f64, f64, f64),
        distance: f64,
    ) -> PyResult<Py<PyAny>> {
        let out = CoreFollowGoalPolicy::standoff_position(
            [robot_pose.0, robot_pose.1, robot_pose.2],
            robot_ground_z,
            [target.0, target.1, target.2],
            distance,
        );
        let arr = numpy(py)?.call_method1("array", ([out[0], out[1], out[2]], "float64"))?;
        Ok(arr.unbind())
    }

    #[staticmethod]
    fn resolve_yaw(
        robot_pose: (f64, f64, f64),
        position: (f64, f64, f64),
        yaw: Option<f64>,
    ) -> f64 {
        CoreFollowGoalPolicy::resolve_yaw(
            [robot_pose.0, robot_pose.1, robot_pose.2],
            [position.0, position.1, position.2],
            yaw,
        )
    }

    fn should_publish(&self, position: (f64, f64, f64), yaw: f64, now_mono: f64) -> bool {
        self.inner
            .should_publish([position.0, position.1, position.2], yaw, now_mono)
    }

    fn record_published(&mut self, position: (f64, f64, f64), yaw: f64, now_mono: f64) {
        self.inner
            .record_published([position.0, position.1, position.2], yaw, now_mono);
    }

    #[pyo3(signature = (*, keep_rate_limit = false))]
    fn clear(&mut self, keep_rate_limit: bool) {
        self.inner.clear(keep_rate_limit);
    }
}

#[pyclass(name = "LostTargetSearch")]
pub struct PyLostTargetSearch {
    inner: CoreLostTargetSearch,
}

#[pymethods]
impl PyLostTargetSearch {
    #[new]
    #[pyo3(signature = (*, enabled, timeout_s, step_rad, max_angle_rad, step_dwell_s, yaw_tolerance_rad))]
    fn new(
        enabled: bool,
        timeout_s: f64,
        step_rad: f64,
        max_angle_rad: f64,
        step_dwell_s: f64,
        yaw_tolerance_rad: f64,
    ) -> Self {
        Self {
            inner: CoreLostTargetSearch::new(
                enabled,
                timeout_s,
                step_rad,
                max_angle_rad,
                step_dwell_s,
                yaw_tolerance_rad,
            ),
        }
    }

    #[getter]
    fn active(&self) -> bool {
        self.inner.active
    }

    #[setter]
    fn set_active(&mut self, value: bool) {
        self.inner.active = value;
    }

    #[getter]
    fn completed(&self) -> bool {
        self.inner.completed
    }

    #[getter]
    fn exit_sign(&self) -> i32 {
        self.inner.exit_sign
    }

    #[getter]
    fn step(&self) -> i64 {
        self.inner.step
    }

    #[getter]
    fn goal_yaw(&self) -> Option<f64> {
        self.inner.goal_yaw
    }

    #[getter]
    fn last_bearing_rad(&self) -> Option<f64> {
        self.inner.last_bearing_rad
    }

    fn clear_search(&mut self) {
        self.inner.clear_search();
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    #[pyo3(signature = (robot_pose, person_position = None, velocity = None, bbox = None, image_width = None))]
    fn record_visible(
        &mut self,
        robot_pose: (f64, f64, f64),
        person_position: Option<Vec<f64>>,
        velocity: Option<Vec<f64>>,
        bbox: Option<Vec<f64>>,
        image_width: Option<f64>,
    ) {
        let pos = person_position
            .as_ref()
            .filter(|v| v.len() >= 2)
            .map(|v| [v[0], v[1], v.get(2).copied().unwrap_or(0.0)]);
        let vel = velocity
            .as_ref()
            .filter(|v| v.len() >= 2)
            .map(|v| [v[0], v[1]]);
        let bx = bbox
            .as_ref()
            .filter(|v| v.len() >= 4)
            .map(|v| [v[0], v[1], v[2], v[3]]);
        self.inner.record_visible(
            [robot_pose.0, robot_pose.1, robot_pose.2],
            pos,
            vel,
            bx,
            image_width,
        );
    }

    #[pyo3(signature = (now_mono, robot_pose, *, motion_ready, has_active_goal, paused))]
    fn tick(
        &mut self,
        now_mono: f64,
        robot_pose: (f64, f64, f64),
        motion_ready: bool,
        has_active_goal: bool,
        paused: bool,
    ) -> (&'static str, Option<f64>) {
        match self.inner.tick(
            now_mono,
            [robot_pose.0, robot_pose.1, robot_pose.2],
            motion_ready,
            has_active_goal,
            paused,
        ) {
            SearchAction::None => ("none", None),
            SearchAction::Pause => ("pause", None),
            SearchAction::Exhausted => ("exhausted", None),
            SearchAction::Rotate(y) => ("rotate", Some(y)),
        }
    }

    fn record_goal_sent(&mut self, target_yaw: f64, now_mono: f64) {
        self.inner.record_goal_sent(target_yaw, now_mono);
    }
}

#[pyclass(name = "PersonTrackCounter")]
pub struct PyPersonTrackCounter {
    inner: CorePersonTrackCounter,
}

#[pymethods]
impl PyPersonTrackCounter {
    #[new]
    #[pyo3(signature = (*, line_y_ratio = 0.5, hysteresis_px = 4.0, min_crossing_gap_frames = 2))]
    fn new(
        line_y_ratio: f64,
        hysteresis_px: f64,
        min_crossing_gap_frames: i64,
    ) -> PyResult<Self> {
        let inner = CorePersonTrackCounter::new(line_y_ratio, hysteresis_px, min_crossing_gap_frames)
            .map_err(PyValueError::new_err)?;
        Ok(Self { inner })
    }

    #[pyo3(signature = (tracks, *, frame_height))]
    fn update(
        &mut self,
        tracks: &Bound<'_, PyAny>,
        frame_height: usize,
    ) -> PyResult<BTreeMap<String, usize>> {
        let mut owned: Vec<(i64, f64, String, i32)> = Vec::new();
        for item in tracks.try_iter()? {
            let obj = item?;
            let tid: i64 = obj.getattr("track_id")?.extract()?;
            let bbox_obj = obj.getattr("bbox")?;
            let bottom_y: f64 = bbox_obj.get_item(3)?.extract()?;
            let label: String = obj
                .getattr("label")
                .and_then(|v| v.extract::<Option<String>>())
                .ok()
                .flatten()
                .unwrap_or_default();
            let class_id: i32 = obj
                .getattr("class_id")
                .and_then(|v| v.extract::<i32>())
                .unwrap_or(-1);
            owned.push((tid, bottom_y, label, class_id));
        }
        let borrowed: Vec<(i64, f64, &str, i32)> = owned
            .iter()
            .map(|(tid, by, lbl, cid)| (*tid, *by, lbl.as_str(), *cid))
            .collect();
        let c = self.inner.update_raw(&borrowed, frame_height);
        Ok(counts_to_map(c.active, c.unique_tracks, c.entered, c.exited))
    }

    fn snapshot(&self) -> BTreeMap<String, usize> {
        let c = self.inner.snapshot();
        counts_to_map(c.active, c.unique_tracks, c.entered, c.exited)
    }

    fn reset(&mut self) {
        self.inner.reset();
    }
}

fn counts_to_map(
    active: usize,
    unique_tracks: usize,
    entered: usize,
    exited: usize,
) -> BTreeMap<String, usize> {
    let mut m = BTreeMap::new();
    m.insert("active".to_owned(), active);
    m.insert("unique_tracks".to_owned(), unique_tracks);
    m.insert("entered".to_owned(), entered);
    m.insert("exited".to_owned(), exited);
    m
}

#[pyfunction]
pub fn parse_person_review(
    response: &str,
    target_ids: Vec<String>,
) -> BTreeMap<String, BTreeMap<String, String>> {
    let parsed = core_parse_review(response, &target_ids);
    let mut out = BTreeMap::new();
    for (id, rev) in parsed {
        let mut inner = BTreeMap::new();
        inner.insert("kind".to_owned(), rev.kind.as_str().to_owned());
        inner.insert("reason".to_owned(), rev.reason);
        out.insert(id, inner);
    }
    out
}

fn read_u16_vec(arr: &Bound<'_, PyAny>) -> PyResult<Vec<u16>> {
    let py = arr.py();
    if let Ok(untyped) = PyUntypedBuffer::get(arr) {
        if let ElementType::UnsignedInteger { bytes: 2 } = ElementType::from_format(untyped.format()) {
            if let Ok(b) = untyped.into_typed::<u16>() {
                return b.to_vec(py);
            }
        }
    }
    let b_obj = arr
        .call_method1("astype", ("uint16",))?
        .call_method0("tobytes")?;
    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
    Ok(pb
        .as_bytes()
        .chunks_exact(2)
        .map(|b| u16::from_le_bytes([b[0], b[1]]))
        .collect())
}

#[allow(clippy::too_many_arguments)]
fn depth_evidence_sampled<F: Fn(usize, usize) -> Option<f64>>(
    width: u32,
    height: u32,
    buf_len: usize,
    depth_ts: f64,
    image_ts: f64,
    scale_m: f64,
    min_d: f64,
    max_d: f64,
    bbox: [f64; 4],
    cam_info: Option<&CameraIntrinsics>,
    depth_m_at: F,
) -> Value {
    if !(scale_m.is_finite() && scale_m > 0.0 && min_d.is_finite() && max_d.is_finite()) {
        return json!({"available": false, "reason": "depth_units_unknown"});
    }
    let expected = (width as usize).saturating_mul(height as usize);
    if width == 0 || height == 0 || buf_len < expected {
        return json!({"available": false, "reason": "depth_not_aligned"});
    }
    let w = width as usize;
    let h = height as usize;
    let x1 = (bbox[0] as isize).clamp(0, w as isize) as usize;
    let y1 = (bbox[1] as isize).clamp(0, h as isize) as usize;
    let x2 = (bbox[2] as isize).clamp(0, w as isize) as usize;
    let y2 = (bbox[3] as isize).clamp(0, h as isize) as usize;
    if x2 <= x1 || y2 <= y1 {
        return json!({"available": false, "reason": "invalid_bbox"});
    }

    let us = linspace_truncated_usize(x1, x2 - 1, (x2 - x1).min(32));
    let vs = linspace_truncated_usize(y1, y2 - 1, (y2 - y1).min(32));
    let total_samples = us.len() * vs.len();
    let mut valid_samples: Vec<(usize, usize, f64)> = Vec::with_capacity(total_samples);
    for &v in &vs {
        for &u in &us {
            if let Some(d) = depth_m_at(v, u) {
                valid_samples.push((u, v, d));
            }
        }
    }

    let skew = (depth_ts - image_ts).abs();
    let valid_fraction = (valid_samples.len() as f64) / (total_samples.max(1) as f64);
    let mut evidence = json!({
        "available": !valid_samples.is_empty(),
        "valid_fraction": valid_fraction,
        "sample_count": total_samples,
        "source_skew_s": skew,
        "median_m": Value::Null,
        "p10_m": Value::Null,
        "p90_m": Value::Null,
        "background_median_m": Value::Null,
        "foreground_gap_m": Value::Null,
        "plane_rms_m": Value::Null,
        "planar_hint": Value::Null,
    });
    if valid_samples.is_empty() {
        evidence["reason"] = json!("no_valid_depth");
        return evidence;
    }

    let mut sorted_z: Vec<f64> = valid_samples.iter().map(|&(_, _, d)| d).collect();
    sorted_z.sort_unstable_by(f64::total_cmp);
    let p10 = percentile_sorted(&sorted_z, 10.0);
    let med = percentile_sorted(&sorted_z, 50.0);
    let p90 = percentile_sorted(&sorted_z, 90.0);
    evidence["median_m"] = json!(med);
    evidence["p10_m"] = json!(p10);
    evidence["p90_m"] = json!(p90);

    let dx = ((x2 - x1) / 5).max(1);
    let dy = ((y2 - y1) / 5).max(1);
    let ru = linspace_truncated_usize(x1.saturating_sub(dx), (w - 1).min(x2 + dx), 32);
    let rv = linspace_truncated_usize(y1.saturating_sub(dy), (h - 1).min(y2 + dy), 32);
    let mut bg = Vec::new();
    for &v in &rv {
        for &u in &ru {
            if u < x1 || u >= x2 || v < y1 || v >= y2 {
                if let Some(d) = depth_m_at(v, u) {
                    bg.push(d);
                }
            }
        }
    }
    let mut fg_gap_val: Option<f64> = None;
    if !bg.is_empty() {
        bg.sort_unstable_by(f64::total_cmp);
        let bg_med = percentile_sorted(&bg, 50.0);
        let fg_gap = bg_med - med;
        fg_gap_val = Some(fg_gap);
        evidence["background_median_m"] = json!(bg_med);
        evidence["foreground_gap_m"] = json!(fg_gap);
    }

    let mut plane_rms_val: Option<f64> = None;
    if valid_samples.len() >= 12 {
        if let Some(k) = cam_info {
            if k.fx > 0.0 && k.fy > 0.0 && k.width == width && k.height == height {
                let pts: Vec<[f64; 3]> = valid_samples
                    .iter()
                    .map(|&(u, v, z)| {
                        let [rx, ry] = undistort_normalized_ray(u as f64, v as f64, k);
                        [rx * z, ry * z, z]
                    })
                    .collect();
                let rms = point_cloud_plane_rms(&pts);
                plane_rms_val = Some(rms);
                evidence["plane_rms_m"] = json!(rms);
            }
        }
    }

    if let (Some(gap), Some(rms)) = (fg_gap_val, plane_rms_val) {
        if skew <= 0.10 && valid_samples.len() >= 64 && valid_fraction >= 0.80 {
            let is_planar = rms <= 0.015 && (p90 - p10) <= 0.08 && gap.abs() <= 0.05;
            evidence["planar_hint"] = json!(is_planar);
        }
    }

    evidence
}

#[inline]
fn sample_depth_cell<T: Copy + pyo3::buffer::Element, F: Fn(T) -> f64>(
    slice: &[ReadOnlyCell<T>],
    width: usize,
    row: usize,
    col: usize,
    scale_m: f64,
    min_d: f64,
    max_d: f64,
    to_f64: F,
) -> Option<f64> {
    let idx = row.checked_mul(width)?.checked_add(col)?;
    let z = to_f64(slice.get(idx)?.get()) * scale_m;
    if z.is_finite() && z > 0.0 && z >= min_d && z <= max_d {
        Some(z)
    } else {
        None
    }
}

#[pyfunction]
#[pyo3(signature = (depth_arr, is_f32, width, height, depth_ts, image_ts, scale_m, min_d, max_d, bbox, fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0, dist = None))]
#[allow(clippy::too_many_arguments)]
pub fn candidate_depth_stats(
    depth_arr: &Bound<'_, PyAny>,
    is_f32: bool,
    width: u32,
    height: u32,
    depth_ts: f64,
    image_ts: f64,
    scale_m: f64,
    min_d: f64,
    max_d: f64,
    bbox: [f64; 4],
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    dist: Option<[f64; 5]>,
) -> PyResult<String> {
    let py = depth_arr.py();
    let cam_info =
        (fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0).then_some(CameraIntrinsics {
            width,
            height,
            fx,
            fy,
            cx,
            cy,
            depth_scale: scale_m,
            dist: dist.unwrap_or([0.0; 5]),
        });

    // Zero-copy fast path: sample only the <=2048 bbox/ring pixels from the contiguous buffer
    // instead of copying the full depth frame into a Vec.
    if let Ok(untyped) = PyUntypedBuffer::get(depth_arr) {
        let fmt = ElementType::from_format(untyped.format());
        let w = width as usize;
        if is_f32 && fmt == (ElementType::Float { bytes: 4 }) {
            if let Ok(buf) = untyped.into_typed::<f32>() {
                #[allow(deprecated)]
                if let Some(slice) = buf.as_slice(py) {
                    let ev = depth_evidence_sampled(
                        width,
                        height,
                        slice.len(),
                        depth_ts,
                        image_ts,
                        scale_m,
                        min_d,
                        max_d,
                        bbox,
                        cam_info.as_ref(),
                        |r, c| sample_depth_cell(slice, w, r, c, scale_m, min_d, max_d, |v| v as f64),
                    );
                    return serde_json::to_string(&ev)
                        .map_err(|e| PyValueError::new_err(e.to_string()));
                }
            }
        } else if !is_f32 && fmt == (ElementType::UnsignedInteger { bytes: 2 }) {
            if let Ok(buf) = untyped.into_typed::<u16>() {
                #[allow(deprecated)]
                if let Some(slice) = buf.as_slice(py) {
                    let ev = depth_evidence_sampled(
                        width,
                        height,
                        slice.len(),
                        depth_ts,
                        image_ts,
                        scale_m,
                        min_d,
                        max_d,
                        bbox,
                        cam_info.as_ref(),
                        |r, c| sample_depth_cell(slice, w, r, c, scale_m, min_d, max_d, |v| v as f64),
                    );
                    return serde_json::to_string(&ev)
                        .map_err(|e| PyValueError::new_err(e.to_string()));
                }
            }
        }
    }

    let pixels = if is_f32 {
        DepthPixels::F32(read_f32_vec(depth_arr)?)
    } else {
        DepthPixels::U16(read_u16_vec(depth_arr)?)
    };
    let obs = SemanticObservation {
        product_session_id: String::new(),
        sequence: 0,
        source_generation: 0,
        map_id: String::new(),
        content_epoch: 0,
        status: ObservationStatus::Positive,
        reason: String::new(),
        source_ts: image_ts,
        robot_pose: None,
        map_from_camera: None,
        camera_info: cam_info,
        image: None,
        depth: Some(DepthBuffer {
            width,
            height,
            ts: depth_ts,
            scale_m,
            range_m: [min_d, max_d],
            pixels,
        }),
        detections: Vec::new(),
    };
    let geom = core_candidate_geometry_with_dims(Some(&obs), Some((width, height)), bbox, None);
    serde_json::to_string(&geom["depth"]).map_err(|e| PyValueError::new_err(e.to_string()))
}

