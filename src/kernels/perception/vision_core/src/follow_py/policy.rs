//! Policy, lost-target search, person counting, candidate geometry, and review PyO3 wrappers.

use std::collections::BTreeMap;

use lingtu_follow_core::candidates::{
    candidate_geometry_with_dims as core_candidate_geometry_with_dims,
    parse_person_review as core_parse_review,
};
use lingtu_follow_core::counting::PersonTrackCounter as CorePersonTrackCounter;
use lingtu_follow_core::motion::{
    wrap_angle as core_wrap_angle, FollowGoalPolicy as CoreFollowGoalPolicy,
    LostTargetSearch as CoreLostTargetSearch, SearchAction,
};
use lingtu_follow_core::{
    CameraIntrinsics, DepthBuffer, DepthPixels, ObservationStatus, SemanticObservation,
};
use pyo3::buffer::{ElementType, PyUntypedBuffer};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyBytes;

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
    let pixels = if is_f32 {
        DepthPixels::F32(read_f32_vec(depth_arr)?)
    } else {
        DepthPixels::U16(read_u16_vec(depth_arr)?)
    };
    let cam_info = (fx.is_finite() && fy.is_finite() && fx > 0.0 && fy > 0.0).then_some(CameraIntrinsics {
        width,
        height,
        fx,
        fy,
        cx,
        cy,
        depth_scale: scale_m,
        dist: dist.unwrap_or([0.0; 5]),
    });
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

