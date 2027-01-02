//! PyO3 bindings for `OcSortByteTracker`, `TriLockFollowEngine`, and `decode_yolo_person`.

use lingtu_follow_core::byte_track::{
    decode_yolo_person as core_decode_yolo_person, ByteTracker2D as CoreByteTracker2D,
};
use lingtu_follow_core::codec::preprocess_dino_crop as core_preprocess_dino_crop;
use lingtu_follow_core::engine::FollowEngine as CoreFollowEngine;
use lingtu_follow_core::{
    FollowConfig, GoalAdmissionUpdate, NavGoalUpdate, ObservationStatus, RobotPose,
    SemanticObservation,
};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use serde_json::{json, Value};

use super::{actions_to_json, parse_detections_2d, parse_detections_3d, read_bgr_image};
use crate::py_array::{make_f32_array4, read_f32_vec};

#[pyclass(name = "OcSortByteTracker")]
pub struct PyOcSortByteTracker {
    inner: CoreByteTracker2D,
}

#[pymethods]
impl PyOcSortByteTracker {
    #[new]
    #[pyo3(signature = (frame_rate = 15, track_thresh = 0.45, low_thresh = 0.10, match_thresh = 0.50, track_buffer = 30, second_match_thresh = 0.80, unconfirmed_match_thresh = 0.50))]
    fn new(
        frame_rate: u32,
        track_thresh: f64,
        low_thresh: f64,
        match_thresh: f64,
        track_buffer: u32,
        second_match_thresh: f64,
        unconfirmed_match_thresh: f64,
    ) -> Self {
        Self {
            inner: CoreByteTracker2D::new(
                frame_rate,
                track_thresh,
                low_thresh,
                match_thresh,
                track_buffer,
                second_match_thresh,
                unconfirmed_match_thresh,
            ),
        }
    }

    fn reset(&mut self) {
        self.inner.reset();
    }

    #[pyo3(signature = (track_id, feature, score = 1.0))]
    fn update_track_appearance(
        &mut self,
        track_id: i64,
        feature: &Bound<'_, PyAny>,
        score: f32,
    ) -> PyResult<()> {
        let feat = if feature.hasattr("__array_interface__")? {
            read_f32_vec(feature)?
        } else {
            feature.extract::<Vec<f32>>()?
        };
        self.inner.update_track_appearance(track_id, &feat, score);
        Ok(())
    }

    fn has_missed_tracks_with_appearance(&self) -> bool {
        self.inner.has_missed_tracks_with_appearance()
    }

    #[pyo3(signature = (detections_json, bgr = None, ts = None, yaw_delta_rad = None, fx = 600.0))]
    fn update(
        &mut self,
        detections_json: &str,
        bgr: Option<&Bound<'_, PyAny>>,
        ts: Option<f64>,
        yaw_delta_rad: Option<f64>,
        fx: f64,
    ) -> PyResult<String> {
        let dets = parse_detections_2d(detections_json)?;
        let frame = bgr.map(read_bgr_image).transpose()?;
        let out = self.inner.update_with_yaw_delta_indexed(
            &dets,
            frame.as_ref(),
            ts,
            yaw_delta_rad.unwrap_or(0.0) as f32,
            fx as f32,
        );
        let serialized: Vec<Value> = out
            .into_iter()
            .map(|(det_idx, d)| {
                let mut val = serde_json::to_value(&d)?;
                if let Some(obj) = val.as_object_mut() {
                    obj.insert("det_idx".to_owned(), json!(det_idx));
                }
                Ok(val)
            })
            .collect::<Result<Vec<Value>, serde_json::Error>>()
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        serde_json::to_string(&serialized).map_err(|e| PyValueError::new_err(e.to_string()))
    }
}

#[pyclass(name = "TriLockFollowEngine")]
pub struct PyTriLockFollowEngine {
    inner: CoreFollowEngine,
}

#[pymethods]
impl PyTriLockFollowEngine {
    #[new]
    #[pyo3(signature = (product_session_id, follow_distance = 1.5, goal_deadband_m = 0.25, lost_timeout_s = 5.0, lost_search_enabled = true))]
    fn new(
        product_session_id: String,
        follow_distance: f64,
        goal_deadband_m: f64,
        lost_timeout_s: f64,
        lost_search_enabled: bool,
    ) -> Self {
        let cfg = FollowConfig {
            product_session_id,
            follow_distance,
            target_distance: follow_distance,
            goal_deadband_m,
            lost_timeout_s,
            lost_search_enabled,
            ..FollowConfig::default()
        };
        Self {
            inner: CoreFollowEngine::new(cfg),
        }
    }

    fn set_capabilities(
        &mut self,
        detector_ready: bool,
        has_clip: bool,
        has_dino: bool,
        has_vlm: bool,
    ) {
        self.inner
            .set_capabilities(detector_ready, has_clip, has_dino, has_vlm);
    }

    #[pyo3(signature = (description, target_id = "", request_id = "", client_id = "python", require_confirmation = false, now_wall = 0.0, now_mono = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn start_follow(
        &mut self,
        description: &str,
        target_id: &str,
        request_id: &str,
        client_id: &str,
        require_confirmation: bool,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<(String, String)> {
        let (receipt, actions) = self.inner.start_follow(
            description,
            target_id,
            request_id,
            client_id,
            require_confirmation,
            now_wall,
            now_mono,
        );
        let rcpt_str =
            serde_json::to_string(&receipt).map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok((rcpt_str, actions_to_json(&actions)?))
    }

    #[pyo3(signature = (follow_task_id, product_session_id, refresh = false, now_wall = 0.0, now_mono = 0.0))]
    fn get_follow_selection(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        refresh: bool,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<(String, String)> {
        let (sel, actions) = self.inner.get_follow_selection(
            follow_task_id,
            product_session_id,
            refresh,
            now_wall,
            now_mono,
        );
        let sel_str =
            serde_json::to_string(&sel).map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok((sel_str, actions_to_json(&actions)?))
    }

    #[pyo3(signature = (follow_task_id, product_session_id, target_id, observation_sequence, request_id = "", now_wall = 0.0, now_mono = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn confirm_follow_target(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        target_id: &str,
        observation_sequence: u64,
        request_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<(String, String)> {
        let (receipt, actions) = self.inner.confirm_follow_target(
            follow_task_id,
            product_session_id,
            target_id,
            observation_sequence,
            request_id,
            now_wall,
            now_mono,
        );
        let rcpt_str =
            serde_json::to_string(&receipt).map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok((rcpt_str, actions_to_json(&actions)?))
    }

    #[pyo3(signature = (follow_task_id = "", product_session_id = "", now_wall = 0.0, now_mono = 0.0))]
    fn stop_servo(
        &mut self,
        follow_task_id: &str,
        product_session_id: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<(String, String)> {
        let (receipt, actions) =
            self.inner
                .stop_servo(follow_task_id, product_session_id, now_wall, now_mono);
        let rcpt_str =
            serde_json::to_string(&receipt).map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok((rcpt_str, actions_to_json(&actions)?))
    }

    #[pyo3(signature = (sequence, source_ts, status = "positive", map_id = "", content_epoch = 0, robot_pose_xyzyaw = None, detections_json = "[]", bgr = None, now_wall = 0.0, now_mono = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn on_observation(
        &mut self,
        sequence: u64,
        source_ts: f64,
        status: &str,
        map_id: &str,
        content_epoch: i64,
        robot_pose_xyzyaw: Option<(f64, f64, f64, f64)>,
        detections_json: &str,
        bgr: Option<&Bound<'_, PyAny>>,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<String> {
        let detections = parse_detections_3d(detections_json, source_ts)?;
        let image = bgr.map(read_bgr_image).transpose()?;
        let robot_pose = robot_pose_xyzyaw.map(|(x, y, z, yaw)| RobotPose {
            x,
            y,
            z,
            yaw,
            frame_id: "map".to_owned(),
        });
        let obs = SemanticObservation {
            product_session_id: self.inner.product_session_id().to_owned(),
            sequence,
            source_generation: 1,
            map_id: map_id.to_owned(),
            content_epoch,
            status: ObservationStatus::parse(status),
            reason: String::new(),
            source_ts,
            robot_pose,
            map_from_camera: None,
            camera_info: None,
            image,
            depth: None,
            detections,
        };
        let actions = self.inner.on_observation(obs, now_wall, now_mono);
        actions_to_json(&actions)
    }

    #[pyo3(signature = (action, task_id, request_id, accepted, state, reason = "", now_wall = 0.0, now_mono = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn on_goal_admission(
        &mut self,
        action: &str,
        task_id: &str,
        request_id: &str,
        accepted: bool,
        state: &str,
        reason: &str,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<String> {
        let update = GoalAdmissionUpdate {
            action: action.to_owned(),
            task_id: task_id.to_owned(),
            request_id: request_id.to_owned(),
            accepted,
            admission_unconfirmed: false,
            state: state.to_owned(),
            reason: reason.to_owned(),
        };
        let actions = self.inner.on_goal_admission(&update, now_wall, now_mono);
        actions_to_json(&actions)
    }

    #[pyo3(signature = (task_id, request_id, state_name, reason = "", terminal = false, ts = 0.0, now_wall = 0.0, now_mono = 0.0))]
    #[allow(clippy::too_many_arguments)]
    fn on_navigation_goal_status(
        &mut self,
        task_id: &str,
        request_id: &str,
        state_name: &str,
        reason: &str,
        terminal: bool,
        ts: f64,
        now_wall: f64,
        now_mono: f64,
    ) -> PyResult<String> {
        let update = NavGoalUpdate {
            task_id: task_id.to_owned(),
            request_id: request_id.to_owned(),
            state_name: state_name.to_owned(),
            reason: reason.to_owned(),
            terminal,
            ts,
        };
        let actions = self
            .inner
            .on_navigation_goal_status(&update, now_wall, now_mono);
        actions_to_json(&actions)
    }

    fn tick_watchdog(&mut self, now_wall: f64, now_mono: f64) -> PyResult<String> {
        let actions = self.inner.tick_watchdog(now_wall, now_mono);
        actions_to_json(&actions)
    }

    #[pyo3(signature = (now_wall = 0.0, now_mono = 0.0))]
    fn get_servo_status(&self, now_wall: f64, now_mono: f64) -> PyResult<String> {
        let st = self.inner.get_servo_status(now_wall, now_mono);
        serde_json::to_string(&st).map_err(|e| PyValueError::new_err(e.to_string()))
    }
}

#[pyfunction]
#[pyo3(signature = (raw, image_width, image_height, scale, left, top, min_score = 0.25, iou_threshold = 0.45, min_box_size_px = 12, max_detections = 64))]
#[allow(clippy::too_many_arguments)]
pub fn decode_yolo_person(
    raw: &Bound<'_, PyAny>,
    image_width: u32,
    image_height: u32,
    scale: f64,
    left: i32,
    top: i32,
    min_score: f32,
    iou_threshold: f64,
    min_box_size_px: i32,
    max_detections: usize,
) -> PyResult<String> {
    let buf = read_f32_vec(raw)?;
    let dets = core_decode_yolo_person(
        &buf,
        image_width,
        image_height,
        scale,
        left,
        top,
        min_score,
        iou_threshold,
        min_box_size_px,
        max_detections,
    );
    let out: Vec<Value> = dets
        .into_iter()
        .map(|d| {
            json!({
                "bbox": d.bbox,
                "score": d.score,
                "label": d.label,
                "class_id": d.class_id,
            })
        })
        .collect();
    serde_json::to_string(&out).map_err(|e| PyValueError::new_err(e.to_string()))
}

#[pyfunction]
#[pyo3(signature = (bgr, input_size = 336))]
pub fn preprocess_dino_crop(
    py: Python<'_>,
    bgr: &Bound<'_, PyAny>,
    input_size: usize,
) -> PyResult<Py<PyAny>> {
    let image = read_bgr_image(bgr)?;
    let nchw = core_preprocess_dino_crop(&image, input_size).map_err(PyValueError::new_err)?;
    make_f32_array4(py, 1, 3, input_size, input_size, &nchw)
}
