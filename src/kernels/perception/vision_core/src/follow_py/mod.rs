//! PyO3 bindings delegating follow policy, lost-target search, person counting, candidate geometry,
//! review parsing, ByteTrack, `TriLockFollowEngine`, and JPEG encoding to `lingtu_follow_core` (`#![forbid(unsafe_code)]`).

mod engine;
mod policy;

pub use engine::{
    decode_yolo_person, preprocess_dino_crop, PyOcSortByteTracker, PyTriLockFollowEngine,
};
pub use policy::{
    candidate_depth_stats, parse_person_review, wrap_angle, PyFollowGoalPolicy,
    PyLostTargetSearch, PyPersonTrackCounter,
};

use lingtu_follow_core::codec::encode_bgr_jpeg as core_encode_bgr_jpeg;
use lingtu_follow_core::{Detection2D, Detection3D, FollowAction, ImageBgr};
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;
use pyo3::types::PyBytes;
use serde_json::{json, Value};

use crate::py_array::read_u8_vec;

#[pyfunction]
#[pyo3(signature = (bgr, quality = 80))]
pub fn encode_bgr_jpeg(
    py: Python<'_>,
    bgr: &Bound<'_, PyAny>,
    quality: u8,
) -> PyResult<Py<PyBytes>> {
    let shape: Vec<usize> = bgr.getattr("shape")?.extract()?;
    if shape.len() != 3 || shape[2] != 3 {
        return Err(PyValueError::new_err("bgr image must have shape (H, W, 3)"));
    }
    let h = shape[0] as u32;
    let w = shape[1] as u32;
    let raw = read_u8_vec(bgr)?;
    let jpg = core_encode_bgr_jpeg(&raw, w, h, quality).map_err(PyValueError::new_err)?;
    Ok(PyBytes::new(py, &jpg).unbind())
}

fn read_bgr_image(bgr: &Bound<'_, PyAny>) -> PyResult<ImageBgr> {
    let shape: Vec<usize> = bgr.getattr("shape")?.extract()?;
    if shape.len() != 3 || shape[2] != 3 || shape[0] == 0 || shape[1] == 0 {
        return Err(PyValueError::new_err(
            "bgr image must have non-empty shape (H, W, 3)",
        ));
    }
    let h = shape[0] as u32;
    let w = shape[1] as u32;
    let data = read_u8_vec(bgr)?;
    let img = ImageBgr {
        width: w,
        height: h,
        data,
    };
    if !img.is_valid() {
        return Err(PyValueError::new_err("bgr buffer shorter than H*W*3"));
    }
    Ok(img)
}

fn parse_detections_2d(detections_json: &str) -> PyResult<Vec<Detection2D>> {
    let vals: Vec<Value> = serde_json::from_str(detections_json)
        .map_err(|e| PyValueError::new_err(format!("invalid detections_json: {e}")))?;
    let mut out = Vec::with_capacity(vals.len());
    for item in vals {
        let Some(bx) = item.get("bbox").and_then(Value::as_array) else {
            return Err(PyValueError::new_err("detection missing bbox array"));
        };
        if bx.len() < 4 {
            return Err(PyValueError::new_err("detection bbox must have 4 elements"));
        }
        let bbox = [
            bx[0].as_f64().unwrap_or(0.0) as f32,
            bx[1].as_f64().unwrap_or(0.0) as f32,
            bx[2].as_f64().unwrap_or(0.0) as f32,
            bx[3].as_f64().unwrap_or(0.0) as f32,
        ];
        let score = item
            .get("score")
            .and_then(Value::as_f64)
            .unwrap_or(0.0) as f32;
        let label = item
            .get("label")
            .and_then(Value::as_str)
            .unwrap_or("person")
            .to_owned();
        let class_id = item.get("class_id").and_then(Value::as_i64).unwrap_or(0) as i32;
        let track_id = item.get("track_id").and_then(Value::as_i64);
        let dino_feature = item
            .get("dino_feature")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_f64().map(|x| x as f32))
                    .collect()
            });
        out.push(Detection2D {
            bbox,
            score,
            label,
            class_id,
            track_id,
            dino_feature,
        });
    }
    Ok(out)
}

fn parse_detections_3d(detections_json: &str, default_ts: f64) -> PyResult<Vec<Detection3D>> {
    let vals: Vec<Value> = serde_json::from_str(detections_json)
        .map_err(|e| PyValueError::new_err(format!("invalid detections_json: {e}")))?;
    let mut out = Vec::with_capacity(vals.len());
    for item in vals {
        let id = item
            .get("id")
            .and_then(Value::as_str)
            .unwrap_or("")
            .to_owned();
        let label = item
            .get("label")
            .and_then(Value::as_str)
            .unwrap_or("person")
            .to_owned();
        let confidence = item
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.0);
        let bx = item
            .get("bbox_2d")
            .and_then(Value::as_array)
            .ok_or_else(|| PyValueError::new_err("detection missing bbox_2d array"))?;
        if bx.len() < 4 {
            return Err(PyValueError::new_err("bbox_2d must have 4 elements"));
        }
        let bbox_2d = [
            bx[0].as_f64().unwrap_or(0.0),
            bx[1].as_f64().unwrap_or(0.0),
            bx[2].as_f64().unwrap_or(0.0),
            bx[3].as_f64().unwrap_or(0.0),
        ];
        let position = item.get("position").and_then(Value::as_array).and_then(|arr| {
            (arr.len() >= 3).then(|| {
                [
                    arr[0].as_f64().unwrap_or(f64::NAN),
                    arr[1].as_f64().unwrap_or(f64::NAN),
                    arr[2].as_f64().unwrap_or(f64::NAN),
                ]
            })
        });
        let dino_feature = item
            .get("dino_feature")
            .and_then(Value::as_array)
            .map(|arr| {
                arr.iter()
                    .filter_map(|v| v.as_f64().map(|x| x as f32))
                    .collect()
            });
        let ts = item.get("ts").and_then(Value::as_f64).unwrap_or(default_ts);
        out.push(Detection3D {
            id,
            label,
            confidence,
            bbox_2d,
            position,
            dino_feature,
            ts,
        });
    }
    Ok(out)
}

fn actions_to_json(actions: &[FollowAction]) -> PyResult<String> {
    let arr: Vec<Value> = actions
        .iter()
        .map(|act| match act {
            FollowAction::PublishGoal {
                x,
                y,
                z,
                yaw,
                task_id,
                request_id,
                product_session_id,
            } => json!({
                "type": "publish_goal",
                "x": x,
                "y": y,
                "z": z,
                "yaw": yaw,
                "task_id": task_id,
                "request_id": request_id,
                "product_session_id": product_session_id,
            }),
            FollowAction::CancelGoals {
                task_ids,
                reason,
                product_session_id,
            } => json!({
                "type": "cancel_goals",
                "task_ids": task_ids,
                "reason": reason,
                "product_session_id": product_session_id,
            }),
            FollowAction::RunVlmVerify {
                request_id,
                generation,
                description,
                candidate_id,
                source_ts,
                deadline_mono,
                budget_s,
                ..
            } => json!({
                "type": "run_vlm_verify",
                "request_id": request_id,
                "generation": generation,
                "description": description,
                "candidate_id": candidate_id,
                "source_ts": source_ts,
                "deadline_mono": deadline_mono,
                "budget_s": budget_s,
            }),
            FollowAction::RunVlmSelect {
                generation,
                description,
                clip_scores,
                budget_s,
                ..
            } => json!({
                "type": "run_vlm_select",
                "generation": generation,
                "description": description,
                "clip_scores": clip_scores,
                "budget_s": budget_s,
            }),
            FollowAction::RunCandidateReview {
                generation,
                follow_task_id,
                observation_sequence,
                candidates,
                budget_s,
                ..
            } => json!({
                "type": "run_candidate_review",
                "generation": generation,
                "follow_task_id": follow_task_id,
                "observation_sequence": observation_sequence,
                "candidates": candidates,
                "budget_s": budget_s,
            }),
            FollowAction::PublishStatus(val) => json!({
                "type": "publish_status",
                "status": val,
            }),
            FollowAction::TaskTerminated {
                follow_task_id,
                reason,
            } => json!({
                "type": "task_terminated",
                "follow_task_id": follow_task_id,
                "reason": reason,
            }),
        })
        .collect();
    serde_json::to_string(&arr).map_err(|e| PyValueError::new_err(e.to_string()))
}

