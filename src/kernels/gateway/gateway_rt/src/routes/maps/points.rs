use std::sync::Arc;

use axum::body::Body;
use axum::extract::{Request, State};
use axum::response::Response;
use http::{header, HeaderValue, StatusCode};
use lingtu_pointcloud_codec::codec::{encode_v2_into, plan_v2_encode};
use serde_json::json;

use crate::http_util::{json_response, parse_query_map, unix_now_s};
use crate::state::GatewayState;

pub async fn get_map_points(State(state): State<Arc<GatewayState>>) -> Response {
    let pts: Vec<[f32; 3]> = state.cloud.lock().scene_cache.points_slice().to_vec();
    let count = pts.len();
    json_response(StatusCode::OK, json!({"count": count, "points": pts}))
}

pub async fn get_global_map_points(State(state): State<Arc<GatewayState>>, req: Request) -> Response {
    let q = parse_query_map(req.uri());
    let max_points = q
        .get("max_points")
        .and_then(|s| s.parse::<usize>().ok())
        .unwrap_or(80_000)
        .clamp(1, 200_000);
    let format = q
        .get("format")
        .map(String::as_str)
        .unwrap_or("json");

    let (pts, total_points, epoch, seq) = {
        let guard = state.cloud.lock();
        let all = guard.scene_cache.points_slice();
        let total = all.len();
        let sampled: Vec<[f32; 3]> = if total <= max_points {
            all.to_vec()
        } else {
            let stride = total.div_ceil(max_points);
            all.iter()
                .step_by(stride)
                .take(max_points)
                .copied()
                .collect()
        };
        (sampled, total, guard.epoch, guard.map_sequence)
    };

    let meta = json!({
        "frame_id": "map",
        "epoch": epoch,
        "sequence": seq,
        "count": pts.len(),
        "total_points": total_points,
        "source": if state.backend.is_live_zenoh() { "zenoh_map_scene" } else { "gateway_cache" },
        "ts": unix_now_s(),
    });

    if format == "binary" {
        let mut flat = Vec::with_capacity(pts.len() * 3);
        for p in &pts {
            flat.extend_from_slice(p);
        }
        let fid = b"map";
        let stamp_s = unix_now_s();
        let frame_bytes = match plan_v2_encode(
            &flat,
            pts.len() as u32,
            0.002,
            false,
            fid.len() as u8,
            stamp_s,
            1,
        ) {
            Ok(plan) => {
                let mut buf = vec![0u8; plan.total_len];
                if encode_v2_into(
                    &mut buf,
                    &flat,
                    pts.len() as u32,
                    None,
                    fid,
                    epoch,
                    seq,
                    stamp_s,
                    1,
                    &plan,
                )
                .is_ok()
                {
                    buf
                } else {
                    Vec::new()
                }
            }
            Err(_) => Vec::new(),
        };
        let mut resp = Response::new(Body::from(frame_bytes));
        *resp.status_mut() = StatusCode::OK;
        resp.headers_mut().insert(
            header::CONTENT_TYPE,
            HeaderValue::from_static("application/octet-stream"),
        );
        resp.headers_mut()
            .insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
        if let Ok(hdr) = HeaderValue::from_str(&meta.to_string()) {
            resp.headers_mut().insert(
                header::HeaderName::from_static("x-lingtu-global-mapping"),
                hdr,
            );
        }
        return resp;
    }

    json_response(
        StatusCode::OK,
        json!({
            "schema_version": 1,
            "ok": true,
            "frame_id": "map",
            "epoch": epoch,
            "sequence": seq,
            "count": pts.len(),
            "total_points": total_points,
            "layout": "xyz_rows",
            "points": pts,
            "ts": unix_now_s(),
        }),
    )
}

pub async fn post_map_cloud_reset(State(state): State<Arc<GatewayState>>) -> Response {
    let _ = state.reset_cloud_cache();
    let backend = Arc::clone(&state.backend);
    let _ = tokio::task::spawn_blocking(move || backend.clear_cloud()).await;
    json_response(StatusCode::OK, json!({"ok": true, "cleared": true}))
}
