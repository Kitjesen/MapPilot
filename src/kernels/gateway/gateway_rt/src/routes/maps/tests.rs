use std::fs;
use std::sync::Arc;

use axum::extract::State;
use http::StatusCode;

use crate::http_util::JsonBody;
use crate::state::GatewayState;

use super::*;
use crate::state::GatewayConfig;
use crate::zenoh_bridge::OfflineMockBackend;

// Failed SLAM relocalization on load must return 503 and leave map_loaded untouched.
#[tokio::test]
async fn load_map_fails_on_slam_error() {
    let dir = std::env::temp_dir().join(format!(
        "lingtu_gw_load_map_test_{}",
        std::process::id()
    ));
    let map_dir = dir.join("demo_map");
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&map_dir).unwrap();
    fs::write(map_dir.join("map.pcd"), b"dummy").unwrap();

    let mock = OfflineMockBackend::new();
    mock.set_fail_slam_action(Some("start-localization".to_owned()));
    let mut cfg = GatewayConfig::default();
    cfg.maps_dir = dir.clone();
    let state = GatewayState::new(cfg, mock);

    let resp = post_load_map(
        State(Arc::clone(&state)),
        JsonBody(LoadMapRequest {
            name: "demo_map".to_owned(),
            relocalize: Some(true),
        }),
    )
    .await;

    assert_eq!(resp.status(), StatusCode::SERVICE_UNAVAILABLE);
    assert!(!state.telemetry.read().localization.map_loaded);
    assert!(state.telemetry.read().map_runtime.active_map_id.is_none());
    let _ = fs::remove_dir_all(&dir);
}
