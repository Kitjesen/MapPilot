//! Default camera and video settings matching `config/system/settings/camera.yaml`.

pub const COLOR_WIDTH: u32 = 640;
pub const COLOR_HEIGHT: u32 = 480;
pub const COLOR_FPS: u32 = 30;
pub const DEPTH_WIDTH: u32 = 640;
pub const DEPTH_HEIGHT: u32 = 480;
pub const DEPTH_FPS: u32 = 30;
pub const CAPTURE_STALE_TIMEOUT_MS: i32 = 15_000;

pub const SHM_COLOR: &str = "/lingtu_camera_color";
pub const SHM_DEPTH: &str = "/lingtu_camera_depth";
pub const SHM_INFO: &str = "/lingtu_camera_info";
pub const SHM_SLOTS: u32 = 16;
pub const SHM_MIN_SLOT_BYTES: u32 = 1_048_576;
pub const SHM_PUBLISH_IMAGE_DDS: bool = false;

pub const VIDEO_LISTEN: &str = "http://127.0.0.1:9090";
pub const VIDEO_FPS: u32 = 20;
pub const VIDEO_MIN_BITRATE: u32 = 600_000;
pub const VIDEO_START_BITRATE: u32 = 2_500_000;
pub const VIDEO_MAX_BITRATE: u32 = 4_000_000;
pub const VIDEO_MAX_AGE_MS: u32 = 250;
pub const VIDEO_IDLE_TIMEOUT_MS: u32 = 0;
pub const VIDEO_METRICS_INTERVAL_MS: u32 = 1_000;
pub const VIDEO_METRICS_FILE: &str = "/dev/null";
pub const VIDEO_STUN_SERVER: &str = "";

pub const CAMERA_STATUS_FILE: &str = "/dev/shm/lingtu/camera_status.json";
pub const VIDEO_STATUS_FILE: &str = "/dev/shm/lingtu/video_status.json";

pub fn default_shm_slot_capacity() -> u32 {
    let color_bytes = COLOR_WIDTH * COLOR_HEIGHT * 3;
    let depth_bytes = DEPTH_WIDTH * DEPTH_HEIGHT * 2;
    SHM_MIN_SLOT_BYTES.max(color_bytes).max(depth_bytes)
}
