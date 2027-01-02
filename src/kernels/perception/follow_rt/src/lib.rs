//! Native Rust person-following runtime (`lingtu_follow_rt`), backends, and RGB-D intake.

pub mod backends;
pub mod depth_shm;
pub mod intake;
pub mod runtime;

#[cfg(test)]
mod tests;

pub use backends::{
    AppearanceBackend, DetectorBackend, MockAppearanceBackend, MockDetectorBackend, MockVlmBackend,
    OpenAiVlmBackend, RemoteVisionBackend, TrtDinoBackend, TrtYoloBackend, VlmBackend,
};
pub use depth_shm::DepthShmReader;
pub use intake::{
    camera_ray_shift_prior, pose_quat_to_mat4, pose_to_mat4, start_live_intake, CameraExtrinsics,
    LiveIntakeConfig, LiveIntakeHandle, LivePoseMapSnapshot, PoseMapProvider,
    RgbDPerceptionPipeline,
};
pub use runtime::{FollowGoalSink, FollowRuntime, FollowRuntimeConfig, NoopGoalSink};
