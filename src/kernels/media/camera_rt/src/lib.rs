//! Pure-Rust camera SHM/Zenoh publisher, H.264 encoder daemon, and WebRTC supervisor.

pub mod camera_dds;
pub mod encoder;
pub mod record;
pub mod settings;
pub mod shm;
pub mod signals;
pub mod supervisor;
pub mod transform;
pub mod video_enc;

#[cfg(test)]
mod tests;
