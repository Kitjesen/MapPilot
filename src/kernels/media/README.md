# Camera & Video Streaming (`src/kernels/media/`)

Pure-Rust camera DDS/SHM publisher, H.264 encoder supervisor, and str0m WebRTC/WHEP server (zero GStreamer runtime dependency).

| Crate | Path | Outputs | Role |
| --- | --- | --- | --- |
| `lingtu_camera_rt` | [`camera_rt/`](camera_rt/Cargo.toml) | `rlib`, bins `lingtu_camera_dds`, `lingtu_video_enc`, `lingtu_camera_webrtc` | Camera SHM/Zenoh publishing, H.264 encoding, and WebRTC supervisor (`lt-camera.service`). |
| `lingtu_whep` | [`whep_server/`](whep_server/Cargo.toml) | `rlib`, bin `lingtu_whep` | Pure-Rust `str0m` + Zenoh WHEP live video streaming server. |

Build commands and encoder selection live in [`scripts/build/README.md`](../../../scripts/build/README.md) and `config/video.env.example`.
