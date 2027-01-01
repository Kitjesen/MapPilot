//! LingTu Zenoh 1.x + SHM + OMG XCDR1 transport core.
//!
//! Provides:
//! - Native Rust API (`BusSession`, `BusPublisher`, `BusSubscriber`, `TypedPublisher<T>`, `TypedSubscriber<T>`)
//! - Generated OMG XCDR1 message codecs (`generated::messages`, `generated::topics`, `generated::enums`)
//! - Zero-external-dependency C ABI (`ffi`, `cdylib`) for Python `src/transport/zenoh_client.py`.

pub mod camera_shm;
pub mod cdr;
pub mod cloud;
pub mod ffi;
pub mod generated;
pub mod qos;
pub mod session;
pub mod telemetry;

pub use cdr::{CdrDecode, CdrEncode, CdrError, CdrReader, CdrResult, CdrWriter};
pub use cloud::{CloudXyzLayout, POINT_FIELD_FLOAT32};
pub use qos::{QosProfile, QosSpec};
pub use session::{
    BusLivelinessToken, BusPublisher, BusQuerier, BusQueryable, BusSession, BusSubscriber,
    ConnectivityInfo, LinkInfo, PublisherStats, ReceivedSample, SubscriberStats, TypedPublisher,
    TypedSubscriber,
};
pub use telemetry::{process_rss_bytes, sum_publisher_stats};
