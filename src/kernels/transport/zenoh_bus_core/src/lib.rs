//! Pure-Rust rlib transport core for LingTu daemons.
//!
//! Separated from `lingtu_zenoh_bus` (`cdylib` + `staticlib` C ABI) so pure-Rust
//! services link an `rlib` without triggering multi-hundred-megabyte C ABI artifacts.

pub mod cdr;
pub mod generated;
pub mod qos;
pub mod session;

pub use cdr::{CdrDecode, CdrEncode, CdrError, CdrReader, CdrResult, CdrWriter};
pub use qos::{QosProfile, QosSpec};
pub use session::{
    BusLivelinessToken, BusPublisher, BusQuerier, BusQueryable, BusSession, BusSubscriber,
    ConnectivityInfo, LinkInfo, PublisherStats, ReceivedSample, SubscriberStats, TypedPublisher,
    TypedSubscriber,
};
