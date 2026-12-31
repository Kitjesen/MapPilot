//! Pure-Rust LingTu maps runtime: on-disk `MapStore`, v3 activation coordinator,
//! `LiveMapEngine` (`VoxelLayer` + `RollingOccupancyGrid` + `PersistentBlockGrid` + ESDF),
//! `SaveCoordinator` (SLAM snapshot handshake + DUFO/2D-grid commit), Zenoh `Queryable`
//! (`rt/maps/query`), `lingtu-mapctl`, and `mapd`.

pub mod activation;
pub mod capture_bundle;
pub mod live_engine;
pub mod save_coord;
pub mod service;
pub mod store;
