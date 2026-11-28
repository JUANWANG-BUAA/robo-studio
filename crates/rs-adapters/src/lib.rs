//! `rs-adapters`: Data source adapters for RoboStudio.
//!
//! - `traits`: Extensible `DataSourceAdapter` trait, `DataSourceManifest`, and `ZenohRos2PluginStub`
//! - `slam_demo`: High-density 3D architectural campus SLAM benchmark with coupled LiDAR + camera
//! - `foxglove_ws`: Pure-std RFC 6455 client for `simplecar-rs` Foxglove WebSocket v1
//! - `mcap_source`: O(log N) time-travel playback adapter for `.mcap` + sibling KITTI assets
//! - `simplecar_http`: Pure-std HTTP/1.1 proxy client for `simplecar-rs` REST API

pub mod foxglove_ws;
pub mod mcap_source;
pub mod simplecar_http;
pub mod slam_demo;
pub mod traits;
