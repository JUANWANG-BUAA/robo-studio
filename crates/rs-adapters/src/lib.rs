//! `rs-adapters`: Data source adapters for RoboStudio.
//!
//! - `traits`: Extensible `DataSourceAdapter` trait, `DataSourceManifest`, and `ZenohRos2PluginStub`
//! - `slam_demo`: High-density 3D architectural campus SLAM benchmark with coupled LiDAR + camera + VLA/VLM
//! - `open_dataset`: Universal adapter for real open-source PCD/PLY/BIN clouds, KITTI/TUM trajectories & MCAP
//! - `foxglove_ws`: Pure-std RFC 6455 client for `simplecar-rs` Foxglove WebSocket v1
//! - `mcap_source`: O(log N) time-travel playback adapter for `.mcap` + sibling KITTI assets
//! - `simplecar_http`: Pure-std HTTP/1.1 proxy client for `simplecar-rs` REST API
//! - `dds_rtps`: Native pure-std OMG RTPS 2.3 / DDS UDP discovery & CDR listener
//! - `dds_frag`: OMG RTPS 2.3 `DATA_FRAG (0x16)` reassembly + `HEARTBEAT`/`ACKNACK`
//! - `ros1_bridge`: Native pure-std ROS 1 Master XML-RPC + TCPROS client

pub mod dds_frag;
pub mod dds_rtps;
pub mod foxglove_ws;
pub mod mcap_source;
pub mod open_dataset;
pub mod ros1_bridge;
pub mod simplecar_http;
pub mod slam_demo;
pub mod traits;
pub mod zenoh_bridge;
