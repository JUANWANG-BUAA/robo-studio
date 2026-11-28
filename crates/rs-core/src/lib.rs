//! `rs-core`: Zero-bloat core primitives for RoboStudio.
//!
//! Includes:
//! - `wire`: `RSB1` little-endian binary WebSocket wire protocol (`0x01..=0x07`)
//! - `voxel`: Incremental 3D `VoxelHashMap` for zero-duplication point cloud streaming
//! - `tf`: SE(3) transforms, ZYX Euler <-> Quaternion, SLERP, and kinematic `TfTree`
//! - `slam`: `PoseGraph` data structures and ATE/RPE trajectory accuracy metrics
//! - `mcap_reader`: Pure-std MCAP v0 binary parser with O(log N) `BTreeMap` time index
//! - `dataset`: Pure-std PCD v0.7 (ascii/binary/LZF binary_compressed), PLY, KITTI & TUM parsers
//! - `store`: Thread-safe `StudioStore` and `ExtrinsicsConfig`
//! - `ws_codec`: Pure-std RFC 3174 SHA-1, RFC 4648 Base64, and RFC 6455 WebSocket framing

pub mod dataset;
pub mod mcap_reader;
pub mod slam;
pub mod store;
pub mod tf;
pub mod voxel;
pub mod wire;
pub mod ws_codec;
