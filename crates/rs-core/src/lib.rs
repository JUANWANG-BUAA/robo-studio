//! `rs-core`: Zero-bloat core primitives for RoboStudio.
//!
//! Includes:
//! - `wire`: `RSB1` little-endian binary WebSocket wire protocol (`0x01..=0x0A`)
//! - `voxel`: Incremental 3D `VoxelHashMap` for zero-duplication point cloud streaming
//! - `octree`: Multi-million-point 3-level Spatial Octree LOD pyramid (`0.60m / 0.25m / 0.08m`)
//! - `jpeg`: Pure-Rust Baseline Sequential DCT JPEG (SOF0 4:2:0) encoder
//! - `cdr`: Pure-Rust OMG CDR (LE/BE) ROS 2 Humble/Jazzy message decoders & encoders
//! - `tf`: SE(3) transforms, ZYX Euler <-> Quaternion, SLERP, and kinematic `TfTree`
//! - `slam`: `PoseGraph` data structures and ATE/RPE trajectory accuracy metrics
//! - `mcap_reader`: Pure-std + `ruzstd`/`lz4_flex` MCAP v0 reader with O(log N) `BTreeMap` time index
//! - `mcap_writer`: Pure-std streaming MCAP v0 binary writer with IEEE 802.3 CRC-32 verification
//! - `dataset`: Pure-std PCD v0.7 (ascii/binary/LZF), PLY + 3DGS PLY, KITTI & TUM parsers
//! - `store`: Thread-safe `StudioStore`, episode ring buffer, Octree LOD, and `ExtrinsicsConfig`
//! - `ws_codec`: Pure-std RFC 3174 SHA-1, RFC 4648 Base64, and RFC 6455 WebSocket framing

pub mod cdr;
pub mod dataset;
pub mod jpeg;
pub mod mcap_reader;
pub mod mcap_writer;
pub mod octree;
pub mod slam;
pub mod store;
pub mod tf;
pub mod voxel;
pub mod wire;
pub mod ws_codec;
