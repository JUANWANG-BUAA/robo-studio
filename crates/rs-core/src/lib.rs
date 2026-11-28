//! `rs-core`: Zero-bloat core primitives for RoboStudio.
//!
//! Includes:
//! - `wire`: `RSB1` little-endian binary WebSocket wire protocol (`0x01..=0x0A`)
//! - `voxel`: Incremental 3D `VoxelHashMap` for zero-duplication point cloud streaming
//! - `octree`: Multi-million-point 3-level Spatial Octree LOD pyramid (`0.60m / 0.25m / 0.08m`)
//! - `jpeg`: Pure-Rust Baseline Sequential DCT JPEG (SOF0 4:2:0) encoder
//! - `cdr`: Pure-Rust OMG CDR (LE/BE) ROS 2 Humble/Jazzy message decoders & encoders
//! - `cdr_dynamic`: Dynamic ROS 2 `.msg` schema parser & OMG CDR runtime reflection
//! - `h264`: Pure-Rust ITU-T H.264 Baseline Profile Level 3.0 (`avc1.42001e`) Annex-B encoder
//! - `h264_nal`: Zero-transcode H.264/H.265 NAL parser, AVCC-to-Annex-B converter & SPS/PPS cache
//! - `ik`: Pure-Rust 6-DoF Damped-Least-Squares (Levenberg-Marquardt) Inverse Kinematics for SO-101
//! - `stl_mesh`: Procedural high-detail Binary STL robot meshes for `package://` serving
//! - `tf`: SE(3) transforms, ZYX Euler <-> Quaternion, SLERP, and kinematic `TfTree`
//! - `slam`: `PoseGraph` data structures and ATE/RPE trajectory accuracy metrics
//! - `mcap_reader`: Pure-std + `ruzstd`/`lz4_flex` MCAP v0 reader with O(log N) `BTreeMap` time index
//! - `mcap_stream`: Out-of-core MCAP v0 disk indexer with bounded LRU chunk cache
//! - `mcap_writer`: Pure-std streaming MCAP v0 binary writer with IEEE 802.3 CRC-32 verification
//! - `rosbag1`: Pure-Rust ROS 1 `.bag` v2.0 binary reader (uncompressed + LZ4), decoders & demo generator
//! - `signals`: Thread-safe multi-source scalar time-series ring buffer (`SignalBus`)
//! - `dataset`: Pure-std PCD v0.7 (ascii/binary/LZF), PLY + 3DGS PLY, KITTI & TUM parsers
//! - `store`: Thread-safe `StudioStore`, episode ring buffer, Octree LOD, and `ExtrinsicsConfig`
//! - `ws_codec`: Pure-std RFC 3174 SHA-1, RFC 4648 Base64, and RFC 6455 WebSocket framing

pub mod cdr;
pub mod cdr_dynamic;
pub mod dataset;
pub mod h264;
pub mod h264_nal;
pub mod ik;
pub mod jpeg;
pub mod mcap_reader;
pub mod mcap_stream;
pub mod mcap_writer;
pub mod octree;
pub mod rosbag1;
pub mod signals;
pub mod slam;
pub mod stl_mesh;
pub mod store;
pub mod tf;
pub mod voxel;
pub mod wire;
pub mod ws_codec;
