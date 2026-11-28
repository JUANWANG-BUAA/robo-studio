//! Exact `RSB1` Little-Endian Binary Wire Protocol for `/ws/bin`.
//!
//! 20-byte base header on every binary frame:
//! - `[0..4]`: `b"RSB1"`
//! - `[4]`: `msg_type: u8` (`0x01..=0x07`)
//! - `[5..8]`: reserved `[0, 0, 0]`
//! - `[8..16]`: `timestamp_ns: u64` (LE)
//! - `[16..20]`: `seq: u32` (LE)

use serde::{Deserialize, Serialize};

use crate::slam::PoseGraph;

pub const RSB1_MAGIC: [u8; 4] = *b"RSB1";
pub const RSB1_BASE_HEADER_LEN: usize = 20;

pub const MSG_VOXEL_CHUNK_DELTA: u8 = 0x01;
pub const MSG_LIVE_SCAN_POINTS: u8 = 0x02;
pub const MSG_TF_BATCH: u8 = 0x03;
pub const MSG_POSE_GRAPH: u8 = 0x04;
pub const MSG_CAMERA_RGB24: u8 = 0x05;
pub const MSG_TELEMETRY_TIMELINE: u8 = 0x06;
pub const MSG_VLA_VLM_OVERLAY: u8 = 0x07;
pub const MSG_COMPRESSED_VIDEO_FRAME: u8 = 0x08;
pub const MSG_JOINT_STATES: u8 = 0x09;
pub const MSG_GAUSSIAN_SPLAT_BATCH: u8 = 0x0A;

pub const VOXEL_FLAG_RESET_MAP: u8 = 0x01;
pub const SPLAT_FLAG_RESET: u8 = 0x01;
pub const VIDEO_CODEC_JPEG: u8 = 0;
pub const VIDEO_CODEC_H264_ANNEXB: u8 = 1;
pub const VIDEO_CODEC_H265_ANNEXB: u8 = 2;
pub const VIDEO_FLAG_DELTA_FRAME: u8 = 0x80;

/// Encodes a video codec identifier (`0..=15`) with the keyframe/delta flag (`0x80` = delta).
#[inline]
pub fn video_codec_byte(codec: u8, is_keyframe: bool) -> u8 {
    if is_keyframe {
        codec & 0x0F
    } else {
        (codec & 0x0F) | VIDEO_FLAG_DELTA_FRAME
    }
}

/// Decodes a wire video codec byte into `(codec_id, is_keyframe)`.
#[inline]
pub fn decode_video_codec_byte(raw: u8) -> (u8, bool) {
    (raw & 0x0F, (raw & VIDEO_FLAG_DELTA_FRAME) == 0)
}

/// 14 × f32 LE (`56` bytes): `[cx, cy, cz, sx, sy, sz, qx, qy, qz, qw, r, g, b, opacity]`.
pub type GaussianSplat = [f32; 14];
pub const GAUSSIAN_SPLAT_STRIDE_BYTES: usize = 56;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct NavGoal {
    pub x: f32,
    pub y: f32,
    pub yaw: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
pub struct JointStatesPayload {
    pub robot_id: String,
    pub names: Vec<String>,
    pub positions: Vec<f32>,
    pub velocities: Vec<f32>,
    pub efforts: Vec<f32>,
    pub ee_target: [f32; 3],
    pub nav_goal: Option<NavGoal>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct VlmDetection2D {
    pub id: u32,
    pub label: String,
    pub confidence: f32,
    /// Normalized [x1, y1, x2, y2] in 0.0..=1.0
    pub bbox_norm: [f32; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct VlmBbox3D {
    pub id: u32,
    pub label: String,
    pub confidence: f32,
    /// Center [x, y, z] in ROS world meters
    pub center: [f32; 3],
    /// Size [lx, ly, lz] in meters
    pub size: [f32; 3],
    pub yaw_rad: f32,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct VlaActionStep {
    pub step: u32,
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub yaw_rad: f32,
    pub vx: f32,
    pub yaw_rate: f32,
    pub gripper: f32, // 0.0 closed .. 1.0 open
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize, Default)]
#[serde(default)]
pub struct VlaVlmOverlayPayload {
    pub prompt: String,
    pub policy_name: String,
    pub vlm_latency_ms: f32,
    pub vla_latency_ms: f32,
    pub detections_2d: Vec<VlmDetection2D>,
    pub bboxes_3d: Vec<VlmBbox3D>,
    pub action_chunk: Vec<VlaActionStep>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TfTransformWire {
    pub parent: String,
    pub child: String,
    pub t: [f64; 3],
    /// Quaternion `[x, y, z, w]`
    pub q: [f64; 4],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TfBatchPayload {
    pub transforms: Vec<TfTransformWire>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct TimelineMark {
    pub ts_ns: u64,
    pub label: String,
    /// `"loop"` | `"mark"` | `"warn"`
    pub kind: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StudioMetrics {
    pub scan_hz: f64,
    pub camera_fps: f64,
    pub map_voxels: u64,
    pub degeneracy: f64,
    pub ate_rmse_m: f64,
    pub rpe_rmse_m: f64,
    pub odom_x: f64,
    pub odom_y: f64,
    pub odom_z: f64,
    pub yaw_deg: f64,
    pub lift_mm: f64,
    pub gimbal_yaw: f64,
    pub gimbal_pitch: f64,
    pub gimbal_roll: f64,
    pub battery_soc: f64,
    pub battery_v: f64,
    pub speed_mps: f64,
    pub steering_deg: f64,
}

impl Default for StudioMetrics {
    fn default() -> Self {
        Self {
            scan_hz: 20.0,
            camera_fps: 8.0,
            map_voxels: 0,
            degeneracy: 0.08,
            ate_rmse_m: 0.0,
            rpe_rmse_m: 0.0,
            odom_x: 0.0,
            odom_y: 0.0,
            odom_z: 0.0,
            yaw_deg: 0.0,
            lift_mm: 0.0,
            gimbal_yaw: 0.0,
            gimbal_pitch: 0.0,
            gimbal_roll: 0.0,
            battery_soc: 91.5,
            battery_v: 49.2,
            speed_mps: 0.0,
            steering_deg: 0.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EntitySummary {
    pub path: String,
    pub kind: String,
    pub rate_hz: f64,
    pub count: u64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TelemetryTimelinePayload {
    pub source_id: String,
    /// `"live"` | `"replay"`
    pub mode: String,
    pub playing: bool,
    pub speed: f64,
    pub cursor_ns: u64,
    pub start_ns: u64,
    pub end_ns: u64,
    pub marks: Vec<TimelineMark>,
    pub metrics: StudioMetrics,
    pub entities: Vec<EntitySummary>,
}

impl Default for TelemetryTimelinePayload {
    fn default() -> Self {
        Self {
            source_id: "slam_demo".to_string(),
            mode: "live".to_string(),
            playing: true,
            speed: 1.0,
            cursor_ns: 0,
            start_ns: 0,
            end_ns: 60_000_000_000,
            marks: Vec::new(),
            metrics: StudioMetrics::default(),
            entities: default_entities(),
        }
    }
}

pub fn default_entities() -> Vec<EntitySummary> {
    vec![
        EntitySummary {
            path: "/map/voxels".to_string(),
            kind: "PointCloud".to_string(),
            rate_hz: 10.0,
            count: 0,
        },
        EntitySummary {
            path: "/lidar/scan".to_string(),
            kind: "PointCloud".to_string(),
            rate_hz: 20.0,
            count: 0,
        },
        EntitySummary {
            path: "/camera/rgb".to_string(),
            kind: "Image".to_string(),
            rate_hz: 8.0,
            count: 0,
        },
        EntitySummary {
            path: "/slam/pose_graph".to_string(),
            kind: "PoseGraph".to_string(),
            rate_hz: 5.0,
            count: 0,
        },
        EntitySummary {
            path: "/tf".to_string(),
            kind: "Transform".to_string(),
            rate_hz: 20.0,
            count: 0,
        },
        EntitySummary {
            path: "/vla/plan_and_semantics".to_string(),
            kind: "VlaOverlay".to_string(),
            rate_hz: 10.0,
            count: 0,
        },
    ]
}

#[derive(Debug, Clone, PartialEq)]
pub enum RsbMessage {
    VoxelChunkDelta {
        timestamp_ns: u64,
        seq: u32,
        reset_map: bool,
        voxel_size_mm: u16,
        points: Vec<[f32; 4]>,
    },
    LiveScanPoints {
        timestamp_ns: u64,
        seq: u32,
        frame_mode: u8,
        points: Vec<[f32; 4]>,
    },
    TfBatch {
        timestamp_ns: u64,
        seq: u32,
        payload: TfBatchPayload,
    },
    PoseGraph {
        timestamp_ns: u64,
        seq: u32,
        payload: PoseGraph,
    },
    CameraRgb24 {
        timestamp_ns: u64,
        seq: u32,
        width: u32,
        height: u32,
        frame_seq: u32,
        rgb24: Vec<u8>,
    },
    TelemetryAndTimeline {
        timestamp_ns: u64,
        seq: u32,
        payload: TelemetryTimelinePayload,
    },
    VlaVlmOverlay {
        timestamp_ns: u64,
        seq: u32,
        payload: VlaVlmOverlayPayload,
    },
    CompressedVideoFrame {
        timestamp_ns: u64,
        seq: u32,
        cam_id: u8,
        codec: u8,
        raw_kb: u16,
        width: u32,
        height: u32,
        frame_seq: u32,
        data: Vec<u8>,
    },
    JointStates {
        timestamp_ns: u64,
        seq: u32,
        payload: JointStatesPayload,
    },
    GaussianSplatBatch {
        timestamp_ns: u64,
        seq: u32,
        reset: bool,
        splats: Vec<GaussianSplat>,
    },
}

fn write_base_header(out: &mut Vec<u8>, msg_type: u8, timestamp_ns: u64, seq: u32) {
    out.extend_from_slice(&RSB1_MAGIC);
    out.push(msg_type);
    out.extend_from_slice(&[0u8; 3]);
    out.extend_from_slice(&timestamp_ns.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
}

fn write_points_le(out: &mut Vec<u8>, points: &[[f32; 4]]) {
    for pt in points {
        out.extend_from_slice(&pt[0].to_le_bytes());
        out.extend_from_slice(&pt[1].to_le_bytes());
        out.extend_from_slice(&pt[2].to_le_bytes());
        out.extend_from_slice(&pt[3].to_le_bytes());
    }
}

fn read_points_le(bytes: &[u8], count: usize) -> Result<Vec<[f32; 4]>, String> {
    let expected = count
        .checked_mul(16)
        .ok_or_else(|| "point count overflow".to_string())?;
    if bytes.len() != expected {
        return Err(format!(
            "point payload length mismatch: expected {expected} bytes for {count} points, got {}",
            bytes.len()
        ));
    }
    let mut pts = Vec::with_capacity(count);
    for chunk in bytes.chunks_exact(16) {
        let x = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        let y = f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
        let z = f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
        let i = f32::from_le_bytes([chunk[12], chunk[13], chunk[14], chunk[15]]);
        pts.push([x, y, z, i]);
    }
    Ok(pts)
}

/// Encodes `0x01 VoxelChunkDelta`.
pub fn encode_voxel_chunk_delta(
    timestamp_ns: u64,
    seq: u32,
    reset_map: bool,
    voxel_size_mm: u16,
    points: &[[f32; 4]],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(32 + points.len() * 16);
    write_base_header(&mut out, MSG_VOXEL_CHUNK_DELTA, timestamp_ns, seq);
    let flags = if reset_map { VOXEL_FLAG_RESET_MAP } else { 0 };
    out.push(flags);
    out.extend_from_slice(&[0u8; 3]);
    out.extend_from_slice(&(points.len() as u32).to_le_bytes());
    out.extend_from_slice(&voxel_size_mm.to_le_bytes());
    out.extend_from_slice(&[0u8; 2]);
    write_points_le(&mut out, points);
    out
}

/// Encodes `0x02 LiveScanPoints`.
pub fn encode_live_scan_points(
    timestamp_ns: u64,
    seq: u32,
    frame_mode: u8,
    points: &[[f32; 4]],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(32 + points.len() * 16);
    write_base_header(&mut out, MSG_LIVE_SCAN_POINTS, timestamp_ns, seq);
    out.extend_from_slice(&(points.len() as u32).to_le_bytes());
    out.push(frame_mode);
    out.extend_from_slice(&[0u8; 7]);
    write_points_le(&mut out, points);
    out
}

/// Encodes `0x03 TfBatch`.
pub fn encode_tf_batch(timestamp_ns: u64, seq: u32, payload: &TfBatchPayload) -> Vec<u8> {
    let json = serde_json::to_vec(payload).unwrap_or_else(|_| b"{\"transforms\":[]}".to_vec());
    let mut out = Vec::with_capacity(RSB1_BASE_HEADER_LEN + json.len());
    write_base_header(&mut out, MSG_TF_BATCH, timestamp_ns, seq);
    out.extend_from_slice(&json);
    out
}

/// Encodes `0x04 PoseGraph`.
pub fn encode_pose_graph(timestamp_ns: u64, seq: u32, payload: &PoseGraph) -> Vec<u8> {
    let json = serde_json::to_vec(payload).unwrap_or_else(|_| b"{}".to_vec());
    let mut out = Vec::with_capacity(RSB1_BASE_HEADER_LEN + json.len());
    write_base_header(&mut out, MSG_POSE_GRAPH, timestamp_ns, seq);
    out.extend_from_slice(&json);
    out
}

/// Encodes `0x05 CameraRgb24`.
pub fn encode_camera_rgb24(
    timestamp_ns: u64,
    seq: u32,
    width: u32,
    height: u32,
    frame_seq: u32,
    rgb24: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(32 + rgb24.len());
    write_base_header(&mut out, MSG_CAMERA_RGB24, timestamp_ns, seq);
    out.extend_from_slice(&width.to_le_bytes());
    out.extend_from_slice(&height.to_le_bytes());
    out.extend_from_slice(&frame_seq.to_le_bytes());
    out.extend_from_slice(rgb24);
    out
}

/// Encodes `0x06 TelemetryAndTimeline`.
pub fn encode_telemetry_timeline(
    timestamp_ns: u64,
    seq: u32,
    payload: &TelemetryTimelinePayload,
) -> Vec<u8> {
    let json = serde_json::to_vec(payload).unwrap_or_else(|_| b"{}".to_vec());
    let mut out = Vec::with_capacity(RSB1_BASE_HEADER_LEN + json.len());
    write_base_header(&mut out, MSG_TELEMETRY_TIMELINE, timestamp_ns, seq);
    out.extend_from_slice(&json);
    out
}

/// Encodes `0x07 VlaVlmOverlay`.
pub fn encode_vla_vlm_overlay(
    timestamp_ns: u64,
    seq: u32,
    payload: &VlaVlmOverlayPayload,
) -> Vec<u8> {
    let json = serde_json::to_vec(payload).unwrap_or_else(|_| b"{}".to_vec());
    let mut out = Vec::with_capacity(RSB1_BASE_HEADER_LEN + json.len());
    write_base_header(&mut out, MSG_VLA_VLM_OVERLAY, timestamp_ns, seq);
    out.extend_from_slice(&json);
    out
}

/// Decodes a `0x07 VlaVlmOverlay` binary frame directly into `(timestamp_ns, seq, payload)`.
pub fn decode_vla_vlm_overlay(bytes: &[u8]) -> Result<(u64, u32, VlaVlmOverlayPayload), String> {
    match decode_rsb1(bytes)? {
        RsbMessage::VlaVlmOverlay {
            timestamp_ns,
            seq,
            payload,
        } => Ok((timestamp_ns, seq, payload)),
        other => Err(format!("expected VlaVlmOverlay (0x07), got {other:?}")),
    }
}

/// Encodes `0x08 CompressedVideoFrame`.
///
/// Layout:
/// - `[0..20]`: standard RSB1 base header (`msg_type = 0x08`)
/// - `[20]`: `cam_id: u8`
/// - `[21]`: `codec: u8` (`0 = jpeg`)
/// - `[22..24]`: `raw_kb: u16 LE`
/// - `[24..28]`: `width: u32 LE`
/// - `[28..32]`: `height: u32 LE`
/// - `[32..36]`: `frame_seq: u32 LE`
/// - `[36..]`: compressed frame bytes (e.g. JPEG)
#[allow(clippy::too_many_arguments)]
pub fn encode_compressed_video_frame(
    timestamp_ns: u64,
    seq: u32,
    cam_id: u8,
    codec: u8,
    raw_kb: u16,
    width: u32,
    height: u32,
    frame_seq: u32,
    data: &[u8],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(36 + data.len());
    write_base_header(&mut out, MSG_COMPRESSED_VIDEO_FRAME, timestamp_ns, seq);
    out.push(cam_id);
    out.push(codec);
    out.extend_from_slice(&raw_kb.to_le_bytes());
    out.extend_from_slice(&width.to_le_bytes());
    out.extend_from_slice(&height.to_le_bytes());
    out.extend_from_slice(&frame_seq.to_le_bytes());
    out.extend_from_slice(data);
    out
}

/// Encodes `0x09 JointStates` (UTF-8 JSON starting at offset 20).
pub fn encode_joint_states(
    timestamp_ns: u64,
    seq: u32,
    payload: &JointStatesPayload,
) -> Vec<u8> {
    let json = serde_json::to_vec(payload).unwrap_or_else(|_| b"{}".to_vec());
    let mut out = Vec::with_capacity(RSB1_BASE_HEADER_LEN + json.len());
    write_base_header(&mut out, MSG_JOINT_STATES, timestamp_ns, seq);
    out.extend_from_slice(&json);
    out
}

/// Encodes `0x0A GaussianSplatBatch`.
///
/// Layout:
/// - `[0..20]`: standard RSB1 base header (`msg_type = 0x0A`)
/// - `[20..24]`: `splat_count: u32 LE`
/// - `[24]`: `flags: u8` (`bit 0 = reset`)
/// - `[25..28]`: reserved `[0, 0, 0]`
/// - `[28..]`: `splat_count * 56` bytes (`14 × f32 LE`)
pub fn encode_gaussian_splat_batch(
    timestamp_ns: u64,
    seq: u32,
    reset: bool,
    splats: &[GaussianSplat],
) -> Vec<u8> {
    let mut out = Vec::with_capacity(28 + splats.len() * GAUSSIAN_SPLAT_STRIDE_BYTES);
    write_base_header(&mut out, MSG_GAUSSIAN_SPLAT_BATCH, timestamp_ns, seq);
    out.extend_from_slice(&(splats.len() as u32).to_le_bytes());
    out.push(if reset { SPLAT_FLAG_RESET } else { 0 });
    out.extend_from_slice(&[0u8; 3]);
    for s in splats {
        for v in s {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out
}

/// Decodes any `RSB1` binary frame into [`RsbMessage`].
pub fn decode_rsb1(bytes: &[u8]) -> Result<RsbMessage, String> {
    if bytes.len() < RSB1_BASE_HEADER_LEN {
        return Err(format!(
            "RSB1 frame too short: {} bytes (min {})",
            bytes.len(),
            RSB1_BASE_HEADER_LEN
        ));
    }
    if bytes[0..4] != RSB1_MAGIC {
        return Err(format!("invalid RSB1 magic: {:?}", &bytes[0..4]));
    }
    let msg_type = bytes[4];
    let timestamp_ns = u64::from_le_bytes([
        bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15],
    ]);
    let seq = u32::from_le_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);

    match msg_type {
        MSG_VOXEL_CHUNK_DELTA => {
            if bytes.len() < 32 {
                return Err("VoxelChunkDelta header truncated".to_string());
            }
            let flags = bytes[20];
            let reset_map = (flags & VOXEL_FLAG_RESET_MAP) != 0;
            let point_count =
                u32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]) as usize;
            let voxel_size_mm = u16::from_le_bytes([bytes[28], bytes[29]]);
            let points = read_points_le(&bytes[32..], point_count)?;
            Ok(RsbMessage::VoxelChunkDelta {
                timestamp_ns,
                seq,
                reset_map,
                voxel_size_mm,
                points,
            })
        }
        MSG_LIVE_SCAN_POINTS => {
            if bytes.len() < 32 {
                return Err("LiveScanPoints header truncated".to_string());
            }
            let point_count =
                u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]) as usize;
            let frame_mode = bytes[24];
            let points = read_points_le(&bytes[32..], point_count)?;
            Ok(RsbMessage::LiveScanPoints {
                timestamp_ns,
                seq,
                frame_mode,
                points,
            })
        }
        MSG_TF_BATCH => {
            let payload: TfBatchPayload = serde_json::from_slice(&bytes[20..])
                .map_err(|e| format!("invalid TfBatch JSON: {e}"))?;
            Ok(RsbMessage::TfBatch {
                timestamp_ns,
                seq,
                payload,
            })
        }
        MSG_POSE_GRAPH => {
            let payload: PoseGraph = serde_json::from_slice(&bytes[20..])
                .map_err(|e| format!("invalid PoseGraph JSON: {e}"))?;
            Ok(RsbMessage::PoseGraph {
                timestamp_ns,
                seq,
                payload,
            })
        }
        MSG_CAMERA_RGB24 => {
            if bytes.len() < 32 {
                return Err("CameraRgb24 header truncated".to_string());
            }
            let width = u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
            let height = u32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]);
            let frame_seq = u32::from_le_bytes([bytes[28], bytes[29], bytes[30], bytes[31]]);
            let expected = (width as usize)
                .checked_mul(height as usize)
                .and_then(|n| n.checked_mul(3))
                .ok_or_else(|| "camera dimensions overflow".to_string())?;
            if bytes[32..].len() != expected {
                return Err(format!(
                    "CameraRgb24 length mismatch: expected {expected}, got {}",
                    bytes[32..].len()
                ));
            }
            Ok(RsbMessage::CameraRgb24 {
                timestamp_ns,
                seq,
                width,
                height,
                frame_seq,
                rgb24: bytes[32..].to_vec(),
            })
        }
        MSG_TELEMETRY_TIMELINE => {
            let payload: TelemetryTimelinePayload = serde_json::from_slice(&bytes[20..])
                .map_err(|e| format!("invalid TelemetryAndTimeline JSON: {e}"))?;
            Ok(RsbMessage::TelemetryAndTimeline {
                timestamp_ns,
                seq,
                payload,
            })
        }
        MSG_VLA_VLM_OVERLAY => {
            let payload: VlaVlmOverlayPayload = serde_json::from_slice(&bytes[20..])
                .map_err(|e| format!("invalid VlaVlmOverlay JSON: {e}"))?;
            Ok(RsbMessage::VlaVlmOverlay {
                timestamp_ns,
                seq,
                payload,
            })
        }
        MSG_COMPRESSED_VIDEO_FRAME => {
            if bytes.len() < 36 {
                return Err("CompressedVideoFrame header truncated".to_string());
            }
            let cam_id = bytes[20];
            let codec = bytes[21];
            let raw_kb = u16::from_le_bytes([bytes[22], bytes[23]]);
            let width = u32::from_le_bytes([bytes[24], bytes[25], bytes[26], bytes[27]]);
            let height = u32::from_le_bytes([bytes[28], bytes[29], bytes[30], bytes[31]]);
            let frame_seq = u32::from_le_bytes([bytes[32], bytes[33], bytes[34], bytes[35]]);
            Ok(RsbMessage::CompressedVideoFrame {
                timestamp_ns,
                seq,
                cam_id,
                codec,
                raw_kb,
                width,
                height,
                frame_seq,
                data: bytes[36..].to_vec(),
            })
        }
        MSG_JOINT_STATES => {
            let payload: JointStatesPayload = serde_json::from_slice(&bytes[20..])
                .map_err(|e| format!("invalid JointStates JSON: {e}"))?;
            Ok(RsbMessage::JointStates {
                timestamp_ns,
                seq,
                payload,
            })
        }
        MSG_GAUSSIAN_SPLAT_BATCH => {
            if bytes.len() < 28 {
                return Err("GaussianSplatBatch header truncated".to_string());
            }
            let count = u32::from_le_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]) as usize;
            let reset = (bytes[24] & SPLAT_FLAG_RESET) != 0;
            let expected = count
                .checked_mul(GAUSSIAN_SPLAT_STRIDE_BYTES)
                .ok_or_else(|| "splat count overflow".to_string())?;
            let payload = &bytes[28..];
            if payload.len() != expected {
                return Err(format!(
                    "GaussianSplatBatch length mismatch: expected {expected} bytes for {count} splats, got {}",
                    payload.len()
                ));
            }
            let mut splats = Vec::with_capacity(count);
            for chunk in payload.chunks_exact(GAUSSIAN_SPLAT_STRIDE_BYTES) {
                let mut s = [0.0f32; 14];
                for (k, val) in s.iter_mut().enumerate() {
                    let o = k * 4;
                    *val = f32::from_le_bytes([chunk[o], chunk[o + 1], chunk[o + 2], chunk[o + 3]]);
                }
                splats.push(s);
            }
            Ok(RsbMessage::GaussianSplatBatch {
                timestamp_ns,
                seq,
                reset,
                splats,
            })
        }
        other => Err(format!("unknown RSB1 msg_type: 0x{other:02X}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::slam::{PoseGraphEdge, PoseGraphNode, PoseGraphStats};

    #[test]
    fn roundtrip_all_six_rsb1_messages() {
        // 0x01 VoxelChunkDelta
        let pts = vec![[1.25f32, -2.5, 3.75, 0.8], [0.0, 4.0, 1.5, 0.25]];
        let raw_vox = encode_voxel_chunk_delta(123_456_789, 7, true, 120, &pts);
        assert_eq!(&raw_vox[0..4], b"RSB1");
        assert_eq!(raw_vox[4], 0x01);
        assert_eq!(raw_vox[20], 0x01);
        assert_eq!(raw_vox.len(), 32 + 32);
        match decode_rsb1(&raw_vox).expect("decode voxel") {
            RsbMessage::VoxelChunkDelta {
                timestamp_ns,
                seq,
                reset_map,
                voxel_size_mm,
                points,
            } => {
                assert_eq!(timestamp_ns, 123_456_789);
                assert_eq!(seq, 7);
                assert!(reset_map);
                assert_eq!(voxel_size_mm, 120);
                assert_eq!(points, pts);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x02 LiveScanPoints
        let raw_scan = encode_live_scan_points(999_000, 42, 1, &pts);
        assert_eq!(raw_scan[4], 0x02);
        assert_eq!(raw_scan[24], 1);
        match decode_rsb1(&raw_scan).expect("decode scan") {
            RsbMessage::LiveScanPoints {
                timestamp_ns,
                seq,
                frame_mode,
                points,
            } => {
                assert_eq!(timestamp_ns, 999_000);
                assert_eq!(seq, 42);
                assert_eq!(frame_mode, 1);
                assert_eq!(points, pts);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x03 TfBatch
        let tf_payload = TfBatchPayload {
            transforms: vec![TfTransformWire {
                parent: "world".to_string(),
                child: "base_link".to_string(),
                t: [1.0, 2.0, 0.85],
                q: [0.0, 0.0, 0.3826834, 0.9238795],
            }],
        };
        let raw_tf = encode_tf_batch(555, 9, &tf_payload);
        assert_eq!(raw_tf[4], 0x03);
        match decode_rsb1(&raw_tf).expect("decode tf") {
            RsbMessage::TfBatch {
                timestamp_ns,
                seq,
                payload,
            } => {
                assert_eq!(timestamp_ns, 555);
                assert_eq!(seq, 9);
                assert_eq!(payload, tf_payload);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x04 PoseGraph
        let pg = PoseGraph {
            nodes: vec![PoseGraphNode {
                id: 0,
                ts_ns: 1000,
                x: 1.0,
                y: 2.0,
                z: 0.5,
                yaw: 0.25,
                cov: [0.05, 0.06, 0.02],
                ate_m: 0.03,
            }],
            edges: vec![PoseGraphEdge {
                from: 0,
                to: 0,
                kind: "loop".to_string(),
                residual: 0.012,
            }],
            gt_path: vec![[1.0, 2.0, 0.5]],
            stats: PoseGraphStats {
                ate_rmse_m: 0.04,
                ate_max_m: 0.08,
                rpe_rmse_m: 0.01,
                loop_closures: 1,
                degeneracy: 0.12,
                map_points: 180_000,
            },
        };
        let raw_pg = encode_pose_graph(777, 11, &pg);
        assert_eq!(raw_pg[4], 0x04);
        match decode_rsb1(&raw_pg).expect("decode pg") {
            RsbMessage::PoseGraph {
                timestamp_ns,
                seq,
                payload,
            } => {
                assert_eq!(timestamp_ns, 777);
                assert_eq!(seq, 11);
                assert_eq!(payload, pg);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x05 CameraRgb24
        let rgb = vec![10u8, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120];
        let raw_cam = encode_camera_rgb24(888, 12, 2, 2, 99, &rgb);
        assert_eq!(raw_cam[4], 0x05);
        assert_eq!(raw_cam.len(), 32 + 12);
        match decode_rsb1(&raw_cam).expect("decode cam") {
            RsbMessage::CameraRgb24 {
                timestamp_ns,
                seq,
                width,
                height,
                frame_seq,
                rgb24,
            } => {
                assert_eq!(timestamp_ns, 888);
                assert_eq!(seq, 12);
                assert_eq!(width, 2);
                assert_eq!(height, 2);
                assert_eq!(frame_seq, 99);
                assert_eq!(rgb24, rgb);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x06 TelemetryAndTimeline
        let mut tel = TelemetryTimelinePayload::default();
        tel.marks.push(TimelineMark {
            ts_ns: 15_000_000_000,
            label: "loop_closure_1".to_string(),
            kind: "loop".to_string(),
        });
        let raw_tel = encode_telemetry_timeline(999, 13, &tel);
        assert_eq!(raw_tel[4], 0x06);
        match decode_rsb1(&raw_tel).expect("decode tel") {
            RsbMessage::TelemetryAndTimeline {
                timestamp_ns,
                seq,
                payload,
            } => {
                assert_eq!(timestamp_ns, 999);
                assert_eq!(seq, 13);
                assert_eq!(payload, tel);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x07 VlaVlmOverlay
        let vla = VlaVlmOverlayPayload {
            prompt: "Inspect shuttle bay".to_string(),
            policy_name: "RoboVLA-7B".to_string(),
            vlm_latency_ms: 31.5,
            vla_latency_ms: 14.2,
            detections_2d: vec![VlmDetection2D {
                id: 1,
                label: "autonomous_shuttle".to_string(),
                confidence: 0.94,
                bbox_norm: [0.2, 0.3, 0.5, 0.7],
            }],
            bboxes_3d: vec![VlmBbox3D {
                id: 1,
                label: "autonomous_shuttle".to_string(),
                confidence: 0.94,
                center: [4.5, 13.6, 1.1],
                size: [3.8, 1.7, 1.8],
                yaw_rad: 0.0,
            }],
            action_chunk: vec![VlaActionStep {
                step: 0,
                x: 1.0,
                y: 2.0,
                z: 0.0,
                yaw_rad: 0.25,
                vx: 1.5,
                yaw_rate: 0.1,
                gripper: 1.0,
            }],
        };
        let raw_vla = encode_vla_vlm_overlay(1234, 14, &vla);
        assert_eq!(raw_vla[4], 0x07);
        let (ts, seq, decoded_vla) = decode_vla_vlm_overlay(&raw_vla).expect("decode vla");
        assert_eq!(ts, 1234);
        assert_eq!(seq, 14);
        assert_eq!(decoded_vla, vla);

        // 0x08 CompressedVideoFrame
        let jpg = vec![0xFF, 0xD8, 0xFF, 0xE0, 0xAA, 0xBB, 0xFF, 0xD9];
        let raw_vid = encode_compressed_video_frame(2000, 15, 2, VIDEO_CODEC_JPEG, 126, 240, 180, 42, &jpg);
        assert_eq!(raw_vid[4], 0x08);
        assert_eq!(raw_vid.len(), 36 + jpg.len());
        match decode_rsb1(&raw_vid).expect("decode compressed video") {
            RsbMessage::CompressedVideoFrame {
                timestamp_ns,
                seq,
                cam_id,
                codec,
                raw_kb,
                width,
                height,
                frame_seq,
                data,
            } => {
                assert_eq!(timestamp_ns, 2000);
                assert_eq!(seq, 15);
                assert_eq!(cam_id, 2);
                assert_eq!(codec, 0);
                assert_eq!(raw_kb, 126);
                assert_eq!(width, 240);
                assert_eq!(height, 180);
                assert_eq!(frame_seq, 42);
                assert_eq!(data, jpg);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x09 JointStates
        let js = JointStatesPayload {
            robot_id: "so101_arm".to_string(),
            names: vec!["shoulder_pan".into(), "shoulder_lift".into(), "gripper".into()],
            positions: vec![0.25, -0.5, 0.8],
            velocities: vec![0.05, 0.02, 0.0],
            efforts: vec![1.1, 2.3, 0.4],
            ee_target: [0.35, 0.12, 0.48],
            nav_goal: Some(NavGoal {
                x: 4.5,
                y: -2.0,
                yaw: 0.78,
            }),
        };
        let raw_js = encode_joint_states(3000, 16, &js);
        assert_eq!(raw_js[4], 0x09);
        match decode_rsb1(&raw_js).expect("decode joint states") {
            RsbMessage::JointStates {
                timestamp_ns,
                seq,
                payload,
            } => {
                assert_eq!(timestamp_ns, 3000);
                assert_eq!(seq, 16);
                assert_eq!(payload, js);
            }
            other => panic!("unexpected variant: {other:?}"),
        }

        // 0x0A GaussianSplatBatch
        let splats = vec![
            [1.0, 2.0, 3.0, 0.2, 0.3, 0.4, 0.0, 0.0, 0.0, 1.0, 0.8, 0.5, 0.2, 0.9],
            [-1.5, 0.5, 1.2, 0.5, 0.5, 0.1, 0.0, 0.0, 0.707, 0.707, 0.2, 0.9, 0.4, 0.75],
        ];
        let raw_sp = encode_gaussian_splat_batch(4000, 17, true, &splats);
        assert_eq!(raw_sp[4], 0x0A);
        assert_eq!(raw_sp[24], 0x01);
        assert_eq!(raw_sp.len(), 28 + 2 * 56);
        match decode_rsb1(&raw_sp).expect("decode splats") {
            RsbMessage::GaussianSplatBatch {
                timestamp_ns,
                seq,
                reset,
                splats: decoded,
            } => {
                assert_eq!(timestamp_ns, 4000);
                assert_eq!(seq, 17);
                assert!(reset);
                assert_eq!(decoded, splats);
            }
            other => panic!("unexpected variant: {other:?}"),
        }
    }
}
