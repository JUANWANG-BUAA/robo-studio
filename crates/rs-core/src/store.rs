//! Central `StudioStore` state container & camera-LiDAR `ExtrinsicsConfig`.

use serde::{Deserialize, Serialize};

use crate::slam::PoseGraph;
use crate::voxel::{VoxelHashMap, DEFAULT_VOXEL_SIZE_M};
use crate::wire::{
    encode_camera_rgb24, encode_live_scan_points, encode_pose_graph, encode_telemetry_timeline,
    encode_tf_batch, encode_vla_vlm_overlay, encode_voxel_chunk_delta, TelemetryTimelinePayload,
    TfBatchPayload, VlaVlmOverlayPayload,
};

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ExtrinsicsConfig {
    pub tx: f64,
    pub ty: f64,
    pub tz: f64,
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub yaw_deg: f64,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

impl Default for ExtrinsicsConfig {
    fn default() -> Self {
        Self {
            tx: 0.12,
            ty: 0.0,
            tz: -0.08,
            roll_deg: 0.0,
            pitch_deg: 0.0,
            yaw_deg: 0.0,
            fx: 240.0,
            fy: 240.0,
            cx: 160.0,
            cy: 120.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CachedLiveScan {
    pub timestamp_ns: u64,
    pub frame_mode: u8,
    pub points: Vec<[f32; 4]>,
}

#[derive(Debug, Clone)]
pub struct CachedCameraFrame {
    pub timestamp_ns: u64,
    pub width: u32,
    pub height: u32,
    pub frame_seq: u32,
    pub rgb24: Vec<u8>,
}

/// Holds the active session's voxel map, latest sensor frames, pose graph, VLA overlay, telemetry, and extrinsics.
#[derive(Debug)]
pub struct StudioStore {
    pub voxel_map: VoxelHashMap,
    /// Optional lossless point-cloud buffer used for dense open-dataset PCD/PLY/BIN clouds (`voxel_size_mm <= 5`).
    pub exact_points: Option<(u16, Vec<[f32; 4]>)>,
    pub latest_scan: Option<CachedLiveScan>,
    pub latest_tf: Option<(u64, TfBatchPayload)>,
    pub latest_pose_graph: Option<(u64, PoseGraph)>,
    pub latest_camera: Option<CachedCameraFrame>,
    pub latest_vla: Option<(u64, VlaVlmOverlayPayload)>,
    pub vla_prompt: String,
    pub telemetry: TelemetryTimelinePayload,
    pub extrinsics: ExtrinsicsConfig,
    seq: u32,
}

impl Default for StudioStore {
    fn default() -> Self {
        Self::new(DEFAULT_VOXEL_SIZE_M)
    }
}

impl StudioStore {
    pub fn new(voxel_size_m: f32) -> Self {
        Self {
            voxel_map: VoxelHashMap::new(voxel_size_m),
            exact_points: None,
            latest_scan: None,
            latest_tf: None,
            latest_pose_graph: None,
            latest_camera: None,
            latest_vla: None,
            vla_prompt: "Navigate courtyard under skybridge and inspect parked shuttle bay"
                .to_string(),
            telemetry: TelemetryTimelinePayload::default(),
            extrinsics: ExtrinsicsConfig::default(),
            seq: 0,
        }
    }

    #[inline]
    pub fn next_seq(&mut self) -> u32 {
        self.seq = self.seq.wrapping_add(1);
        self.seq
    }

    #[inline]
    pub fn total_map_points(&self) -> usize {
        if let Some((_, pts)) = &self.exact_points {
            pts.len()
        } else {
            self.voxel_map.len()
        }
    }

    pub fn reset_for_source(&mut self, source_id: &str, mode: &str) {
        self.voxel_map.clear();
        self.exact_points = None;
        self.latest_scan = None;
        self.latest_tf = None;
        self.latest_pose_graph = None;
        self.latest_camera = None;
        self.latest_vla = None;
        self.telemetry.source_id = source_id.to_string();
        self.telemetry.mode = mode.to_string();
        self.telemetry.marks.clear();
        self.telemetry.metrics.map_voxels = 0;
    }

    /// Builds the ordered list of `RSB1` binary frames needed to hydrate a newly connected WS client
    /// immediately (chunked full voxel map with `reset_map=true` on the first chunk, plus latest
    /// TF, LiveScan, PoseGraph, CameraRgb24, VlaVlmOverlay, and TelemetryAndTimeline).
    pub fn build_initial_snapshot_frames(&mut self, chunk_size: usize) -> Vec<Vec<u8>> {
        let mut frames = Vec::new();
        let now_ns = self.telemetry.cursor_ns;
        let (voxel_mm, all_voxels) = if let Some((mm, pts)) = &self.exact_points {
            (*mm, pts.clone())
        } else {
            (self.voxel_map.voxel_size_mm(), self.voxel_map.snapshot_all())
        };
        let step = chunk_size.max(512);

        if all_voxels.is_empty() {
            let seq = self.next_seq();
            frames.push(encode_voxel_chunk_delta(now_ns, seq, true, voxel_mm, &[]));
        } else {
            for (idx, chunk) in all_voxels.chunks(step).enumerate() {
                let seq = self.next_seq();
                frames.push(encode_voxel_chunk_delta(
                    now_ns,
                    seq,
                    idx == 0,
                    voxel_mm,
                    chunk,
                ));
            }
        }

        if let Some((ts, tf)) = self.latest_tf.clone() {
            let seq = self.next_seq();
            frames.push(encode_tf_batch(ts, seq, &tf));
        }
        if let Some(scan) = self.latest_scan.clone() {
            let seq = self.next_seq();
            frames.push(encode_live_scan_points(
                scan.timestamp_ns,
                seq,
                scan.frame_mode,
                &scan.points,
            ));
        }
        if let Some((ts, pg)) = self.latest_pose_graph.clone() {
            let seq = self.next_seq();
            frames.push(encode_pose_graph(ts, seq, &pg));
        }
        if let Some(cam) = self.latest_camera.clone() {
            let seq = self.next_seq();
            frames.push(encode_camera_rgb24(
                cam.timestamp_ns,
                seq,
                cam.width,
                cam.height,
                cam.frame_seq,
                &cam.rgb24,
            ));
        }
        if let Some((ts, vla)) = self.latest_vla.clone() {
            let seq = self.next_seq();
            frames.push(encode_vla_vlm_overlay(ts, seq, &vla));
        }
        let tel = self.telemetry.clone();
        let seq = self.next_seq();
        frames.push(encode_telemetry_timeline(now_ns, seq, &tel));
        frames
    }
}
