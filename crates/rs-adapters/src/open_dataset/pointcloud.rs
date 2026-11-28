//! Point cloud dataset playback (`.pcd`, `.ply` + 3DGS PLY, KITTI `.bin`) for `open_dataset`.

use serde_json::{json, Value};

use rs_core::dataset::{OpenDatasetSummary, ParsedPointCloud};
use rs_core::tf::euler_zyx_to_quat;
use rs_core::wire::{
    default_entities, GaussianSplat, StudioMetrics, TelemetryTimelinePayload, TfBatchPayload,
    TfTransformWire, TimelineMark, VlaActionStep, VlaVlmOverlayPayload, VlmBbox3D,
};

use crate::traits::{AdapterEvent, TimelineCommand};

use super::{POINT_CLOUD_CHUNKS_PER_TICK, POINT_CLOUD_CHUNK_SIZE, POINT_CLOUD_DURATION_NS};

pub(super) struct PointCloudDataset {
    pub name: String,
    pub format: String,
    pub points: Vec<[f32; 4]>,
    pub gaussian_splats: Option<Vec<GaussianSplat>>,
    pub needs_splats_emit: bool,
    pub valid_points: usize,
    pub min_xyz: [f32; 3],
    pub max_xyz: [f32; 3],
    pub stream_cursor: usize,
    pub needs_map_reset: bool,
    pub playing: bool,
    pub speed: f64,
    pub cursor_ns: u64,
    pub tick_counter: u64,
    pub scan_count: u64,
    pub tf_count: u64,
    pub vla_count: u64,
    pub vla_prompt: String,
}

impl PointCloudDataset {
    pub(super) fn from_parsed_with_splats(
        name: String,
        parsed: ParsedPointCloud,
        raw_splats: Option<Vec<GaussianSplat>>,
    ) -> (Self, Value) {
        let cx = 0.5 * (parsed.min_xyz[0] + parsed.max_xyz[0]);
        let cy = 0.5 * (parsed.min_xyz[1] + parsed.max_xyz[1]);
        let z_shift = parsed.min_xyz[2];

        let mut points = Vec::with_capacity(parsed.points.len());
        let mut min_xyz = [f32::INFINITY; 3];
        let mut max_xyz = [f32::NEG_INFINITY; 3];
        for p in parsed.points {
            let q = [p[0] - cx, p[1] - cy, p[2] - z_shift, p[3]];
            for k in 0..3 {
                if q[k] < min_xyz[k] {
                    min_xyz[k] = q[k];
                }
                if q[k] > max_xyz[k] {
                    max_xyz[k] = q[k];
                }
            }
            points.push(q);
        }

        let gaussian_splats = raw_splats.map(|mut sp| {
            for s in &mut sp {
                s[0] -= cx;
                s[1] -= cy;
                s[2] -= z_shift;
            }
            sp
        });
        let splat_count = gaussian_splats.as_ref().map_or(0, Vec::len);

        let parse_info = json!({
            "name": name,
            "category": "pointcloud",
            "format": parsed.format,
            "total_points": parsed.total_points,
            "valid_points": parsed.valid_points,
            "nan_filtered": parsed.nan_filtered,
            "gaussian_splats": splat_count,
            "raw_min_xyz": parsed.min_xyz,
            "raw_max_xyz": parsed.max_xyz,
            "framed_min_xyz": min_xyz,
            "framed_max_xyz": max_xyz,
        });

        let pc = Self {
            name: name.clone(),
            format: parsed.format,
            points,
            needs_splats_emit: gaussian_splats.is_some(),
            gaussian_splats,
            valid_points: parsed.valid_points,
            min_xyz,
            max_xyz,
            stream_cursor: 0,
            needs_map_reset: true,
            playing: true,
            speed: 1.0,
            cursor_ns: 0,
            tick_counter: 0,
            scan_count: 0,
            tf_count: 0,
            vla_count: 0,
            vla_prompt: format!("Inspect 3D geometry and semantic structure of {name}"),
        };

        (pc, parse_info)
    }

    pub(super) fn build_summary(&self, size_bytes: u64) -> OpenDatasetSummary {
        OpenDatasetSummary {
            id: format!("upload_{}", self.name.to_ascii_lowercase().replace('.', "_")),
            name: self.name.clone(),
            format: self.format.clone(),
            category: "pointcloud".to_string(),
            path: format!("uploaded://{}", self.name),
            gt_path: None,
            size_bytes,
            summary_text: format!("{} valid pts ({})", self.valid_points, self.format),
            points_or_frames: self.valid_points,
        }
    }

    pub(super) fn build_tf_and_scan(&mut self) -> (TfBatchPayload, Vec<[f32; 4]>, VlaVlmOverlayPayload) {
        let frac = (self.cursor_ns as f64 / POINT_CLOUD_DURATION_NS as f64).clamp(0.0, 1.0);
        let angle = frac * std::f64::consts::TAU;
        let span_x = (self.max_xyz[0] - self.min_xyz[0]).max(0.5);
        let span_y = (self.max_xyz[1] - self.min_xyz[1]).max(0.5);
        let span_z = (self.max_xyz[2] - self.min_xyz[2]).max(0.2);
        let radius = (span_x.hypot(span_y) * 0.55).clamp(1.2, 18.0) as f64;
        let sensor_z = (self.max_xyz[2] * 0.65).max(0.6) as f64;

        let sx = radius * angle.cos();
        let sy = radius * angle.sin();
        let yaw_to_center = (-sy).atan2(-sx);

        let tf = TfBatchPayload {
            transforms: vec![
                TfTransformWire {
                    parent: "world".to_string(),
                    child: "base_link".to_string(),
                    t: [sx, sy, 0.0],
                    q: euler_zyx_to_quat(yaw_to_center, 0.0, 0.0),
                },
                TfTransformWire {
                    parent: "base_link".to_string(),
                    child: "lidar".to_string(),
                    t: [0.0, 0.0, sensor_z],
                    q: [0.0, 0.0, 0.0, 1.0],
                },
            ],
        };

        let sweep_t = (frac * 2.0) as f32;
        let sweep_u = if sweep_t <= 1.0 { sweep_t } else { 2.0 - sweep_t };
        let slice_x = self.min_xyz[0] + sweep_u * span_x;
        let slice_half_w = (span_x * 0.035).max(0.04);

        let mut scan_pts = Vec::with_capacity(1536);
        let stride = (self.points.len() / 24_000).max(1);
        for p in self.points.iter().step_by(stride) {
            if (p[0] - slice_x).abs() <= slice_half_w {
                scan_pts.push([p[0], p[1], p[2], (p[3] + 0.25).min(1.0)]);
                if scan_pts.len() >= 1536 {
                    break;
                }
            }
        }

        let cx = 0.5 * (self.min_xyz[0] + self.max_xyz[0]);
        let cy = 0.5 * (self.min_xyz[1] + self.max_xyz[1]);
        let cz = 0.5 * (self.min_xyz[2] + self.max_xyz[2]);
        let obj_label = if self.name.to_ascii_lowercase().contains("table") {
            "tabletop_workspace"
        } else if self.name.to_ascii_lowercase().contains("room") {
            "indoor_room_structure"
        } else {
            "scanned_3d_scene"
        };

        let mut action_chunk = Vec::with_capacity(16);
        for step in 0..16u32 {
            let a = angle + (step as f64) * 0.055;
            let px = (radius * a.cos()) as f32;
            let py = (radius * a.sin()) as f32;
            let pyaw = (-py).atan2(-px);
            action_chunk.push(VlaActionStep {
                step,
                x: px,
                y: py,
                z: 0.0,
                yaw_rad: pyaw,
                vx: (radius * 0.22) as f32,
                yaw_rate: 0.22,
                gripper: 0.5,
            });
        }

        let vla = VlaVlmOverlayPayload {
            prompt: self.vla_prompt.clone(),
            policy_name: "OpenDataset-Inspector-VLA".to_string(),
            vlm_latency_ms: 26.4 + 4.0 * (angle as f32).sin().abs(),
            vla_latency_ms: 11.8 + 2.2 * (angle as f32).cos().abs(),
            detections_2d: Vec::new(),
            bboxes_3d: vec![VlmBbox3D {
                id: 1,
                label: obj_label.to_string(),
                confidence: 0.96,
                center: [cx, cy, cz],
                size: [span_x, span_y, span_z],
                yaw_rad: 0.0,
            }],
            action_chunk,
        };

        (tf, scan_pts, vla)
    }

    pub(super) fn emit_step(&mut self, include_chunks: bool) -> Vec<AdapterEvent> {
        let mut events = Vec::new();

        if include_chunks && self.stream_cursor < self.points.len() {
            for _ in 0..POINT_CLOUD_CHUNKS_PER_TICK {
                if self.stream_cursor >= self.points.len() {
                    break;
                }
                let start = self.stream_cursor;
                let end = (start + POINT_CLOUD_CHUNK_SIZE).min(self.points.len());
                let reset = self.needs_map_reset;
                self.needs_map_reset = false;
                self.stream_cursor = end;
                events.push(AdapterEvent::VoxelChunkDelta {
                    timestamp_ns: self.cursor_ns,
                    reset_map: reset,
                    voxel_size_mm: 1,
                    points: self.points[start..end].to_vec(),
                });
            }
        }

        if self.needs_splats_emit {
            self.needs_splats_emit = false;
            if let Some(ref splats) = self.gaussian_splats {
                events.push(AdapterEvent::GaussianSplatBatch {
                    timestamp_ns: self.cursor_ns,
                    reset: true,
                    splats: splats.clone(),
                });
            }
        }

        let (tf, scan_pts, vla) = self.build_tf_and_scan();
        self.tf_count += 1;
        events.push(AdapterEvent::TfBatch {
            timestamp_ns: self.cursor_ns,
            payload: tf,
        });

        self.scan_count += 1;
        events.push(AdapterEvent::LiveScanPoints {
            timestamp_ns: self.cursor_ns,
            frame_mode: 0,
            points: scan_pts,
        });

        if !include_chunks || self.tick_counter == 1 || self.tick_counter % 4 == 0 {
            self.vla_count += 1;
            events.push(AdapterEvent::VlaVlmOverlay {
                timestamp_ns: self.cursor_ns,
                payload: vla,
            });
        }

        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: self.cursor_ns,
            payload: self.telemetry(),
        });
        events
    }

    pub(super) fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        self.tick_counter = self.tick_counter.wrapping_add(1);
        if self.playing {
            let adv = (dt_sec.max(0.0) * self.speed * 1_000_000_000.0) as u64;
            self.cursor_ns = (self.cursor_ns + adv) % POINT_CLOUD_DURATION_NS;
            self.emit_step(true)
        } else if self.stream_cursor < self.points.len() {
            self.emit_step(true)
        } else {
            Vec::new()
        }
    }

    pub(super) fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent> {
        match cmd {
            TimelineCommand::Play => {
                self.playing = true;
                vec![self.telemetry_event()]
            }
            TimelineCommand::Pause => {
                self.playing = false;
                vec![self.telemetry_event()]
            }
            TimelineCommand::Toggle => {
                self.playing = !self.playing;
                vec![self.telemetry_event()]
            }
            TimelineCommand::SetSpeed { speed } => {
                self.speed = speed.clamp(0.25, 8.0);
                vec![self.telemetry_event()]
            }
            TimelineCommand::Seek { cursor_ns } => {
                self.cursor_ns = cursor_ns.min(POINT_CLOUD_DURATION_NS - 1);
                self.emit_step(false)
            }
            TimelineCommand::StepForward => {
                self.playing = false;
                self.cursor_ns = (self.cursor_ns + 250_000_000) % POINT_CLOUD_DURATION_NS;
                self.emit_step(false)
            }
            TimelineCommand::StepBackward => {
                self.playing = false;
                self.cursor_ns = if self.cursor_ns >= 250_000_000 {
                    self.cursor_ns - 250_000_000
                } else {
                    POINT_CLOUD_DURATION_NS - 250_000_000
                };
                self.emit_step(false)
            }
            TimelineCommand::Reset => {
                self.cursor_ns = 0;
                self.stream_cursor = 0;
                self.needs_map_reset = true;
                self.emit_step(true)
            }
        }
    }

    fn telemetry_event(&self) -> AdapterEvent {
        AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: self.cursor_ns,
            payload: self.telemetry(),
        }
    }

    pub(super) fn telemetry(&self) -> TelemetryTimelinePayload {
        let frac = (self.cursor_ns as f64 / POINT_CLOUD_DURATION_NS as f64).clamp(0.0, 1.0);
        let angle = frac * std::f64::consts::TAU;
        let span = (self.max_xyz[0] - self.min_xyz[0]).hypot(self.max_xyz[1] - self.min_xyz[1]);
        let radius = (span * 0.55).clamp(1.2, 18.0) as f64;
        let sx = radius * angle.cos();
        let sy = radius * angle.sin();

        let metrics = StudioMetrics {
            scan_hz: 20.0 * self.speed,
            camera_fps: 0.0,
            map_voxels: self.valid_points as u64,
            degeneracy: 0.04,
            ate_rmse_m: 0.0,
            rpe_rmse_m: 0.0,
            odom_x: sx,
            odom_y: sy,
            odom_z: 0.0,
            yaw_deg: (-sy).atan2(-sx).to_degrees(),
            lift_mm: 0.0,
            gimbal_yaw: 0.0,
            gimbal_pitch: 0.0,
            gimbal_roll: 0.0,
            battery_soc: 96.0,
            battery_v: 50.4,
            speed_mps: radius * 0.2,
            steering_deg: 0.0,
        };

        let mut entities = default_entities();
        for e in &mut entities {
            match e.path.as_str() {
                "/map/voxels" => e.count = self.stream_cursor.max(self.valid_points) as u64,
                "/lidar/scan" => e.count = self.scan_count,
                "/tf" => e.count = self.tf_count,
                "/vla/plan_and_semantics" => e.count = self.vla_count,
                _ => {}
            }
        }

        TelemetryTimelinePayload {
            source_id: "open_dataset".to_string(),
            mode: "replay".to_string(),
            playing: self.playing,
            speed: self.speed,
            cursor_ns: self.cursor_ns,
            start_ns: 0,
            end_ns: POINT_CLOUD_DURATION_NS,
            marks: vec![TimelineMark {
                ts_ns: 0,
                label: format!("{} ({} pts)", self.name, self.valid_points),
                kind: "mark".to_string(),
            }],
            metrics,
            entities,
        }
    }
}
