//! High-density 3D Architectural Campus SLAM Benchmark (`slam_demo`).
//!
//! Pre-generates a 60m×60m Modern Research Campus / Courtyard & Multi-Floor Atrium
//! (~180,000+ unique voxels at 0.12m) with coupled spinning LiDAR, 4-camera RGB/JPEG/H.264
//! feeds, 3DGS splats, SO-101 6-DoF arm kinematics, and VLA/VLM overlays.

mod sensors;
mod vla_arm;
mod world_gen;

use rs_core::slam::PoseGraph;
use rs_core::store::ExtrinsicsConfig;
use rs_core::wire::{
    default_entities, GaussianSplat, NavGoal, StudioMetrics, TelemetryTimelinePayload,
    TimelineMark, VIDEO_CODEC_H264_ANNEXB, VIDEO_CODEC_JPEG,
};

use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

pub const SPLAT_STREAM_CHUNK_SIZE: usize = 4000;
pub const DEFAULT_SPLAT_COUNT: usize = 2400;
pub const MIN_SPLAT_COUNT: usize = 2400;
pub const MAX_SPLAT_COUNT: usize = 200_000;

pub(super) const LOOP_DURATION_S: f64 = 60.0;
pub(super) const LOOP_DURATION_NS: u64 = 60_000_000_000;
pub(super) const POSE_SAMPLES: usize = 1200; // 20 Hz * 60 s
pub(super) const KEYFRAME_STRIDE: usize = 12; // 100 keyframes around figure-8
pub(super) const LIDAR_HEIGHT_M: f32 = 0.85;
pub(super) const VOXEL_SIZE_M: f32 = 0.12;
pub(super) const INITIAL_CHUNK_SIZE: usize = 8192;
pub(super) const CAM_W: usize = 320;
pub(super) const CAM_H: usize = 240;
pub(super) const SUB_CAM_W: usize = 240;
pub(super) const SUB_CAM_H: usize = 180;

#[derive(Debug, Clone, Copy)]
pub(super) struct SceneBox {
    pub min: [f32; 3],
    pub max: [f32; 3],
    pub color: [u8; 3],
    pub intensity: f32,
    pub windowed: bool,
    pub step: f32,
}

#[derive(Debug, Clone, Copy)]
pub(super) struct TrajectorySample {
    pub ts_ns: u64,
    pub gt_pos: [f64; 3],
    pub est_pos: [f64; 3],
    pub yaw_rad: f64,
    pub speed_mps: f64,
    pub steering_deg: f64,
    pub degeneracy: f64,
    pub cov: [f64; 3],
}

pub struct SlamDemoAdapter {
    boxes: Vec<SceneBox>,
    pregen_voxels: Vec<[f32; 4]>,
    pregen_splats: Vec<GaussianSplat>,
    target_splat_count: usize,
    video_codec: u8,
    streamed_voxel_cursor: usize,
    needs_map_reset: bool,
    needs_splats_emit: bool,
    trajectory: Vec<TrajectorySample>,
    loop_closures: Vec<(usize, usize, f64, String)>,
    marks: Vec<TimelineMark>,
    playing: bool,
    speed: f64,
    cursor_ns: u64,
    tick_counter: u64,
    cam_seq: u32,
    scan_count: u64,
    cam_count: u64,
    tf_count: u64,
    vla_count: u64,
    vla_prompt: String,
    joint_override: Option<Vec<f32>>,
    nav_goal: Option<NavGoal>,
    extrinsics: ExtrinsicsConfig,
}

impl Default for SlamDemoAdapter {
    fn default() -> Self {
        Self::new()
    }
}

impl SlamDemoAdapter {
    pub fn new() -> Self {
        let boxes = world_gen::build_campus_scene();
        let pregen_voxels = world_gen::sample_campus_voxels(&boxes);
        let pregen_splats =
            world_gen::sample_campus_gaussian_splats_with_count(&boxes, DEFAULT_SPLAT_COUNT);
        let (trajectory, loop_closures, marks) = world_gen::build_figure8_trajectory();

        Self {
            boxes,
            pregen_voxels,
            pregen_splats,
            target_splat_count: DEFAULT_SPLAT_COUNT,
            video_codec: VIDEO_CODEC_JPEG,
            streamed_voxel_cursor: 0,
            needs_map_reset: true,
            needs_splats_emit: true,
            trajectory,
            loop_closures,
            marks,
            playing: true,
            speed: 1.0,
            cursor_ns: 0,
            tick_counter: 0,
            cam_seq: 0,
            scan_count: 0,
            cam_count: 0,
            tf_count: 0,
            vla_count: 0,
            vla_prompt: "Navigate courtyard under skybridge and inspect parked shuttle bay"
                .to_string(),
            joint_override: None,
            nav_goal: None,
            extrinsics: ExtrinsicsConfig::default(),
        }
    }

    pub fn splat_count(&self) -> usize {
        self.pregen_splats.len()
    }

    pub fn total_map_points(&self) -> usize {
        self.pregen_voxels.len()
    }

    pub fn set_extrinsics(&mut self, cfg: ExtrinsicsConfig) {
        self.extrinsics = cfg;
    }

    fn sample_idx_for_cursor(&self) -> usize {
        let frac = (self.cursor_ns as f64 / LOOP_DURATION_NS as f64).clamp(0.0, 0.999999);
        ((frac * POSE_SAMPLES as f64) as usize).min(POSE_SAMPLES - 1)
    }

    pub fn build_pose_graph_at(&self, sample_idx: usize) -> PoseGraph {
        world_gen::build_pose_graph_at(
            &self.trajectory,
            &self.loop_closures,
            self.streamed_voxel_cursor,
            sample_idx,
        )
    }

    fn push_chunked_splat_events(&self, timestamp_ns: u64, out: &mut Vec<AdapterEvent>) {
        for (idx, chunk) in self.pregen_splats.chunks(SPLAT_STREAM_CHUNK_SIZE).enumerate() {
            out.push(AdapterEvent::GaussianSplatBatch {
                timestamp_ns,
                reset: idx == 0,
                splats: chunk.to_vec(),
            });
        }
    }

    fn emit_camera_events(&mut self, sample: &TrajectorySample, events: &mut Vec<AdapterEvent>) {
        self.cam_seq = self.cam_seq.wrapping_add(1);
        self.cam_count += 1;
        sensors::emit_camera_events(
            &self.boxes,
            &self.extrinsics,
            self.nav_goal,
            self.video_codec,
            self.cam_seq,
            sample,
            events,
        );
    }

    fn build_snapshot_events(&mut self, include_map_chunk: bool) -> Vec<AdapterEvent> {
        let mut events = Vec::new();
        let sample_idx = self.sample_idx_for_cursor();
        let sample = self.trajectory[sample_idx];

        if include_map_chunk && self.streamed_voxel_cursor < self.pregen_voxels.len() {
            for _ in 0..2 {
                if self.streamed_voxel_cursor >= self.pregen_voxels.len() {
                    break;
                }
                let start = self.streamed_voxel_cursor;
                let end = (start + INITIAL_CHUNK_SIZE).min(self.pregen_voxels.len());
                let reset = self.needs_map_reset;
                self.needs_map_reset = false;
                self.streamed_voxel_cursor = end;
                events.push(AdapterEvent::VoxelChunkDelta {
                    timestamp_ns: sample.ts_ns,
                    reset_map: reset,
                    voxel_size_mm: (VOXEL_SIZE_M * 1000.0) as u16,
                    points: self.pregen_voxels[start..end].to_vec(),
                });
            }
        }

        self.tf_count += 1;
        events.push(AdapterEvent::TfBatch {
            timestamp_ns: sample.ts_ns,
            payload: sensors::build_tf_batch(&sample),
        });

        self.scan_count += 1;
        let scan_pts = sensors::simulate_lidar_scan(&self.boxes, &sample);
        events.push(AdapterEvent::LiveScanPoints {
            timestamp_ns: sample.ts_ns,
            frame_mode: 1,
            points: scan_pts,
        });

        if !include_map_chunk || self.tick_counter == 1 || self.tick_counter % 4 == 0 {
            events.push(AdapterEvent::PoseGraph {
                timestamp_ns: sample.ts_ns,
                payload: self.build_pose_graph_at(sample_idx),
            });
        }

        if self.needs_splats_emit && !self.pregen_splats.is_empty() {
            self.needs_splats_emit = false;
            self.push_chunked_splat_events(sample.ts_ns, &mut events);
        }

        events.push(AdapterEvent::JointStates {
            timestamp_ns: sample.ts_ns,
            payload: vla_arm::build_joint_states(
                &sample,
                self.joint_override.as_deref(),
                self.nav_goal,
            ),
        });

        if !include_map_chunk || self.tick_counter == 1 || self.tick_counter % 2 == 0 {
            self.emit_camera_events(&sample, &mut events);
            self.vla_count += 1;
            events.push(AdapterEvent::VlaVlmOverlay {
                timestamp_ns: sample.ts_ns,
                payload: vla_arm::build_vla_vlm_overlay(
                    &self.trajectory,
                    sample_idx,
                    &self.extrinsics,
                    &self.vla_prompt,
                    self.nav_goal,
                ),
            });
        }

        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: sample.ts_ns,
            payload: self.telemetry(),
        });

        events
    }
}

impl DataSourceAdapter for SlamDemoAdapter {
    fn id(&self) -> &str {
        "slam_demo"
    }

    fn mode(&self) -> &str {
        "live"
    }

    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        self.tick_counter = self.tick_counter.wrapping_add(1);
        if self.playing {
            let adv_ns = (dt_sec.max(0.0) * self.speed * 1_000_000_000.0) as u64;
            self.cursor_ns = (self.cursor_ns + adv_ns) % LOOP_DURATION_NS;
            self.build_snapshot_events(true)
        } else if self.streamed_voxel_cursor < self.pregen_voxels.len() {
            self.build_snapshot_events(true)
        } else {
            Vec::new()
        }
    }

    fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent> {
        match cmd {
            TimelineCommand::Play => {
                self.playing = true;
                vec![AdapterEvent::TelemetryAndTimeline {
                    timestamp_ns: self.cursor_ns,
                    payload: self.telemetry(),
                }]
            }
            TimelineCommand::Pause => {
                self.playing = false;
                vec![AdapterEvent::TelemetryAndTimeline {
                    timestamp_ns: self.cursor_ns,
                    payload: self.telemetry(),
                }]
            }
            TimelineCommand::Toggle => {
                self.playing = !self.playing;
                vec![AdapterEvent::TelemetryAndTimeline {
                    timestamp_ns: self.cursor_ns,
                    payload: self.telemetry(),
                }]
            }
            TimelineCommand::SetSpeed { speed } => {
                self.speed = speed.clamp(0.25, 4.0);
                vec![AdapterEvent::TelemetryAndTimeline {
                    timestamp_ns: self.cursor_ns,
                    payload: self.telemetry(),
                }]
            }
            TimelineCommand::Seek { cursor_ns } => {
                self.cursor_ns = cursor_ns.min(LOOP_DURATION_NS - 1);
                self.build_snapshot_events(false)
            }
            TimelineCommand::StepForward => {
                self.playing = false;
                self.cursor_ns = (self.cursor_ns + 50_000_000) % LOOP_DURATION_NS;
                self.build_snapshot_events(false)
            }
            TimelineCommand::StepBackward => {
                self.playing = false;
                self.cursor_ns = if self.cursor_ns >= 50_000_000 {
                    self.cursor_ns - 50_000_000
                } else {
                    LOOP_DURATION_NS - 50_000_000
                };
                self.build_snapshot_events(false)
            }
            TimelineCommand::Reset => {
                self.cursor_ns = 0;
                self.streamed_voxel_cursor = 0;
                self.needs_map_reset = true;
                self.needs_splats_emit = true;
                self.build_snapshot_events(true)
            }
        }
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        let idx = self.sample_idx_for_cursor();
        let s = self.trajectory[idx];
        let pg = self.build_pose_graph_at(idx);
        let t_sec = s.ts_ns as f64 * 1e-9;

        let metrics = StudioMetrics {
            scan_hz: 20.0 * self.speed,
            camera_fps: 10.0 * self.speed,
            map_voxels: self.streamed_voxel_cursor.max(self.pregen_voxels.len()) as u64,
            degeneracy: s.degeneracy,
            ate_rmse_m: pg.stats.ate_rmse_m,
            rpe_rmse_m: pg.stats.rpe_rmse_m,
            odom_x: s.est_pos[0],
            odom_y: s.est_pos[1],
            odom_z: s.est_pos[2],
            yaw_deg: s.yaw_rad.to_degrees(),
            lift_mm: 180.0 + 120.0 * (t_sec * 0.25).sin(),
            gimbal_yaw: 14.0 * (t_sec * 0.45).sin(),
            gimbal_pitch: -4.0 + 3.0 * (t_sec * 0.3).cos(),
            gimbal_roll: 1.5 * (t_sec * 0.6).sin(),
            battery_soc: (92.0 - 0.06 * t_sec).max(20.0),
            battery_v: 49.4 - 0.01 * t_sec,
            speed_mps: s.speed_mps,
            steering_deg: s.steering_deg,
        };

        let mut entities = default_entities();
        for e in &mut entities {
            match e.path.as_str() {
                "/map/voxels" => e.count = self.streamed_voxel_cursor as u64,
                "/lidar/scan" => e.count = self.scan_count,
                "/camera/rgb" => e.count = self.cam_count,
                "/slam/pose_graph" => e.count = pg.nodes.len() as u64,
                "/tf" => e.count = self.tf_count,
                "/vla/plan_and_semantics" => e.count = self.vla_count,
                _ => {}
            }
        }

        TelemetryTimelinePayload {
            source_id: "slam_demo".to_string(),
            mode: "live".to_string(),
            playing: self.playing,
            speed: self.speed,
            cursor_ns: self.cursor_ns,
            start_ns: 0,
            end_ns: LOOP_DURATION_NS,
            marks: self.marks.clone(),
            metrics,
            entities,
        }
    }

    fn set_vla_prompt(&mut self, prompt: &str) -> Option<AdapterEvent> {
        self.vla_prompt = prompt.to_string();
        let idx = self.sample_idx_for_cursor();
        self.vla_count += 1;
        Some(AdapterEvent::VlaVlmOverlay {
            timestamp_ns: self.trajectory[idx].ts_ns,
            payload: vla_arm::build_vla_vlm_overlay(
                &self.trajectory,
                idx,
                &self.extrinsics,
                &self.vla_prompt,
                self.nav_goal,
            ),
        })
    }

    fn set_joint_targets(
        &mut self,
        positions: Vec<f32>,
        _names: Option<Vec<String>>,
    ) -> Option<AdapterEvent> {
        if positions.is_empty() {
            self.joint_override = None;
        } else {
            self.joint_override = Some(positions);
        }
        let idx = self.sample_idx_for_cursor();
        let sample = self.trajectory[idx];
        Some(AdapterEvent::JointStates {
            timestamp_ns: sample.ts_ns,
            payload: vla_arm::build_joint_states(
                &sample,
                self.joint_override.as_deref(),
                self.nav_goal,
            ),
        })
    }

    fn set_nav_goal(&mut self, goal: NavGoal) -> Vec<AdapterEvent> {
        self.nav_goal = Some(goal);
        let idx = self.sample_idx_for_cursor();
        let sample = self.trajectory[idx];
        self.marks.push(TimelineMark {
            ts_ns: sample.ts_ns,
            label: format!("nav_goal ({:.1}, {:.1})", goal.x, goal.y),
            kind: "mark".to_string(),
        });
        self.vla_count += 1;
        vec![
            AdapterEvent::JointStates {
                timestamp_ns: sample.ts_ns,
                payload: vla_arm::build_joint_states(
                    &sample,
                    self.joint_override.as_deref(),
                    self.nav_goal,
                ),
            },
            AdapterEvent::VlaVlmOverlay {
                timestamp_ns: sample.ts_ns,
                payload: vla_arm::build_vla_vlm_overlay(
                    &self.trajectory,
                    idx,
                    &self.extrinsics,
                    &self.vla_prompt,
                    self.nav_goal,
                ),
            },
            AdapterEvent::TelemetryAndTimeline {
                timestamp_ns: sample.ts_ns,
                payload: self.telemetry(),
            },
        ]
    }

    fn set_video_codec(&mut self, codec: u8) -> Vec<AdapterEvent> {
        self.video_codec = if codec == VIDEO_CODEC_H264_ANNEXB {
            VIDEO_CODEC_H264_ANNEXB
        } else {
            VIDEO_CODEC_JPEG
        };
        let idx = self.sample_idx_for_cursor();
        let sample = self.trajectory[idx];
        let mut events = Vec::with_capacity(5);
        self.emit_camera_events(&sample, &mut events);
        events
    }

    fn video_codec(&self) -> u8 {
        self.video_codec
    }

    fn set_splat_density(&mut self, count: usize) -> Vec<AdapterEvent> {
        let clamped = count.clamp(MIN_SPLAT_COUNT, MAX_SPLAT_COUNT);
        self.target_splat_count = clamped;
        self.pregen_splats =
            world_gen::sample_campus_gaussian_splats_with_count(&self.boxes, clamped);
        self.needs_splats_emit = false;
        let idx = self.sample_idx_for_cursor();
        let ts = self.trajectory[idx].ts_ns;
        let mut events = Vec::new();
        self.push_chunked_splat_events(ts, &mut events);
        events
    }

    fn splat_target_count(&self) -> usize {
        self.target_splat_count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rs_core::ik::{forward_kinematics_so101, solve_ik_so101};

    #[test]
    fn slam_demo_generates_dense_map_and_coupled_sensors() {
        let mut demo = SlamDemoAdapter::new();
        assert!(
            demo.total_map_points() > 120_000,
            "expected >120k campus map points, got {}",
            demo.total_map_points()
        );

        let events = demo.tick(0.05);
        assert!(!events.is_empty());

        let has_voxel = events
            .iter()
            .any(|e| matches!(e, AdapterEvent::VoxelChunkDelta { reset_map: true, .. }));
        let has_scan = events.iter().any(|e| {
            matches!(
                e,
                AdapterEvent::LiveScanPoints {
                    frame_mode: 1,
                    points,
                    ..
                } if points.len() > 800
            )
        });
        let has_tf = events.iter().any(|e| matches!(e, AdapterEvent::TfBatch { .. }));
        let has_cam = events.iter().any(|e| {
            matches!(
                e,
                AdapterEvent::CameraRgb24 {
                    width: 320,
                    height: 240,
                    rgb24,
                    ..
                } if rgb24.len() == 320 * 240 * 3
            )
        });
        assert!(has_voxel, "missing initial VoxelChunkDelta");
        assert!(has_scan, "missing high-density LiveScanPoints");
        assert!(has_tf, "missing TfBatch");
        assert!(has_cam, "missing 320x240 CameraRgb24");

        let pg = demo.build_pose_graph_at(POSE_SAMPLES - 1);
        assert_eq!(pg.stats.loop_closures, 6);
        assert!(pg.nodes.len() >= 80);
        assert!(pg.stats.ate_rmse_m > 0.03 && pg.stats.ate_rmse_m < 0.25);
        assert!(pg.stats.rpe_rmse_m > 0.0 && pg.stats.rpe_rmse_m < 0.15);

        let sample = demo.trajectory[0];
        let scan = sensors::simulate_lidar_scan(&demo.boxes, &sample);
        let img = sensors::render_synthetic_camera(&demo.boxes, &demo.extrinsics, &sample);
        assert_eq!(img.len(), CAM_W * CAM_H * 3);
        let ext = ExtrinsicsConfig::default();
        let mut projected_hits = 0usize;
        for p in &scan {
            let x_ros = p[0] as f64 - ext.tx;
            let y_ros = p[1] as f64 - ext.ty;
            let z_ros = p[2] as f64 - ext.tz;
            if x_ros > 1.5 && p[2] > 0.3 {
                let u = ext.fx * (-y_ros / x_ros) + ext.cx;
                let v = ext.fy * (-z_ros / x_ros) + ext.cy;
                if u >= 0.0 && u < CAM_W as f64 && v >= 0.0 && v < CAM_H as f64 {
                    projected_hits += 1;
                }
            }
        }
        assert!(
            projected_hits > 60,
            "expected >60 forward elevated LiDAR hits projecting into 320x240 camera FOV, got {projected_hits}"
        );

        // Verify SO-101 arm FK in slam_demo agrees exactly with rs_core::ik
        let q = vec![0.4f32, 0.5, 0.6, -0.2, 0.1, 0.7];
        let ev = demo.set_joint_targets(q.clone(), None).expect("joint event");
        if let AdapterEvent::JointStates { payload, .. } = ev {
            let fk = forward_kinematics_so101(&[q[0], q[1], q[2], q[3], q[4], q[5]]);
            let diff_mm = ((payload.ee_target[0] - fk[0]).powi(2)
                + (payload.ee_target[1] - fk[1]).powi(2)
                + (payload.ee_target[2] - fk[2]).powi(2))
            .sqrt()
                * 1000.0;
            assert!(diff_mm < 0.01, "FK mismatch: {diff_mm} mm");
            let ik = solve_ik_so101(payload.ee_target, &[0.0; 6], 40);
            assert!(ik.converged && ik.pos_error_mm < 1.0);
        } else {
            panic!("expected JointStates event");
        }
    }
}
