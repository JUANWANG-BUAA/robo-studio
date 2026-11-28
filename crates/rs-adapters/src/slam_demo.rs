//! High-density 3D Architectural Campus SLAM Benchmark (`slam_demo`).
//!
//! Pre-generates a 60m×60m Modern Research Campus / Courtyard & Multi-Floor Atrium
//! (~180,000+ unique voxels at 0.12m) with 4 multi-story stepped buildings, colonnade
//! archway pillars, overhead pedestrian skybridge, courtyard pavilions, parked shuttles,
//! and trees/planters.
//!
//! Both the 20Hz 1,440-point multi-ring spinning LiDAR AND the 8Hz 320×240 software
//! pinhole camera rasterizer query the EXACT SAME 3D scene primitives so that LiDAR-to-Camera
//! projection aligns pixel-accurately with default extrinsics.

use std::f32::consts::PI as PI32;
use std::f64::consts::PI;

use rs_core::h264::encode_rgb24_to_h264_annexb;
use rs_core::jpeg::encode_rgb24_to_jpeg;
use rs_core::slam::{compute_ate_rpe, PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::store::ExtrinsicsConfig;
use rs_core::tf::euler_zyx_deg_to_quat;
use rs_core::voxel::VoxelHashMap;
use rs_core::wire::{
    default_entities, GaussianSplat, JointStatesPayload, NavGoal, StudioMetrics,
    TelemetryTimelinePayload, TfBatchPayload, TfTransformWire, TimelineMark, VlaActionStep,
    VlaVlmOverlayPayload, VlmBbox3D, VlmDetection2D, VIDEO_CODEC_H264_ANNEXB, VIDEO_CODEC_JPEG,
};

use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

const LOOP_DURATION_S: f64 = 60.0;
const LOOP_DURATION_NS: u64 = 60_000_000_000;
const POSE_SAMPLES: usize = 1200; // 20 Hz * 60 s
const KEYFRAME_STRIDE: usize = 12; // 100 keyframes around the 60 s figure-8
const LIDAR_HEIGHT_M: f32 = 0.85;
const VOXEL_SIZE_M: f32 = 0.12;
const INITIAL_CHUNK_SIZE: usize = 8192;
pub const SPLAT_STREAM_CHUNK_SIZE: usize = 4000;
pub const DEFAULT_SPLAT_COUNT: usize = 2400;
pub const MIN_SPLAT_COUNT: usize = 2400;
pub const MAX_SPLAT_COUNT: usize = 200_000;
const CAM_W: usize = 320;
const CAM_H: usize = 240;
const SUB_CAM_W: usize = 240;
const SUB_CAM_H: usize = 180;
const JOINT_NAMES: [&str; 6] = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
];

#[derive(Debug, Clone, Copy)]
struct SceneBox {
    min: [f32; 3],
    max: [f32; 3],
    color: [u8; 3],
    intensity: f32,
    windowed: bool,
    step: f32,
}

#[derive(Debug, Clone, Copy)]
struct TrajectorySample {
    ts_ns: u64,
    gt_pos: [f64; 3],
    est_pos: [f64; 3],
    yaw_rad: f64,
    speed_mps: f64,
    steering_deg: f64,
    degeneracy: f64,
    cov: [f64; 3],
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
    loop_closures: Vec<(usize, usize, f64, String)>, // (from_kf, to_kf, residual, label)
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
        let boxes = build_campus_scene();
        let pregen_voxels = sample_campus_voxels(&boxes);
        let pregen_splats = sample_campus_gaussian_splats_with_count(&boxes, DEFAULT_SPLAT_COUNT);
        let (trajectory, loop_closures, marks) = build_figure8_trajectory();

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

    fn build_tf_batch(&self, sample: &TrajectorySample) -> TfBatchPayload {
        let yaw_deg = sample.yaw_rad.to_degrees();
        let t_sec = sample.ts_ns as f64 * 1e-9;
        let lift_mm = 180.0 + 120.0 * (t_sec * 0.25).sin();
        let gimbal_yaw = 14.0 * (t_sec * 0.45).sin();
        let gimbal_pitch = -4.0 + 3.0 * (t_sec * 0.3).cos();
        let gimbal_roll = 1.5 * (t_sec * 0.6).sin();

        TfBatchPayload {
            transforms: vec![
                TfTransformWire {
                    parent: "world".to_string(),
                    child: "base_link".to_string(),
                    t: [sample.est_pos[0], sample.est_pos[1], sample.est_pos[2]],
                    q: euler_zyx_deg_to_quat(yaw_deg, 0.0, 0.0),
                },
                TfTransformWire {
                    parent: "base_link".to_string(),
                    child: "lift".to_string(),
                    t: [0.0, 0.0, lift_mm * 0.001],
                    q: [0.0, 0.0, 0.0, 1.0],
                },
                TfTransformWire {
                    parent: "lift".to_string(),
                    child: "gimbal".to_string(),
                    t: [0.0, 0.0, 0.0],
                    q: euler_zyx_deg_to_quat(gimbal_yaw, gimbal_pitch, gimbal_roll),
                },
                TfTransformWire {
                    parent: "base_link".to_string(),
                    child: "lidar".to_string(),
                    t: [0.0, 0.0, LIDAR_HEIGHT_M as f64],
                    q: [0.0, 0.0, 0.0, 1.0],
                },
            ],
        }
    }

    pub fn build_pose_graph_at(&self, sample_idx: usize) -> PoseGraph {
        let active_kfs = ((sample_idx / KEYFRAME_STRIDE) + 1).max(2);
        let max_kfs = POSE_SAMPLES / KEYFRAME_STRIDE;
        let kf_count = active_kfs.min(max_kfs);

        let mut nodes = Vec::with_capacity(kf_count);
        let mut edges = Vec::with_capacity(kf_count + self.loop_closures.len());
        let mut est_pts = Vec::with_capacity(kf_count);
        let mut gt_pts = Vec::with_capacity(kf_count);

        for kf in 0..kf_count {
            let s = self.trajectory[kf * KEYFRAME_STRIDE];
            let dx = s.est_pos[0] - s.gt_pos[0];
            let dy = s.est_pos[1] - s.gt_pos[1];
            let dz = s.est_pos[2] - s.gt_pos[2];
            let ate_m = (dx * dx + dy * dy + dz * dz).sqrt();
            nodes.push(PoseGraphNode {
                id: kf as u32,
                ts_ns: s.ts_ns,
                x: s.est_pos[0],
                y: s.est_pos[1],
                z: s.est_pos[2],
                yaw: s.yaw_rad,
                cov: s.cov,
                ate_m,
            });
            est_pts.push(s.est_pos);
            gt_pts.push(s.gt_pos);

            if kf > 0 {
                edges.push(PoseGraphEdge {
                    from: (kf - 1) as u32,
                    to: kf as u32,
                    kind: "odom".to_string(),
                    residual: 0.012 + 0.018 * s.degeneracy,
                });
            }
        }

        // Include GPS priors every 20 keyframes
        for kf in (10..kf_count).step_by(20) {
            edges.push(PoseGraphEdge {
                from: kf as u32,
                to: kf as u32,
                kind: "gps".to_string(),
                residual: 0.025,
            });
        }

        let mut active_loops = 0u32;
        for (from_kf, to_kf, residual, _) in &self.loop_closures {
            if *from_kf < kf_count && *to_kf < kf_count {
                edges.push(PoseGraphEdge {
                    from: *from_kf as u32,
                    to: *to_kf as u32,
                    kind: "loop".to_string(),
                    residual: *residual,
                });
                active_loops += 1;
            }
        }

        let (ate_rmse_m, ate_max_m, rpe_rmse_m) = compute_ate_rpe(&est_pts, &gt_pts);
        let cur = self.trajectory[sample_idx];
        PoseGraph {
            nodes,
            edges,
            gt_path: gt_pts,
            stats: PoseGraphStats {
                ate_rmse_m,
                ate_max_m,
                rpe_rmse_m,
                loop_closures: active_loops,
                degeneracy: cur.degeneracy,
                map_points: self.streamed_voxel_cursor.max(1) as u64,
            },
        }
    }

    /// Casts 1,440 analytical spinning multi-ring LiDAR rays (12 rings × 120 azimuths)
    /// against the exact campus `SceneBox` primitives and ground plane, returning points
    /// in the LiDAR sensor frame (`frame_mode = 1`).
    fn simulate_lidar_scan(&self, sample: &TrajectorySample) -> Vec<[f32; 4]> {
        const RINGS: usize = 12;
        const AZIMUTHS: usize = 120;
        const MAX_RANGE: f32 = 36.0;

        let ox = sample.est_pos[0] as f32;
        let oy = sample.est_pos[1] as f32;
        let oz = sample.est_pos[2] as f32 + LIDAR_HEIGHT_M;
        let yaw = sample.yaw_rad as f32;
        let (sin_y, cos_y) = yaw.sin_cos();

        let mut pts = Vec::with_capacity(RINGS * AZIMUTHS);
        let mut ring_elevs = [0.0f32; RINGS];
        for (r, elev) in ring_elevs.iter_mut().enumerate() {
            // Vertical FOV from -12 deg to +21 deg
            let deg = -12.0 + (r as f32) * (33.0 / (RINGS as f32 - 1.0));
            *elev = deg.to_radians();
        }

        for &elev in &ring_elevs {
            let (sin_e, cos_e) = elev.sin_cos();
            for a in 0..AZIMUTHS {
                let az = (a as f32) * (2.0 * PI32 / AZIMUTHS as f32);
                let (sin_a, cos_a) = az.sin_cos();
                // Sensor-frame unit ray
                let lx = cos_e * cos_a;
                let ly = cos_e * sin_a;
                let lz = sin_e;

                // Rotate into world frame
                let wx = cos_y * lx - sin_y * ly;
                let wy = sin_y * lx + cos_y * ly;
                let wz = lz;

                let mut best_t = MAX_RANGE;
                let mut best_intensity = 0.25f32;

                // Ground plane intersection (z = 0)
                if wz < -1e-4 {
                    let t_g = -oz / wz;
                    if t_g > 0.35 && t_g < best_t {
                        best_t = t_g;
                        let gx = ox + wx * t_g;
                        let gy = oy + wy * t_g;
                        let seam = ((gx / 2.4).fract().abs() < 0.06)
                            || ((gy / 2.4).fract().abs() < 0.06);
                        best_intensity = if seam { 0.58 } else { 0.30 };
                    }
                }

                // Exact AABB slab intersection against campus boxes
                let inv_x = if wx.abs() > 1e-6 { 1.0 / wx } else { 1e9 };
                let inv_y = if wy.abs() > 1e-6 { 1.0 / wy } else { 1e9 };
                let inv_z = if wz.abs() > 1e-6 { 1.0 / wz } else { 1e9 };

                for b in &self.boxes {
                    let t1 = (b.min[0] - ox) * inv_x;
                    let t2 = (b.max[0] - ox) * inv_x;
                    let t3 = (b.min[1] - oy) * inv_y;
                    let t4 = (b.max[1] - oy) * inv_y;
                    let t5 = (b.min[2] - oz) * inv_z;
                    let t6 = (b.max[2] - oz) * inv_z;

                    let tmin = t1.min(t2).max(t3.min(t4)).max(t5.min(t6));
                    let tmax = t1.max(t2).min(t3.max(t4)).min(t5.max(t6));
                    if tmax >= 0.0 && tmin <= tmax && tmin > 0.35 && tmin < best_t {
                        best_t = tmin;
                        best_intensity = b.intensity;
                    }
                }

                if best_t < MAX_RANGE - 0.05 {
                    pts.push([lx * best_t, ly * best_t, lz * best_t, best_intensity]);
                }
            }
        }
        pts
    }

    /// Renders a 320×240 RGB24 forward pinhole camera frame of the EXACT SAME campus primitives
    /// from the camera pose defined by default extrinsics relative to the LiDAR frame.
    fn render_synthetic_camera(&self, sample: &TrajectorySample) -> Vec<u8> {
        self.render_perspective_camera(
            sample,
            CAM_W,
            CAM_H,
            [
                self.extrinsics.tx as f32,
                self.extrinsics.ty as f32,
                self.extrinsics.tz as f32,
            ],
            0.0,
            0.0,
            self.extrinsics.fx as f32,
            self.extrinsics.fy as f32,
        )
    }

    /// Renders a perspective pinhole camera at arbitrary resolution & mounting offset relative to LiDAR.
    #[allow(clippy::too_many_arguments)]
    fn render_perspective_camera(
        &self,
        sample: &TrajectorySample,
        cam_w: usize,
        cam_h: usize,
        body_offset: [f32; 3],
        yaw_offset: f32,
        pitch_offset: f32,
        fx: f32,
        fy: f32,
    ) -> Vec<u8> {
        let mut rgb = vec![0u8; cam_w * cam_h * 3];
        let mut zbuf = vec![f32::INFINITY; cam_w * cam_h];

        let cx = cam_w as f32 * 0.5;
        let cy = cam_h as f32 * 0.5;

        let base_yaw = sample.yaw_rad as f32;
        let (sin_by, cos_by) = base_yaw.sin_cos();
        let cam_wx = sample.est_pos[0] as f32 + cos_by * body_offset[0] - sin_by * body_offset[1];
        let cam_wy = sample.est_pos[1] as f32 + sin_by * body_offset[0] + cos_by * body_offset[1];
        let cam_wz = (sample.est_pos[2] as f32 + LIDAR_HEIGHT_M + body_offset[2]).max(0.25);

        let yaw = base_yaw + yaw_offset;
        let (sin_y, cos_y) = yaw.sin_cos();
        let (sin_p, cos_p) = pitch_offset.sin_cos();

        // 1. Sky gradient + perspective-correct courtyard ground plane (z = 0)
        let horizon_v = cy - fy * pitch_offset.tan();
        for py in 0..cam_h {
            let v = py as f32 + 0.5;
            if v < horizon_v {
                let t = (v / horizon_v.max(1.0)).clamp(0.0, 1.0);
                let r = (22.0 + 38.0 * t) as u8;
                let g = (34.0 + 54.0 * t) as u8;
                let b = (58.0 + 68.0 * t) as u8;
                for px in 0..cam_w {
                    let o = (py * cam_w + px) * 3;
                    rgb[o] = r;
                    rgb[o + 1] = g;
                    rgb[o + 2] = b;
                }
            } else {
                let dy = (v - horizon_v).max(0.5);
                let depth = cam_wz * fy / dy;
                let fog = (1.0 - (depth / 45.0).clamp(0.0, 1.0)).powf(1.2);
                for px in 0..cam_w {
                    let x_cam = ((px as f32 + 0.5) - cx) * depth / fx;
                    let rx = depth;
                    let ry = -x_cam;
                    let gx = cam_wx + cos_y * rx - sin_y * ry;
                    let gy = cam_wy + sin_y * rx + cos_y * ry;

                    let tile_x = (gx / 2.4).rem_euclid(1.0);
                    let tile_y = (gy / 2.4).rem_euclid(1.0);
                    let is_seam = tile_x < 0.045 || tile_y < 0.045;
                    let base = if is_seam { 78.0 } else { 44.0 };
                    let r = (24.0 + (base - 24.0) * fog) as u8;
                    let g = (30.0 + (base + 4.0 - 30.0) * fog) as u8;
                    let b = (40.0 + (base + 12.0 - 40.0) * fog) as u8;

                    let idx = py * cam_w + px;
                    zbuf[idx] = depth;
                    let o = idx * 3;
                    rgb[o] = r;
                    rgb[o + 1] = g;
                    rgb[o + 2] = b;
                }
            }
        }

        // Helper: world point -> camera optical coordinates (x_right, y_down, z_fwd)
        let world_to_cam = |p: [f32; 3]| -> [f32; 3] {
            let dx = p[0] - cam_wx;
            let dy = p[1] - cam_wy;
            let dz = p[2] - cam_wz;
            let rx0 = cos_y * dx + sin_y * dy;
            let ry = -sin_y * dx + cos_y * dy;
            let rz0 = dz;
            // Apply camera pitch (positive pitch tilts nose down toward ground)
            let rx = cos_p * rx0 - sin_p * rz0;
            let rz = sin_p * rx0 + cos_p * rz0;
            [-ry, -rz, rx]
        };

        const FACE_INDICES: [[usize; 4]; 6] = [
            [0, 1, 5, 4],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
            [1, 2, 6, 5],
            [4, 5, 6, 7],
            [3, 2, 1, 0],
        ];
        const FACE_SHADE: [f32; 6] = [0.76, 0.92, 0.68, 1.00, 1.08, 0.52];

        for b in &self.boxes {
            let corners_w = [
                [b.min[0], b.min[1], b.min[2]],
                [b.max[0], b.min[1], b.min[2]],
                [b.max[0], b.max[1], b.min[2]],
                [b.min[0], b.max[1], b.min[2]],
                [b.min[0], b.min[1], b.max[2]],
                [b.max[0], b.min[1], b.max[2]],
                [b.max[0], b.max[1], b.max[2]],
                [b.min[0], b.max[1], b.max[2]],
            ];
            let corners_c: [[f32; 3]; 8] = corners_w.map(world_to_cam);

            if corners_c.iter().all(|c| c[2] <= 0.25) {
                continue;
            }

            for (fi, quad) in FACE_INDICES.iter().enumerate() {
                let shade = FACE_SHADE[fi];
                let base_col = [
                    ((b.color[0] as f32) * shade).clamp(0.0, 255.0) as u8,
                    ((b.color[1] as f32) * shade).clamp(0.0, 255.0) as u8,
                    ((b.color[2] as f32) * shade).clamp(0.0, 255.0) as u8,
                ];
                let q = [
                    corners_c[quad[0]],
                    corners_c[quad[1]],
                    corners_c[quad[2]],
                    corners_c[quad[3]],
                ];
                rasterize_clipped_tri(
                    [q[0], q[1], q[2]],
                    base_col,
                    b.windowed && fi < 4,
                    cam_w,
                    cam_h,
                    fx,
                    fy,
                    cx,
                    cy,
                    &mut zbuf,
                    &mut rgb,
                );
                rasterize_clipped_tri(
                    [q[0], q[2], q[3]],
                    base_col,
                    b.windowed && fi < 4,
                    cam_w,
                    cam_h,
                    fx,
                    fy,
                    cx,
                    cy,
                    &mut zbuf,
                    &mut rgb,
                );
            }
        }

        rgb
    }

    /// Renders a true top-down bird's-eye view (`overhead_bev`) centered on the robot pose.
    fn render_overhead_bev(&self, sample: &TrajectorySample, w: usize, h: usize) -> Vec<u8> {
        let mut rgb = vec![0u8; w * h * 3];
        let rx = sample.est_pos[0] as f32;
        let ry = sample.est_pos[1] as f32;
        let yaw = sample.yaw_rad as f32;
        let (sy, cy) = yaw.sin_cos();
        // 32m vertical span around the robot
        let meters_per_px = 32.0 / (h as f32);
        let half_w = w as f32 * 0.5;
        let half_h = h as f32 * 0.5;

        for py in 0..h {
            // Up in image = robot forward (+X in local)
            let local_fwd = (half_h - (py as f32 + 0.5)) * meters_per_px;
            for px in 0..w {
                // Right in image = robot right (-Y in ROS)
                let local_left = (half_w - (px as f32 + 0.5)) * meters_per_px;
                let wx = rx + cy * local_fwd - sy * local_left;
                let wy = ry + sy * local_fwd + cy * local_left;

                let tile_x = (wx / 2.4).rem_euclid(1.0);
                let tile_y = (wy / 2.4).rem_euclid(1.0);
                let is_seam = tile_x < 0.05 || tile_y < 0.05;
                let mut col = if is_seam {
                    [58u8, 66, 78]
                } else {
                    [30u8, 36, 46]
                };

                // Highest SceneBox roof covering (wx, wy)
                let mut best_z = 0.0f32;
                for b in &self.boxes {
                    if wx >= b.min[0] && wx <= b.max[0] && wy >= b.min[1] && wy <= b.max[1] {
                        if b.max[2] > best_z {
                            best_z = b.max[2];
                            let h_tint = (0.72 + (b.max[2] / 14.0).min(0.35)).min(1.08);
                            col = [
                                ((b.color[0] as f32) * h_tint).clamp(0.0, 255.0) as u8,
                                ((b.color[1] as f32) * h_tint).clamp(0.0, 255.0) as u8,
                                ((b.color[2] as f32) * h_tint).clamp(0.0, 255.0) as u8,
                            ];
                        }
                    }
                }

                // Highlight robot chassis + forward arrow at image center
                if local_fwd.abs() < 0.75 && local_left.abs() < 0.45 {
                    col = if local_fwd > 0.3 {
                        [72, 232, 180]
                    } else {
                        [56, 152, 248]
                    };
                }

                // Highlight active nav goal beacon if set
                if let Some(goal) = self.nav_goal {
                    let gd = (wx - goal.x).hypot(wy - goal.y);
                    if gd < 0.85 {
                        col = [255, 196, 48];
                    }
                }

                let o = (py * w + px) * 3;
                rgb[o] = col[0];
                rgb[o + 1] = col[1];
                rgb[o + 2] = col[2];
            }
        }
        rgb
    }

    /// Builds articulated 6-DoF `so101_arm` joint states (live animated or overridden via API).
    fn build_joint_states(&self, sample: &TrajectorySample) -> JointStatesPayload {
        let t = sample.ts_ns as f32 * 1e-9;
        let positions = if let Some(ref ov) = self.joint_override {
            let mut p = vec![0.0f32; 6];
            for (i, dst) in p.iter_mut().enumerate() {
                *dst = ov.get(i).copied().unwrap_or(0.0);
            }
            p
        } else {
            vec![
                0.55 * (t * 0.45).sin(),
                -0.35 + 0.28 * (t * 0.65).cos(),
                0.75 + 0.32 * (t * 0.55).sin(),
                -0.42 + 0.25 * (t * 0.80).cos(),
                0.40 * (t * 0.90).sin(),
                0.45 + 0.35 * (t * 0.50).sin().abs(),
            ]
        };
        let velocities = if self.joint_override.is_some() {
            vec![0.0; 6]
        } else {
            vec![
                0.25 * (t * 0.45).cos(),
                -0.18 * (t * 0.65).sin(),
                0.18 * (t * 0.55).cos(),
                -0.20 * (t * 0.80).sin(),
                0.36 * (t * 0.90).cos(),
                0.15 * (t * 0.50).cos(),
            ]
        };
        let efforts = vec![
            1.4 + 0.6 * positions[0].abs(),
            3.2 + 1.1 * positions[1].cos().abs(),
            2.1 + 0.8 * positions[2].sin().abs(),
            0.9 + 0.3 * positions[3].abs(),
            0.5 + 0.2 * positions[4].abs(),
            0.4 + 0.7 * positions[5],
        ];
        // Simple 2-link planar+pan FK for end-effector target in base_link frame
        let pan = positions[0];
        let l1 = 0.24f32;
        let l2 = 0.22f32;
        let q1 = positions[1] + 1.1;
        let q2 = positions[2];
        let reach = l1 * q1.cos() + l2 * (q1 + q2).cos();
        let ee_z = 0.92 + l1 * q1.sin() + l2 * (q1 + q2).sin();
        let ee_target = [
            0.22 + reach * pan.cos(),
            reach * pan.sin(),
            ee_z.clamp(0.45, 1.55),
        ];

        JointStatesPayload {
            robot_id: "so101_arm".to_string(),
            names: JOINT_NAMES.iter().map(|s| (*s).to_string()).collect(),
            positions,
            velocities,
            efforts,
            ee_target,
            nav_goal: self.nav_goal,
        }
    }

    /// Builds live VLA/VLM semantic 3D bounding boxes, exact camera-projected 2D detections,
    /// and a 16-step future trajectory action chunk along the campus figure-8 path.
    fn build_vla_vlm_overlay(&self, sample_idx: usize) -> VlaVlmOverlayPayload {
        let sample = self.trajectory[sample_idx];
        let fx = self.extrinsics.fx as f32;
        let fy = self.extrinsics.fy as f32;
        let cx = self.extrinsics.cx as f32;
        let cy = self.extrinsics.cy as f32;

        let yaw = sample.yaw_rad as f32;
        let (sin_y, cos_y) = yaw.sin_cos();
        let cam_wx = sample.est_pos[0] as f32 + cos_y * (self.extrinsics.tx as f32)
            - sin_y * (self.extrinsics.ty as f32);
        let cam_wy = sample.est_pos[1] as f32 + sin_y * (self.extrinsics.tx as f32)
            + cos_y * (self.extrinsics.ty as f32);
        let cam_wz = sample.est_pos[2] as f32 + LIDAR_HEIGHT_M + (self.extrinsics.tz as f32);

        let bboxes_3d = vec![
            VlmBbox3D {
                id: 1,
                label: "autonomous_shuttle_sw".to_string(),
                confidence: 0.96,
                center: [-10.5, -13.6, 1.12],
                size: [3.8, 1.7, 1.8],
                yaw_rad: 0.0,
            },
            VlmBbox3D {
                id: 2,
                label: "autonomous_shuttle_ne".to_string(),
                confidence: 0.94,
                center: [4.5, 13.6, 1.12],
                size: [3.8, 1.7, 1.8],
                yaw_rad: 0.0,
            },
            VlmBbox3D {
                id: 3,
                label: "skybridge_overpass".to_string(),
                confidence: 0.92,
                center: [0.0, 0.0, 5.7],
                size: [34.0, 4.3, 2.2],
                yaw_rad: 0.0,
            },
            VlmBbox3D {
                id: 4,
                label: "east_courtyard_plinth".to_string(),
                confidence: 0.91,
                center: [8.2, 0.0, 1.6],
                size: [4.0, 4.0, 3.2],
                yaw_rad: 0.0,
            },
            VlmBbox3D {
                id: 5,
                label: "north_research_tower".to_string(),
                confidence: 0.89,
                center: [0.0, 22.25, 5.3],
                size: [44.0, 8.5, 10.6],
                yaw_rad: 0.0,
            },
        ];

        // Project each 3D bbox's 8 corners into the exact 320x240 pinhole camera frame
        let mut detections_2d = Vec::new();
        for b in &bboxes_3d {
            let hx = b.size[0] * 0.5;
            let hy = b.size[1] * 0.5;
            let hz = b.size[2] * 0.5;
            let mut min_u = f32::INFINITY;
            let mut min_v = f32::INFINITY;
            let mut max_u = f32::NEG_INFINITY;
            let mut max_v = f32::NEG_INFINITY;
            let mut front_corners = 0usize;

            for &sx in &[-1.0f32, 1.0] {
                for &sy in &[-1.0f32, 1.0] {
                    for &sz in &[-1.0f32, 1.0] {
                        let wx = b.center[0] + sx * hx;
                        let wy = b.center[1] + sy * hy;
                        let wz = b.center[2] + sz * hz;
                        let dx = wx - cam_wx;
                        let dy = wy - cam_wy;
                        let dz = wz - cam_wz;
                        // World -> ROS camera frame -> optical (x_right, y_down, z_fwd)
                        let rx = cos_y * dx + sin_y * dy;
                        let ry = -sin_y * dx + cos_y * dy;
                        let rz = dz;
                        if rx > 0.5 {
                            front_corners += 1;
                            let u = fx * (-ry / rx) + cx;
                            let v = fy * (-rz / rx) + cy;
                            min_u = min_u.min(u);
                            min_v = min_v.min(v);
                            max_u = max_u.max(u);
                            max_v = max_v.max(v);
                        }
                    }
                }
            }
            if front_corners >= 2 {
                let x1 = (min_u / CAM_W as f32).clamp(0.0, 1.0);
                let y1 = (min_v / CAM_H as f32).clamp(0.0, 1.0);
                let x2 = (max_u / CAM_W as f32).clamp(0.0, 1.0);
                let y2 = (max_v / CAM_H as f32).clamp(0.0, 1.0);
                if x2 - x1 > 0.025 && y2 - y1 > 0.025 {
                    detections_2d.push(VlmDetection2D {
                        id: b.id,
                        label: b.label.clone(),
                        confidence: b.confidence,
                        bbox_norm: [x1, y1, x2, y2],
                    });
                }
            }
        }

        // 16-step VLA action chunk: steers dynamically toward nav_goal if set, else along figure-8!
        let mut action_chunk = Vec::with_capacity(16);
        if let Some(goal) = self.nav_goal {
            let sx = sample.est_pos[0] as f32;
            let sy = sample.est_pos[1] as f32;
            let sz = sample.est_pos[2] as f32;
            let dx = goal.x - sx;
            let dy = goal.y - sy;
            let dist = dx.hypot(dy).max(0.05);
            let heading = dy.atan2(dx);
            for step in 0..16u32 {
                let frac = (step as f32 + 1.0) / 16.0;
                // Smooth cubic ease-out blend toward the interactive nav goal
                let ease = 1.0 - (1.0 - frac).powi(2);
                let px = sx + dx * ease;
                let py = sy + dy * ease;
                let step_yaw = if step >= 12 { goal.yaw } else { heading };
                let vx = (dist / 3.2).clamp(0.3, 2.2) * (1.0 - 0.55 * frac);
                let mut dyaw = step_yaw - sample.yaw_rad as f32;
                while dyaw > PI32 {
                    dyaw -= 2.0 * PI32;
                }
                while dyaw < -PI32 {
                    dyaw += 2.0 * PI32;
                }
                action_chunk.push(VlaActionStep {
                    step,
                    x: px,
                    y: py,
                    z: sz,
                    yaw_rad: step_yaw,
                    vx,
                    yaw_rate: (dyaw * 0.4).clamp(-1.2, 1.2),
                    gripper: 0.85,
                });
            }
        } else {
            let step_stride = 4usize;
            for step in 0..16u32 {
                let idx = (sample_idx + (step as usize + 1) * step_stride) % POSE_SAMPLES;
                let prev_idx = (idx + POSE_SAMPLES - 1) % POSE_SAMPLES;
                let cur = self.trajectory[idx];
                let prev = self.trajectory[prev_idx];
                let mut dyaw = cur.yaw_rad - prev.yaw_rad;
                while dyaw > PI {
                    dyaw -= 2.0 * PI;
                }
                while dyaw < -PI {
                    dyaw += 2.0 * PI;
                }
                let yaw_rate = (dyaw / 0.05) as f32;
                action_chunk.push(VlaActionStep {
                    step,
                    x: cur.est_pos[0] as f32,
                    y: cur.est_pos[1] as f32,
                    z: cur.est_pos[2] as f32,
                    yaw_rad: cur.yaw_rad as f32,
                    vx: cur.speed_mps as f32,
                    yaw_rate,
                    gripper: if cur.degeneracy > 0.35 { 0.25 } else { 0.85 },
                });
            }
        }

        let phase = sample.ts_ns as f64 * 1e-9;
        let vlm_latency_ms = 34.5 + 6.2 * (phase * 0.7).sin() as f32;
        let vla_latency_ms = 14.2 + 3.1 * (phase * 1.1).cos() as f32;

        VlaVlmOverlayPayload {
            prompt: self.vla_prompt.clone(),
            policy_name: "RoboVLA-7B-FlowMatch".to_string(),
            vlm_latency_ms,
            vla_latency_ms,
            detections_2d,
            bboxes_3d,
            action_chunk,
        }
    }

    fn build_snapshot_events(&mut self, include_map_chunk: bool) -> Vec<AdapterEvent> {
        let mut events = Vec::new();
        let sample_idx = self.sample_idx_for_cursor();
        let sample = self.trajectory[sample_idx];

        // Stream initial dense architectural voxel map in fast 8,192-point chunks
        if include_map_chunk && self.streamed_voxel_cursor < self.pregen_voxels.len() {
            // Emit 2 chunks per 50ms tick => ~16,384 pts/tick => ~180k pts in ~0.55s!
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

        // TF batch (20Hz)
        self.tf_count += 1;
        events.push(AdapterEvent::TfBatch {
            timestamp_ns: sample.ts_ns,
            payload: self.build_tf_batch(&sample),
        });

        // Live spinning LiDAR scan in sensor frame (20Hz)
        self.scan_count += 1;
        let scan_pts = self.simulate_lidar_scan(&sample);
        events.push(AdapterEvent::LiveScanPoints {
            timestamp_ns: sample.ts_ns,
            frame_mode: 1,
            points: scan_pts,
        });

        // PoseGraph (~5Hz, always on first tick or on seek)
        if !include_map_chunk || self.tick_counter == 1 || self.tick_counter % 4 == 0 {
            events.push(AdapterEvent::PoseGraph {
                timestamp_ns: sample.ts_ns,
                payload: self.build_pose_graph_at(sample_idx),
            });
        }

        // Emit 3D Gaussian Splatting batches in chunked 4,000-splat frames (reset=true on chunk 0)
        if self.needs_splats_emit && !self.pregen_splats.is_empty() {
            self.needs_splats_emit = false;
            self.push_chunked_splat_events(sample.ts_ns, &mut events);
        }

        // Articulated 6-DoF URDF Joint States (20Hz)
        events.push(AdapterEvent::JointStates {
            timestamp_ns: sample.ts_ns,
            payload: self.build_joint_states(&sample),
        });

        // Multi-camera JPEG or H.264 Annex-B streams (~8-10Hz, always on first tick or seek) + legacy cam 0 RGB24
        if !include_map_chunk || self.tick_counter == 1 || self.tick_counter % 2 == 0 {
            self.emit_camera_events(&sample, &mut events);

            // Live VLA/VLM overlay (~10Hz = every ~100ms, always on tick 1 or seek)
            self.vla_count += 1;
            events.push(AdapterEvent::VlaVlmOverlay {
                timestamp_ns: sample.ts_ns,
                payload: self.build_vla_vlm_overlay(sample_idx),
            });
        }

        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: sample.ts_ns,
            payload: self.telemetry(),
        });

        events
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

    fn encode_camera_frame(&self, rgb: &[u8], width: usize, height: usize, jpeg_q: u8) -> (u8, Vec<u8>) {
        if self.video_codec == VIDEO_CODEC_H264_ANNEXB {
            (
                VIDEO_CODEC_H264_ANNEXB,
                encode_rgb24_to_h264_annexb(rgb, width, height),
            )
        } else {
            (
                VIDEO_CODEC_JPEG,
                encode_rgb24_to_jpeg(width as u32, height as u32, rgb, jpeg_q),
            )
        }
    }

    fn emit_camera_events(&mut self, sample: &TrajectorySample, events: &mut Vec<AdapterEvent>) {
        self.cam_seq = self.cam_seq.wrapping_add(1);
        self.cam_count += 1;

        // cam_id=0: front_wide (320x240)
        let front_rgb = self.render_synthetic_camera(sample);
        let (codec, front_data) = self.encode_camera_frame(&front_rgb, CAM_W, CAM_H, 72);
        events.push(AdapterEvent::CompressedVideoFrame {
            timestamp_ns: sample.ts_ns,
            cam_id: 0,
            codec,
            raw_kb: ((CAM_W * CAM_H * 3) / 1024) as u16,
            width: CAM_W as u32,
            height: CAM_H as u32,
            frame_seq: self.cam_seq,
            data: front_data,
        });
        events.push(AdapterEvent::CameraRgb24 {
            timestamp_ns: sample.ts_ns,
            width: CAM_W as u32,
            height: CAM_H as u32,
            frame_seq: self.cam_seq,
            rgb24: front_rgb,
        });

        let sub_raw_kb = ((SUB_CAM_W * SUB_CAM_H * 3) / 1024) as u16;
        // cam_id=1: wrist_left (240x180)
        let wl_rgb = self.render_perspective_camera(
            sample,
            SUB_CAM_W,
            SUB_CAM_H,
            [0.32, 0.36, 0.14],
            -0.38,
            0.22,
            180.0,
            180.0,
        );
        let (codec, wl_data) = self.encode_camera_frame(&wl_rgb, SUB_CAM_W, SUB_CAM_H, 70);
        events.push(AdapterEvent::CompressedVideoFrame {
            timestamp_ns: sample.ts_ns,
            cam_id: 1,
            codec,
            raw_kb: sub_raw_kb,
            width: SUB_CAM_W as u32,
            height: SUB_CAM_H as u32,
            frame_seq: self.cam_seq,
            data: wl_data,
        });

        // cam_id=2: wrist_right (240x180)
        let wr_rgb = self.render_perspective_camera(
            sample,
            SUB_CAM_W,
            SUB_CAM_H,
            [0.32, -0.36, 0.14],
            0.38,
            0.22,
            180.0,
            180.0,
        );
        let (codec, wr_data) = self.encode_camera_frame(&wr_rgb, SUB_CAM_W, SUB_CAM_H, 70);
        events.push(AdapterEvent::CompressedVideoFrame {
            timestamp_ns: sample.ts_ns,
            cam_id: 2,
            codec,
            raw_kb: sub_raw_kb,
            width: SUB_CAM_W as u32,
            height: SUB_CAM_H as u32,
            frame_seq: self.cam_seq,
            data: wr_data,
        });

        // cam_id=3: overhead_bev (240x180)
        let bev_rgb = self.render_overhead_bev(sample, SUB_CAM_W, SUB_CAM_H);
        let (codec, bev_data) = self.encode_camera_frame(&bev_rgb, SUB_CAM_W, SUB_CAM_H, 72);
        events.push(AdapterEvent::CompressedVideoFrame {
            timestamp_ns: sample.ts_ns,
            cam_id: 3,
            codec,
            raw_kb: sub_raw_kb,
            width: SUB_CAM_W as u32,
            height: SUB_CAM_H as u32,
            frame_seq: self.cam_seq,
            data: bev_data,
        });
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
            // Even when paused, finish hydrating the dense map chunks cleanly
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
            payload: self.build_vla_vlm_overlay(idx),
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
            payload: self.build_joint_states(&sample),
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
                payload: self.build_joint_states(&sample),
            },
            AdapterEvent::VlaVlmOverlay {
                timestamp_ns: sample.ts_ns,
                payload: self.build_vla_vlm_overlay(idx),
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
        self.pregen_splats = sample_campus_gaussian_splats_with_count(&self.boxes, clamped);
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

// ---------------------------------------------------------------------------
// 3D Modern Research Campus / Courtyard Geometry & Dense Voxel Sampling
// ---------------------------------------------------------------------------

fn build_campus_scene() -> Vec<SceneBox> {
    let mut boxes = Vec::with_capacity(96);

    // 1. North Research Tower (stepped 3-story + balconies + rooftop mechanical block)
    boxes.push(SceneBox {
        min: [-22.0, 18.0, 0.0],
        max: [22.0, 26.5, 7.4],
        color: [170, 182, 198],
        intensity: 0.72,
        windowed: true,
        step: 0.16,
    });
    boxes.push(SceneBox {
        min: [-15.0, 19.2, 7.4],
        max: [15.0, 26.5, 10.6],
        color: [148, 166, 190],
        intensity: 0.82,
        windowed: true,
        step: 0.18,
    });
    boxes.push(SceneBox {
        min: [-6.5, 20.8, 10.6],
        max: [6.5, 25.0, 11.8],
        color: [118, 132, 148],
        intensity: 0.65,
        windowed: false,
        step: 0.22,
    });
    // North cantilevered balcony slabs
    for &z in &[3.4f32, 6.8] {
        boxes.push(SceneBox {
            min: [-20.5, 16.6, z],
            max: [20.5, 18.1, z + 0.35],
            color: [205, 210, 218],
            intensity: 0.90,
            windowed: false,
            step: 0.18,
        });
    }

    // 2. South Robotics Lab (stepped 2-story + entrance canopy)
    boxes.push(SceneBox {
        min: [-22.0, -26.5, 0.0],
        max: [22.0, -18.0, 6.4],
        color: [176, 178, 186],
        intensity: 0.70,
        windowed: true,
        step: 0.16,
    });
    boxes.push(SceneBox {
        min: [-13.0, -26.5, 6.4],
        max: [13.0, -19.5, 9.0],
        color: [146, 160, 180],
        intensity: 0.80,
        windowed: true,
        step: 0.18,
    });
    // South glass canopy overhang
    boxes.push(SceneBox {
        min: [-8.5, -18.0, 3.3],
        max: [8.5, -15.4, 3.65],
        color: [120, 185, 215],
        intensity: 0.88,
        windowed: false,
        step: 0.20,
    });

    // 3. West Atrium Wing (stepped terraces + louvers)
    boxes.push(SceneBox {
        min: [-25.5, -16.5, 0.0],
        max: [-17.0, 16.5, 8.8],
        color: [164, 174, 190],
        intensity: 0.74,
        windowed: true,
        step: 0.16,
    });
    boxes.push(SceneBox {
        min: [-25.5, -10.0, 8.8],
        max: [-18.5, 10.0, 11.2],
        color: [138, 152, 174],
        intensity: 0.84,
        windowed: true,
        step: 0.18,
    });
    for &z in &[3.2f32, 6.1] {
        boxes.push(SceneBox {
            min: [-17.1, -15.0, z],
            max: [-15.8, 15.0, z + 0.32],
            color: [204, 208, 214],
            intensity: 0.88,
            windowed: false,
            step: 0.20,
        });
    }

    // 4. East Glass Corridor Wing (long low-feature facade triggering SLAM degeneracy!)
    boxes.push(SceneBox {
        min: [17.0, -16.5, 0.0],
        max: [25.0, 16.5, 8.2],
        color: [152, 168, 186],
        intensity: 0.68,
        windowed: true,
        step: 0.16,
    });
    boxes.push(SceneBox {
        min: [18.5, -9.0, 8.2],
        max: [24.5, 9.0, 10.4],
        color: [134, 152, 172],
        intensity: 0.78,
        windowed: true,
        step: 0.20,
    });

    // 5. Overhead Pedestrian Skybridge spanning X in [-17.0, 17.0], Y in [-2.1, 2.1]
    // Robot figure-8 drives cleanly underneath at z < 4.5m!
    boxes.push(SceneBox {
        min: [-17.0, -2.1, 4.6],
        max: [17.0, 2.1, 5.05],
        color: [212, 218, 226],
        intensity: 0.94,
        windowed: false,
        step: 0.16,
    });
    // Skybridge north & south glass/steel balustrades
    boxes.push(SceneBox {
        min: [-16.8, 1.9, 5.05],
        max: [16.8, 2.15, 6.25],
        color: [98, 178, 218],
        intensity: 0.85,
        windowed: false,
        step: 0.20,
    });
    boxes.push(SceneBox {
        min: [-16.8, -2.15, 5.05],
        max: [16.8, -1.9, 6.25],
        color: [98, 178, 218],
        intensity: 0.85,
        windowed: false,
        step: 0.20,
    });
    // Skybridge overhead roof beam
    boxes.push(SceneBox {
        min: [-16.8, -2.2, 6.45],
        max: [16.8, 2.2, 6.8],
        color: [182, 190, 200],
        intensity: 0.90,
        windowed: false,
        step: 0.20,
    });
    // Skybridge vertical truss ribs
    for x_i in -5..=5 {
        let x = x_i as f32 * 3.0;
        for &sy in &[-2.05f32, 2.05] {
            boxes.push(SceneBox {
                min: [x - 0.14, sy - 0.14, 5.05],
                max: [x + 0.14, sy + 0.14, 6.45],
                color: [74, 88, 106],
                intensity: 0.96,
                windowed: false,
                step: 0.18,
            });
        }
    }
    // Skybridge structural support columns at (±5.5, ±2.5) — well clear of figure-8!
    for &sx in &[-5.5f32, 5.5] {
        for &sy in &[-2.4f32, 2.4] {
            boxes.push(SceneBox {
                min: [sx - 0.42, sy - 0.42, 0.0],
                max: [sx + 0.42, sy + 0.42, 4.65],
                color: [194, 198, 206],
                intensity: 0.95,
                windowed: false,
                step: 0.14,
            });
        }
    }

    // 6. Colonnade Archway Pillars along West & North/South promenades
    for i in -3..=3 {
        let y = i as f32 * 4.4;
        if y.abs() < 2.8 {
            continue; // Leave wide passage under skybridge
        }
        // West colonnade
        boxes.push(SceneBox {
            min: [-15.8, y - 0.36, 0.0],
            max: [-15.1, y + 0.36, 4.4],
            color: [198, 194, 186],
            intensity: 0.92,
            windowed: false,
            step: 0.15,
        });
        // East colonnade
        boxes.push(SceneBox {
            min: [15.1, y - 0.36, 0.0],
            max: [15.8, y + 0.36, 4.4],
            color: [198, 194, 186],
            intensity: 0.92,
            windowed: false,
            step: 0.15,
        });
    }
    // North & South colonnade lintel beams + pillars
    for i in -3..=3 {
        let x = i as f32 * 5.2;
        for &y in &[-15.6f32, 15.6] {
            boxes.push(SceneBox {
                min: [x - 0.35, y - 0.35, 0.0],
                max: [x + 0.35, y + 0.35, 3.8],
                color: [192, 196, 202],
                intensity: 0.90,
                windowed: false,
                step: 0.16,
            });
        }
    }

    // 7. Two Central Loop Architectural Sculptures / Stepped Plinths at (±8.2, 0.0)
    // (Dead center of the East and West lobes of the figure-8!)
    for &cx in &[-8.2f32, 8.2] {
        boxes.push(SceneBox {
            min: [cx - 2.0, -2.0, 0.0],
            max: [cx + 2.0, 2.0, 0.65],
            color: [138, 146, 158],
            intensity: 0.78,
            windowed: false,
            step: 0.15,
        });
        boxes.push(SceneBox {
            min: [cx - 1.2, -1.2, 0.65],
            max: [cx + 1.2, 1.2, 1.4],
            color: [96, 165, 202],
            intensity: 0.86,
            windowed: false,
            step: 0.15,
        });
        boxes.push(SceneBox {
            min: [cx - 0.45, -0.45, 1.4],
            max: [cx + 0.45, 0.45, 3.2],
            color: [224, 158, 76],
            intensity: 0.96,
            windowed: false,
            step: 0.14,
        });
    }

    // 8. Four Parked Autonomous Shuttles / Vehicles in Courtyard Bays
    let vehicles = [
        (-10.5f32, -13.6f32, [215u8, 86, 72]),
        (-4.5, -13.6, [72, 150, 212]),
        (4.5, 13.6, [224, 178, 68]),
        (10.5, 13.6, [84, 176, 138]),
    ];
    for (vx, vy, col) in vehicles {
        // Lower chassis body
        boxes.push(SceneBox {
            min: [vx - 1.9, vy - 0.85, 0.22],
            max: [vx + 1.9, vy + 0.85, 1.05],
            color: col,
            intensity: 0.84,
            windowed: false,
            step: 0.15,
        });
        // Upper greenhouse cabin
        boxes.push(SceneBox {
            min: [vx - 1.1, vy - 0.75, 1.05],
            max: [vx + 0.9, vy + 0.75, 1.75],
            color: [68, 84, 102],
            intensity: 0.76,
            windowed: false,
            step: 0.15,
        });
        // Roof sensor pod
        boxes.push(SceneBox {
            min: [vx - 0.25, vy - 0.25, 1.75],
            max: [vx + 0.25, vy + 0.25, 2.02],
            color: [230, 236, 244],
            intensity: 0.98,
            windowed: false,
            step: 0.12,
        });
    }

    // 9. Architectural Planters & Courtyard Trees
    let trees = [
        (-8.2f32, 6.2f32),
        (-8.2, -6.2),
        (8.2, 6.2),
        (8.2, -6.2),
        (-2.2, 13.6),
        (2.2, -13.6),
        (-13.8, 12.0),
        (-13.8, -12.0),
    ];
    for (tx, ty) in trees {
        // Stone planter box
        boxes.push(SceneBox {
            min: [tx - 0.95, ty - 0.95, 0.0],
            max: [tx + 0.95, ty + 0.95, 0.65],
            color: [166, 160, 152],
            intensity: 0.66,
            windowed: false,
            step: 0.18,
        });
        // Tree trunk
        boxes.push(SceneBox {
            min: [tx - 0.18, ty - 0.18, 0.65],
            max: [tx + 0.18, ty + 0.18, 2.55],
            color: [110, 78, 56],
            intensity: 0.55,
            windowed: false,
            step: 0.16,
        });
        // Lower & upper layered canopy
        boxes.push(SceneBox {
            min: [tx - 1.35, ty - 1.35, 2.55],
            max: [tx + 1.35, ty + 1.35, 3.85],
            color: [66, 136, 86],
            intensity: 0.48,
            windowed: false,
            step: 0.20,
        });
        boxes.push(SceneBox {
            min: [tx - 0.85, ty - 0.85, 3.85],
            max: [tx + 0.85, ty + 0.85, 4.75],
            color: [82, 158, 98],
            intensity: 0.52,
            windowed: false,
            step: 0.20,
        });
    }

    boxes
}

fn sample_campus_voxels(boxes: &[SceneBox]) -> Vec<[f32; 4]> {
    let mut map = VoxelHashMap::new(VOXEL_SIZE_M);
    let mut raw = Vec::with_capacity(220_000);

    // 1. Courtyard ground paver grid (x in [-26, 26], y in [-26, 26] at 0.28m -> ~35k ground points)
    let g_step = 0.28f32;
    let mut gx = -26.0f32;
    while gx <= 26.0 {
        let mut gy = -26.0f32;
        while gy <= 26.0 {
            let seam_x = (gx / 2.4).rem_euclid(1.0) < 0.06;
            let seam_y = (gy / 2.4).rem_euclid(1.0) < 0.06;
            let lane_ring = (gx.abs() < 14.2 && gy.abs() < 12.8)
                && ((gx / 1.2).rem_euclid(1.0) < 0.05 || (gy / 1.2).rem_euclid(1.0) < 0.05);
            let intensity = if seam_x || seam_y {
                0.56
            } else if lane_ring {
                0.42
            } else {
                0.24
            };
            raw.push([gx, gy, 0.0, intensity]);
            gy += g_step;
        }
        gx += g_step;
    }

    // 2. Crisp surface sampling of every architectural SceneBox
    for b in boxes {
        let step = b.step.max(VOXEL_SIZE_M);
        let [x0, y0, z0] = b.min;
        let [x1, y1, z1] = b.max;

        let facade_intensity = |u: f32, z: f32| -> f32 {
            if !b.windowed {
                return b.intensity;
            }
            // Architectural curtain-wall mullion & floor-slab modulation
            let floor_slab = (z % 3.2) < 0.35;
            let mullion = (u.rem_euclid(2.2)) < 0.22;
            if floor_slab || mullion {
                (b.intensity + 0.18).min(1.0)
            } else {
                (b.intensity - 0.28).max(0.15)
            }
        };

        // -Y and +Y faces
        let mut x = x0;
        while x <= x1 {
            let mut z = z0;
            while z <= z1 {
                let i = facade_intensity(x, z);
                raw.push([x, y0, z, i]);
                raw.push([x, y1, z, i]);
                z += step;
            }
            x += step;
        }

        // -X and +X faces
        let mut y = y0;
        while y <= y1 {
            let mut z = z0;
            while z <= z1 {
                let i = facade_intensity(y, z);
                raw.push([x0, y, z, i]);
                raw.push([x1, y, z, i]);
                z += step;
            }
            y += step;
        }

        // Roof (+Z) and elevated undersides (e.g., skybridge deck at z0 > 0.5)
        let roof_step = (step * 1.35).max(0.18);
        let mut x = x0;
        while x <= x1 {
            let mut y = y0;
            while y <= y1 {
                raw.push([x, y, z1, (b.intensity + 0.08).min(1.0)]);
                if z0 > 0.5 {
                    raw.push([x, y, z0, (b.intensity - 0.12).max(0.2)]);
                }
                y += roof_step;
            }
            x += roof_step;
        }
    }

    map.insert_points_bulk(&raw);
    let mut voxels = map.snapshot_all();
    // Deterministic spatial ordering (radial outward from courtyard center so progressive load looks awesome!)
    voxels.sort_by(|a, b| {
        let ra = a[0] * a[0] + a[1] * a[1];
        let rb = b[0] * b[0] + b[1] * b[1];
        ra.total_cmp(&rb)
    });
    voxels
}

#[inline]
fn hash_u32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    x
}

#[inline]
fn hash_f32(seed: u32) -> f32 {
    (hash_u32(seed) & 0x00FF_FFFF) as f32 / 16_777_215.0
}

/// Samples `target_count` (`2,400..=200,000`) spatially coherent anisotropic 3D Gaussian Splats
/// covering campus buildings (brick/concrete/glass color gradients), tree canopies, street lamps,
/// courtyard road markings, and UGV + robotic arm neighborhood landmarks.
fn sample_campus_gaussian_splats_with_count(
    boxes: &[SceneBox],
    target_count: usize,
) -> Vec<GaussianSplat> {
    let target = target_count.clamp(MIN_SPLAT_COUNT, MAX_SPLAT_COUNT);
    let mut splats = Vec::with_capacity(target);

    // Budget proportions across coherent semantic layers:
    // ~14% road markings & courtyard pavers, ~6% street lamps & UGV neighborhood, ~80% campus architecture & tree canopies
    let ground_budget = (target * 14) / 100;
    let lamp_ugv_budget = (target * 6) / 100;
    let scene_budget = target.saturating_sub(ground_budget + lamp_ugv_budget);

    // 1. Courtyard pavers + crisp road markings (lane dashes, crosswalk stripes, shuttle bay outlines)
    let g_side = ((ground_budget as f32).sqrt().ceil() as usize).max(12);
    let g_step = 44.0 / (g_side as f32);
    let g_scale = (g_step * 0.62).clamp(0.14, 1.55);
    'ground: for ix in 0..g_side {
        let x = -22.0 + (ix as f32 + 0.5) * g_step;
        for iy in 0..g_side {
            if splats.len() >= ground_budget {
                break 'ground;
            }
            let y = -22.0 + (iy as f32 + 0.5) * g_step;
            let on_crosswalk = y.abs() < 2.2 && x.abs() > 1.8 && x.abs() < 4.5 && ((y * 2.5).floor() as i32 & 1 == 0);
            let on_lane = (y.abs() - 9.8).abs() < 0.35 && ((x * 0.8).floor() as i32 & 1 == 0);
            let on_bay = (y.abs() - 13.6).abs() < 1.2 && (x.abs() - 7.5).abs() < 4.8;
            let checker = ((ix + iy) & 1) == 0;
            let (r, g, b, op) = if on_crosswalk {
                (0.88, 0.90, 0.92, 0.88)
            } else if on_lane {
                (0.92, 0.76, 0.24, 0.85)
            } else if on_bay {
                (0.28, 0.34, 0.44, 0.78)
            } else if checker {
                (0.20, 0.25, 0.32, 0.72)
            } else {
                (0.26, 0.31, 0.39, 0.72)
            };
            splats.push([x, y, 0.03, g_scale, g_scale, 0.05, 0.0, 0.0, 0.0, 1.0, r, g, b, op]);
        }
    }

    // 2. Courtyard Street Lamps (posts + warm glowing globes) & UGV + SO-101 Arm Neighborhood
    let lamp_coords = [
        (-13.5f32, -8.5f32),
        (-13.5, 8.5),
        (13.5, -8.5),
        (13.5, 8.5),
        (-4.8, -11.5),
        (4.8, -11.5),
        (-4.8, 11.5),
        (4.8, 11.5),
    ];
    let per_lamp = (lamp_ugv_budget / 2 / lamp_coords.len()).max(6);
    for (li, &(lx, ly)) in lamp_coords.iter().enumerate() {
        let post_n = (per_lamp * 2) / 3;
        let globe_n = per_lamp.saturating_sub(post_n).max(2);
        let post_s = (3.6 / (post_n as f32)).clamp(0.08, 0.38);
        for k in 0..post_n {
            let z = 0.15 + (k as f32 + 0.5) * (3.6 / post_n as f32);
            splats.push([lx, ly, z, 0.09, 0.09, post_s, 0.0, 0.0, 0.0, 1.0, 0.32, 0.36, 0.42, 0.92]);
        }
        for k in 0..globe_n {
            let h = (li * 997 + k * 37) as u32;
            let a = hash_f32(h) * std::f32::consts::TAU;
            let r_off = hash_f32(h + 1) * 0.22;
            let z_off = (hash_f32(h + 2) - 0.5) * 0.22;
            splats.push([
                lx + r_off * a.cos(),
                ly + r_off * a.sin(),
                3.85 + z_off,
                0.24,
                0.24,
                0.22,
                0.0,
                0.0,
                0.0,
                1.0,
                1.00,
                0.86,
                0.56,
                0.90,
            ]);
        }
    }
    // UGV + SO-101 arm staging pad & neighborhood detail around origin `(0, 0)`
    let ugv_remaining = (ground_budget + lamp_ugv_budget).saturating_sub(splats.len());
    for k in 0..ugv_remaining {
        let h = (0x5010_0000u32).wrapping_add((k as u32).wrapping_mul(17));
        let u = hash_f32(h);
        let v = hash_f32(h + 1);
        let w = hash_f32(h + 2);
        let x = (u - 0.5) * 1.4;
        let y = (v - 0.5) * 0.9;
        let z = 0.14 + w * 0.95;
        let is_arm = z > 0.48 && x.abs() < 0.38 && y.abs() < 0.35;
        let (r, g, b, sx, sy, sz) = if is_arm {
            (0.95, 0.56, 0.18, 0.07, 0.07, 0.07)
        } else {
            (0.22, 0.62, 0.92, 0.11, 0.09, 0.08)
        };
        splats.push([x, y, z, sx, sy, sz, 0.0, 0.0, 0.0, 1.0, r, g, b, 0.88]);
    }

    // 3. Proportional high-detail sampling of every architectural SceneBox & tree canopy
    let mut areas = Vec::with_capacity(boxes.len());
    let mut total_area = 0.0f32;
    for b in boxes {
        let dx = (b.max[0] - b.min[0]).max(0.2);
        let dy = (b.max[1] - b.min[1]).max(0.2);
        let dz = (b.max[2] - b.min[2]).max(0.2);
        let area = 2.0 * (dx * dy + dx * dz + dy * dz);
        areas.push((dx, dy, dz, area));
        total_area += area;
    }
    let inv_total_area = 1.0 / total_area.max(1.0);

    for (bi, b) in boxes.iter().enumerate() {
        let (dx, dy, dz, area) = areas[bi];
        let box_budget = ((scene_budget as f32) * (area * inv_total_area)).round() as usize;
        if box_budget == 0 {
            continue;
        }

        let base_r = (b.color[0] as f32) / 255.0;
        let base_g = (b.color[1] as f32) / 255.0;
        let base_b = (b.color[2] as f32) / 255.0;
        let is_foliage = b.color[1] > b.color[0].saturating_add(30) && b.color[1] > b.color[2];

        // Scale Gaussian ellipsoid size inversely with sqrt(density) for smooth surface coverage
        let cell_area = area / (box_budget as f32);
        let radius = (cell_area.sqrt() * 0.66).clamp(0.06, 1.45);
        let thin = if is_foliage {
            radius * 0.90
        } else {
            (radius * 0.34).clamp(0.04, 0.38)
        };

        let area_xy = dx * dy;
        let area_xz = dx * dz;
        let w_roof = area_xy / area;
        let w_y_faces = (2.0 * area_xz) / area;

        for k in 0..box_budget {
            if splats.len() >= target {
                break;
            }
            let seed = ((bi as u32).wrapping_mul(1_000_003))
                .wrapping_add((k as u32).wrapping_mul(265_443_5761u32));
            let face_pick = hash_f32(seed);
            let u = hash_f32(seed.wrapping_add(1));
            let v = hash_f32(seed.wrapping_add(2));
            let jitter = (hash_f32(seed.wrapping_add(3)) - 0.5) * 0.10;

            let (x, y, z, sx, sy, sz, shade) = if is_foliage {
                // Volumetric organic tree canopy cluster
                let w = hash_f32(seed.wrapping_add(4));
                (
                    b.min[0] + u * dx,
                    b.min[1] + v * dy,
                    b.min[2] + w * dz,
                    radius,
                    radius,
                    radius * 0.85,
                    0.82 + 0.32 * w,
                )
            } else if face_pick < w_roof {
                // Roof (+Z)
                (
                    b.min[0] + u * dx,
                    b.min[1] + v * dy,
                    b.max[2],
                    radius,
                    radius,
                    thin,
                    1.08,
                )
            } else if face_pick < w_roof + w_y_faces {
                // -Y or +Y facade
                let pos_side = face_pick >= w_roof + w_y_faces * 0.5;
                (
                    b.min[0] + u * dx,
                    if pos_side { b.max[1] } else { b.min[1] },
                    b.min[2] + v * dz,
                    radius,
                    thin,
                    radius,
                    if pos_side { 0.96 } else { 0.88 },
                )
            } else {
                // -X or +X facade
                let pos_side = (seed & 1) == 0;
                (
                    if pos_side { b.max[0] } else { b.min[0] },
                    b.min[1] + u * dy,
                    b.min[2] + v * dz,
                    thin,
                    radius,
                    radius,
                    if pos_side { 1.03 } else { 0.91 },
                )
            };

            let z_frac = ((z - b.min[2]) / dz).clamp(0.0, 1.0);
            let is_window = b.windowed
                && z < b.max[2] - 0.25
                && ((z % 3.2) > 0.55)
                && ((z % 3.2) < 2.65)
                && (((x + y).rem_euclid(2.2)) > 0.35);

            let (r, g, bl) = if is_window {
                // Sky-reflecting architectural curtain-wall glass gradient
                (
                    (0.22 + 0.14 * z_frac + jitter * 0.4).clamp(0.05, 1.0),
                    (0.46 + 0.18 * z_frac + jitter * 0.4).clamp(0.05, 1.0),
                    (0.72 + 0.16 * z_frac + jitter * 0.4).clamp(0.05, 1.0),
                )
            } else if is_foliage {
                (
                    (base_r * shade + jitter).clamp(0.08, 0.92),
                    (base_g * shade + jitter).clamp(0.18, 0.96),
                    (base_b * shade + jitter * 0.5).clamp(0.08, 0.85),
                )
            } else {
                // Subtle warm-brick / architectural concrete vertical gradient
                let warm_base = if b.windowed && z_frac < 0.28 { 0.06 } else { 0.0 };
                (
                    (base_r * (0.86 + 0.22 * z_frac) * shade + warm_base + jitter * 0.5).clamp(0.05, 1.0),
                    (base_g * (0.86 + 0.20 * z_frac) * shade + jitter * 0.5).clamp(0.05, 1.0),
                    (base_b * (0.88 + 0.18 * z_frac) * shade - warm_base * 0.4 + jitter * 0.5).clamp(0.05, 1.0),
                )
            };
            splats.push([x, y, z, sx, sy, sz, 0.0, 0.0, 0.0, 1.0, r, g, bl, 0.88]);
        }
    }

    // Top off any rounding remainder smoothly on courtyard facades/ground so len == target exactly
    let mut fill_idx = 0u32;
    while splats.len() < target {
        let seed = 0x9E37_79B9u32.wrapping_add(fill_idx.wrapping_mul(16_645_25));
        let x = (hash_f32(seed) - 0.5) * 40.0;
        let y = (hash_f32(seed + 1) - 0.5) * 40.0;
        splats.push([x, y, 0.04, 0.28, 0.28, 0.05, 0.0, 0.0, 0.0, 1.0, 0.24, 0.30, 0.38, 0.72]);
        fill_idx = fill_idx.wrapping_add(1);
    }
    splats.truncate(target);
    splats
}

fn build_figure8_trajectory() -> (
    Vec<TrajectorySample>,
    Vec<(usize, usize, f64, String)>,
    Vec<TimelineMark>,
) {
    let mut samples = Vec::with_capacity(POSE_SAMPLES);

    for i in 0..POSE_SAMPLES {
        let frac = i as f64 / POSE_SAMPLES as f64;
        let ts_ns = (frac * LOOP_DURATION_NS as f64) as u64;
        let u = 2.0 * PI * frac;

        // Smooth wide courtyard figure-8 passing under the central skybridge at u = 0 & u = PI
        let gt_x = 12.6 * u.sin();
        let gt_y = 10.6 * (2.0 * u).sin();
        let gt_z = 0.0;

        let dx_du = 12.6 * u.cos();
        let dy_du = 21.2 * (2.0 * u).cos();
        let yaw_rad = dy_du.atan2(dx_du);

        let d2x_du2 = -12.6 * u.sin();
        let d2y_du2 = -42.4 * (2.0 * u).sin();
        let speed_du = (dx_du * dx_du + dy_du * dy_du).sqrt();
        let speed_mps = speed_du * (2.0 * PI / LOOP_DURATION_S);
        let curvature = (dx_du * d2y_du2 - dy_du * d2x_du2) / (speed_du.powi(3).max(1e-6));
        let steering_deg = (curvature * 0.65).atan().to_degrees().clamp(-30.0, 30.0);

        // Degeneracy spikes when traversing the long featureless East glass corridor (u ~ PI/2)
        let east_corridor_dist = ((u - PI * 0.5).abs()).min((u - 2.5 * PI).abs());
        let corridor_spike = (-east_corridor_dist.powi(2) / 0.14).exp() * 0.56;
        let degeneracy = (0.09 + 0.04 * (3.0 * u).sin().abs() + corridor_spike).clamp(0.05, 0.85);

        // Subtle realistic SLAM drift that grows before loop closures and tightens after
        let drift_env = 0.045 + 0.065 * (2.0 * u - 0.5).sin().abs() + 0.055 * corridor_spike;
        let est_x = gt_x + drift_env * (3.0 * u + 0.4).cos();
        let est_y = gt_y + drift_env * (2.0 * u - 0.8).sin();
        let est_z = gt_z + 0.015 * (4.0 * u).sin();

        // 1-sigma covariance std dev grows along the degenerate corridor and shrinks at loop closures
        let cov_xy = 0.045 + 0.11 * corridor_spike + 0.025 * (2.0 * u).sin().abs();
        let cov_z = 0.022 + 0.028 * corridor_spike;

        samples.push(TrajectorySample {
            ts_ns,
            gt_pos: [gt_x, gt_y, gt_z],
            est_pos: [est_x, est_y, est_z],
            yaw_rad,
            speed_mps,
            steering_deg,
            degeneracy,
            cov: [cov_xy, cov_xy * 1.08, cov_z],
        });
    }

    // 6 realistic loop closures (including 1 high-residual amber/red diagnostic loop edge!)
    let loop_closures = vec![
        (24usize, 4usize, 0.018, "loop_closure_1_east_entry".to_string()),
        (50, 0, 0.014, "loop_closure_2_skybridge_cross".to_string()),
        (62, 14, 0.021, "loop_closure_3_north_atrium".to_string()),
        (76, 26, 0.245, "loop_closure_4_corridor_warn".to_string()), // High-residual diagnostic edge!
        (88, 38, 0.019, "loop_closure_5_west_colonnade".to_string()),
        (98, 2, 0.012, "loop_closure_6_global_closure".to_string()),
    ];

    let mut marks = Vec::new();
    for (from_kf, _, residual, label) in &loop_closures {
        let ts_ns = samples[(from_kf * KEYFRAME_STRIDE).min(POSE_SAMPLES - 1)].ts_ns;
        marks.push(TimelineMark {
            ts_ns,
            label: label.clone(),
            kind: if *residual > 0.15 {
                "warn".to_string()
            } else {
                "loop".to_string()
            },
        });
    }
    // Corridor degeneracy warning marker
    marks.push(TimelineMark {
        ts_ns: 15_000_000_000,
        label: "east_corridor_degeneracy".to_string(),
        kind: "warn".to_string(),
    });
    marks.sort_by_key(|m| m.ts_ns);

    (samples, loop_closures, marks)
}

// ---------------------------------------------------------------------------
// Fast Near-Plane-Clipped 3D Triangle Z-Buffer Rasterizer (320×240)
// ---------------------------------------------------------------------------

#[allow(clippy::too_many_arguments)]
fn rasterize_clipped_tri(
    tri: [[f32; 3]; 3],
    color: [u8; 3],
    windowed: bool,
    cam_w: usize,
    cam_h: usize,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    zbuf: &mut [f32],
    rgb: &mut [u8],
) {
    const NEAR: f32 = 0.28;
    // Clip triangle against z = NEAR (Sutherland-Hodgman yields 0, 3, or 4 vertices)
    let mut clipped = [[0.0f32; 3]; 4];
    let mut count = 0usize;

    for i in 0..3 {
        let a = tri[i];
        let b = tri[(i + 1) % 3];
        let a_in = a[2] >= NEAR;
        let b_in = b[2] >= NEAR;
        if a_in {
            if count < 4 {
                clipped[count] = a;
                count += 1;
            }
        }
        if a_in != b_in {
            let t = (NEAR - a[2]) / (b[2] - a[2]);
            let inter = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                NEAR,
            ];
            if count < 4 {
                clipped[count] = inter;
                count += 1;
            }
        }
    }

    if count < 3 {
        return;
    }
    rasterize_screen_tri(
        [clipped[0], clipped[1], clipped[2]],
        color,
        windowed,
        cam_w,
        cam_h,
        fx,
        fy,
        cx,
        cy,
        zbuf,
        rgb,
    );
    if count == 4 {
        rasterize_screen_tri(
            [clipped[0], clipped[2], clipped[3]],
            color,
            windowed,
            cam_w,
            cam_h,
            fx,
            fy,
            cx,
            cy,
            zbuf,
            rgb,
        );
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_screen_tri(
    tri: [[f32; 3]; 3],
    color: [u8; 3],
    windowed: bool,
    cam_w: usize,
    cam_h: usize,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    zbuf: &mut [f32],
    rgb: &mut [u8],
) {
    let p0 = [fx * tri[0][0] / tri[0][2] + cx, fy * tri[0][1] / tri[0][2] + cy];
    let p1 = [fx * tri[1][0] / tri[1][2] + cx, fy * tri[1][1] / tri[1][2] + cy];
    let p2 = [fx * tri[2][0] / tri[2][2] + cx, fy * tri[2][1] / tri[2][2] + cy];

    let area = edge_fn(p0, p1, p2);
    if area.abs() < 0.25 {
        return;
    }
    let inv_area = 1.0 / area;

    let min_x = p0[0].min(p1[0]).min(p2[0]).floor().max(0.0) as i32;
    let max_x = p0[0].max(p1[0]).max(p2[0]).ceil().min((cam_w - 1) as f32) as i32;
    let min_y = p0[1].min(p1[1]).min(p2[1]).floor().max(0.0) as i32;
    let max_y = p0[1].max(p1[1]).max(p2[1]).ceil().min((cam_h - 1) as f32) as i32;
    if min_x > max_x || min_y > max_y {
        return;
    }

    let iz0 = 1.0 / tri[0][2];
    let iz1 = 1.0 / tri[1][2];
    let iz2 = 1.0 / tri[2][2];

    for py in min_y..=max_y {
        let fy_p = py as f32 + 0.5;
        for px in min_x..=max_x {
            let fx_p = px as f32 + 0.5;
            let p = [fx_p, fy_p];
            let w0 = edge_fn(p1, p2, p) * inv_area;
            let w1 = edge_fn(p2, p0, p) * inv_area;
            let w2 = 1.0 - w0 - w1;
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            let inv_z = w0 * iz0 + w1 * iz1 + w2 * iz2;
            if inv_z <= 0.0 {
                continue;
            }
            let z = 1.0 / inv_z;
            let idx = (py as usize) * cam_w + (px as usize);
            if z < zbuf[idx] {
                zbuf[idx] = z;
                let fog = (1.0 - (z / 52.0).clamp(0.0, 0.72)).max(0.28);
                let mut r = color[0] as f32 * fog;
                let mut g = color[1] as f32 * fog;
                let mut b = color[2] as f32 * fog;
                if windowed && ((py % 14) > 3 && (py % 14) < 11) && ((px % 10) > 1 && (px % 10) < 8)
                {
                    // Subtle glass window reflection band
                    r = r * 0.45 + 34.0;
                    g = g * 0.52 + 54.0;
                    b = b * 0.65 + 78.0;
                }
                let o = idx * 3;
                rgb[o] = r.clamp(0.0, 255.0) as u8;
                rgb[o + 1] = g.clamp(0.0, 255.0) as u8;
                rgb[o + 2] = b.clamp(0.0, 255.0) as u8;
            }
        }
    }
}

#[inline]
fn edge_fn(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    (c[0] - a[0]) * (b[1] - a[1]) - (c[1] - a[1]) * (b[0] - a[0])
}

#[cfg(test)]
mod tests {
    use super::*;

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
        let has_tf = events
            .iter()
            .any(|e| matches!(e, AdapterEvent::TfBatch { .. }));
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

        // Verify PoseGraph at full loop has 6 loop closures and realistic ATE/RPE
        let pg = demo.build_pose_graph_at(POSE_SAMPLES - 1);
        assert_eq!(pg.stats.loop_closures, 6);
        assert!(pg.nodes.len() >= 80);
        assert!(pg.stats.ate_rmse_m > 0.03 && pg.stats.ate_rmse_m < 0.25);
        assert!(pg.stats.rpe_rmse_m > 0.0 && pg.stats.rpe_rmse_m < 0.15);

        // Verify exact LiDAR-to-Camera pinhole projection lands forward building hits inside the 320x240 image
        let sample = demo.trajectory[0];
        let scan = demo.simulate_lidar_scan(&sample);
        let img = demo.render_synthetic_camera(&sample);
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
        eprintln!(
            "[slam_demo] total_map_points={}, forward_projected_hits={}",
            demo.total_map_points(),
            projected_hits
        );
    }
}
