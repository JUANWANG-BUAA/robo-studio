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

use rs_core::slam::{compute_ate_rpe, PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::store::ExtrinsicsConfig;
use rs_core::tf::euler_zyx_deg_to_quat;
use rs_core::voxel::VoxelHashMap;
use rs_core::wire::{
    default_entities, StudioMetrics, TelemetryTimelinePayload, TfBatchPayload, TfTransformWire,
    TimelineMark, VlaActionStep, VlaVlmOverlayPayload, VlmBbox3D, VlmDetection2D,
};

use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

const LOOP_DURATION_S: f64 = 60.0;
const LOOP_DURATION_NS: u64 = 60_000_000_000;
const POSE_SAMPLES: usize = 1200; // 20 Hz * 60 s
const KEYFRAME_STRIDE: usize = 12; // 100 keyframes around the 60 s figure-8
const LIDAR_HEIGHT_M: f32 = 0.85;
const VOXEL_SIZE_M: f32 = 0.12;
const INITIAL_CHUNK_SIZE: usize = 8192;
const CAM_W: usize = 320;
const CAM_H: usize = 240;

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
    streamed_voxel_cursor: usize,
    needs_map_reset: bool,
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
        let (trajectory, loop_closures, marks) = build_figure8_trajectory();

        Self {
            boxes,
            pregen_voxels,
            streamed_voxel_cursor: 0,
            needs_map_reset: true,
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
            extrinsics: ExtrinsicsConfig::default(),
        }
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
        let mut rgb = vec![0u8; CAM_W * CAM_H * 3];
        let mut zbuf = vec![f32::INFINITY; CAM_W * CAM_H];

        let fx = self.extrinsics.fx as f32;
        let fy = self.extrinsics.fy as f32;
        let cx = self.extrinsics.cx as f32;
        let cy = self.extrinsics.cy as f32;

        // Camera position in world = lidar_pos + R_yaw * [tx, ty, tz]
        let yaw = sample.yaw_rad as f32;
        let (sin_y, cos_y) = yaw.sin_cos();
        let tx = self.extrinsics.tx as f32;
        let ty = self.extrinsics.ty as f32;
        let tz = self.extrinsics.tz as f32;

        let cam_wx = sample.est_pos[0] as f32 + cos_y * tx - sin_y * ty;
        let cam_wy = sample.est_pos[1] as f32 + sin_y * tx + cos_y * ty;
        let cam_wz = sample.est_pos[2] as f32 + LIDAR_HEIGHT_M + tz;

        // 1. Sky gradient + perspective-correct courtyard ground plane (z = 0)
        for py in 0..CAM_H {
            let v = py as f32 + 0.5;
            if v < cy {
                // Crisp dusk-to-steel architectural sky gradient
                let t = (v / cy).clamp(0.0, 1.0);
                let r = (22.0 + 38.0 * t) as u8;
                let g = (34.0 + 54.0 * t) as u8;
                let b = (58.0 + 68.0 * t) as u8;
                for px in 0..CAM_W {
                    let o = (py * CAM_W + px) * 3;
                    rgb[o] = r;
                    rgb[o + 1] = g;
                    rgb[o + 2] = b;
                }
            } else {
                // Ground plane ray: y_cam = (v - cy) / fy = -z_ros / x_ros -> depth = cam_wz * fy / (v - cy)
                let dy = (v - cy).max(0.5);
                let depth = cam_wz * fy / dy;
                let fog = (1.0 - (depth / 45.0).clamp(0.0, 1.0)).powf(1.2);
                for px in 0..CAM_W {
                    let x_cam = ((px as f32 + 0.5) - cx) * depth / fx;
                    // ROS forward = depth, ROS left = -x_cam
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

                    let idx = py * CAM_W + px;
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
            // Rotate into ROS camera frame (-yaw)
            let rx = cos_y * dx + sin_y * dy;
            let ry = -sin_y * dx + cos_y * dy;
            let rz = dz;
            [-ry, -rz, rx]
        };

        // 2. Rasterize all visible faces of all SceneBoxes into the Z-buffer
        const FACE_INDICES: [[usize; 4]; 6] = [
            [0, 1, 5, 4], // -Y
            [2, 3, 7, 6], // +Y
            [3, 0, 4, 7], // -X
            [1, 2, 6, 5], // +X
            [4, 5, 6, 7], // +Z (roof)
            [3, 2, 1, 0], // -Z (underside of skybridge!)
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

            // Fast frustum rejection: if all corners are behind near plane, skip box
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
                // Split quad into 2 triangles (0,1,2) and (0,2,3)
                rasterize_clipped_tri(
                    [q[0], q[1], q[2]],
                    base_col,
                    b.windowed && fi < 4,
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

        // 16-step VLA action chunk along future figure-8 trajectory (4 samples = 0.2s/step -> 3.2s horizon)
        let mut action_chunk = Vec::with_capacity(16);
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

        // Synthetic forward camera (~8-10Hz, always on first tick or on seek)
        if !include_map_chunk || self.tick_counter == 1 || self.tick_counter % 2 == 0 {
            self.cam_seq = self.cam_seq.wrapping_add(1);
            self.cam_count += 1;
            let rgb24 = self.render_synthetic_camera(&sample);
            events.push(AdapterEvent::CameraRgb24 {
                timestamp_ns: sample.ts_ns,
                width: CAM_W as u32,
                height: CAM_H as u32,
                frame_seq: self.cam_seq,
                rgb24,
            });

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
    let max_x = p0[0].max(p1[0]).max(p2[0]).ceil().min((CAM_W - 1) as f32) as i32;
    let min_y = p0[1].min(p1[1]).min(p2[1]).floor().max(0.0) as i32;
    let max_y = p0[1].max(p1[1]).max(p2[1]).ceil().min((CAM_H - 1) as f32) as i32;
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
            let idx = (py as usize) * CAM_W + (px as usize);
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
