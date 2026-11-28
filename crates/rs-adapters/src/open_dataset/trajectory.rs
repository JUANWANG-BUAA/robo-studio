//! SLAM benchmark trajectory dataset playback (KITTI 3×4 & TUM RGB-D with Horn SE(3)
//! alignment, exact ATE/RPE, spatial loop-closure detection, contextual corridor cloud,
//! and 16-step VLA lookahead) for `open_dataset`.

use std::collections::{BTreeSet, HashMap};

use serde_json::{json, Value};

use rs_core::dataset::{
    align_trajectories_se3, associate_tum_trajectories, parse_kitti_poses_str, parse_tum_poses_str,
    OpenDatasetSummary,
};
use rs_core::slam::{compute_ate_rpe, PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::tf::euler_zyx_to_quat;
use rs_core::wire::{
    default_entities, StudioMetrics, TelemetryTimelinePayload, TfBatchPayload, TfTransformWire,
    TimelineMark, VlaActionStep, VlaVlmOverlayPayload, VlmBbox3D,
};

use crate::traits::{AdapterEvent, TimelineCommand};

use super::{MAX_DISPLAY_POSE_NODES, POINT_CLOUD_CHUNK_SIZE};

#[derive(Debug, Clone, Copy)]
pub(super) struct AlignedFrame {
    pub ts_ns: u64,
    pub est_pos: [f64; 3],
    pub gt_pos: Option<[f64; 3]>,
    pub yaw_rad: f64,
    pub ate_m: f64,
    pub speed_mps: f64,
    pub cov: [f64; 3],
}

pub(super) struct TrajectoryDataset {
    pub name: String,
    pub format: String,
    pub frames: Vec<AlignedFrame>,
    pub loop_closures: Vec<(usize, usize, f64, String)>,
    pub marks: Vec<TimelineMark>,
    pub corridor_points: Vec<[f32; 4]>,
    pub corridor_stream_cursor: usize,
    pub needs_map_reset: bool,
    pub has_gt: bool,
    pub full_ate_rmse_m: f64,
    pub full_ate_max_m: f64,
    pub full_rpe_rmse_m: f64,
    pub playing: bool,
    pub speed: f64,
    pub cursor_ns: u64,
    pub start_ns: u64,
    pub end_ns: u64,
    pub tick_counter: u64,
    pub scan_count: u64,
    pub tf_count: u64,
    pub vla_count: u64,
    pub vla_prompt: String,
}

impl TrajectoryDataset {
    pub(super) fn from_texts(
        name: String,
        est_text: &str,
        gt_text: Option<&str>,
    ) -> Result<(Self, Value), String> {
        let first_cols = est_text
            .lines()
            .map(str::trim)
            .find(|l| !l.is_empty() && !l.starts_with('#'))
            .map(|l| l.split_whitespace().count())
            .ok_or_else(|| "trajectory file has no data lines".to_string())?;

        let (format, est_poses, gt_poses_opt, is_tum) = match first_cols {
            12 => (
                "kitti_pose".to_string(),
                parse_kitti_poses_str(est_text)?,
                gt_text.map(parse_kitti_poses_str).transpose()?,
                false,
            ),
            8 => (
                "tum_pose".to_string(),
                parse_tum_poses_str(est_text)?,
                gt_text.map(parse_tum_poses_str).transpose()?,
                true,
            ),
            n => {
                return Err(format!(
                    "unrecognized trajectory column count {n} (expected 12 for KITTI or 8 for TUM)"
                ));
            }
        };

        let (raw_ts, raw_est_pos, raw_gt_pos, raw_yaws) = if let Some(gt_poses) = gt_poses_opt {
            if is_tum {
                let pairs = associate_tum_trajectories(&est_poses, &gt_poses, 50_000_000);
                if pairs.len() < 3 {
                    return Err(format!(
                        "TUM trajectory timestamp association yielded only {} pairs (<= 0.05s)",
                        pairs.len()
                    ));
                }
                let est_pts: Vec<[f64; 3]> = pairs.iter().map(|&(ei, _)| est_poses[ei].pos).collect();
                let gt_pts: Vec<[f64; 3]> = pairs.iter().map(|&(_, gi)| gt_poses[gi].pos).collect();
                let (_q, _t, aligned_est) = align_trajectories_se3(&est_pts, &gt_pts);

                let ts0 = est_poses[pairs[0].0].ts_ns;
                let mut ts_out = Vec::with_capacity(pairs.len());
                let mut gt_out = Vec::with_capacity(pairs.len());
                let mut yaws = Vec::with_capacity(pairs.len());
                for (k, &(ei, gi)) in pairs.iter().enumerate() {
                    ts_out.push(est_poses[ei].ts_ns.saturating_sub(ts0));
                    gt_out.push(Some(gt_poses[gi].pos));
                    let yaw = if k + 1 < aligned_est.len() {
                        let dx = aligned_est[k + 1][0] - aligned_est[k][0];
                        let dy = aligned_est[k + 1][1] - aligned_est[k][1];
                        if dx * dx + dy * dy > 1e-8 { dy.atan2(dx) } else { gt_poses[gi].yaw_rad }
                    } else {
                        gt_poses[gi].yaw_rad
                    };
                    yaws.push(yaw);
                }
                (ts_out, aligned_est, gt_out, yaws)
            } else {
                let n = est_poses.len().min(gt_poses.len());
                let ts0 = est_poses[0].ts_ns;
                (
                    (0..n).map(|i| est_poses[i].ts_ns.saturating_sub(ts0)).collect(),
                    (0..n).map(|i| est_poses[i].pos).collect(),
                    (0..n).map(|i| Some(gt_poses[i].pos)).collect(),
                    (0..n).map(|i| est_poses[i].yaw_rad).collect(),
                )
            }
        } else {
            let ts0 = est_poses[0].ts_ns;
            (
                est_poses.iter().map(|p| p.ts_ns.saturating_sub(ts0)).collect(),
                est_poses.iter().map(|p| p.pos).collect(),
                vec![None; est_poses.len()],
                est_poses.iter().map(|p| p.yaw_rad).collect(),
            )
        };

        let origin = raw_gt_pos[0].unwrap_or(raw_est_pos[0]);
        let n = raw_est_pos.len();
        let mut frames = Vec::with_capacity(n);
        let mut est_all: Vec<[f64; 3]> = Vec::with_capacity(n);
        let mut gt_all: Vec<[f64; 3]> = Vec::with_capacity(n);
        let has_gt = raw_gt_pos[0].is_some();

        let mut min_xy = [f64::INFINITY; 2];
        let mut max_xy = [f64::NEG_INFINITY; 2];

        for i in 0..n {
            let ep = [
                raw_est_pos[i][0] - origin[0],
                raw_est_pos[i][1] - origin[1],
                raw_est_pos[i][2] - origin[2],
            ];
            let gp = raw_gt_pos[i].map(|g| [g[0] - origin[0], g[1] - origin[1], g[2] - origin[2]]);
            min_xy[0] = min_xy[0].min(ep[0]);
            min_xy[1] = min_xy[1].min(ep[1]);
            max_xy[0] = max_xy[0].max(ep[0]);
            max_xy[1] = max_xy[1].max(ep[1]);

            let ate_m = match gp {
                Some(g) => {
                    let dx = ep[0] - g[0];
                    let dy = ep[1] - g[1];
                    let dz = ep[2] - g[2];
                    (dx * dx + dy * dy + dz * dz).sqrt()
                }
                None => 0.0,
            };
            let speed_mps = if i > 0 {
                let dt = (raw_ts[i].saturating_sub(raw_ts[i - 1]) as f64 * 1e-9).max(1e-3);
                let prev = est_all[i - 1];
                let d = ((ep[0] - prev[0]).powi(2)
                    + (ep[1] - prev[1]).powi(2)
                    + (ep[2] - prev[2]).powi(2))
                .sqrt();
                d / dt
            } else {
                0.0
            };

            let cov_base = (0.04 + ate_m * 0.12).clamp(0.02, 2.5);
            frames.push(AlignedFrame {
                ts_ns: raw_ts[i],
                est_pos: ep,
                gt_pos: gp,
                yaw_rad: raw_yaws[i],
                ate_m,
                speed_mps,
                cov: [cov_base, cov_base, cov_base * 0.5],
            });
            est_all.push(ep);
            if let Some(g) = gp {
                gt_all.push(g);
            }
        }

        let (full_ate_rmse_m, full_ate_max_m, full_rpe_rmse_m) = if has_gt {
            compute_ate_rpe(&est_all, &gt_all)
        } else {
            (0.0, 0.0, 0.0)
        };

        let span = ((max_xy[0] - min_xy[0]).hypot(max_xy[1] - min_xy[1])).max(1.0);
        let loop_radius = if span > 50.0 { 6.0 } else { 0.5 };
        let loop_closures = detect_real_loop_closures(&frames, 80, loop_radius);

        let marks: Vec<TimelineMark> = loop_closures
            .iter()
            .map(|(from_idx, _to_idx, res, label)| TimelineMark {
                ts_ns: frames[*from_idx].ts_ns,
                label: label.clone(),
                kind: if *res > loop_radius * 0.65 {
                    "warn".to_string()
                } else {
                    "loop".to_string()
                },
            })
            .collect();

        let corridor_points = build_corridor_reference_cloud(&frames, span);
        let start_ns = frames.first().map(|f| f.ts_ns).unwrap_or(0);
        let end_ns = frames
            .last()
            .map(|f| f.ts_ns)
            .unwrap_or(start_ns)
            .max(start_ns + 1_000_000);

        let parse_info = json!({
            "name": name,
            "category": "trajectory",
            "format": format,
            "frames": frames.len(),
            "has_ground_truth": has_gt,
            "ate_rmse_m": full_ate_rmse_m,
            "ate_max_m": full_ate_max_m,
            "rpe_rmse_m": full_rpe_rmse_m,
            "loop_closures": loop_closures.len(),
            "duration_s": (end_ns - start_ns) as f64 * 1e-9,
            "span_m": span,
            "corridor_points": corridor_points.len(),
        });

        let tr = Self {
            name: name.clone(),
            format,
            frames,
            loop_closures,
            marks,
            corridor_points,
            corridor_stream_cursor: 0,
            needs_map_reset: true,
            has_gt,
            full_ate_rmse_m,
            full_ate_max_m,
            full_rpe_rmse_m,
            playing: true,
            speed: 1.0,
            cursor_ns: start_ns,
            start_ns,
            end_ns,
            tick_counter: 0,
            scan_count: 0,
            tf_count: 0,
            vla_count: 0,
            vla_prompt: format!("Track {name} real benchmark trajectory with 16-step VLA lookahead"),
        };

        Ok((tr, parse_info))
    }

    pub(super) fn build_summary(&self, size_bytes: u64) -> OpenDatasetSummary {
        OpenDatasetSummary {
            id: format!("upload_{}", self.name.to_ascii_lowercase().replace('.', "_")),
            name: self.name.clone(),
            format: self.format.clone(),
            category: "trajectory".to_string(),
            path: format!("uploaded://{}", self.name),
            gt_path: None,
            size_bytes,
            summary_text: format!("{} frames ({})", self.frames.len(), self.format),
            points_or_frames: self.frames.len(),
        }
    }

    pub(super) fn frame_idx_for_cursor(&self) -> usize {
        if self.frames.is_empty() {
            return 0;
        }
        let pos = self
            .frames
            .partition_point(|f| f.ts_ns <= self.cursor_ns)
            .saturating_sub(1);
        pos.min(self.frames.len() - 1)
    }

    fn build_pose_graph_at(&self, cur_idx: usize) -> PoseGraph {
        let count = (cur_idx + 1).min(self.frames.len()).max(1);
        let stride = (count / MAX_DISPLAY_POSE_NODES).max(1);

        let mut kept: BTreeSet<usize> = BTreeSet::new();
        for i in (0..count).step_by(stride) {
            kept.insert(i);
        }
        kept.insert(count - 1);
        for &(from_i, to_i, _, _) in &self.loop_closures {
            if from_i < count && to_i < count {
                kept.insert(from_i);
                kept.insert(to_i);
            }
        }

        let kept_vec: Vec<usize> = kept.into_iter().collect();
        let mut nodes = Vec::with_capacity(kept_vec.len());
        let mut edges = Vec::with_capacity(kept_vec.len() + self.loop_closures.len());
        let mut gt_path = Vec::with_capacity(kept_vec.len());
        let mut frame_to_node: HashMap<usize, u32> = HashMap::with_capacity(kept_vec.len());

        for (nid, &fi) in kept_vec.iter().enumerate() {
            let f = self.frames[fi];
            let id = nid as u32;
            frame_to_node.insert(fi, id);
            nodes.push(PoseGraphNode {
                id,
                ts_ns: f.ts_ns,
                x: f.est_pos[0],
                y: f.est_pos[1],
                z: f.est_pos[2],
                yaw: f.yaw_rad,
                cov: f.cov,
                ate_m: f.ate_m,
            });
            if let Some(g) = f.gt_pos {
                gt_path.push(g);
            }
            if id > 0 {
                edges.push(PoseGraphEdge {
                    from: id - 1,
                    to: id,
                    kind: "odom".to_string(),
                    residual: 0.015 + f.ate_m * 0.02,
                });
            }
        }

        let mut active_loops = 0u32;
        for &(from_i, to_i, res, _) in &self.loop_closures {
            if from_i < count && to_i < count {
                if let (Some(&fnid), Some(&tnid)) =
                    (frame_to_node.get(&from_i), frame_to_node.get(&to_i))
                {
                    edges.push(PoseGraphEdge {
                        from: fnid,
                        to: tnid,
                        kind: "loop".to_string(),
                        residual: res,
                    });
                    active_loops += 1;
                }
            }
        }

        let (ate_rmse_m, ate_max_m, rpe_rmse_m) = if self.has_gt {
            if count == self.frames.len() {
                (self.full_ate_rmse_m, self.full_ate_max_m, self.full_rpe_rmse_m)
            } else {
                let est_slice: Vec<[f64; 3]> =
                    self.frames[..count].iter().map(|f| f.est_pos).collect();
                let gt_slice: Vec<[f64; 3]> = self.frames[..count]
                    .iter()
                    .filter_map(|f| f.gt_pos)
                    .collect();
                compute_ate_rpe(&est_slice, &gt_slice)
            }
        } else {
            (0.0, 0.0, 0.0)
        };

        PoseGraph {
            nodes,
            edges,
            gt_path,
            stats: PoseGraphStats {
                ate_rmse_m,
                ate_max_m,
                rpe_rmse_m,
                loop_closures: active_loops,
                degeneracy: 0.08 + (ate_rmse_m * 0.03).min(0.45),
                map_points: self.corridor_points.len() as u64,
            },
        }
    }

    pub(super) fn build_vla_lookahead(&self, cur_idx: usize) -> VlaVlmOverlayPayload {
        let mut action_chunk = Vec::with_capacity(16);
        let n = self.frames.len();
        let lookahead_stride = if n > 2000 { 2 } else { 1 };

        for step in 0..16u32 {
            let idx = (cur_idx + (step as usize + 1) * lookahead_stride).min(n - 1);
            let prev = self.frames[idx.saturating_sub(1)];
            let cur = self.frames[idx];
            let dt = (cur.ts_ns.saturating_sub(prev.ts_ns) as f64 * 1e-9).max(0.05);
            let mut dyaw = cur.yaw_rad - prev.yaw_rad;
            while dyaw > std::f64::consts::PI {
                dyaw -= std::f64::consts::TAU;
            }
            while dyaw < -std::f64::consts::PI {
                dyaw += std::f64::consts::TAU;
            }
            action_chunk.push(VlaActionStep {
                step,
                x: cur.est_pos[0] as f32,
                y: cur.est_pos[1] as f32,
                z: cur.est_pos[2] as f32,
                yaw_rad: cur.yaw_rad as f32,
                vx: cur.speed_mps as f32,
                yaw_rate: (dyaw / dt) as f32,
                gripper: 1.0,
            });
        }

        let horizon = action_chunk.last().cloned().unwrap_or_default();
        VlaVlmOverlayPayload {
            prompt: self.vla_prompt.clone(),
            policy_name: format!("RoboVLA-Lookahead ({})", self.format),
            vlm_latency_ms: 29.5 + (cur_idx % 7) as f32 * 1.1,
            vla_latency_ms: 12.1 + (cur_idx % 5) as f32 * 0.8,
            detections_2d: Vec::new(),
            bboxes_3d: vec![VlmBbox3D {
                id: 1,
                label: "vla_lookahead_goal".to_string(),
                confidence: 0.93,
                center: [horizon.x, horizon.y, horizon.z + 0.75],
                size: [1.6, 1.2, 1.5],
                yaw_rad: horizon.yaw_rad,
            }],
            action_chunk,
        }
    }

    fn build_local_scan(&self, cur_idx: usize) -> Vec<[f32; 4]> {
        let cur = self.frames[cur_idx].est_pos;
        let cx = cur[0] as f32;
        let cy = cur[1] as f32;
        let r2 = 24.0f32 * 24.0;
        let mut pts = Vec::with_capacity(512);
        for &p in &self.corridor_points {
            let dx = p[0] - cx;
            let dy = p[1] - cy;
            if dx * dx + dy * dy <= r2 {
                pts.push([p[0], p[1], p[2], (p[3] + 0.2).min(1.0)]);
                if pts.len() >= 512 {
                    break;
                }
            }
        }
        pts
    }

    pub(super) fn emit_step(&mut self, include_corridor: bool) -> Vec<AdapterEvent> {
        let mut events = Vec::new();
        let cur_idx = self.frame_idx_for_cursor();
        let cur = self.frames[cur_idx];

        if include_corridor && self.corridor_stream_cursor < self.corridor_points.len() {
            let start = self.corridor_stream_cursor;
            let end = (start + POINT_CLOUD_CHUNK_SIZE).min(self.corridor_points.len());
            let reset = self.needs_map_reset;
            self.needs_map_reset = false;
            self.corridor_stream_cursor = end;
            events.push(AdapterEvent::VoxelChunkDelta {
                timestamp_ns: cur.ts_ns,
                reset_map: reset,
                voxel_size_mm: 5,
                points: self.corridor_points[start..end].to_vec(),
            });
        }

        self.tf_count += 1;
        events.push(AdapterEvent::TfBatch {
            timestamp_ns: cur.ts_ns,
            payload: TfBatchPayload {
                transforms: vec![
                    TfTransformWire {
                        parent: "world".to_string(),
                        child: "base_link".to_string(),
                        t: cur.est_pos,
                        q: euler_zyx_to_quat(cur.yaw_rad, 0.0, 0.0),
                    },
                    TfTransformWire {
                        parent: "base_link".to_string(),
                        child: "lidar".to_string(),
                        t: [0.0, 0.0, 0.85],
                        q: [0.0, 0.0, 0.0, 1.0],
                    },
                ],
            },
        });

        self.scan_count += 1;
        events.push(AdapterEvent::LiveScanPoints {
            timestamp_ns: cur.ts_ns,
            frame_mode: 0,
            points: self.build_local_scan(cur_idx),
        });

        if !include_corridor || self.tick_counter == 1 || self.tick_counter % 4 == 0 {
            events.push(AdapterEvent::PoseGraph {
                timestamp_ns: cur.ts_ns,
                payload: self.build_pose_graph_at(cur_idx),
            });
        }

        if !include_corridor || self.tick_counter == 1 || self.tick_counter % 2 == 0 {
            self.vla_count += 1;
            events.push(AdapterEvent::VlaVlmOverlay {
                timestamp_ns: cur.ts_ns,
                payload: self.build_vla_lookahead(cur_idx),
            });
        }

        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: cur.ts_ns,
            payload: self.telemetry(),
        });
        events
    }

    pub(super) fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        self.tick_counter = self.tick_counter.wrapping_add(1);
        if self.playing {
            let adv = (dt_sec.max(0.0) * self.speed * 1_000_000_000.0) as u64;
            let span = self.end_ns.saturating_sub(self.start_ns).max(1);
            let rel = self.cursor_ns.saturating_sub(self.start_ns).saturating_add(adv) % span;
            self.cursor_ns = self.start_ns + rel;
            self.emit_step(true)
        } else if self.corridor_stream_cursor < self.corridor_points.len() {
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
                self.speed = speed.clamp(0.25, 16.0);
                vec![self.telemetry_event()]
            }
            TimelineCommand::Seek { cursor_ns } => {
                self.cursor_ns = cursor_ns.clamp(self.start_ns, self.end_ns);
                self.emit_step(false)
            }
            TimelineCommand::StepForward => {
                self.playing = false;
                let idx = (self.frame_idx_for_cursor() + 1).min(self.frames.len() - 1);
                self.cursor_ns = self.frames[idx].ts_ns;
                self.emit_step(false)
            }
            TimelineCommand::StepBackward => {
                self.playing = false;
                let idx = self.frame_idx_for_cursor().saturating_sub(1);
                self.cursor_ns = self.frames[idx].ts_ns;
                self.emit_step(false)
            }
            TimelineCommand::Reset => {
                self.cursor_ns = self.start_ns;
                self.corridor_stream_cursor = 0;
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
        let idx = self.frame_idx_for_cursor();
        let f = self.frames[idx];
        let metrics = StudioMetrics {
            scan_hz: 10.0 * self.speed,
            camera_fps: 0.0,
            map_voxels: self.corridor_points.len() as u64,
            degeneracy: 0.08 + (f.ate_m * 0.04).min(0.55),
            ate_rmse_m: self.full_ate_rmse_m,
            rpe_rmse_m: self.full_rpe_rmse_m,
            odom_x: f.est_pos[0],
            odom_y: f.est_pos[1],
            odom_z: f.est_pos[2],
            yaw_deg: f.yaw_rad.to_degrees(),
            lift_mm: 0.0,
            gimbal_yaw: 0.0,
            gimbal_pitch: 0.0,
            gimbal_roll: 0.0,
            battery_soc: 90.0,
            battery_v: 49.0,
            speed_mps: f.speed_mps,
            steering_deg: 0.0,
        };

        let mut entities = default_entities();
        for e in &mut entities {
            match e.path.as_str() {
                "/map/voxels" => e.count = self.corridor_points.len() as u64,
                "/lidar/scan" => e.count = self.scan_count,
                "/slam/pose_graph" => e.count = (idx + 1) as u64,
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
            start_ns: self.start_ns,
            end_ns: self.end_ns,
            marks: self.marks.clone(),
            metrics,
            entities,
        }
    }
}

fn detect_real_loop_closures(
    frames: &[AlignedFrame],
    min_frame_sep: usize,
    radius_m: f64,
) -> Vec<(usize, usize, f64, String)> {
    let n = frames.len();
    if n <= min_frame_sep + 10 {
        return Vec::new();
    }
    let r2 = radius_m * radius_m;
    let mut loops = Vec::new();
    let mut last_from = 0usize;
    let step = if n > 2000 { 4 } else { 2 };

    let mut i = min_frame_sep;
    while i < n {
        if !loops.is_empty() && i.saturating_sub(last_from) < 45 {
            i += step;
            continue;
        }
        let pi = frames[i].est_pos;
        let mut best_j: Option<(usize, f64)> = None;
        let limit = i.saturating_sub(min_frame_sep);
        let mut j = 0usize;
        while j <= limit {
            let pj = frames[j].est_pos;
            let dx = pi[0] - pj[0];
            let dy = pi[1] - pj[1];
            let dz = pi[2] - pj[2];
            let d2 = dx * dx + dy * dy + dz * dz;
            if d2 < r2 {
                let d = d2.sqrt();
                if best_j.map_or(true, |(_, bd)| d < bd) {
                    best_j = Some((j, d));
                }
            }
            j += step;
        }
        if let Some((to_j, dist)) = best_j {
            let idx_num = loops.len() + 1;
            loops.push((i, to_j, dist, format!("loop_{idx_num}_f{i}_to_f{to_j}")));
            last_from = i;
            if loops.len() >= 24 {
                break;
            }
        }
        i += step;
    }
    loops
}

fn build_corridor_reference_cloud(frames: &[AlignedFrame], span: f64) -> Vec<[f32; 4]> {
    if frames.is_empty() {
        return Vec::new();
    }
    let outdoor = span > 50.0;
    let half_w = if outdoor { 4.2f32 } else { 0.45f32 };
    let wall_h = if outdoor { 2.8f32 } else { 0.35f32 };
    let stride = (frames.len() / 650).max(1);
    let mut pts = Vec::with_capacity(frames.len() / stride * 24);

    for (idx, f) in frames.iter().enumerate().step_by(stride) {
        let p = f.gt_pos.unwrap_or(f.est_pos);
        let x = p[0] as f32;
        let y = p[1] as f32;
        let z = p[2] as f32;
        let (sy, cy) = (f.yaw_rad as f32).sin_cos();
        let nx = -sy;
        let ny = cy;

        for k in -3i32..=3 {
            let lat = (k as f32 / 3.0) * half_w;
            let inten = if k.abs() == 3 {
                0.78
            } else if k == 0 {
                0.52
            } else {
                0.28
            };
            pts.push([x + nx * lat, y + ny * lat, z, inten]);
        }

        if idx % (stride * 3) == 0 {
            for &side in &[-1.0f32, 1.0f32] {
                let bx = x + nx * side * (half_w * 1.15);
                let by = y + ny * side * (half_w * 1.15);
                for h_i in 1..=4 {
                    let hz = z + (h_i as f32 / 4.0) * wall_h;
                    pts.push([bx, by, hz, 0.55 + 0.08 * h_i as f32]);
                }
            }
        }
    }
    pts
}
