//! Universal `OpenDatasetAdapter` supporting real open-source robotics datasets:
//! - Dense 3D point clouds: `.pcd` (ascii / binary / LZF binary_compressed), `.ply`, KITTI `.bin`
//! - Real SLAM benchmark trajectories: KITTI 3×4 (`KITTI_00`) & TUM RGB-D (`fr2_desk`) with
//!   paired Ground Truth, Horn SE(3) alignment, real `compute_ate_rpe`, loop-closure detection,
//!   contextual corridor reference cloud, timeline scrubbing, and live 16-step VLA action lookahead
//! - Standard `.mcap` recordings (delegating cleanly to `McapReplayAdapter`)

use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

use serde_json::{json, Value};

use rs_core::dataset::{
    align_trajectories_se3, associate_tum_trajectories, is_gaussian_ply_bytes,
    parse_gaussian_ply_bytes, parse_kitti_bin_bytes, parse_kitti_poses_str, parse_pcd_bytes,
    parse_ply_bytes, parse_tum_poses_str, OpenDatasetSummary, ParsedPointCloud,
};
use rs_core::mcap_reader::McapRecording;
use rs_core::rosbag1::{
    decode_ros1_laserscan, decode_ros1_msg_dynamic, decode_ros1_odometry, Ros1Bag, ROSBAG_V2_MAGIC,
};
use rs_core::slam::{compute_ate_rpe, PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::tf::{euler_zyx_to_quat, quat_to_euler_zyx};
use rs_core::wire::{
    default_entities, GaussianSplat, StudioMetrics, TelemetryTimelinePayload, TfBatchPayload,
    TfTransformWire, TimelineMark, VlaActionStep, VlaVlmOverlayPayload, VlmBbox3D,
};

use crate::mcap_source::McapReplayAdapter;
use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

const POINT_CLOUD_CHUNK_SIZE: usize = 16_384;
const POINT_CLOUD_CHUNKS_PER_TICK: usize = 4; // 65,536 pts/tick -> 460k pts in ~0.35s
const POINT_CLOUD_DURATION_NS: u64 = 30_000_000_000;
const MAX_DISPLAY_POSE_NODES: usize = 420;

enum InnerMode {
    PointCloud(PointCloudDataset),
    Trajectory(TrajectoryDataset),
    Mcap(McapReplayAdapter),
    Ros1Bag(Ros1BagDataset),
}

struct Ros1BagStep {
    ts_ns: u64,
    position: [f64; 3],
    orientation: [f64; 4],
    yaw_rad: f64,
    vx: f64,
    wz: f64,
    scan_points: Vec<[f32; 4]>,
    custom_events: Vec<(String, String, Value, Vec<(String, f64)>)>,
}

struct Ros1BagDataset {
    name: String,
    message_count: usize,
    topic_count: usize,
    all_points: Vec<[f32; 4]>,
    steps: Vec<Ros1BagStep>,
    needs_map_reset: bool,
    emitted_initial_map: bool,
    playing: bool,
    speed: f64,
    cursor_ns: u64,
    start_ns: u64,
    end_ns: u64,
    scan_count: u64,
    tf_count: u64,
}

struct PointCloudDataset {
    name: String,
    format: String,
    points: Vec<[f32; 4]>,
    gaussian_splats: Option<Vec<GaussianSplat>>,
    needs_splats_emit: bool,
    valid_points: usize,
    min_xyz: [f32; 3],
    max_xyz: [f32; 3],
    stream_cursor: usize,
    needs_map_reset: bool,
    playing: bool,
    speed: f64,
    cursor_ns: u64,
    tick_counter: u64,
    scan_count: u64,
    tf_count: u64,
    vla_count: u64,
    vla_prompt: String,
}

#[derive(Debug, Clone, Copy)]
struct AlignedFrame {
    ts_ns: u64,
    est_pos: [f64; 3],
    gt_pos: Option<[f64; 3]>,
    yaw_rad: f64,
    ate_m: f64,
    speed_mps: f64,
    cov: [f64; 3],
}

struct TrajectoryDataset {
    name: String,
    format: String,
    frames: Vec<AlignedFrame>,
    /// `(from_frame_idx, to_frame_idx, residual_m, label)`
    loop_closures: Vec<(usize, usize, f64, String)>,
    marks: Vec<TimelineMark>,
    corridor_points: Vec<[f32; 4]>,
    corridor_stream_cursor: usize,
    needs_map_reset: bool,
    has_gt: bool,
    full_ate_rmse_m: f64,
    full_ate_max_m: f64,
    full_rpe_rmse_m: f64,
    playing: bool,
    speed: f64,
    cursor_ns: u64,
    start_ns: u64,
    end_ns: u64,
    tick_counter: u64,
    scan_count: u64,
    tf_count: u64,
    vla_count: u64,
    vla_prompt: String,
}

pub struct OpenDatasetAdapter {
    dataset_id: String,
    inner: InnerMode,
    parse_info: Value,
}

impl OpenDatasetAdapter {
    pub fn from_summary(summary: &OpenDatasetSummary) -> Result<Self, String> {
        let path = Path::new(&summary.path);
        let gt_path = summary.gt_path.as_deref().map(Path::new);
        let mut adapter = Self::from_path(path, gt_path)?;
        adapter.dataset_id = summary.id.clone();
        Ok(adapter)
    }

    pub fn from_path(path: &Path, gt_path: Option<&Path>) -> Result<Self, String> {
        if !path.is_file() {
            return Err(format!("dataset file not found: {}", path.display()));
        }
        let filename = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("dataset")
            .to_string();
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        match ext.as_str() {
            "pcd" | "ply" | "bin" => {
                let bytes = fs::read(path)
                    .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
                let (parsed, splats) = match ext.as_str() {
                    "pcd" => (parse_pcd_bytes(&bytes)?, None),
                    "ply" => {
                        let parsed = parse_ply_bytes(&bytes)?;
                        let sp = if is_gaussian_ply_bytes(&bytes) {
                            parse_gaussian_ply_bytes(&bytes).ok()
                        } else {
                            None
                        };
                        (parsed, sp)
                    }
                    _ => (parse_kitti_bin_bytes(&bytes)?, None),
                };
                Ok(Self::from_parsed_pointcloud_with_splats(filename, parsed, splats))
            }
            "txt" => {
                let est_text = fs::read_to_string(path)
                    .map_err(|e| format!("failed to read trajectory {}: {e}", path.display()))?;
                let gt_text = match gt_path {
                    Some(gp) if gp.is_file() => Some(
                        fs::read_to_string(gp)
                            .map_err(|e| format!("failed to read GT {}: {e}", gp.display()))?,
                    ),
                    _ => None,
                };
                Self::from_trajectory_texts(filename, &est_text, gt_text.as_deref())
            }
            "mcap" => {
                let mcap = McapReplayAdapter::from_file(path)?;
                let msg_count = mcap.recording().messages.len();
                let topics = mcap.recording().topics();
                let parse_info = json!({
                    "name": filename,
                    "category": "mcap",
                    "format": "mcap_v0",
                    "messages": msg_count,
                    "topics": topics,
                });
                Ok(Self {
                    dataset_id: filename,
                    inner: InnerMode::Mcap(mcap),
                    parse_info,
                })
            }
            "bag" => {
                let bag = Ros1Bag::from_file(path)?;
                Ok(Self::from_ros1_bag(filename, bag))
            }
            other => Err(format!(
                "unsupported dataset extension '.{other}' (expected .pcd, .ply, .bin, .txt, .mcap, or .bag)"
            )),
        }
    }

    /// Parses and instantiates an `OpenDatasetAdapter` directly from uploaded bytes.
    /// Never panics on corrupt/truncated/malformed payloads; returns clean `Err(String)`.
    pub fn from_uploaded_bytes(
        filename: &str,
        bytes: &[u8],
    ) -> Result<(Self, OpenDatasetSummary), String> {
        if bytes.is_empty() {
            return Err("uploaded file is empty".to_string());
        }
        let clean_name = Path::new(filename)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("upload")
            .to_string();
        let ext = Path::new(&clean_name)
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        let adapter = match ext.as_str() {
            "pcd" => {
                let parsed = parse_pcd_bytes(bytes)?;
                Self::from_parsed_pointcloud(clean_name.clone(), parsed)
            }
            "ply" => {
                let parsed = parse_ply_bytes(bytes)?;
                let splats = if is_gaussian_ply_bytes(bytes) {
                    parse_gaussian_ply_bytes(bytes).ok()
                } else {
                    None
                };
                Self::from_parsed_pointcloud_with_splats(clean_name.clone(), parsed, splats)
            }
            "bin" => {
                let parsed = parse_kitti_bin_bytes(bytes)?;
                Self::from_parsed_pointcloud(clean_name.clone(), parsed)
            }
            "mcap" => {
                let rec = McapRecording::from_bytes(bytes)?;
                let msg_count = rec.messages.len();
                let topics = rec.topics();
                let mcap = McapReplayAdapter::from_recording(rec);
                let parse_info = json!({
                    "name": clean_name,
                    "category": "mcap",
                    "format": "mcap_v0",
                    "messages": msg_count,
                    "topics": topics,
                });
                Self {
                    dataset_id: clean_name.clone(),
                    inner: InnerMode::Mcap(mcap),
                    parse_info,
                }
            }
            "bag" => {
                let bag = Ros1Bag::from_bytes(bytes)?;
                Self::from_ros1_bag(clean_name.clone(), bag)
            }
            "txt" => {
                let text = std::str::from_utf8(bytes)
                    .map_err(|e| format!("uploaded trajectory is not valid UTF-8: {e}"))?;
                Self::from_trajectory_texts(clean_name.clone(), text, None)?
            }
            _ => {
                // Auto-detect by magic bytes if extension is missing or unfamiliar
                if bytes.starts_with(ROSBAG_V2_MAGIC) {
                    let bag = Ros1Bag::from_bytes(bytes)?;
                    Self::from_ros1_bag(clean_name.clone(), bag)
                } else if bytes.starts_with(b"ply") {
                    Self::from_parsed_pointcloud(clean_name.clone(), parse_ply_bytes(bytes)?)
                } else if bytes.starts_with(&[0x89, b'M', b'C', b'A', b'P', 0x30, b'\r', b'\n']) {
                    let rec = McapRecording::from_bytes(bytes)?;
                    let msg_count = rec.messages.len();
                    let topics = rec.topics();
                    let parse_info = json!({
                        "name": clean_name,
                        "category": "mcap",
                        "format": "mcap_v0",
                        "messages": msg_count,
                        "topics": topics,
                    });
                    Self {
                        dataset_id: clean_name.clone(),
                        inner: InnerMode::Mcap(McapReplayAdapter::from_recording(rec)),
                        parse_info,
                    }
                } else if bytes
                    .windows(6)
                    .take(256)
                    .any(|w| w == b"FIELDS" || w == b"POINTS")
                {
                    Self::from_parsed_pointcloud(clean_name.clone(), parse_pcd_bytes(bytes)?)
                } else {
                    return Err(format!(
                        "unsupported or unrecognized upload format for '{clean_name}'"
                    ));
                }
            }
        };

        let summary = adapter.build_summary(bytes.len() as u64);
        Ok((adapter, summary))
    }

    pub fn summary_stats(&self) -> Value {
        self.parse_info.clone()
    }

    fn build_summary(&self, size_bytes: u64) -> OpenDatasetSummary {
        match &self.inner {
            InnerMode::PointCloud(pc) => OpenDatasetSummary {
                id: format!("upload_{}", pc.name.to_ascii_lowercase().replace('.', "_")),
                name: pc.name.clone(),
                format: pc.format.clone(),
                category: "pointcloud".to_string(),
                path: format!("uploaded://{}", pc.name),
                gt_path: None,
                size_bytes,
                summary_text: format!("{} valid pts ({})", pc.valid_points, pc.format),
                points_or_frames: pc.valid_points,
            },
            InnerMode::Trajectory(tr) => OpenDatasetSummary {
                id: format!("upload_{}", tr.name.to_ascii_lowercase().replace('.', "_")),
                name: tr.name.clone(),
                format: tr.format.clone(),
                category: "trajectory".to_string(),
                path: format!("uploaded://{}", tr.name),
                gt_path: None,
                size_bytes,
                summary_text: format!("{} frames ({})", tr.frames.len(), tr.format),
                points_or_frames: tr.frames.len(),
            },
            InnerMode::Mcap(mc) => {
                let rec = mc.recording();
                OpenDatasetSummary {
                    id: format!(
                        "upload_{}",
                        self.dataset_id.to_ascii_lowercase().replace('.', "_")
                    ),
                    name: self.dataset_id.clone(),
                    format: "mcap_v0".to_string(),
                    category: "mcap".to_string(),
                    path: format!("uploaded://{}", self.dataset_id),
                    gt_path: None,
                    size_bytes,
                    summary_text: format!(
                        "{} msgs, {} topics (MCAP v0)",
                        rec.messages.len(),
                        rec.topics().len()
                    ),
                    points_or_frames: rec.messages.len(),
                }
            }
            InnerMode::Ros1Bag(rb) => OpenDatasetSummary {
                id: format!(
                    "upload_{}",
                    rb.name.to_ascii_lowercase().replace('.', "_")
                ),
                name: rb.name.clone(),
                format: "rosbag_v2".to_string(),
                category: "rosbag1".to_string(),
                path: format!("uploaded://{}", rb.name),
                gt_path: None,
                size_bytes,
                summary_text: format!(
                    "{} msgs, {} topics (ROS 1 .bag v2.0)",
                    rb.message_count, rb.topic_count
                ),
                points_or_frames: rb.message_count,
            },
        }
    }

    fn from_ros1_bag(name: String, bag: Ros1Bag) -> Self {
        let summaries = bag.topic_summaries();
        let message_count = bag.messages.len();
        let topic_count = summaries.len();
        let start_ns = bag.start_ns;
        let end_ns = bag.end_ns.max(start_ns + 1_000_000);

        let mut all_points: Vec<[f32; 4]> = Vec::new();
        let mut steps: Vec<Ros1BagStep> = Vec::new();
        let mut cur_pose: ([f64; 3], [f64; 4], f64, f64, f64) =
            ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], 0.0, 0.0, 0.0);

        for msg in &bag.messages {
            let rel_ts = msg.timestamp_ns.saturating_sub(start_ns);
            match msg.msg_type.as_str() {
                "nav_msgs/Odometry" => {
                    if let Ok(odom) = decode_ros1_odometry(&msg.data) {
                        let (yaw, _, _) = quat_to_euler_zyx(odom.orientation);
                        cur_pose = (
                            odom.position,
                            odom.orientation,
                            yaw,
                            odom.linear_vel[0],
                            odom.angular_vel[2],
                        );
                        steps.push(Ros1BagStep {
                            ts_ns: rel_ts,
                            position: odom.position,
                            orientation: odom.orientation,
                            yaw_rad: yaw,
                            vx: odom.linear_vel[0],
                            wz: odom.angular_vel[2],
                            scan_points: Vec::new(),
                            custom_events: Vec::new(),
                        });
                    }
                }
                "sensor_msgs/LaserScan" => {
                    if let Ok(scan) = decode_ros1_laserscan(&msg.data) {
                        let pts = scan.to_points(Some((cur_pose.0, cur_pose.1)), 0.35);
                        all_points.extend_from_slice(&pts);
                        if let Some(last) = steps.last_mut() {
                            if last.scan_points.is_empty() {
                                last.scan_points = pts;
                            } else {
                                steps.push(Ros1BagStep {
                                    ts_ns: rel_ts,
                                    position: cur_pose.0,
                                    orientation: cur_pose.1,
                                    yaw_rad: cur_pose.2,
                                    vx: cur_pose.3,
                                    wz: cur_pose.4,
                                    scan_points: pts,
                                    custom_events: Vec::new(),
                                });
                            }
                        } else {
                            steps.push(Ros1BagStep {
                                ts_ns: rel_ts,
                                position: cur_pose.0,
                                orientation: cur_pose.1,
                                yaw_rad: cur_pose.2,
                                vx: cur_pose.3,
                                wz: cur_pose.4,
                                scan_points: pts,
                                custom_events: Vec::new(),
                            });
                        }
                    }
                }
                _ => {
                    if let Some(conn) = bag.connections.get(&msg.conn_id) {
                        if !conn.message_definition.trim().is_empty() {
                            if let Ok((val, series)) = decode_ros1_msg_dynamic(
                                &conn.msg_type,
                                &conn.message_definition,
                                &msg.data,
                            ) {
                                let prefixed_series: Vec<(String, f64)> = series
                                    .into_iter()
                                    .map(|(k, v)| (format!("ros1/{k}"), v))
                                    .collect();
                                if let Some(last) = steps.last_mut() {
                                    last.custom_events.push((
                                        conn.topic.clone(),
                                        conn.msg_type.clone(),
                                        val,
                                        prefixed_series,
                                    ));
                                } else {
                                    steps.push(Ros1BagStep {
                                        ts_ns: rel_ts,
                                        position: cur_pose.0,
                                        orientation: cur_pose.1,
                                        yaw_rad: cur_pose.2,
                                        vx: cur_pose.3,
                                        wz: cur_pose.4,
                                        scan_points: Vec::new(),
                                        custom_events: vec![(
                                            conn.topic.clone(),
                                            conn.msg_type.clone(),
                                            val,
                                            prefixed_series,
                                        )],
                                    });
                                }
                            }
                        }
                    }
                }
            }
        }

        if steps.is_empty() {
            steps.push(Ros1BagStep {
                ts_ns: 0,
                position: [0.0, 0.0, 0.0],
                orientation: [0.0, 0.0, 0.0, 1.0],
                yaw_rad: 0.0,
                vx: 0.0,
                wz: 0.0,
                scan_points: Vec::new(),
                custom_events: Vec::new(),
            });
        }

        let rel_end = end_ns.saturating_sub(start_ns).max(1_000_000);
        let parse_info = json!({
            "name": name,
            "category": "rosbag1",
            "format": "rosbag_v2",
            "records": bag.record_count,
            "connections": bag.connections.len(),
            "messages": message_count,
            "chunks": bag.chunk_count,
            "points": all_points.len(),
            "topics": summaries,
            "duration_s": rel_end as f64 * 1e-9,
        });

        let rb = Ros1BagDataset {
            name: name.clone(),
            message_count,
            topic_count,
            all_points,
            steps,
            needs_map_reset: true,
            emitted_initial_map: false,
            playing: true,
            speed: 1.0,
            cursor_ns: 0,
            start_ns: 0,
            end_ns: rel_end,
            scan_count: 0,
            tf_count: 0,
        };

        Self {
            dataset_id: name,
            inner: InnerMode::Ros1Bag(rb),
            parse_info,
        }
    }

    fn from_parsed_pointcloud(name: String, parsed: ParsedPointCloud) -> Self {
        Self::from_parsed_pointcloud_with_splats(name, parsed, None)
    }

    fn from_parsed_pointcloud_with_splats(
        name: String,
        parsed: ParsedPointCloud,
        raw_splats: Option<Vec<GaussianSplat>>,
    ) -> Self {
        // Preserve exact 1:1 metric scale; rigidly translate XY center to (0,0) and floor min_z to 0.0
        // so both room scans (z in [-1.35, 1.71]) and LMS400 tabletop scans (z in [-1.92, -1.02])
        // sit cleanly above the ground grid with zero geometric distortion.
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

        let pc = PointCloudDataset {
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

        Self {
            dataset_id: name,
            inner: InnerMode::PointCloud(pc),
            parse_info,
        }
    }

    fn from_trajectory_texts(
        name: String,
        est_text: &str,
        gt_text: Option<&str>,
    ) -> Result<Self, String> {
        // Detect 12-float KITTI vs 8-float TUM from first non-comment line
        let first_cols = est_text
            .lines()
            .map(str::trim)
            .find(|l| !l.is_empty() && !l.starts_with('#'))
            .map(|l| l.split_whitespace().count())
            .ok_or_else(|| "trajectory file has no data lines".to_string())?;

        let (format, est_poses, gt_poses_opt, is_tum) = match first_cols {
            12 => {
                let est = parse_kitti_poses_str(est_text)?;
                let gt = match gt_text {
                    Some(g) => Some(parse_kitti_poses_str(g)?),
                    None => None,
                };
                ("kitti_pose".to_string(), est, gt, false)
            }
            8 => {
                let est = parse_tum_poses_str(est_text)?;
                let gt = match gt_text {
                    Some(g) => Some(parse_tum_poses_str(g)?),
                    None => None,
                };
                ("tum_pose".to_string(), est, gt, true)
            }
            n => {
                return Err(format!(
                    "unrecognized trajectory column count {n} (expected 12 for KITTI or 8 for TUM)"
                ));
            }
        };

        // Pair & align estimated vs GT trajectories
        let (raw_ts, raw_est_pos, raw_gt_pos, raw_yaws): (
            Vec<u64>,
            Vec<[f64; 3]>,
            Vec<Option<[f64; 3]>>,
            Vec<f64>,
        ) = if let Some(gt_poses) = gt_poses_opt {
            if is_tum {
                // Nearest-neighbor timestamp association within 50ms
                let pairs = associate_tum_trajectories(&est_poses, &gt_poses, 50_000_000);
                if pairs.len() < 3 {
                    return Err(format!(
                        "TUM trajectory timestamp association yielded only {} pairs (<= 0.05s)",
                        pairs.len()
                    ));
                }
                let est_pts: Vec<[f64; 3]> = pairs.iter().map(|&(ei, _)| est_poses[ei].pos).collect();
                let gt_pts: Vec<[f64; 3]> = pairs.iter().map(|&(_, gi)| gt_poses[gi].pos).collect();
                // Align ORB local frame -> GT Mocap world frame via exact SE(3) Horn rigid transform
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
                        if dx * dx + dy * dy > 1e-8 {
                            dy.atan2(dx)
                        } else {
                            gt_poses[gi].yaw_rad
                        }
                    } else {
                        gt_poses[gi].yaw_rad
                    };
                    yaws.push(yaw);
                }
                (ts_out, aligned_est, gt_out, yaws)
            } else {
                // KITTI paired by frame index
                let n = est_poses.len().min(gt_poses.len());
                let ts0 = est_poses[0].ts_ns;
                let mut ts_out = Vec::with_capacity(n);
                let mut est_out = Vec::with_capacity(n);
                let mut gt_out = Vec::with_capacity(n);
                let mut yaws = Vec::with_capacity(n);
                for i in 0..n {
                    ts_out.push(est_poses[i].ts_ns.saturating_sub(ts0));
                    est_out.push(est_poses[i].pos);
                    gt_out.push(Some(gt_poses[i].pos));
                    yaws.push(est_poses[i].yaw_rad);
                }
                (ts_out, est_out, gt_out, yaws)
            }
        } else {
            let ts0 = est_poses[0].ts_ns;
            let n = est_poses.len();
            let mut ts_out = Vec::with_capacity(n);
            let mut est_out = Vec::with_capacity(n);
            let mut gt_out = Vec::with_capacity(n);
            let mut yaws = Vec::with_capacity(n);
            for p in &est_poses {
                ts_out.push(p.ts_ns.saturating_sub(ts0));
                est_out.push(p.pos);
                gt_out.push(None);
                yaws.push(p.yaw_rad);
            }
            (ts_out, est_out, gt_out, yaws)
        };

        // Shift scene origin so frame 0 sits cleanly near (0, 0, 0) while preserving exact 1:1 metric scale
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
                let d = ((ep[0] - prev[0]).powi(2) + (ep[1] - prev[1]).powi(2) + (ep[2] - prev[2]).powi(2)).sqrt();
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

        // Real spatial loop-closure detection (nodes separated by > 80 frames within radius)
        let span = ((max_xy[0] - min_xy[0]).hypot(max_xy[1] - min_xy[1])).max(1.0);
        let loop_radius = if span > 50.0 { 6.0 } else { 0.5 };
        let loop_closures = detect_real_loop_closures(&frames, 80, loop_radius);

        let mut marks = Vec::with_capacity(loop_closures.len());
        for (from_idx, _to_idx, res, label) in &loop_closures {
            marks.push(TimelineMark {
                ts_ns: frames[*from_idx].ts_ns,
                label: label.clone(),
                kind: if *res > loop_radius * 0.65 {
                    "warn".to_string()
                } else {
                    "loop".to_string()
                },
            });
        }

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

        let tr = TrajectoryDataset {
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

        Ok(Self {
            dataset_id: name,
            inner: InnerMode::Trajectory(tr),
            parse_info,
        })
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
            loops.push((
                i,
                to_j,
                dist,
                format!("loop_{idx_num}_f{i}_to_f{to_j}"),
            ));
            last_from = i;
            if loops.len() >= 24 {
                break;
            }
        }
        i += step;
    }
    loops
}

/// Generates a lightweight contextual road/corridor reference cloud along the real trajectory
/// so 3D visualization has crisp spatial grounding alongside PoseGraph + ATE heatmap.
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
        // Left normal (-sy, cy)
        let nx = -sy;
        let ny = cy;

        // Road / floor surface cross-section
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

        // Flanking architectural facade/curb posts every 3rd sample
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

// ---------------------------------------------------------------------------
// PointCloudDataset implementation
// ---------------------------------------------------------------------------

impl PointCloudDataset {
    fn build_tf_and_scan(&mut self) -> (TfBatchPayload, Vec<[f32; 4]>, VlaVlmOverlayPayload) {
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

        // Sweeping virtual inspection scanner slice across X bounds
        let sweep_t = (frac * 2.0) as f32;
        let sweep_u = if sweep_t <= 1.0 {
            sweep_t
        } else {
            2.0 - sweep_t
        };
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

        // Semantic 3D bbox around the scanned structure/table + 16-step orbital inspection action chunk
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

    fn emit_step(&mut self, include_chunks: bool) -> Vec<AdapterEvent> {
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
                    voxel_size_mm: 1, // Lossless exact point cloud signal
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
            frame_mode: 0, // World-frame inspection slice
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

    fn telemetry(&self) -> TelemetryTimelinePayload {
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

// ---------------------------------------------------------------------------
// TrajectoryDataset implementation
// ---------------------------------------------------------------------------

impl TrajectoryDataset {
    fn frame_idx_for_cursor(&self) -> usize {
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

        // Keep strided frames + all active loop-closure endpoints + latest frame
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

        let mut frame_to_node: std::collections::HashMap<usize, u32> =
            std::collections::HashMap::with_capacity(kept_vec.len());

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

        // Compute exact ATE/RPE up to current cursor over ALL real frames (never approximated!)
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
                degeneracy: (0.08 + (ate_rmse_m * 0.03).min(0.45)),
                map_points: self.corridor_points.len() as u64,
            },
        }
    }

    fn build_vla_lookahead(&self, cur_idx: usize) -> VlaVlmOverlayPayload {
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

        // Semantic lookahead waypoint bbox at end of horizon
        let horizon = action_chunk.last().cloned().unwrap_or_default();
        let bboxes_3d = vec![VlmBbox3D {
            id: 1,
            label: "vla_lookahead_goal".to_string(),
            confidence: 0.93,
            center: [horizon.x, horizon.y, horizon.z + 0.75],
            size: [1.6, 1.2, 1.5],
            yaw_rad: horizon.yaw_rad,
        }];

        VlaVlmOverlayPayload {
            prompt: self.vla_prompt.clone(),
            policy_name: format!("RoboVLA-Lookahead ({})", self.format),
            vlm_latency_ms: 29.5 + (cur_idx % 7) as f32 * 1.1,
            vla_latency_ms: 12.1 + (cur_idx % 5) as f32 * 0.8,
            detections_2d: Vec::new(),
            bboxes_3d,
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

    fn emit_step(&mut self, include_corridor: bool) -> Vec<AdapterEvent> {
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
                voxel_size_mm: 5, // Keep corridor crisp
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

    fn telemetry(&self) -> TelemetryTimelinePayload {
        let idx = self.frame_idx_for_cursor();
        let f = self.frames[idx];
        let metrics = StudioMetrics {
            scan_hz: 10.0 * self.speed,
            camera_fps: 0.0,
            map_voxels: self.corridor_points.len() as u64,
            degeneracy: (0.08 + (f.ate_m * 0.04).min(0.55)),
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

impl DataSourceAdapter for OpenDatasetAdapter {
    fn id(&self) -> &str {
        "open_dataset"
    }

    fn mode(&self) -> &str {
        "replay"
    }

    fn stream_stats(&self) -> Option<rs_core::mcap_stream::McapStreamStats> {
        match &self.inner {
            InnerMode::Mcap(mc) => mc.stream_stats(),
            _ => None,
        }
    }

    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        match &mut self.inner {
            InnerMode::PointCloud(pc) => {
                pc.tick_counter = pc.tick_counter.wrapping_add(1);
                if pc.playing {
                    let adv = (dt_sec.max(0.0) * pc.speed * 1_000_000_000.0) as u64;
                    pc.cursor_ns = (pc.cursor_ns + adv) % POINT_CLOUD_DURATION_NS;
                    pc.emit_step(true)
                } else if pc.stream_cursor < pc.points.len() {
                    pc.emit_step(true)
                } else {
                    Vec::new()
                }
            }
            InnerMode::Trajectory(tr) => {
                tr.tick_counter = tr.tick_counter.wrapping_add(1);
                if tr.playing {
                    // Advance at 4x realtime default feel for 454s KITTI so motion is lively
                    let adv = (dt_sec.max(0.0) * tr.speed * 1_000_000_000.0) as u64;
                    let span = tr.end_ns.saturating_sub(tr.start_ns).max(1);
                    let rel = tr.cursor_ns.saturating_sub(tr.start_ns).saturating_add(adv) % span;
                    tr.cursor_ns = tr.start_ns + rel;
                    tr.emit_step(true)
                } else if tr.corridor_stream_cursor < tr.corridor_points.len() {
                    tr.emit_step(true)
                } else {
                    Vec::new()
                }
            }
            InnerMode::Mcap(mc) => mc.tick(dt_sec),
            InnerMode::Ros1Bag(rb) => rb.tick(dt_sec),
        }
    }

    fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent> {
        match &mut self.inner {
            InnerMode::PointCloud(pc) => match cmd {
                TimelineCommand::Play => {
                    pc.playing = true;
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: pc.cursor_ns,
                        payload: pc.telemetry(),
                    }]
                }
                TimelineCommand::Pause => {
                    pc.playing = false;
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: pc.cursor_ns,
                        payload: pc.telemetry(),
                    }]
                }
                TimelineCommand::Toggle => {
                    pc.playing = !pc.playing;
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: pc.cursor_ns,
                        payload: pc.telemetry(),
                    }]
                }
                TimelineCommand::SetSpeed { speed } => {
                    pc.speed = speed.clamp(0.25, 8.0);
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: pc.cursor_ns,
                        payload: pc.telemetry(),
                    }]
                }
                TimelineCommand::Seek { cursor_ns } => {
                    pc.cursor_ns = cursor_ns.min(POINT_CLOUD_DURATION_NS - 1);
                    pc.emit_step(false)
                }
                TimelineCommand::StepForward => {
                    pc.playing = false;
                    pc.cursor_ns = (pc.cursor_ns + 250_000_000) % POINT_CLOUD_DURATION_NS;
                    pc.emit_step(false)
                }
                TimelineCommand::StepBackward => {
                    pc.playing = false;
                    pc.cursor_ns = if pc.cursor_ns >= 250_000_000 {
                        pc.cursor_ns - 250_000_000
                    } else {
                        POINT_CLOUD_DURATION_NS - 250_000_000
                    };
                    pc.emit_step(false)
                }
                TimelineCommand::Reset => {
                    pc.cursor_ns = 0;
                    pc.stream_cursor = 0;
                    pc.needs_map_reset = true;
                    pc.emit_step(true)
                }
            },
            InnerMode::Trajectory(tr) => match cmd {
                TimelineCommand::Play => {
                    tr.playing = true;
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: tr.cursor_ns,
                        payload: tr.telemetry(),
                    }]
                }
                TimelineCommand::Pause => {
                    tr.playing = false;
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: tr.cursor_ns,
                        payload: tr.telemetry(),
                    }]
                }
                TimelineCommand::Toggle => {
                    tr.playing = !tr.playing;
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: tr.cursor_ns,
                        payload: tr.telemetry(),
                    }]
                }
                TimelineCommand::SetSpeed { speed } => {
                    tr.speed = speed.clamp(0.25, 16.0);
                    vec![AdapterEvent::TelemetryAndTimeline {
                        timestamp_ns: tr.cursor_ns,
                        payload: tr.telemetry(),
                    }]
                }
                TimelineCommand::Seek { cursor_ns } => {
                    tr.cursor_ns = cursor_ns.clamp(tr.start_ns, tr.end_ns);
                    tr.emit_step(false)
                }
                TimelineCommand::StepForward => {
                    tr.playing = false;
                    let idx = (tr.frame_idx_for_cursor() + 1).min(tr.frames.len() - 1);
                    tr.cursor_ns = tr.frames[idx].ts_ns;
                    tr.emit_step(false)
                }
                TimelineCommand::StepBackward => {
                    tr.playing = false;
                    let idx = tr.frame_idx_for_cursor().saturating_sub(1);
                    tr.cursor_ns = tr.frames[idx].ts_ns;
                    tr.emit_step(false)
                }
                TimelineCommand::Reset => {
                    tr.cursor_ns = tr.start_ns;
                    tr.corridor_stream_cursor = 0;
                    tr.needs_map_reset = true;
                    tr.emit_step(true)
                }
            },
            InnerMode::Mcap(mc) => mc.apply_timeline(cmd),
            InnerMode::Ros1Bag(rb) => rb.apply_timeline(cmd),
        }
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        match &self.inner {
            InnerMode::PointCloud(pc) => pc.telemetry(),
            InnerMode::Trajectory(tr) => tr.telemetry(),
            InnerMode::Mcap(mc) => {
                let mut tel = mc.telemetry();
                tel.source_id = "open_dataset".to_string();
                tel
            }
            InnerMode::Ros1Bag(rb) => rb.telemetry(),
        }
    }

    fn set_vla_prompt(&mut self, prompt: &str) -> Option<AdapterEvent> {
        match &mut self.inner {
            InnerMode::PointCloud(pc) => {
                pc.vla_prompt = prompt.to_string();
                let (_, _, vla) = pc.build_tf_and_scan();
                Some(AdapterEvent::VlaVlmOverlay {
                    timestamp_ns: pc.cursor_ns,
                    payload: vla,
                })
            }
            InnerMode::Trajectory(tr) => {
                tr.vla_prompt = prompt.to_string();
                let idx = tr.frame_idx_for_cursor();
                Some(AdapterEvent::VlaVlmOverlay {
                    timestamp_ns: tr.cursor_ns,
                    payload: tr.build_vla_lookahead(idx),
                })
            }
            InnerMode::Mcap(_) | InnerMode::Ros1Bag(_) => None,
        }
    }

    fn last_parse_info(&self) -> Option<Value> {
        Some(self.parse_info.clone())
    }

    fn current_mcap_recording(&self) -> Option<&McapRecording> {
        match &self.inner {
            InnerMode::Mcap(mc) => Some(mc.recording()),
            _ => None,
        }
    }
}

impl Ros1BagDataset {
    fn step_idx_for_cursor(&self) -> usize {
        if self.steps.is_empty() {
            return 0;
        }
        match self.steps.binary_search_by_key(&self.cursor_ns, |s| s.ts_ns) {
            Ok(i) => i,
            Err(0) => 0,
            Err(i) => (i - 1).min(self.steps.len() - 1),
        }
    }

    fn emit_step(&mut self) -> Vec<AdapterEvent> {
        let mut events = Vec::new();
        let ts = self.cursor_ns;
        if !self.emitted_initial_map || self.needs_map_reset {
            let reset = self.needs_map_reset;
            self.needs_map_reset = false;
            self.emitted_initial_map = true;
            events.push(AdapterEvent::VoxelChunkDelta {
                timestamp_ns: ts,
                reset_map: reset,
                voxel_size_mm: 50,
                points: self.all_points.clone(),
            });
        }

        let idx = self.step_idx_for_cursor();
        let step = &self.steps[idx];
        let tf = TfBatchPayload {
            transforms: vec![
                TfTransformWire {
                    parent: "world".to_string(),
                    child: "base_link".to_string(),
                    t: step.position,
                    q: step.orientation,
                },
                TfTransformWire {
                    parent: "base_link".to_string(),
                    child: "laser_link".to_string(),
                    t: [0.0, 0.0, 0.35],
                    q: [0.0, 0.0, 0.0, 1.0],
                },
            ],
        };
        self.tf_count += 1;
        events.push(AdapterEvent::TfBatch {
            timestamp_ns: ts,
            payload: tf,
        });

        if !step.scan_points.is_empty() {
            self.scan_count += 1;
            events.push(AdapterEvent::LiveScanPoints {
                timestamp_ns: ts,
                frame_mode: 0,
                points: step.scan_points.clone(),
            });
        }

        let mut nodes = Vec::with_capacity(idx + 1);
        let mut edges = Vec::with_capacity(idx);
        for (i, s) in self.steps.iter().take(idx + 1).enumerate() {
            nodes.push(PoseGraphNode {
                id: i as u32,
                ts_ns: s.ts_ns,
                x: s.position[0],
                y: s.position[1],
                z: s.position[2],
                yaw: s.yaw_rad,
                cov: [0.04, 0.04, 0.02],
                ate_m: 0.0,
            });
            if i > 0 {
                edges.push(PoseGraphEdge {
                    from: (i - 1) as u32,
                    to: i as u32,
                    kind: "odom".to_string(),
                    residual: 0.01,
                });
            }
        }
        events.push(AdapterEvent::PoseGraph {
            timestamp_ns: ts,
            payload: PoseGraph {
                nodes,
                edges,
                gt_path: Vec::new(),
                stats: PoseGraphStats {
                    ate_rmse_m: 0.0,
                    ate_max_m: 0.0,
                    rpe_rmse_m: 0.0,
                    loop_closures: 0,
                    degeneracy: 0.05,
                    map_points: self.all_points.len() as u64,
                },
            },
        });

        for (topic, schema_name, decoded, series) in &step.custom_events {
            events.push(AdapterEvent::CustomCdrDecoded {
                timestamp_ns: ts,
                topic: topic.clone(),
                schema_name: schema_name.clone(),
                decoded: decoded.clone(),
                numeric_series: series.clone(),
            });
        }

        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: ts,
            payload: self.telemetry(),
        });
        events
    }

    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        if self.playing {
            let adv = (dt_sec.max(0.0) * self.speed * 1_000_000_000.0) as u64;
            let span = self.end_ns.saturating_sub(self.start_ns).max(1);
            self.cursor_ns = (self.cursor_ns + adv) % span;
            self.emit_step()
        } else if !self.emitted_initial_map {
            self.emit_step()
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
                self.speed = speed.clamp(0.25, 8.0);
                vec![AdapterEvent::TelemetryAndTimeline {
                    timestamp_ns: self.cursor_ns,
                    payload: self.telemetry(),
                }]
            }
            TimelineCommand::Seek { cursor_ns } => {
                self.cursor_ns = cursor_ns.clamp(self.start_ns, self.end_ns);
                self.emit_step()
            }
            TimelineCommand::StepForward => {
                self.playing = false;
                let next = (self.step_idx_for_cursor() + 1).min(self.steps.len() - 1);
                self.cursor_ns = self.steps[next].ts_ns;
                self.emit_step()
            }
            TimelineCommand::StepBackward => {
                self.playing = false;
                let prev = self.step_idx_for_cursor().saturating_sub(1);
                self.cursor_ns = self.steps[prev].ts_ns;
                self.emit_step()
            }
            TimelineCommand::Reset => {
                self.cursor_ns = 0;
                self.needs_map_reset = true;
                self.emit_step()
            }
        }
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        let idx = self.step_idx_for_cursor();
        let s = &self.steps[idx];
        let metrics = StudioMetrics {
            scan_hz: 2.0 * self.speed,
            camera_fps: 0.0,
            map_voxels: self.all_points.len() as u64,
            degeneracy: 0.05,
            ate_rmse_m: 0.0,
            rpe_rmse_m: 0.0,
            odom_x: s.position[0],
            odom_y: s.position[1],
            odom_z: s.position[2],
            yaw_deg: s.yaw_rad.to_degrees(),
            lift_mm: 0.0,
            gimbal_yaw: 0.0,
            gimbal_pitch: 0.0,
            gimbal_roll: 0.0,
            battery_soc: 92.0,
            battery_v: 48.5,
            speed_mps: s.vx,
            steering_deg: s.wz.to_degrees(),
        };
        let mut entities = default_entities();
        for e in &mut entities {
            match e.path.as_str() {
                "/map/voxels" => e.count = self.all_points.len() as u64,
                "/lidar/scan" => e.count = self.scan_count,
                "/slam/pose_graph" => e.count = (idx + 1) as u64,
                "/tf" => e.count = self.tf_count,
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
            marks: Vec::new(),
            metrics,
            entities,
        }
    }
}
