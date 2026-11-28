//! MCAP v0 time-travel replay adapter supporting both `simplecar-rs` recordings
//! (with sibling KITTI `.bin` LiDAR & `.ppm` RGB24 files) and Foxglove JSON MCAP files.

use std::path::Path;

use serde_json::Value;

use rs_core::cdr::{
    decode_compressed_image_cdr, decode_joint_state_cdr, decode_laserscan_cdr, decode_odometry_cdr,
    decode_pointcloud2_cdr, decode_tf_message_cdr,
};
use rs_core::mcap_reader::{
    decode_foxglove_pointcloud_json, decode_foxglove_raw_image_json, read_kitti_lidar_bin,
    read_ppm_p6, McapMessage, McapRecording,
};
use rs_core::slam::{PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::tf::{euler_zyx_deg_to_quat, quat_to_euler_zyx, TransformSe3};
use rs_core::voxel::VoxelHashMap;
use rs_core::wire::{
    default_entities, JointStatesPayload, StudioMetrics, TelemetryTimelinePayload, TfBatchPayload,
    TfTransformWire, TimelineMark, VIDEO_CODEC_JPEG,
};

use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

pub struct McapReplayAdapter {
    rec: McapRecording,
    voxel_map: VoxelHashMap,
    playing: bool,
    speed: f64,
    cursor_ns: u64,
    next_msg_idx: usize,
    marks: Vec<TimelineMark>,
    metrics: StudioMetrics,
    // Kinematic state reconstructed from messages
    odom_x: f64,
    odom_y: f64,
    odom_z: f64,
    yaw_rad: f64,
    lift_mm: f64,
    gimbal_yaw_deg: f64,
    gimbal_pitch_deg: f64,
    gimbal_roll_deg: f64,
    last_pose_ts_ns: Option<u64>,
    gps_origin: Option<(f64, f64, f64)>,
    pose_nodes: Vec<PoseGraphNode>,
    pose_edges: Vec<PoseGraphEdge>,
    latest_joint_states: Option<JointStatesPayload>,
    latest_compressed_img: Option<(u64, Vec<u8>)>,
    cam_seq: u32,
    scan_count: u64,
    cam_count: u64,
    tf_count: u64,
    needs_initial_emit: bool,
}

impl McapReplayAdapter {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let rec = McapRecording::from_file(path)?;
        Ok(Self::from_recording(rec))
    }

    pub fn from_recording(rec: McapRecording) -> Self {
        let mut marks = Vec::new();
        for msg in &rec.messages {
            if msg.topic == "/simplecar/events" || msg.topic == "/events/mark" {
                let label = serde_json::from_slice::<Value>(&msg.data)
                    .ok()
                    .and_then(|v| {
                        v.get("label")
                            .and_then(Value::as_str)
                            .map(ToString::to_string)
                    })
                    .unwrap_or_else(|| "event_mark".to_string());
                marks.push(TimelineMark {
                    ts_ns: msg.log_time_ns,
                    label,
                    kind: "mark".to_string(),
                });
            }
        }
        let start_ns = rec.start_ns;
        Self {
            rec,
            voxel_map: VoxelHashMap::new(0.12),
            playing: true,
            speed: 1.0,
            cursor_ns: start_ns,
            next_msg_idx: 0,
            marks,
            metrics: StudioMetrics::default(),
            odom_x: 0.0,
            odom_y: 0.0,
            odom_z: 0.0,
            yaw_rad: 0.0,
            lift_mm: 0.0,
            gimbal_yaw_deg: 0.0,
            gimbal_pitch_deg: 0.0,
            gimbal_roll_deg: 0.0,
            last_pose_ts_ns: None,
            gps_origin: None,
            pose_nodes: Vec::new(),
            pose_edges: Vec::new(),
            latest_joint_states: None,
            latest_compressed_img: None,
            cam_seq: 0,
            scan_count: 0,
            cam_count: 0,
            tf_count: 0,
            needs_initial_emit: true,
        }
    }

    pub fn recording(&self) -> &McapRecording {
        &self.rec
    }

    fn reset_state(&mut self) {
        self.voxel_map.clear();
        self.odom_x = 0.0;
        self.odom_y = 0.0;
        self.odom_z = 0.0;
        self.yaw_rad = 0.0;
        self.lift_mm = 0.0;
        self.gimbal_yaw_deg = 0.0;
        self.gimbal_pitch_deg = 0.0;
        self.gimbal_roll_deg = 0.0;
        self.last_pose_ts_ns = None;
        self.gps_origin = None;
        self.pose_nodes.clear();
        self.pose_edges.clear();
        self.latest_joint_states = None;
        self.latest_compressed_img = None;
        self.scan_count = 0;
        self.cam_count = 0;
        self.tf_count = 0;
        self.next_msg_idx = 0;
        self.cursor_ns = self.rec.start_ns;
    }

    /// Reconstructs state cleanly from `start_ns` up to `target_ns` (O(log N) seek + replay).
    fn seek_to(&mut self, target_ns: u64) -> Vec<AdapterEvent> {
        let clamped = target_ns.clamp(self.rec.start_ns, self.rec.end_ns);
        self.reset_state();
        self.cursor_ns = clamped;

        let end_idx = self.rec.seek(clamped.saturating_add(1));
        let mut last_scan: Option<(u64, Vec<[f32; 4]>)> = None;
        let mut last_cam: Option<(u64, u32, u32, Vec<u8>)> = None;

        for idx in 0..end_idx {
            let msg = self.rec.messages[idx].clone();
            let (scan_opt, cam_opt) = self.ingest_message(&msg, true);
            if let Some(pts) = scan_opt {
                last_scan = Some((msg.log_time_ns, pts));
            }
            if let Some((w, h, rgb)) = cam_opt {
                last_cam = Some((msg.log_time_ns, w, h, rgb));
            }
        }
        self.next_msg_idx = end_idx;

        let mut events = Vec::new();
        let all_voxels = self.voxel_map.snapshot_all();
        let voxel_mm = self.voxel_map.voxel_size_mm();
        if all_voxels.is_empty() {
            events.push(AdapterEvent::VoxelChunkDelta {
                timestamp_ns: clamped,
                reset_map: true,
                voxel_size_mm: voxel_mm,
                points: Vec::new(),
            });
        } else {
            for (i, chunk) in all_voxels.chunks(8192).enumerate() {
                events.push(AdapterEvent::VoxelChunkDelta {
                    timestamp_ns: clamped,
                    reset_map: i == 0,
                    voxel_size_mm: voxel_mm,
                    points: chunk.to_vec(),
                });
            }
        }

        events.push(AdapterEvent::TfBatch {
            timestamp_ns: clamped,
            payload: self.current_tf_batch(),
        });
        if let Some((ts, pts)) = last_scan {
            events.push(AdapterEvent::LiveScanPoints {
                timestamp_ns: ts,
                frame_mode: 1,
                points: pts,
            });
        }
        events.push(AdapterEvent::PoseGraph {
            timestamp_ns: clamped,
            payload: self.current_pose_graph(),
        });
        if let Some((ts, w, h, rgb)) = last_cam {
            self.cam_seq = self.cam_seq.wrapping_add(1);
            events.push(AdapterEvent::CameraRgb24 {
                timestamp_ns: ts,
                width: w,
                height: h,
                frame_seq: self.cam_seq,
                rgb24: rgb,
            });
        }
        if let Some((ts, jpeg)) = self.latest_compressed_img.clone() {
            self.cam_seq = self.cam_seq.wrapping_add(1);
            events.push(AdapterEvent::CompressedVideoFrame {
                timestamp_ns: ts,
                cam_id: 0,
                codec: VIDEO_CODEC_JPEG,
                raw_kb: 225,
                width: 320,
                height: 240,
                frame_seq: self.cam_seq,
                data: jpeg,
            });
        }
        if let Some(js) = self.latest_joint_states.clone() {
            events.push(AdapterEvent::JointStates {
                timestamp_ns: clamped,
                payload: js,
            });
        }
        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: clamped,
            payload: self.telemetry(),
        });
        events
    }

    fn current_base_tf(&self) -> TransformSe3 {
        TransformSe3::from_translation_euler_zyx(
            [self.odom_x, self.odom_y, self.odom_z],
            self.yaw_rad,
            0.0,
            0.0,
        )
    }

    fn current_tf_batch(&self) -> TfBatchPayload {
        let base_q = euler_zyx_deg_to_quat(self.yaw_rad.to_degrees(), 0.0, 0.0);
        let gimbal_q =
            euler_zyx_deg_to_quat(self.gimbal_yaw_deg, self.gimbal_pitch_deg, self.gimbal_roll_deg);
        TfBatchPayload {
            transforms: vec![
                TfTransformWire {
                    parent: "world".to_string(),
                    child: "base_link".to_string(),
                    t: [self.odom_x, self.odom_y, self.odom_z],
                    q: base_q,
                },
                TfTransformWire {
                    parent: "base_link".to_string(),
                    child: "lift".to_string(),
                    t: [0.0, 0.0, self.lift_mm * 0.001],
                    q: [0.0, 0.0, 0.0, 1.0],
                },
                TfTransformWire {
                    parent: "lift".to_string(),
                    child: "gimbal".to_string(),
                    t: [0.0, 0.0, 0.0],
                    q: gimbal_q,
                },
            ],
        }
    }

    fn current_pose_graph(&self) -> PoseGraph {
        PoseGraph {
            nodes: self.pose_nodes.clone(),
            edges: self.pose_edges.clone(),
            gt_path: Vec::new(),
            stats: PoseGraphStats {
                ate_rmse_m: 0.0,
                ate_max_m: 0.0,
                rpe_rmse_m: 0.0,
                loop_closures: 0,
                degeneracy: 0.12,
                map_points: self.voxel_map.len() as u64,
            },
        }
    }

    /// Processes one MCAP message (supporting both Foxglove JSON and ROS 2 CDR channels),
    /// updating internal kinematic, joint, image & voxel state.
    /// Returns `(Option<sensor_scan_points>, Option<(w, h, rgb24)>)`.
    fn ingest_message(
        &mut self,
        msg: &McapMessage,
        bulk_mode: bool,
    ) -> (Option<Vec<[f32; 4]>>, Option<(u32, u32, Vec<u8>)>) {
        let encoding = self
            .rec
            .channel_encoding(msg.channel_id)
            .unwrap_or("json")
            .to_ascii_lowercase();
        if encoding == "cdr" {
            return self.ingest_cdr_message(msg, bulk_mode);
        }

        let Ok(val) = serde_json::from_slice::<Value>(&msg.data) else {
            return (None, None);
        };

        match msg.topic.as_str() {
            "/simplecar/gimbal_attitude" => {
                if let Some(y) = val.get("yaw_deg").and_then(Value::as_f64) {
                    self.gimbal_yaw_deg = y;
                }
                if let Some(p) = val.get("pitch_deg").and_then(Value::as_f64) {
                    self.gimbal_pitch_deg = p;
                }
                if let Some(r) = val.get("roll_deg").and_then(Value::as_f64) {
                    self.gimbal_roll_deg = r;
                }
                let speed = val
                    .get("chassis_speed_mps")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let steer = val
                    .get("chassis_steering_deg")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                self.metrics.speed_mps = speed;
                self.metrics.steering_deg = steer;

                // Dead-reckoning fallback if GPS/INS hasn't moved us yet
                if let Some(prev_ts) = self.last_pose_ts_ns {
                    let dt = msg.log_time_ns.saturating_sub(prev_ts) as f64 * 1e-9;
                    if dt > 0.0 && dt < 2.0 && self.gps_origin.is_none() {
                        let wheelbase = 0.65;
                        self.yaw_rad += (speed / wheelbase) * steer.to_radians().tan() * dt;
                        self.odom_x += speed * self.yaw_rad.cos() * dt;
                        self.odom_y += speed * self.yaw_rad.sin() * dt;
                    }
                }
                self.last_pose_ts_ns = Some(msg.log_time_ns);
                self.tf_count += 1;
                self.maybe_push_pose_node(msg.log_time_ns);
                (None, None)
            }
            "/simplecar/lift_height" => {
                if let Some(mm) = val.get("lift_mm").and_then(Value::as_f64) {
                    self.lift_mm = mm;
                }
                (None, None)
            }
            "/simplecar/ins_oxts" => {
                if let Some(fpd) = val.get("fpd") {
                    let lat = fpd.get("lat_deg").and_then(Value::as_f64);
                    let lon = fpd.get("lon_deg").and_then(Value::as_f64);
                    let alt = fpd.get("alt_m").and_then(Value::as_f64).unwrap_or(0.0);
                    if let (Some(lat), Some(lon)) = (lat, lon) {
                        if lat.abs() > 1e-4 || lon.abs() > 1e-4 {
                            let (lat0, lon0, alt0) =
                                *self.gps_origin.get_or_insert((lat, lon, alt));
                            let m_per_deg_lat = 111_132.92;
                            let m_per_deg_lon = 111_412.84 * lat0.to_radians().cos();
                            self.odom_x = (lon - lon0) * m_per_deg_lon;
                            self.odom_y = (lat - lat0) * m_per_deg_lat;
                            self.odom_z = alt - alt0;
                        }
                    }
                    if let Some(hdg) = fpd.get("heading_deg").and_then(Value::as_f64) {
                        self.yaw_rad = hdg.to_radians();
                    }
                    self.maybe_push_pose_node(msg.log_time_ns);
                }
                (None, None)
            }
            "/tf" => {
                if let Some(arr) = val.get("transforms").and_then(Value::as_array) {
                    for item in arr {
                        let child = item
                            .get("child_frame_id")
                            .and_then(Value::as_str)
                            .unwrap_or("");
                        if child == "base_link" {
                            self.odom_x = item
                                .pointer("/translation/x")
                                .and_then(Value::as_f64)
                                .unwrap_or(self.odom_x);
                            self.odom_y = item
                                .pointer("/translation/y")
                                .and_then(Value::as_f64)
                                .unwrap_or(self.odom_y);
                            self.odom_z = item
                                .pointer("/translation/z")
                                .and_then(Value::as_f64)
                                .unwrap_or(self.odom_z);
                            let q = [
                                item.pointer("/rotation/x")
                                    .and_then(Value::as_f64)
                                    .unwrap_or(0.0),
                                item.pointer("/rotation/y")
                                    .and_then(Value::as_f64)
                                    .unwrap_or(0.0),
                                item.pointer("/rotation/z")
                                    .and_then(Value::as_f64)
                                    .unwrap_or(0.0),
                                item.pointer("/rotation/w")
                                    .and_then(Value::as_f64)
                                    .unwrap_or(1.0),
                            ];
                            let (yaw, _, _) = quat_to_euler_zyx(q);
                            self.yaw_rad = yaw;
                        } else if child == "lift" {
                            if let Some(z) = item.pointer("/translation/z").and_then(Value::as_f64)
                            {
                                self.lift_mm = z * 1000.0;
                            }
                        }
                    }
                }
                self.tf_count += 1;
                self.maybe_push_pose_node(msg.log_time_ns);
                (None, None)
            }
            "/simplecar/lidar/points" | "/lidar/points" => {
                let sensor_pts = if let Some(bin_rel) = val.get("bin_file").and_then(Value::as_str)
                {
                    self.rec
                        .session_dir()
                        .and_then(|dir| read_kitti_lidar_bin(&dir.join(bin_rel)).ok())
                } else {
                    decode_foxglove_pointcloud_json(&val)
                };

                if let Some(pts) = sensor_pts {
                    self.scan_count += 1;
                    let base_tf = self.current_base_tf();
                    let lift_z = (self.lift_mm * 0.001) as f32 + 0.85;
                    let world_pts: Vec<[f32; 4]> = pts
                        .iter()
                        .map(|p| {
                            let w = base_tf.transform_point([p[0], p[1], p[2] + lift_z]);
                            [w[0], w[1], w[2], p[3]]
                        })
                        .collect();
                    if bulk_mode {
                        self.voxel_map.insert_points_bulk(&world_pts);
                    } else {
                        self.voxel_map.insert_points(&world_pts);
                    }
                    return (Some(pts), None);
                }
                (None, None)
            }
            "/simplecar/camera/image_00" | "/camera/image" => {
                let cam = if let Some(ppm_rel) = val.get("ppm_file").and_then(Value::as_str) {
                    if bulk_mode {
                        // Defer loading heavy PPM until the last visible frame when seeking!
                        None
                    } else {
                        self.rec
                            .session_dir()
                            .and_then(|dir| read_ppm_p6(&dir.join(ppm_rel)).ok())
                    }
                } else {
                    decode_foxglove_raw_image_json(&val)
                };
                if cam.is_some() {
                    self.cam_count += 1;
                }
                (None, cam)
            }
            _ => (None, None),
        }
    }

    fn ingest_cdr_message(
        &mut self,
        msg: &McapMessage,
        bulk_mode: bool,
    ) -> (Option<Vec<[f32; 4]>>, Option<(u32, u32, Vec<u8>)>) {
        let schema = self
            .rec
            .schema_name_for_channel(msg.channel_id)
            .unwrap_or("");
        let topic = msg.topic.as_str();

        if schema == "sensor_msgs/msg/PointCloud2" || topic.contains("point") || topic.contains("lidar") {
            if let Ok(pts) = decode_pointcloud2_cdr(&msg.data) {
                self.scan_count += 1;
                let base_tf = self.current_base_tf();
                let lift_z = (self.lift_mm * 0.001) as f32 + 0.85;
                let world_pts: Vec<[f32; 4]> = pts
                    .iter()
                    .map(|p| {
                        let w = base_tf.transform_point([p[0], p[1], p[2] + lift_z]);
                        [w[0], w[1], w[2], p[3]]
                    })
                    .collect();
                if bulk_mode {
                    self.voxel_map.insert_points_bulk(&world_pts);
                } else {
                    self.voxel_map.insert_points(&world_pts);
                }
                return (Some(pts), None);
            }
        } else if schema == "sensor_msgs/msg/LaserScan" || topic.contains("scan") {
            if let Ok(pts) = decode_laserscan_cdr(&msg.data) {
                self.scan_count += 1;
                let base_tf = self.current_base_tf();
                let world_pts: Vec<[f32; 4]> = pts
                    .iter()
                    .map(|p| {
                        let w = base_tf.transform_point([p[0], p[1], p[2] + 0.35]);
                        [w[0], w[1], w[2], p[3]]
                    })
                    .collect();
                if bulk_mode {
                    self.voxel_map.insert_points_bulk(&world_pts);
                } else {
                    self.voxel_map.insert_points(&world_pts);
                }
                return (Some(pts), None);
            }
        } else if schema == "tf2_msgs/msg/TFMessage" || topic == "/tf" || topic == "/tf_static" {
            if let Ok(tf) = decode_tf_message_cdr(&msg.data) {
                for item in &tf.transforms {
                    if item.child == "base_link" {
                        self.odom_x = item.t[0];
                        self.odom_y = item.t[1];
                        self.odom_z = item.t[2];
                        let (yaw, _, _) = quat_to_euler_zyx(item.q);
                        self.yaw_rad = yaw;
                    } else if item.child == "lift" {
                        self.lift_mm = item.t[2] * 1000.0;
                    }
                }
                self.tf_count += 1;
                self.maybe_push_pose_node(msg.log_time_ns);
            }
        } else if schema == "nav_msgs/msg/Odometry" || topic.contains("odom") {
            if let Ok((x, y, z, yaw, vx, _vy, wz)) = decode_odometry_cdr(&msg.data) {
                self.odom_x = x;
                self.odom_y = y;
                self.odom_z = z;
                self.yaw_rad = yaw;
                self.metrics.speed_mps = vx;
                self.metrics.steering_deg = wz.to_degrees().clamp(-32.0, 32.0);
                self.tf_count += 1;
                self.maybe_push_pose_node(msg.log_time_ns);
            }
        } else if schema == "sensor_msgs/msg/JointState" || topic.contains("joint") {
            if let Ok(js) = decode_joint_state_cdr(&msg.data) {
                self.latest_joint_states = Some(js);
            }
        } else if schema == "sensor_msgs/msg/CompressedImage" || topic.contains("compressed") {
            if let Ok((_fmt, bytes)) = decode_compressed_image_cdr(&msg.data) {
                self.cam_count += 1;
                self.latest_compressed_img = Some((msg.log_time_ns, bytes));
            }
        }
        (None, None)
    }

    fn maybe_push_pose_node(&mut self, ts_ns: u64) {
        let should_add = self.pose_nodes.last().map_or(true, |last| {
            let dx = self.odom_x - last.x;
            let dy = self.odom_y - last.y;
            let dt = ts_ns.saturating_sub(last.ts_ns);
            (dx * dx + dy * dy).sqrt() >= 0.25 || dt >= 500_000_000
        });
        if should_add {
            let id = self.pose_nodes.len() as u32;
            self.pose_nodes.push(PoseGraphNode {
                id,
                ts_ns,
                x: self.odom_x,
                y: self.odom_y,
                z: self.odom_z,
                yaw: self.yaw_rad,
                cov: [0.05, 0.05, 0.02],
                ate_m: 0.0,
            });
            if id > 0 {
                self.pose_edges.push(PoseGraphEdge {
                    from: id - 1,
                    to: id,
                    kind: "odom".to_string(),
                    residual: 0.012,
                });
            }
        }
    }
}

impl DataSourceAdapter for McapReplayAdapter {
    fn id(&self) -> &str {
        "mcap_replay"
    }

    fn mode(&self) -> &str {
        "replay"
    }

    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        if self.needs_initial_emit {
            self.needs_initial_emit = false;
            return self.seek_to(self.rec.start_ns);
        }
        if !self.playing || self.rec.messages.is_empty() {
            return Vec::new();
        }

        let adv_ns = (dt_sec.max(0.0) * self.speed * 1_000_000_000.0) as u64;
        let next_cursor = self.cursor_ns.saturating_add(adv_ns);
        if next_cursor > self.rec.end_ns {
            // Loop cleanly to start of recording
            return self.seek_to(self.rec.start_ns);
        }
        self.cursor_ns = next_cursor;

        let mut latest_scan: Option<(u64, Vec<[f32; 4]>)> = None;
        let mut latest_cam: Option<(u64, u32, u32, Vec<u8>)> = None;
        let mut processed = 0usize;

        while self.next_msg_idx < self.rec.messages.len() {
            let msg_ts = self.rec.messages[self.next_msg_idx].log_time_ns;
            if msg_ts > self.cursor_ns {
                break;
            }
            let msg = self.rec.messages[self.next_msg_idx].clone();
            self.next_msg_idx += 1;
            processed += 1;
            let (scan_opt, cam_opt) = self.ingest_message(&msg, false);
            if let Some(pts) = scan_opt {
                latest_scan = Some((msg.log_time_ns, pts));
            }
            if let Some((w, h, rgb)) = cam_opt {
                latest_cam = Some((msg.log_time_ns, w, h, rgb));
            }
        }

        let mut events = Vec::new();
        let dirty_voxels = self.voxel_map.take_dirty();
        if !dirty_voxels.is_empty() {
            events.push(AdapterEvent::VoxelChunkDelta {
                timestamp_ns: self.cursor_ns,
                reset_map: false,
                voxel_size_mm: self.voxel_map.voxel_size_mm(),
                points: dirty_voxels,
            });
        }
        if processed > 0 {
            events.push(AdapterEvent::TfBatch {
                timestamp_ns: self.cursor_ns,
                payload: self.current_tf_batch(),
            });
            if let Some((ts, pts)) = latest_scan {
                events.push(AdapterEvent::LiveScanPoints {
                    timestamp_ns: ts,
                    frame_mode: 1,
                    points: pts,
                });
            }
            events.push(AdapterEvent::PoseGraph {
                timestamp_ns: self.cursor_ns,
                payload: self.current_pose_graph(),
            });
            if let Some((ts, w, h, rgb)) = latest_cam {
                self.cam_seq = self.cam_seq.wrapping_add(1);
                events.push(AdapterEvent::CameraRgb24 {
                    timestamp_ns: ts,
                    width: w,
                    height: h,
                    frame_seq: self.cam_seq,
                    rgb24: rgb,
                });
            }
            if let Some((ts, jpeg)) = self.latest_compressed_img.take() {
                self.cam_seq = self.cam_seq.wrapping_add(1);
                events.push(AdapterEvent::CompressedVideoFrame {
                    timestamp_ns: ts,
                    cam_id: 0,
                    codec: VIDEO_CODEC_JPEG,
                    raw_kb: 225,
                    width: 320,
                    height: 240,
                    frame_seq: self.cam_seq,
                    data: jpeg,
                });
            }
            if let Some(js) = self.latest_joint_states.clone() {
                events.push(AdapterEvent::JointStates {
                    timestamp_ns: self.cursor_ns,
                    payload: js,
                });
            }
        }
        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: self.cursor_ns,
            payload: self.telemetry(),
        });
        events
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
                self.needs_initial_emit = false;
                self.seek_to(cursor_ns)
            }
            TimelineCommand::StepForward => {
                self.playing = false;
                self.needs_initial_emit = false;
                let step = 100_000_000u64; // 100ms
                self.seek_to(self.cursor_ns.saturating_add(step))
            }
            TimelineCommand::StepBackward => {
                self.playing = false;
                self.needs_initial_emit = false;
                let step = 100_000_000u64;
                self.seek_to(self.cursor_ns.saturating_sub(step))
            }
            TimelineCommand::Reset => {
                self.needs_initial_emit = false;
                self.seek_to(self.rec.start_ns)
            }
        }
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        let mut metrics = self.metrics.clone();
        metrics.map_voxels = self.voxel_map.len() as u64;
        metrics.odom_x = self.odom_x;
        metrics.odom_y = self.odom_y;
        metrics.odom_z = self.odom_z;
        metrics.yaw_deg = self.yaw_rad.to_degrees();
        metrics.lift_mm = self.lift_mm;
        metrics.gimbal_yaw = self.gimbal_yaw_deg;
        metrics.gimbal_pitch = self.gimbal_pitch_deg;
        metrics.gimbal_roll = self.gimbal_roll_deg;

        let mut entities = default_entities();
        for e in &mut entities {
            match e.path.as_str() {
                "/map/voxels" => e.count = self.voxel_map.len() as u64,
                "/lidar/scan" => e.count = self.scan_count,
                "/camera/rgb" => e.count = self.cam_count,
                "/slam/pose_graph" => e.count = self.pose_nodes.len() as u64,
                "/tf" => e.count = self.tf_count,
                _ => {}
            }
        }

        TelemetryTimelinePayload {
            source_id: "mcap_replay".to_string(),
            mode: "replay".to_string(),
            playing: self.playing,
            speed: self.speed,
            cursor_ns: self.cursor_ns,
            start_ns: self.rec.start_ns,
            end_ns: self.rec.end_ns,
            marks: self.marks.clone(),
            metrics,
            entities,
        }
    }

    fn current_mcap_recording(&self) -> Option<&McapRecording> {
        Some(&self.rec)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rs_core::mcap_reader::discover_mcap_files;

    #[test]
    fn replays_and_seeks_real_simplecar_mcap() {
        let dir = Path::new("/Users/juanwang/code/project_python/graduate/simplecar-rs/recordings");
        if !dir.is_dir() {
            return;
        }
        let files = discover_mcap_files(dir);
        if let Some(first) = files.first() {
            let mut adapter = McapReplayAdapter::from_file(&first.path).expect("load mcap");
            let init = adapter.tick(0.05);
            assert!(!init.is_empty());
            let mid = adapter.recording().start_ns
                + (adapter.recording().end_ns - adapter.recording().start_ns) / 2;
            let seek_ev = adapter.apply_timeline(TimelineCommand::Seek { cursor_ns: mid });
            assert!(!seek_ev.is_empty());
            let tel = adapter.telemetry();
            assert_eq!(tel.source_id, "mcap_replay");
            assert!(tel.cursor_ns >= tel.start_ns && tel.cursor_ns <= tel.end_ns);
        }
    }
}
