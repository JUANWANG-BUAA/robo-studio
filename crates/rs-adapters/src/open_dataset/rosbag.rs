//! ROS 1 `.bag` v2.0 dataset playback & telemetry for `open_dataset`.

use serde_json::{json, Value};

use rs_core::dataset::OpenDatasetSummary;
use rs_core::rosbag1::{
    decode_ros1_laserscan, decode_ros1_msg_dynamic, decode_ros1_odometry, Ros1Bag,
};
use rs_core::slam::{PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::tf::quat_to_euler_zyx;
use rs_core::wire::{
    default_entities, StudioMetrics, TelemetryTimelinePayload, TfBatchPayload, TfTransformWire,
};

use crate::traits::{AdapterEvent, TimelineCommand};

pub(super) struct Ros1BagStep {
    pub ts_ns: u64,
    pub position: [f64; 3],
    pub orientation: [f64; 4],
    pub yaw_rad: f64,
    pub vx: f64,
    pub wz: f64,
    pub scan_points: Vec<[f32; 4]>,
    pub custom_events: Vec<(String, String, Value, Vec<(String, f64)>)>,
}

pub(super) struct Ros1BagDataset {
    pub name: String,
    pub message_count: usize,
    pub topic_count: usize,
    pub all_points: Vec<[f32; 4]>,
    pub steps: Vec<Ros1BagStep>,
    pub needs_map_reset: bool,
    pub emitted_initial_map: bool,
    pub playing: bool,
    pub speed: f64,
    pub cursor_ns: u64,
    pub start_ns: u64,
    pub end_ns: u64,
    pub scan_count: u64,
    pub tf_count: u64,
}

impl Ros1BagDataset {
    pub(super) fn from_ros1_bag(name: String, bag: Ros1Bag) -> (Self, Value) {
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

        let rb = Self {
            name,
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

        (rb, parse_info)
    }

    pub(super) fn build_summary(&self, size_bytes: u64) -> OpenDatasetSummary {
        OpenDatasetSummary {
            id: format!("upload_{}", self.name.to_ascii_lowercase().replace('.', "_")),
            name: self.name.clone(),
            format: "rosbag_v2".to_string(),
            category: "rosbag1".to_string(),
            path: format!("uploaded://{}", self.name),
            gt_path: None,
            size_bytes,
            summary_text: format!(
                "{} msgs, {} topics (ROS 1 .bag v2.0)",
                self.message_count, self.topic_count
            ),
            points_or_frames: self.message_count,
        }
    }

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
        self.tf_count += 1;
        events.push(AdapterEvent::TfBatch {
            timestamp_ns: ts,
            payload: TfBatchPayload {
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
            },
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

    pub(super) fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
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

    fn telemetry_event(&self) -> AdapterEvent {
        AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: self.cursor_ns,
            payload: self.telemetry(),
        }
    }

    pub(super) fn telemetry(&self) -> TelemetryTimelinePayload {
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
