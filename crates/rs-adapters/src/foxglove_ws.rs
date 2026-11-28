//! Pure-std RFC 6455 Foxglove WebSocket v1 client adapter (`foxglove.websocket.v1`).
//!
//! Connects to `ws://127.0.0.1:8765`, subscribes to `/tf`, `/lidar/points`, `/camera/image`,
//! and `/gps/fix`, accumulates live LiDAR scans into a `VoxelHashMap`, and emits `AdapterEvent`s.

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde_json::Value;

use rs_core::cdr::{
    decode_compressed_image_cdr, decode_joint_state_cdr, decode_laserscan_cdr, decode_odometry_cdr,
    decode_pointcloud2_cdr, decode_tf_message_cdr,
};
use rs_core::mcap_reader::{decode_foxglove_pointcloud_json, decode_foxglove_raw_image_json};
use rs_core::slam::{PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::tf::{quat_to_euler_zyx, TfTree, TransformSe3};
use rs_core::voxel::VoxelHashMap;
use rs_core::wire::{
    default_entities, TelemetryTimelinePayload, TfBatchPayload, TfTransformWire, VIDEO_CODEC_JPEG,
};
use rs_core::ws_codec::{
    compute_websocket_accept, read_ws_frame, write_ws_masked_frame, WS_OP_BINARY, WS_OP_CLOSE,
    WS_OP_PING, WS_OP_PONG, WS_OP_TEXT,
};

use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

const FOXGLOVE_SUBPROTOCOL: &str = "foxglove.sdk.v1, foxglove.websocket.v1";
const MAX_WS_FRAME_BYTES: usize = 8 * 1024 * 1024;

#[derive(Debug)]
struct SharedState {
    queue: Mutex<Vec<AdapterEvent>>,
    telemetry: Mutex<TelemetryTimelinePayload>,
    connected: AtomicBool,
    shutdown: AtomicBool,
}

/// Live Foxglove WebSocket v1 client adapter.
pub struct FoxgloveWsAdapter {
    url: String,
    shared: Arc<SharedState>,
    worker: Option<JoinHandle<()>>,
}

impl FoxgloveWsAdapter {
    pub fn new(url: impl Into<String>) -> Self {
        let url_str = url.into();
        let mut telemetry = TelemetryTimelinePayload::default();
        telemetry.source_id = "foxglove_ws".to_string();
        telemetry.mode = "live".to_string();
        telemetry.playing = true;
        telemetry.speed = 1.0;
        telemetry.entities = default_entities();

        let shared = Arc::new(SharedState {
            queue: Mutex::new(Vec::new()),
            telemetry: Mutex::new(telemetry),
            connected: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
        });

        let st = Arc::clone(&shared);
        let target_url = url_str.clone();
        let worker = thread::Builder::new()
            .name("rs-foxglove-client".to_string())
            .spawn(move || client_loop(&target_url, st))
            .ok();

        Self {
            url: url_str,
            shared,
            worker,
        }
    }

    pub fn url(&self) -> &str {
        &self.url
    }

    pub fn is_connected(&self) -> bool {
        self.shared.connected.load(Ordering::Acquire)
    }
}

impl Drop for FoxgloveWsAdapter {
    fn drop(&mut self) {
        self.shared.shutdown.store(true, Ordering::SeqCst);
        if let Some(jh) = self.worker.take() {
            let _ = jh.join();
        }
    }
}

impl DataSourceAdapter for FoxgloveWsAdapter {
    fn id(&self) -> &str {
        "foxglove_ws"
    }

    fn mode(&self) -> &str {
        "live"
    }

    fn tick(&mut self, _dt_sec: f64) -> Vec<AdapterEvent> {
        let mut q = self.shared.queue.lock().unwrap();
        let mut out = std::mem::take(&mut *q);
        if out.is_empty() {
            let tel = self.shared.telemetry.lock().unwrap().clone();
            out.push(AdapterEvent::TelemetryAndTimeline {
                timestamp_ns: tel.cursor_ns,
                payload: tel,
            });
        }
        out
    }

    fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent> {
        let mut tel = self.shared.telemetry.lock().unwrap();
        match cmd {
            TimelineCommand::Play => tel.playing = true,
            TimelineCommand::Pause => tel.playing = false,
            TimelineCommand::Toggle => tel.playing = !tel.playing,
            TimelineCommand::Reset => {
                let mut q = self.shared.queue.lock().unwrap();
                q.push(AdapterEvent::VoxelChunkDelta {
                    timestamp_ns: tel.cursor_ns,
                    reset_map: true,
                    voxel_size_mm: 120,
                    points: Vec::new(),
                });
            }
            _ => {}
        }
        vec![AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: tel.cursor_ns,
            payload: tel.clone(),
        }]
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        self.shared.telemetry.lock().unwrap().clone()
    }
}

fn parse_ws_url(url: &str) -> Result<(String, String), String> {
    let stripped = url
        .trim()
        .strip_prefix("ws://")
        .ok_or_else(|| format!("expected ws:// URL, got: {url}"))?;
    if let Some((hp, path)) = stripped.split_once('/') {
        Ok((hp.to_string(), format!("/{path}")))
    } else {
        Ok((stripped.to_string(), "/".to_string()))
    }
}

fn client_loop(url: &str, shared: Arc<SharedState>) {
    let mut voxel_map = VoxelHashMap::new(0.12);
    let mut tf_tree = TfTree::new();
    let mut pose_nodes: Vec<PoseGraphNode> = Vec::new();
    let mut pose_edges: Vec<PoseGraphEdge> = Vec::new();
    let mut cam_seq: u32 = 0;

    while !shared.shutdown.load(Ordering::Acquire) {
        let Ok((host_port, path)) = parse_ws_url(url) else {
            thread::sleep(Duration::from_secs(1));
            continue;
        };
        let Ok(mut stream) = TcpStream::connect(&host_port) else {
            shared.connected.store(false, Ordering::Release);
            thread::sleep(Duration::from_millis(500));
            continue;
        };
        let _ = stream.set_nodelay(true);
        let _ = stream.set_read_timeout(Some(Duration::from_millis(120)));
        let _ = stream.set_write_timeout(Some(Duration::from_millis(250)));

        // RFC 6455 §4.1 requires a base64-encoded 16-byte nonce (24 chars ending with "==")
        let key = "Um9ib1N0dWRpb0ZveEd2MQ=="; // 16 bytes: "RoboStudioFoxGv1"
        let expected_accept = compute_websocket_accept(key);
        let handshake = format!(
            "GET {path} HTTP/1.1\r\n\
             Host: {host_port}\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Key: {key}\r\n\
             Sec-WebSocket-Version: 13\r\n\
             Sec-WebSocket-Protocol: {FOXGLOVE_SUBPROTOCOL}\r\n\r\n"
        );
        if stream.write_all(handshake.as_bytes()).is_err() || stream.flush().is_err() {
            thread::sleep(Duration::from_millis(500));
            continue;
        }

        if !read_upgrade_response(&mut stream, &expected_accept) {
            thread::sleep(Duration::from_millis(500));
            continue;
        }

        shared.connected.store(true, Ordering::Release);
        // sub_id -> (topic, encoding, schema_name)
        let mut sub_to_channel: HashMap<u32, (String, String, String)> = HashMap::new();
        let mut next_sub_id: u32 = 1;
        let mut mask_counter: u32 = 0x51A3_9B01;

        while !shared.shutdown.load(Ordering::Acquire) {
            match read_ws_frame(&mut stream, MAX_WS_FRAME_BYTES) {
                Ok(None) => continue,
                Ok(Some(frame)) => match frame.opcode {
                    WS_OP_TEXT => {
                        if let Ok(val) = serde_json::from_slice::<Value>(&frame.payload) {
                            if val.get("op").and_then(Value::as_str) == Some("advertise") {
                                if let Some(channels) =
                                    val.get("channels").and_then(Value::as_array)
                                {
                                    let mut subs = Vec::new();
                                    for ch in channels {
                                        let Some(ch_id) = ch.get("id").and_then(Value::as_u64)
                                        else {
                                            continue;
                                        };
                                        let Some(topic) = ch.get("topic").and_then(Value::as_str)
                                        else {
                                            continue;
                                        };
                                        let encoding = ch
                                            .get("encoding")
                                            .and_then(Value::as_str)
                                            .unwrap_or("json")
                                            .to_string();
                                        let schema_name = ch
                                            .get("schemaName")
                                            .and_then(Value::as_str)
                                            .unwrap_or("")
                                            .to_string();
                                        let matches_topic = matches!(
                                            topic,
                                            "/tf"
                                                | "/lidar/points"
                                                | "/scan"
                                                | "/odom"
                                                | "/joint_states"
                                                | "/camera/image"
                                                | "/gps/fix"
                                        );
                                        let matches_ros_cdr = encoding.eq_ignore_ascii_case("cdr")
                                            && (schema_name.ends_with("PointCloud2")
                                                || schema_name.ends_with("LaserScan")
                                                || schema_name.ends_with("Odometry")
                                                || schema_name.ends_with("TFMessage")
                                                || schema_name.ends_with("JointState")
                                                || schema_name.ends_with("CompressedImage"));
                                        if matches_topic || matches_ros_cdr {
                                            let sub_id = next_sub_id;
                                            next_sub_id += 1;
                                            sub_to_channel.insert(
                                                sub_id,
                                                (topic.to_string(), encoding, schema_name),
                                            );
                                            subs.push(serde_json::json!({
                                                "id": sub_id,
                                                "channelId": ch_id,
                                            }));
                                        }
                                    }
                                    if !subs.is_empty() {
                                        let msg = serde_json::json!({
                                            "op": "subscribe",
                                            "subscriptions": subs,
                                        });
                                        if let Ok(bytes) = serde_json::to_vec(&msg) {
                                            mask_counter = mask_counter.wrapping_add(0x0101_0101);
                                            let _ = write_ws_masked_frame(
                                                &mut stream,
                                                WS_OP_TEXT,
                                                &bytes,
                                                mask_counter.to_le_bytes(),
                                            );
                                        }
                                    }
                                }
                            }
                        }
                    }
                    WS_OP_BINARY => {
                        if frame.payload.len() >= 13 && frame.payload[0] == 0x01 {
                            let sub_id = u32::from_le_bytes([
                                frame.payload[1],
                                frame.payload[2],
                                frame.payload[3],
                                frame.payload[4],
                            ]);
                            let ts_ns = u64::from_le_bytes([
                                frame.payload[5],
                                frame.payload[6],
                                frame.payload[7],
                                frame.payload[8],
                                frame.payload[9],
                                frame.payload[10],
                                frame.payload[11],
                                frame.payload[12],
                            ]);
                            let body = &frame.payload[13..];
                            if let Some((topic, encoding, schema_name)) =
                                sub_to_channel.get(&sub_id)
                            {
                                if encoding.eq_ignore_ascii_case("cdr") {
                                    handle_foxglove_cdr_message(
                                        topic,
                                        schema_name,
                                        ts_ns,
                                        body,
                                        &mut voxel_map,
                                        &mut tf_tree,
                                        &mut pose_nodes,
                                        &mut pose_edges,
                                        &mut cam_seq,
                                        &shared,
                                    );
                                } else {
                                    handle_foxglove_message(
                                        topic,
                                        ts_ns,
                                        body,
                                        &mut voxel_map,
                                        &mut tf_tree,
                                        &mut pose_nodes,
                                        &mut pose_edges,
                                        &mut cam_seq,
                                        &shared,
                                    );
                                }
                            }
                        }
                    }
                    WS_OP_PING => {
                        mask_counter = mask_counter.wrapping_add(1);
                        let _ = write_ws_masked_frame(
                            &mut stream,
                            WS_OP_PONG,
                            &frame.payload,
                            mask_counter.to_le_bytes(),
                        );
                    }
                    WS_OP_CLOSE => break,
                    _ => {}
                },
                Err(_) => break,
            }
        }

        shared.connected.store(false, Ordering::Release);
        thread::sleep(Duration::from_millis(400));
    }
}

fn read_upgrade_response(stream: &mut TcpStream, expected_accept: &str) -> bool {
    let mut buf = Vec::with_capacity(512);
    let mut one = [0u8; 1];
    let mut timeouts = 0usize;
    while buf.len() < 8192 {
        match stream.read(&mut one) {
            Ok(0) => return false,
            Ok(_) => {
                buf.push(one[0]);
                if buf.ends_with(b"\r\n\r\n") {
                    let hdr = String::from_utf8_lossy(&buf[..buf.len() - 4]);
                    let has_101 = hdr.lines().next().is_some_and(|l| l.contains("101"));
                    let has_accept = hdr.lines().any(|l| {
                        if let Some((k, v)) = l.split_once(':') {
                            k.trim().eq_ignore_ascii_case("sec-websocket-accept")
                                && v.trim() == expected_accept
                        } else {
                            false
                        }
                    });
                    return has_101 && has_accept;
                }
            }
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                timeouts += 1;
                if timeouts > 20 {
                    return false;
                }
            }
            Err(_) => return false,
        }
    }
    false
}

#[allow(clippy::too_many_arguments)]
fn handle_foxglove_cdr_message(
    topic: &str,
    schema_name: &str,
    ts_ns: u64,
    body: &[u8],
    voxel_map: &mut VoxelHashMap,
    tf_tree: &mut TfTree,
    pose_nodes: &mut Vec<PoseGraphNode>,
    pose_edges: &mut Vec<PoseGraphEdge>,
    cam_seq: &mut u32,
    shared: &Arc<SharedState>,
) {
    let now_ns = if ts_ns > 0 {
        ts_ns
    } else {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos() as u64
    };
    let mut events = Vec::new();

    if schema_name.ends_with("PointCloud2") || topic == "/lidar/points" {
        if let Ok(points) = decode_pointcloud2_cdr(body) {
            let t_world_base = tf_tree
                .lookup("map", "base_link")
                .or_else(|| tf_tree.lookup("world", "base_link"))
                .unwrap_or_else(TransformSe3::identity);
            let world_pts: Vec<[f32; 4]> = points
                .iter()
                .map(|p| {
                    let w = t_world_base.transform_point([p[0], p[1], p[2]]);
                    [w[0], w[1], w[2], p[3]]
                })
                .collect();
            let delta = voxel_map.insert_points(&world_pts);
            if !delta.is_empty() {
                events.push(AdapterEvent::VoxelChunkDelta {
                    timestamp_ns: now_ns,
                    reset_map: false,
                    voxel_size_mm: voxel_map.voxel_size_mm(),
                    points: delta,
                });
            }
            events.push(AdapterEvent::LiveScanPoints {
                timestamp_ns: now_ns,
                frame_mode: 1,
                points,
            });
            let mut tel = shared.telemetry.lock().unwrap();
            tel.cursor_ns = now_ns;
            tel.metrics.map_voxels = voxel_map.len() as u64;
            if let Some(e) = tel.entities.iter_mut().find(|e| e.path == "/map/voxels") {
                e.count = voxel_map.len() as u64;
            }
            if let Some(e) = tel.entities.iter_mut().find(|e| e.path == "/lidar/scan") {
                e.count += 1;
            }
        }
    } else if schema_name.ends_with("LaserScan") || topic == "/scan" {
        if let Ok(points) = decode_laserscan_cdr(body) {
            if !points.is_empty() {
                events.push(AdapterEvent::LiveScanPoints {
                    timestamp_ns: now_ns,
                    frame_mode: 1,
                    points,
                });
            }
        }
    } else if schema_name.ends_with("Odometry") || topic == "/odom" {
        if let Ok((x, y, z, qx, qy, qz, qw)) = decode_odometry_cdr(body) {
            let (_, _, yaw) = quat_to_euler_zyx([qx, qy, qz, qw]);
            let id = pose_nodes.len() as u32;
            pose_nodes.push(PoseGraphNode {
                id,
                ts_ns: now_ns,
                x,
                y,
                z,
                yaw,
                cov: [0.05, 0.05, 0.02],
                ate_m: 0.0,
            });
            if id > 0 {
                pose_edges.push(PoseGraphEdge {
                    from: id - 1,
                    to: id,
                    kind: "odom".to_string(),
                    residual: 0.01,
                });
            }
            if pose_nodes.len() > 250 {
                pose_nodes.remove(0);
            }
            events.push(AdapterEvent::PoseGraph {
                timestamp_ns: now_ns,
                payload: PoseGraph {
                    nodes: pose_nodes.clone(),
                    edges: pose_edges.clone(),
                    gt_path: Vec::new(),
                    stats: PoseGraphStats {
                        map_points: voxel_map.len() as u64,
                        ..PoseGraphStats::default()
                    },
                },
            });
            let mut tel = shared.telemetry.lock().unwrap();
            tel.cursor_ns = now_ns;
            tel.metrics.odom_x = x;
            tel.metrics.odom_y = y;
            tel.metrics.odom_z = z;
            tel.metrics.yaw_deg = yaw.to_degrees();
        }
    } else if schema_name.ends_with("TFMessage") || topic == "/tf" {
        if let Ok(tf_batch) = decode_tf_message_cdr(body) {
            for tr in &tf_batch.transforms {
                let se3 = TransformSe3 {
                    translation: tr.t,
                    quat_xyzw: tr.q,
                };
                tf_tree.set_transform(tr.parent.clone(), tr.child.clone(), se3);
            }
            if !tf_batch.transforms.is_empty() {
                events.push(AdapterEvent::TfBatch {
                    timestamp_ns: now_ns,
                    payload: tf_batch,
                });
            }
        }
    } else if schema_name.ends_with("JointState") || topic == "/joint_states" {
        if let Ok(js) = decode_joint_state_cdr(body) {
            events.push(AdapterEvent::JointStates {
                timestamp_ns: now_ns,
                payload: js,
            });
        }
    } else if schema_name.ends_with("CompressedImage") {
        if let Ok((_fmt, img_bytes)) = decode_compressed_image_cdr(body) {
            *cam_seq = cam_seq.wrapping_add(1);
            events.push(AdapterEvent::CompressedVideoFrame {
                timestamp_ns: now_ns,
                cam_id: 0,
                codec: VIDEO_CODEC_JPEG,
                raw_kb: 180,
                width: 320,
                height: 240,
                frame_seq: *cam_seq,
                data: img_bytes,
            });
        }
    }

    if !events.is_empty() {
        if let Ok(mut q) = shared.queue.lock() {
            q.extend(events);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn handle_foxglove_message(
    topic: &str,
    ts_ns: u64,
    body: &[u8],
    voxel_map: &mut VoxelHashMap,
    tf_tree: &mut TfTree,
    pose_nodes: &mut Vec<PoseGraphNode>,
    pose_edges: &mut Vec<PoseGraphEdge>,
    cam_seq: &mut u32,
    shared: &Arc<SharedState>,
) {
    let Ok(val) = serde_json::from_slice::<Value>(body) else {
        return;
    };
    let mut events = Vec::new();
    let now_ns = if ts_ns > 0 {
        ts_ns
    } else {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos() as u64
    };

    match topic {
        "/tf" => {
            if let Some(arr) = val.get("transforms").and_then(Value::as_array) {
                let mut wire_tfs = Vec::with_capacity(arr.len());
                for item in arr {
                    let parent = item
                        .get("parent_frame_id")
                        .and_then(Value::as_str)
                        .unwrap_or("world")
                        .to_string();
                    let child = item
                        .get("child_frame_id")
                        .and_then(Value::as_str)
                        .unwrap_or("base_link")
                        .to_string();
                    let tx = item
                        .pointer("/translation/x")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    let ty = item
                        .pointer("/translation/y")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    let tz = item
                        .pointer("/translation/z")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    let qx = item
                        .pointer("/rotation/x")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    let qy = item
                        .pointer("/rotation/y")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    let qz = item
                        .pointer("/rotation/z")
                        .and_then(Value::as_f64)
                        .unwrap_or(0.0);
                    let qw = item
                        .pointer("/rotation/w")
                        .and_then(Value::as_f64)
                        .unwrap_or(1.0);
                    let se3 = TransformSe3 {
                        translation: [tx, ty, tz],
                        quat_xyzw: [qx, qy, qz, qw],
                    };
                    tf_tree.set_transform(parent.clone(), child.clone(), se3);
                    wire_tfs.push(TfTransformWire {
                        parent,
                        child,
                        t: [tx, ty, tz],
                        q: [qx, qy, qz, qw],
                    });
                }

                // Append keyframe when robot moves >= 0.4m
                if let Some(base) = tf_tree.lookup("world", "base_link") {
                    let (yaw, _, _) = quat_to_euler_zyx(base.quat_xyzw);
                    let mut tel = shared.telemetry.lock().unwrap();
                    tel.cursor_ns = now_ns;
                    if tel.start_ns == 0 {
                        tel.start_ns = now_ns;
                    }
                    tel.end_ns = now_ns;
                    tel.metrics.odom_x = base.translation[0];
                    tel.metrics.odom_y = base.translation[1];
                    tel.metrics.odom_z = base.translation[2];
                    tel.metrics.yaw_deg = yaw.to_degrees();
                    if let Some(lift) = tf_tree.lookup("base_link", "lift") {
                        tel.metrics.lift_mm = lift.translation[2] * 1000.0;
                    }
                    if let Some(gimbal) = tf_tree.lookup("lift", "gimbal") {
                        let (gy, gp, gr) = quat_to_euler_zyx(gimbal.quat_xyzw);
                        tel.metrics.gimbal_yaw = gy.to_degrees();
                        tel.metrics.gimbal_pitch = gp.to_degrees();
                        tel.metrics.gimbal_roll = gr.to_degrees();
                    }

                    let should_add = pose_nodes.last().map_or(true, |last| {
                        let dx = base.translation[0] - last.x;
                        let dy = base.translation[1] - last.y;
                        (dx * dx + dy * dy).sqrt() >= 0.4
                    });
                    if should_add {
                        let id = pose_nodes.len() as u32;
                        pose_nodes.push(PoseGraphNode {
                            id,
                            ts_ns: now_ns,
                            x: base.translation[0],
                            y: base.translation[1],
                            z: base.translation[2],
                            yaw,
                            cov: [0.06, 0.06, 0.03],
                            ate_m: 0.0,
                        });
                        if id > 0 {
                            pose_edges.push(PoseGraphEdge {
                                from: id - 1,
                                to: id,
                                kind: "odom".to_string(),
                                residual: 0.015,
                            });
                        }
                        if pose_nodes.len() > 250 {
                            pose_nodes.remove(0);
                        }
                        events.push(AdapterEvent::PoseGraph {
                            timestamp_ns: now_ns,
                            payload: PoseGraph {
                                nodes: pose_nodes.clone(),
                                edges: pose_edges.clone(),
                                gt_path: Vec::new(),
                                stats: PoseGraphStats {
                                    map_points: voxel_map.len() as u64,
                                    ..PoseGraphStats::default()
                                },
                            },
                        });
                    }
                }

                events.push(AdapterEvent::TfBatch {
                    timestamp_ns: now_ns,
                    payload: TfBatchPayload {
                        transforms: wire_tfs,
                    },
                });
            }
        }
        "/lidar/points" => {
            if let Some(sensor_pts) = decode_foxglove_pointcloud_json(&val) {
                let t_world_base = tf_tree
                    .lookup("world", "base_link")
                    .unwrap_or_else(TransformSe3::identity);
                let world_pts: Vec<[f32; 4]> = sensor_pts
                    .iter()
                    .map(|p| {
                        let w = t_world_base.transform_point([p[0], p[1], p[2]]);
                        [w[0], w[1], w[2], p[3]]
                    })
                    .collect();
                let delta = voxel_map.insert_points(&world_pts);
                if !delta.is_empty() {
                    events.push(AdapterEvent::VoxelChunkDelta {
                        timestamp_ns: now_ns,
                        reset_map: false,
                        voxel_size_mm: voxel_map.voxel_size_mm(),
                        points: delta,
                    });
                }
                events.push(AdapterEvent::LiveScanPoints {
                    timestamp_ns: now_ns,
                    frame_mode: 1,
                    points: sensor_pts,
                });
                let mut tel = shared.telemetry.lock().unwrap();
                tel.cursor_ns = now_ns;
                tel.metrics.map_voxels = voxel_map.len() as u64;
                if let Some(e) = tel.entities.iter_mut().find(|e| e.path == "/map/voxels") {
                    e.count = voxel_map.len() as u64;
                }
                if let Some(e) = tel.entities.iter_mut().find(|e| e.path == "/lidar/scan") {
                    e.count += 1;
                }
            }
        }
        "/camera/image" => {
            if let Some((w, h, rgb24)) = decode_foxglove_raw_image_json(&val) {
                *cam_seq = cam_seq.wrapping_add(1);
                events.push(AdapterEvent::CameraRgb24 {
                    timestamp_ns: now_ns,
                    width: w,
                    height: h,
                    frame_seq: *cam_seq,
                    rgb24,
                });
            }
        }
        "/gps/fix" => {
            let mut tel = shared.telemetry.lock().unwrap();
            tel.cursor_ns = now_ns;
        }
        _ => {}
    }

    if !events.is_empty() {
        let tel_snap = shared.telemetry.lock().unwrap().clone();
        events.push(AdapterEvent::TelemetryAndTimeline {
            timestamp_ns: now_ns,
            payload: tel_snap,
        });
        let mut q = shared.queue.lock().unwrap();
        if q.len() > 256 {
            q.drain(..128);
        }
        q.extend(events);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    use rs_core::ws_codec::{base64_encode, write_ws_frame};

    #[test]
    fn foxglove_client_connects_subscribes_and_decodes_frames() {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind mock foxglove");
        let addr = listener.local_addr().unwrap();

        let srv = thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let _ = stream.set_read_timeout(Some(Duration::from_secs(2)));
            let mut req = vec![0u8; 2048];
            let n = stream.read(&mut req).unwrap();
            let req_str = String::from_utf8_lossy(&req[..n]);
            let key = req_str
                .lines()
                .find_map(|l| {
                    let (k, v) = l.split_once(':')?;
                    if k.trim().eq_ignore_ascii_case("sec-websocket-key") {
                        Some(v.trim().to_string())
                    } else {
                        None
                    }
                })
                .unwrap();
            let accept = compute_websocket_accept(&key);
            let resp = format!(
                "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\nSec-WebSocket-Protocol: foxglove.websocket.v1\r\n\r\n"
            );
            stream.write_all(resp.as_bytes()).unwrap();

            let adv = serde_json::json!({
                "op": "advertise",
                "channels": [
                    { "id": 1, "topic": "/tf", "encoding": "json", "schemaName": "foxglove.FrameTransforms", "schema": "{}" },
                    { "id": 2, "topic": "/lidar/points", "encoding": "json", "schemaName": "foxglove.PointCloud", "schema": "{}" }
                ]
            });
            write_ws_frame(&mut stream, WS_OP_TEXT, &serde_json::to_vec(&adv).unwrap()).unwrap();

            // Read subscribe message from client
            let sub_frame = read_ws_frame(&mut stream, 64 * 1024).unwrap().unwrap();
            let sub_val: Value = serde_json::from_slice(&sub_frame.payload).unwrap();
            assert_eq!(sub_val["op"], "subscribe");
            let subs = sub_val["subscriptions"].as_array().unwrap();
            let tf_sub = subs.iter().find(|s| s["channelId"] == 1).unwrap()["id"].as_u64().unwrap() as u32;
            let lidar_sub = subs.iter().find(|s| s["channelId"] == 2).unwrap()["id"].as_u64().unwrap() as u32;

            // Send /tf binary message
            let tf_json = serde_json::to_vec(&serde_json::json!({
                "transforms": [{
                    "parent_frame_id": "world",
                    "child_frame_id": "base_link",
                    "translation": { "x": 2.0, "y": 3.0, "z": 0.0 },
                    "rotation": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 }
                }]
            }))
            .unwrap();
            let mut bin_tf = vec![0x01u8];
            bin_tf.extend_from_slice(&tf_sub.to_le_bytes());
            bin_tf.extend_from_slice(&1_000_000u64.to_le_bytes());
            bin_tf.extend_from_slice(&tf_json);
            write_ws_frame(&mut stream, WS_OP_BINARY, &bin_tf).unwrap();

            // Send /lidar/points binary message (2 points)
            let mut raw_pts = Vec::new();
            for p in [[1.0f32, 0.0, 0.5, 0.8], [2.0f32, 1.0, 0.5, 0.6]] {
                for v in p {
                    raw_pts.extend_from_slice(&v.to_le_bytes());
                }
            }
            let pc_json = serde_json::to_vec(&serde_json::json!({
                "frame_id": "lidar",
                "point_stride": 16,
                "data": base64_encode(&raw_pts)
            }))
            .unwrap();
            let mut bin_pc = vec![0x01u8];
            bin_pc.extend_from_slice(&lidar_sub.to_le_bytes());
            bin_pc.extend_from_slice(&1_100_000u64.to_le_bytes());
            bin_pc.extend_from_slice(&pc_json);
            write_ws_frame(&mut stream, WS_OP_BINARY, &bin_pc).unwrap();

            thread::sleep(Duration::from_millis(250));
        });

        let mut adapter = FoxgloveWsAdapter::new(format!("ws://{addr}"));
        let mut saw_tf = false;
        let mut saw_voxel = false;
        let mut saw_scan = false;
        for _ in 0..30 {
            thread::sleep(Duration::from_millis(20));
            for ev in adapter.tick(0.05) {
                match ev {
                    AdapterEvent::TfBatch { .. } => saw_tf = true,
                    AdapterEvent::VoxelChunkDelta { points, .. } if points.len() == 2 => {
                        saw_voxel = true;
                    }
                    AdapterEvent::LiveScanPoints { points, .. } if points.len() == 2 => {
                        saw_scan = true;
                    }
                    _ => {}
                }
            }
            if saw_tf && saw_voxel && saw_scan {
                break;
            }
        }
        assert!(saw_tf, "expected TfBatch from mock Foxglove server");
        assert!(saw_voxel, "expected VoxelChunkDelta from mock Foxglove server");
        assert!(saw_scan, "expected LiveScanPoints from mock Foxglove server");
        drop(adapter);
        let _ = srv.join();
    }
}
