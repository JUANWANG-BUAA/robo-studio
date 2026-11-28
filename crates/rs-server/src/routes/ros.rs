//! ROS 2 OMG RTPS 2.3 DDS discovery/DATA_FRAG routes, dynamic CDR reflection,
//! and native ROS 1 XML-RPC / `.bag` v2.0 dual-stack routes.

use std::collections::BTreeMap;
use std::fs;
use std::net::TcpStream;
use std::sync::Arc;

use serde::Deserialize;
use serde_json::{json, Value};

use rs_adapters::dds_rtps::DdsDiscoverySnapshot;
use rs_adapters::ros1_bridge::{Ros1Status, Ros1TopicInfo};
use rs_core::cdr::Endian;
use rs_core::cdr_dynamic::{
    decode_cdr_dynamic, encode_cdr_dynamic_with_endian, extract_numeric_series,
    parse_ros2_msg_schema,
};
use rs_core::rosbag1::{
    build_demo_ros1_bag_bytes, decode_ros1_laserscan, decode_ros1_msg_dynamic,
    decode_ros1_odometry, Ros1Bag,
};
use rs_core::slam::{PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::store::CachedLiveScan;
use rs_core::tf::quat_to_euler_zyx;
use rs_core::wire::{
    encode_live_scan_points, encode_pose_graph, encode_tf_batch, encode_voxel_chunk_delta,
    TfBatchPayload, TfTransformWire,
};
use rs_core::ws_codec::{base64_decode, base64_encode};

use crate::engine::AppState;
use crate::http::{decode_hex_bytes, encode_hex_bytes, send_json};

pub(crate) fn dds_snapshot_json(snap: &DdsDiscoverySnapshot) -> Value {
    json!({
        "ok": true,
        "enabled": snap.enabled,
        "domain_id": snap.domain_id,
        "multicast_group": snap.multicast_group,
        "multicast_port": snap.multicast_port,
        "bind_addr": snap.bind_addr,
        "multicast_active": snap.multicast_active,
        "packets_received": snap.packets_received,
        "cdr_decoded": snap.cdr_decoded,
        "frags_received": snap.frags_received,
        "frags_reassembled": snap.frags_reassembled,
        "heartbeats_received": snap.heartbeats_received,
        "participants": snap.participants,
        "topics": snap.topics,
        "last_decoded": snap.last_decoded,
    })
}

fn push_dds_decoded_signals(snap: &DdsDiscoverySnapshot, app: &Arc<AppState>) {
    if let Some(ref sample) = snap.last_decoded {
        let t_s = app.started_at.elapsed().as_secs_f64();
        let rt = app.runtime.lock().unwrap();
        for (k, v) in &sample.numeric_series {
            let sig = if k.contains('/') {
                k.clone()
            } else {
                format!("dds/{k}")
            };
            rt.store.signals.push(&sig, t_s, *v);
        }
    }
}

pub(crate) fn handle_dds_status(stream: &mut TcpStream, app: &Arc<AppState>) {
    let snap = app.dds_rtps.status();
    send_json(stream, 200, &dds_snapshot_json(&snap));
}

#[derive(Debug, Deserialize)]
struct DdsConfigureBody {
    domain_id: Option<u16>,
    enabled: Option<bool>,
}

pub(crate) fn handle_dds_configure(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: DdsConfigureBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid DDS configure JSON: {e}") }),
            );
            return;
        }
    };
    let cur = app.dds_rtps.status();
    let domain_id = parsed.domain_id.unwrap_or(cur.domain_id).min(232);
    let enabled = parsed.enabled.unwrap_or(cur.enabled);
    let snap = app.dds_rtps.configure(domain_id, enabled);
    send_json(stream, 200, &dds_snapshot_json(&snap));
}

pub(crate) fn handle_dds_inject_demo(stream: &mut TcpStream, app: &Arc<AppState>) {
    match app.dds_rtps.inject_demo_packet() {
        Ok(snap) => {
            push_dds_decoded_signals(&snap, app);
            send_json(stream, 200, &dds_snapshot_json(&snap));
        }
        Err(e) => send_json(stream, 400, &json!({ "ok": false, "error": e })),
    }
}

/// `POST /api/ros2/dds/inject_frag_demo`: sends an >80 KB 5,200-point `PointCloud2`
/// split into 11 out-of-order `DATA_FRAG` UDP datagrams + 1 `HEARTBEAT` over loopback UDP.
pub(crate) fn handle_dds_inject_frag_demo(stream: &mut TcpStream, app: &Arc<AppState>) {
    match app.dds_rtps.inject_frag_demo() {
        Ok(snap) => {
            push_dds_decoded_signals(&snap, app);
            send_json(stream, 200, &dds_snapshot_json(&snap));
        }
        Err(e) => send_json(stream, 400, &json!({ "ok": false, "error": e })),
    }
}

#[derive(Debug, Deserialize)]
struct CdrDecodeBody {
    #[serde(alias = "msg_type", alias = "type_name")]
    root_type: String,
    #[serde(alias = "schema_text")]
    schema: String,
    cdr_base64: Option<String>,
    cdr_hex: Option<String>,
    #[serde(alias = "payload")]
    sample_json: Option<Value>,
    #[serde(default)]
    endian: Option<String>,
}

pub(crate) fn handle_ros2_cdr_decode(stream: &mut TcpStream, body: &[u8]) {
    let parsed: CdrDecodeBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid CDR decode JSON: {e}") }),
            );
            return;
        }
    };

    let registry = match parse_ros2_msg_schema(&parsed.root_type, &parsed.schema) {
        Ok(r) => r,
        Err(e) => {
            send_json(stream, 400, &json!({ "ok": false, "error": e }));
            return;
        }
    };

    let cdr_bytes = if let Some(ref b64) = parsed.cdr_base64 {
        match base64_decode(b64) {
            Ok(b) => b,
            Err(e) => {
                send_json(
                    stream,
                    400,
                    &json!({ "ok": false, "error": format!("invalid cdr_base64: {e}") }),
                );
                return;
            }
        }
    } else if let Some(ref hex) = parsed.cdr_hex {
        match decode_hex_bytes(hex) {
            Ok(b) => b,
            Err(e) => {
                send_json(stream, 400, &json!({ "ok": false, "error": e }));
                return;
            }
        }
    } else if let Some(ref sample) = parsed.sample_json {
        let endian = match parsed
            .endian
            .as_deref()
            .map(str::to_ascii_lowercase)
            .as_deref()
        {
            Some("be" | "big") => Endian::Big,
            _ => Endian::Little,
        };
        match encode_cdr_dynamic_with_endian(&registry, &parsed.root_type, sample, endian) {
            Ok(b) => b,
            Err(e) => {
                send_json(stream, 400, &json!({ "ok": false, "error": e }));
                return;
            }
        }
    } else {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "provide one of 'cdr_base64', 'cdr_hex', or 'sample_json'" }),
        );
        return;
    };

    let decoded = match decode_cdr_dynamic(&registry, &parsed.root_type, &cdr_bytes) {
        Ok(v) => v,
        Err(e) => {
            send_json(stream, 400, &json!({ "ok": false, "error": e }));
            return;
        }
    };

    let prefix = parsed
        .root_type
        .rsplit('/')
        .next()
        .unwrap_or("msg")
        .to_ascii_lowercase();
    let numeric_series = extract_numeric_series(&prefix, &decoded);

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "root_type": parsed.root_type,
            "msg_type": parsed.root_type,
            "decoded": decoded,
            "numeric_series": numeric_series,
            "cdr_bytes": cdr_bytes.len(),
            "cdr_byte_len": cdr_bytes.len(),
            "cdr_hex": encode_hex_bytes(&cdr_bytes),
            "cdr_base64": base64_encode(&cdr_bytes),
            "registered_types": registry.type_names(),
        }),
    );
}

fn ros1_status_json(st: &Ros1Status) -> Value {
    json!({
        "ok": true,
        "master_uri": st.master_uri,
        "connected": st.connected,
        "mode": st.mode,
        "nodes": st.nodes,
        "topics": st.topics,
        "bags_loaded": st.bags_loaded,
        "last_error": st.last_error,
        "demo_mode": st.demo_mode,
    })
}

pub(crate) fn handle_ros1_status(stream: &mut TcpStream, app: &Arc<AppState>) {
    let st = app.ros1_bridge.status();
    send_json(stream, 200, &ros1_status_json(&st));
}

#[derive(Debug, Deserialize)]
struct Ros1ConnectBody {
    master_uri: String,
}

pub(crate) fn handle_ros1_connect(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: Ros1ConnectBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid ROS 1 connect JSON: {e}") }),
            );
            return;
        }
    };
    if parsed.master_uri.trim().is_empty() {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "master_uri must not be empty" }),
        );
        return;
    }
    let st = app.ros1_bridge.connect(&parsed.master_uri);
    send_json(stream, 200, &ros1_status_json(&st));
}

pub(crate) fn handle_ros1_demo_bag(stream: &mut TcpStream, app: &Arc<AppState>) {
    let bag_dir = app.config.dataset_dir.join("ros1_bag");
    if let Err(e) = fs::create_dir_all(&bag_dir) {
        send_json(
            stream,
            500,
            &json!({ "ok": false, "error": format!("failed to create ros1_bag dir: {e}") }),
        );
        return;
    }
    let bag_path = bag_dir.join("ros1_noetic_demo.bag");
    let bag_bytes = build_demo_ros1_bag_bytes();
    if let Err(e) = fs::write(&bag_path, &bag_bytes) {
        send_json(
            stream,
            500,
            &json!({ "ok": false, "error": format!("failed to write demo ROS 1 bag: {e}") }),
        );
        return;
    }

    let bag = match Ros1Bag::from_file(&bag_path) {
        Ok(b) => b,
        Err(e) => {
            send_json(
                stream,
                500,
                &json!({ "ok": false, "error": format!("failed to parse demo ROS 1 bag: {e}") }),
            );
            return;
        }
    };

    let mut all_points: Vec<[f32; 4]> = Vec::new();
    let mut pose_nodes: Vec<PoseGraphNode> = Vec::new();
    let mut pose_edges: Vec<PoseGraphEdge> = Vec::new();
    let mut last_pose: Option<([f64; 3], [f64; 4])> = None;
    let mut last_scan_pts: Vec<[f32; 4]> = Vec::new();
    let mut ros1_signals: Vec<(f64, String, f64)> = Vec::new();
    let mut decoded_custom: BTreeMap<String, Value> = BTreeMap::new();
    let start_ns = bag.start_ns;

    for msg in &bag.messages {
        let rel_t_s = msg.timestamp_ns.saturating_sub(start_ns) as f64 * 1e-9;
        match msg.msg_type.as_str() {
            "nav_msgs/Odometry" => {
                if let Ok(odom) = decode_ros1_odometry(&msg.data) {
                    let (yaw, _, _) = quat_to_euler_zyx(odom.orientation);
                    let node_id = pose_nodes.len() as u32;
                    pose_nodes.push(PoseGraphNode {
                        id: node_id,
                        ts_ns: msg.timestamp_ns.saturating_sub(start_ns),
                        x: odom.position[0],
                        y: odom.position[1],
                        z: odom.position[2],
                        yaw,
                        cov: [0.04, 0.04, 0.02],
                        ate_m: 0.0,
                    });
                    if node_id > 0 {
                        pose_edges.push(PoseGraphEdge {
                            from: node_id - 1,
                            to: node_id,
                            kind: "odom".to_string(),
                            residual: 0.01,
                        });
                    }
                    last_pose = Some((odom.position, odom.orientation));
                    ros1_signals.push((rel_t_s, "ros1/odom_x".to_string(), odom.position[0]));
                    ros1_signals.push((rel_t_s, "ros1/odom_y".to_string(), odom.position[1]));
                    ros1_signals.push((rel_t_s, "ros1/odom_vx".to_string(), odom.linear_vel[0]));
                    ros1_signals.push((rel_t_s, "ros1/odom_wz".to_string(), odom.angular_vel[2]));
                }
            }
            "sensor_msgs/LaserScan" => {
                if let Ok(scan) = decode_ros1_laserscan(&msg.data) {
                    let pts = scan.to_points(last_pose, 0.35);
                    if !pts.is_empty() {
                        last_scan_pts = pts.clone();
                        all_points.extend_from_slice(&pts);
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
                            decoded_custom.insert(conn.topic.clone(), val);
                            for (k, v) in series {
                                ros1_signals.push((rel_t_s, format!("ros1/{k}"), v));
                            }
                        }
                    }
                }
            }
        }
    }

    let points_ingested = all_points.len();
    let topic_summaries = bag.topic_summaries();
    let bridge_topics: Vec<Ros1TopicInfo> = topic_summaries
        .iter()
        .map(|t| Ros1TopicInfo {
            topic: t.topic.clone(),
            msg_type: t.msg_type.clone(),
            publishers: vec!["/robostudio_ros1_noetic_sim".to_string()],
            subscribers: vec!["/robostudio".to_string()],
            msg_count: t.message_count as u64,
        })
        .collect();
    app.ros1_bridge.record_bag_loaded(bridge_topics, true);

    let frames = {
        let mut rt = app.runtime.lock().unwrap();
        let ts_ns = bag.end_ns.saturating_sub(bag.start_ns);
        rt.store.exact_points = None;
        rt.store.voxel_map.clear();
        rt.store.octree.clear();
        if !all_points.is_empty() {
            rt.store.voxel_map.insert_points_bulk(&all_points);
            rt.store.octree.insert_batch(&all_points);
        }
        rt.store.telemetry.metrics.map_voxels = rt.store.total_map_points() as u64;

        for (t_s, name, val) in &ros1_signals {
            rt.store.signals.push(name, *t_s, *val);
            rt.store.custom_numeric_series.insert(name.clone(), *val);
        }
        for (topic, val) in decoded_custom {
            rt.store.custom_cdr_topics.insert(topic, val);
        }

        let mut frames = Vec::new();
        let voxel_mm = rt.store.voxel_map.voxel_size_mm();
        if all_points.is_empty() {
            let seq = rt.store.next_seq();
            frames.push(encode_voxel_chunk_delta(ts_ns, seq, true, voxel_mm, &[]));
        } else {
            for (idx, chunk) in all_points.chunks(16_384).enumerate() {
                let seq = rt.store.next_seq();
                frames.push(encode_voxel_chunk_delta(
                    ts_ns,
                    seq,
                    idx == 0,
                    voxel_mm,
                    chunk,
                ));
            }
        }

        if let Some((pos, q)) = last_pose {
            let tf = TfBatchPayload {
                transforms: vec![
                    TfTransformWire {
                        parent: "world".to_string(),
                        child: "base_link".to_string(),
                        t: pos,
                        q,
                    },
                    TfTransformWire {
                        parent: "base_link".to_string(),
                        child: "laser_link".to_string(),
                        t: [0.0, 0.0, 0.35],
                        q: [0.0, 0.0, 0.0, 1.0],
                    },
                ],
            };
            let seq = rt.store.next_seq();
            frames.push(encode_tf_batch(ts_ns, seq, &tf));
            rt.store.latest_tf = Some((ts_ns, tf));
        }
        if !last_scan_pts.is_empty() {
            let seq = rt.store.next_seq();
            frames.push(encode_live_scan_points(ts_ns, seq, 0, &last_scan_pts));
            rt.store.latest_scan = Some(CachedLiveScan {
                timestamp_ns: ts_ns,
                frame_mode: 0,
                points: last_scan_pts,
            });
        }
        if !pose_nodes.is_empty() {
            let pg = PoseGraph {
                nodes: pose_nodes,
                edges: pose_edges,
                gt_path: Vec::new(),
                stats: PoseGraphStats {
                    ate_rmse_m: 0.0,
                    ate_max_m: 0.0,
                    rpe_rmse_m: 0.0,
                    loop_closures: 0,
                    degeneracy: 0.05,
                    map_points: points_ingested as u64,
                },
            };
            let seq = rt.store.next_seq();
            frames.push(encode_pose_graph(ts_ns, seq, &pg));
            rt.store.latest_pose_graph = Some((ts_ns, pg));
        }
        frames
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "path": bag_path.display().to_string(),
            "records": bag.record_count,
            "connections": bag.connections.len(),
            "messages": bag.messages.len(),
            "points_ingested": points_ingested,
            "topics": topic_summaries,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct Ros1SubscribeBody {
    topic: String,
    #[serde(default)]
    msg_type: Option<String>,
}

pub(crate) fn handle_ros1_subscribe(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: Ros1SubscribeBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid ROS 1 subscribe JSON: {e}") }),
            );
            return;
        }
    };
    let topic = parsed.topic.trim();
    if topic.is_empty() {
        send_json(stream, 400, &json!({ "ok": false, "error": "missing 'topic' field" }));
        return;
    }
    let msg_type = parsed.msg_type.as_deref().unwrap_or("");
    match app.ros1_bridge.subscribe_topic(topic, msg_type) {
        Ok(res) => send_json(
            stream,
            200,
            &json!({
                "ok": true,
                "subscription": res,
                "status": app.ros1_bridge.status(),
            }),
        ),
        Err(e) => send_json(
            stream,
            502,
            &json!({
                "ok": false,
                "error": e,
                "status": app.ros1_bridge.status(),
            }),
        ),
    }
}
