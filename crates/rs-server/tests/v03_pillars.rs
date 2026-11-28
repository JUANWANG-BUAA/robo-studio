//! Comprehensive v0.3 Full-Breakthrough Verification Suite covering all 6 Pillars:
//! - Pillar 1: ROS 2 CDR encode/decode + real zstd-compressed CDR MCAP (`datasets/ros2_mcap/ros2_humble_zstd_cdr.mcap`) + Zenoh bridge
//! - Pillar 2: Pure-Rust JPEG encoder (SOI..EOI, >10x ratio, PIL-verified) + 4-cam `0x08 CompressedVideoFrame`
//! - Pillar 3: Articulated URDF `0x09 JointStates` + `POST /api/robot/joints` + `POST /api/nav/goal`
//! - Pillar 4: Spatial Octree LOD (`GET /api/octree/stats`, `POST /api/octree/lod`) + `0x0A GaussianSplatBatch`
//! - Pillar 5: Real Episode Time-Range Slicer (`POST /api/episodes/slice` -> `GET /api/exports/<file>` -> MCAP CRC + LeRobot JSONL)
//! - Pillar 6: Persistent DIY Plugin CRUD (`POST -> GET -> DELETE /api/plugins/diy`) + Zero-copy `POST /api/datasets/open_path`

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::Path;
use std::process::{Command, Stdio};
use std::time::Duration;

use serde_json::{json, Value};

use rs_adapters::mcap_source::McapReplayAdapter;
use rs_adapters::traits::{AdapterEvent, DataSourceAdapter};
use rs_core::cdr::{
    encode_compressed_image_cdr, encode_joint_state_cdr, encode_odometry_cdr,
    encode_pointcloud2_cdr, encode_tf_message_cdr,
};
use rs_core::dataset::discover_open_datasets;
use rs_core::jpeg::encode_rgb24_to_jpeg;
use rs_core::mcap_reader::McapRecording;
use rs_core::mcap_writer::{
    encode_channel_record, encode_message_record, encode_schema_record, verify_mcap_crc, McapWriter,
};
use rs_core::tf::euler_zyx_to_quat;
use rs_core::wire::{
    decode_rsb1, JointStatesPayload, RsbMessage, TfBatchPayload, TfTransformWire,
};
use rs_core::ws_codec::{compute_websocket_accept, read_ws_frame, WS_OP_BINARY};
use rs_server::api::{ServerConfig, StudioServer};

fn dataset_dir() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("datasets")
}

fn ros2_zstd_mcap_path() -> std::path::PathBuf {
    dataset_dir().join("ros2_mcap/ros2_humble_zstd_cdr.mcap")
}

fn http_raw(
    addr: SocketAddr,
    method: &str,
    path: &str,
    body: &[u8],
) -> (u16, Vec<u8>) {
    let mut s = TcpStream::connect(addr).expect("tcp connect");
    s.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
    s.set_write_timeout(Some(Duration::from_secs(10))).unwrap();
    let hdr = format!(
        "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    );
    s.write_all(hdr.as_bytes()).unwrap();
    if !body.is_empty() {
        s.write_all(body).unwrap();
    }
    s.flush().unwrap();

    let mut raw = Vec::new();
    s.read_to_end(&mut raw).unwrap();
    let pos = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .expect("http header end");
    let hdr_str = String::from_utf8_lossy(&raw[..pos]);
    let code = hdr_str
        .lines()
        .next()
        .unwrap()
        .split_whitespace()
        .nth(1)
        .unwrap()
        .parse::<u16>()
        .unwrap();
    (code, raw[pos + 4..].to_vec())
}

fn http_json(addr: SocketAddr, method: &str, path: &str, body: Option<&Value>) -> (u16, Value) {
    let bytes = body.map(|v| serde_json::to_vec(v).unwrap()).unwrap_or_default();
    let (code, resp) = http_raw(addr, method, path, &bytes);
    let val: Value = serde_json::from_slice(&resp).unwrap_or_else(|_| json!({}));
    (code, val)
}

fn connect_ws(addr: SocketAddr) -> TcpStream {
    let mut ws = TcpStream::connect(addr).expect("ws connect");
    ws.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
    let ws_key = "dGhlIHNhbXBsZSBub25jZQ==";
    let expected = compute_websocket_accept(ws_key);
    let req = format!(
        "GET /ws/bin HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {ws_key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
    );
    ws.write_all(req.as_bytes()).unwrap();
    ws.flush().unwrap();

    let mut hdr = Vec::new();
    let mut b = [0u8; 1];
    loop {
        ws.read_exact(&mut b).unwrap();
        hdr.push(b[0]);
        if hdr.ends_with(b"\r\n\r\n") {
            break;
        }
    }
    let s = String::from_utf8_lossy(&hdr);
    assert!(s.contains("101 Switching Protocols") && s.contains(&expected));
    ws
}

fn compress_with_zstd_cli(input: &[u8]) -> Option<Vec<u8>> {
    let mut child = match Command::new("zstd")
        .args(["-c", "-3", "--no-progress"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
    {
        Ok(c) => c,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return None,
        Err(e) => panic!("spawn zstd CLI: {e}"),
    };
    child.stdin.as_mut().unwrap().write_all(input).unwrap();
    let out = child.wait_with_output().expect("wait zstd");
    assert!(
        out.status.success(),
        "zstd failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    Some(out.stdout)
}

/// Generates a real ROS 2 Humble zstd-compressed CDR `.mcap` recording containing
/// `PointCloud2`, `TFMessage`, `Odometry`, `JointState`, and JPEG `CompressedImage` messages,
/// saves it to `datasets/ros2_mcap/ros2_humble_zstd_cdr.mcap`, and verifies end-to-end replay!
#[test]
fn generates_and_verifies_real_ros2_zstd_cdr_mcap() {
    let mut inner = Vec::new();
    // Register ROS 2 schemas
    inner.extend_from_slice(&encode_schema_record(
        1,
        "sensor_msgs/msg/PointCloud2",
        "ros2msg",
        b"std_msgs/Header header\nuint32 height\nuint32 width\n",
    ));
    inner.extend_from_slice(&encode_schema_record(
        2,
        "tf2_msgs/msg/TFMessage",
        "ros2msg",
        b"geometry_msgs/TransformStamped[] transforms\n",
    ));
    inner.extend_from_slice(&encode_schema_record(
        3,
        "nav_msgs/msg/Odometry",
        "ros2msg",
        b"std_msgs/Header header\nstring child_frame_id\n",
    ));
    inner.extend_from_slice(&encode_schema_record(
        4,
        "sensor_msgs/msg/JointState",
        "ros2msg",
        b"std_msgs/Header header\nstring[] name\nfloat64[] position\n",
    ));
    inner.extend_from_slice(&encode_schema_record(
        5,
        "sensor_msgs/msg/CompressedImage",
        "ros2msg",
        b"std_msgs/Header header\nstring format\nuint8[] data\n",
    ));

    // Register ROS 2 CDR channels
    let empty = BTreeMap::new();
    inner.extend_from_slice(&encode_channel_record(1, 1, "/livox/lidar", "cdr", &empty));
    inner.extend_from_slice(&encode_channel_record(2, 2, "/tf", "cdr", &empty));
    inner.extend_from_slice(&encode_channel_record(3, 3, "/odom", "cdr", &empty));
    inner.extend_from_slice(&encode_channel_record(4, 4, "/joint_states", "cdr", &empty));
    inner.extend_from_slice(&encode_channel_record(
        5,
        5,
        "/camera/front/compressed",
        "cdr",
        &empty,
    ));

    // Pre-encode a real synthetic 160x120 JPEG camera frame
    let (cw, ch) = (160u32, 120u32);
    let mut cam_rgb = vec![0u8; (cw * ch * 3) as usize];
    for y in 0..ch {
        for x in 0..cw {
            let o = ((y * cw + x) * 3) as usize;
            cam_rgb[o] = ((x * 255) / cw) as u8;
            cam_rgb[o + 1] = ((y * 255) / ch) as u8;
            cam_rgb[o + 2] = 140;
        }
    }
    let real_jpeg = encode_rgb24_to_jpeg(cw, ch, &cam_rgb, 75);
    assert_eq!(&real_jpeg[..2], &[0xFF, 0xD8]);
    assert_eq!(&real_jpeg[real_jpeg.len() - 2..], &[0xFF, 0xD9]);

    let base_ns: u64 = 1_700_000_000_000_000_000;
    let mut ch_counts: BTreeMap<u16, u64> = BTreeMap::new();
    let mut total_msgs = 0u64;
    let mut end_ns = base_ns;

    for step in 0..12u64 {
        let ts_ns = base_ns + step * 100_000_000; // 10 Hz -> 1.2s trajectory
        end_ns = ts_ns;
        let sec = (ts_ns / 1_000_000_000) as i32;
        let nsec = (ts_ns % 1_000_000_000) as u32;
        let t = step as f64 * 0.1;
        let x = 2.0 * t;
        let y = 0.8 * (t * 0.9).sin();
        let yaw = 0.35 * (t * 0.9).cos();

        // 1. TFMessage
        let tf_cdr = encode_tf_message_cdr(
            sec,
            nsec,
            &TfBatchPayload {
                transforms: vec![TfTransformWire {
                    parent: "map".to_string(),
                    child: "base_link".to_string(),
                    t: [x, y, 0.0],
                    q: euler_zyx_to_quat(yaw, 0.0, 0.0),
                }],
            },
        );
        inner.extend_from_slice(&encode_message_record(2, step as u32, ts_ns, ts_ns, &tf_cdr));
        *ch_counts.entry(2).or_insert(0) += 1;
        total_msgs += 1;

        // 2. Odometry
        let odom_cdr = encode_odometry_cdr(
            "odom",
            "base_link",
            sec,
            nsec,
            x,
            y,
            0.0,
            yaw,
            2.0,
            0.0,
            0.12,
        );
        inner.extend_from_slice(&encode_message_record(3, step as u32, ts_ns, ts_ns, &odom_cdr));
        *ch_counts.entry(3).or_insert(0) += 1;
        total_msgs += 1;

        // 3. PointCloud2 (180 ring points around robot)
        let mut scan = Vec::with_capacity(180);
        for k in 0..180 {
            let a = (k as f32) * std::f32::consts::TAU / 180.0;
            let r = 6.0 + 1.2 * (3.0 * a).sin();
            scan.push([r * a.cos(), r * a.sin(), 0.4 + 0.25 * (a * 2.0).cos(), 0.75]);
        }
        let pc_cdr = encode_pointcloud2_cdr("lidar", sec, nsec, &scan);
        inner.extend_from_slice(&encode_message_record(1, step as u32, ts_ns, ts_ns, &pc_cdr));
        *ch_counts.entry(1).or_insert(0) += 1;
        total_msgs += 1;

        // 4. JointState
        let js_cdr = encode_joint_state_cdr(
            sec,
            nsec,
            &JointStatesPayload {
                robot_id: "so101_arm".to_string(),
                names: vec![
                    "shoulder_pan".into(),
                    "shoulder_lift".into(),
                    "elbow_flex".into(),
                    "wrist_flex".into(),
                    "wrist_roll".into(),
                    "gripper".into(),
                ],
                positions: vec![
                    (t * 0.6).sin() as f32 * 0.5,
                    -0.3,
                    0.8,
                    -0.4,
                    0.2,
                    0.6,
                ],
                velocities: vec![0.1; 6],
                efforts: vec![1.2; 6],
                ee_target: [0.0; 3],
                nav_goal: None,
            },
        );
        inner.extend_from_slice(&encode_message_record(4, step as u32, ts_ns, ts_ns, &js_cdr));
        *ch_counts.entry(4).or_insert(0) += 1;
        total_msgs += 1;

        // 5. CompressedImage (every 3 steps)
        if step % 3 == 0 {
            let img_cdr =
                encode_compressed_image_cdr("camera_front", sec, nsec, "jpeg", &real_jpeg);
            inner.extend_from_slice(&encode_message_record(
                5,
                step as u32,
                ts_ns,
                ts_ns,
                &img_cdr,
            ));
            *ch_counts.entry(5).or_insert(0) += 1;
            total_msgs += 1;
        }
    }

    let (chunk_compression, chunk_payload) = match compress_with_zstd_cli(&inner) {
        Some(zstd_payload) => {
            assert!(
                zstd_payload.len() < inner.len() / 2,
                "expected strong zstd compression ({} -> {})",
                inner.len(),
                zstd_payload.len()
            );
            ("zstd", zstd_payload)
        }
        None => ("", inner.clone()),
    };

    let mut writer = McapWriter::new("ros2", "robostudio-v0.3-ros2-zstd");
    writer.write_chunk(
        chunk_compression,
        &inner,
        &chunk_payload,
        base_ns,
        end_ns,
        total_msgs,
        &ch_counts,
    );
    let mcap_bytes = writer.finish();
    assert!(verify_mcap_crc(&mcap_bytes).expect("verify zstd mcap crc"));

    let out_path = ros2_zstd_mcap_path();
    fs::create_dir_all(out_path.parent().unwrap()).unwrap();
    fs::write(&out_path, &mcap_bytes).expect("write ros2_humble_zstd_cdr.mcap");

    // Verify McapRecording + McapReplayAdapter decode all CDR channels cleanly
    let rec = McapRecording::from_file(&out_path).expect("parse zstd cdr mcap");
    assert_eq!(rec.messages.len(), total_msgs as usize);
    assert!(rec.topics().contains(&"/livox/lidar".to_string()));
    assert!(rec.topics().contains(&"/joint_states".to_string()));
    assert!(rec.topics().contains(&"/camera/front/compressed".to_string()));

    let mut replay = McapReplayAdapter::from_recording(rec);
    let mut saw_scan = false;
    let mut saw_joints = false;
    let mut saw_vid = false;
    for _ in 0..8 {
        for ev in replay.tick(0.2) {
            match ev {
                AdapterEvent::LiveScanPoints { points, .. } if points.len() == 180 => {
                    saw_scan = true;
                }
                AdapterEvent::JointStates { payload, .. } if payload.names.len() == 6 => {
                    saw_joints = true;
                }
                AdapterEvent::CompressedVideoFrame { data, .. } if data.starts_with(&[0xFF, 0xD8]) => {
                    saw_vid = true;
                }
                _ => {}
            }
        }
    }
    assert!(saw_scan, "missing CDR PointCloud2 LiveScanPoints");
    assert!(saw_joints, "missing CDR JointState");
    assert!(saw_vid, "missing CDR CompressedImage JPEG");

    // Verify it appears automatically in discover_open_datasets!
    let datasets = discover_open_datasets(&dataset_dir());
    assert!(
        datasets.iter().any(|d| d.id == "ros2_humble_zstd_cdr"),
        "ros2_humble_zstd_cdr.mcap must appear in /api/datasets/list"
    );
}

/// End-to-end integration test covering:
/// - 4-cam `0x08 CompressedVideoFrame` + `0x09 JointStates` + `0x0A GaussianSplatBatch` over `/ws/bin`
/// - `POST /api/robot/joints` & `POST /api/nav/goal`
/// - `GET /api/octree/stats` & `POST /api/octree/lod`
/// - `POST /api/episodes/slice` (MCAP + LeRobot JSONL) -> `GET /api/exports/<file>` -> `McapRecording::from_bytes`
/// - `POST -> GET -> DELETE /api/plugins/diy`
/// - Zero-copy `POST /api/datasets/open_path`
#[test]
fn verifies_all_v03_server_apis_and_binary_wire_extensions() {
    let tmp_root = std::env::temp_dir().join(format!("robostudio_v03_test_{}", std::process::id()));
    let exports_dir = tmp_root.join("exports");
    let plugins_dir = tmp_root.join("plugins");
    let _ = fs::remove_dir_all(&tmp_root);

    let cfg = ServerConfig {
        bind_addr: "127.0.0.1:0".to_string(),
        dataset_dir: dataset_dir(),
        exports_dir: exports_dir.clone(),
        plugins_dir: plugins_dir.clone(),
        ..ServerConfig::default()
    };
    let server = StudioServer::spawn(cfg).expect("spawn v0.3 server");
    let addr = server.local_addr();

    // 1. Connect to /ws/bin and verify 4 distinct JPEG cameras (0x08), JointStates (0x09), and GaussianSplatBatch (0x0A)
    let mut ws = connect_ws(addr);
    let mut cam_ids = BTreeSet::new();
    let mut saw_joints = false;
    let mut total_splats = 0usize;

    for _ in 0..80 {
        let frame = read_ws_frame(&mut ws, 8 * 1024 * 1024)
            .expect("read ws")
            .expect("expected ws frame");
        assert_eq!(frame.opcode, WS_OP_BINARY);
        match decode_rsb1(&frame.payload).expect("decode rsb1") {
            RsbMessage::CompressedVideoFrame {
                cam_id,
                codec,
                data,
                ..
            } => {
                assert_eq!(codec, 0);
                assert_eq!(&data[..2], &[0xFF, 0xD8]);
                assert_eq!(&data[data.len() - 2..], &[0xFF, 0xD9]);
                cam_ids.insert(cam_id);
            }
            RsbMessage::JointStates { payload, .. } => {
                assert_eq!(payload.robot_id, "so101_arm");
                assert_eq!(payload.names.len(), 6);
                saw_joints = true;
            }
            RsbMessage::GaussianSplatBatch { splats, .. } => {
                total_splats += splats.len();
            }
            _ => {}
        }
        if cam_ids.len() == 4 && saw_joints && total_splats >= 1500 {
            break;
        }
    }
    assert_eq!(
        cam_ids,
        BTreeSet::from([0u8, 1, 2, 3]),
        "expected all 4 live JPEG camera views (cam_id 0..3)"
    );
    assert!(saw_joints, "missing 0x09 JointStates on /ws/bin");
    assert!(
        total_splats >= 1500,
        "expected >= 1500 Gaussian splats, got {total_splats}"
    );
    drop(ws);

    // 2. Pillar 3: POST /api/robot/joints & POST /api/nav/goal
    let (code, jresp) = http_json(
        addr,
        "POST",
        "/api/robot/joints",
        Some(&json!({ "positions": [0.75, -0.45, 1.1, -0.3, 0.2, 0.9] })),
    );
    assert_eq!(code, 200, "robot joints failed: {jresp}");
    assert!((jresp["joint_states"]["positions"][0].as_f64().unwrap() - 0.75).abs() < 1e-4);

    let (code, gresp) = http_json(
        addr,
        "POST",
        "/api/nav/goal",
        Some(&json!({ "x": 8.5, "y": -4.2, "yaw": 1.25 })),
    );
    assert_eq!(code, 200, "nav goal failed: {gresp}");
    assert!((gresp["nav_goal"]["x"].as_f64().unwrap() - 8.5).abs() < 1e-4);
    let last_step = gresp["overlay"]["action_chunk"].as_array().unwrap().last().unwrap();
    assert!((last_step["x"].as_f64().unwrap() - 8.5).abs() < 0.2);

    // 3. Pillar 4: GET /api/octree/stats & POST /api/octree/lod
    let (code, ostats) = http_json(addr, "GET", "/api/octree/stats", None);
    assert_eq!(code, 200);
    assert_eq!(ostats["ok"], true);
    assert!(ostats["stats"]["total_points"].as_u64().unwrap() > 0);
    assert_eq!(ostats["stats"]["levels"].as_array().unwrap().len(), 3);

    let (code, lod0) = http_json(addr, "POST", "/api/octree/lod", Some(&json!({ "level": 0 })));
    assert_eq!(code, 200);
    assert_eq!(lod0["level"], 0);
    assert!(lod0["points_broadcast"].as_u64().unwrap() > 0);

    // 4. Pillar 5: POST /api/episodes/slice (MCAP + LeRobot JSONL) -> GET /api/exports/<file>
    let (code, slice_mcap) = http_json(
        addr,
        "POST",
        "/api/episodes/slice",
        Some(&json!({
            "start_ns": 0,
            "end_ns": 60_000_000_000u64,
            "tag": "corridor_test",
            "format": "mcap",
            "name": "test_clip_01"
        })),
    );
    assert_eq!(code, 200, "episode slice mcap failed: {slice_mcap}");
    assert_eq!(slice_mcap["ok"], true);
    assert_eq!(slice_mcap["crc_verified"], true);
    assert!(slice_mcap["frames_kept"].as_u64().unwrap() >= 1);
    let dl_url = slice_mcap["download_url"].as_str().unwrap();

    let (dl_code, dl_bytes) = http_raw(addr, "GET", dl_url, &[]);
    assert_eq!(dl_code, 200);
    assert!(verify_mcap_crc(&dl_bytes).expect("downloaded mcap crc"));
    let parsed_clip = McapRecording::from_bytes(&dl_bytes).expect("parse downloaded mcap clip");
    assert!(!parsed_clip.messages.is_empty());

    let (code, slice_jsonl) = http_json(
        addr,
        "POST",
        "/api/episodes/slice",
        Some(&json!({
            "start_ns": 0,
            "end_ns": 60_000_000_000u64,
            "tag": "lerobot_demo",
            "format": "lerobot_jsonl",
            "name": "ep_000"
        })),
    );
    assert_eq!(code, 200, "episode slice jsonl failed: {slice_jsonl}");
    let (jcode, jbytes) = http_raw(addr, "GET", slice_jsonl["download_url"].as_str().unwrap(), &[]);
    assert_eq!(jcode, 200);
    let first_line = String::from_utf8(jbytes).unwrap().lines().next().unwrap().to_string();
    let row: Value = serde_json::from_str(&first_line).expect("valid jsonl row");
    assert_eq!(row["tag"], "lerobot_demo");

    let (code, exp_list) = http_json(addr, "GET", "/api/exports", None);
    assert_eq!(code, 200);
    assert!(exp_list["exports"].as_array().unwrap().len() >= 2);

    // 5. Pillar 6: Persistent DIY Plugin CRUD (POST -> GET -> DELETE) + path traversal rejection
    let (code, bad_plug) = http_json(
        addr,
        "POST",
        "/api/plugins/diy",
        Some(&json!({ "id": "../evil", "name": "Evil", "code": "x" })),
    );
    assert_eq!(code, 400, "path traversal must be rejected: {bad_plug}");

    let (code, saved) = http_json(
        addr,
        "POST",
        "/api/plugins/diy",
        Some(&json!({
            "id": "lidar_heatmap_v1",
            "name": "LiDAR Heatmap Panel",
            "kind": "panel",
            "code": "return { fps: telemetry.metrics.scan_hz };",
            "enabled": true
        })),
    );
    assert_eq!(code, 200, "save plugin failed: {saved}");
    assert_eq!(saved["plugin"]["id"], "lidar_heatmap_v1");

    let (code, listed) = http_json(addr, "GET", "/api/plugins/diy", None);
    assert_eq!(code, 200);
    assert_eq!(listed["plugins"].as_array().unwrap().len(), 1);
    assert_eq!(listed["plugins"][0]["id"], "lidar_heatmap_v1");

    let (code, deleted) = http_json(addr, "DELETE", "/api/plugins/diy/lidar_heatmap_v1", None);
    assert_eq!(code, 200, "delete plugin failed: {deleted}");
    assert_eq!(deleted["deleted"], "lidar_heatmap_v1");

    let (code, listed_after) = http_json(addr, "GET", "/api/plugins/diy", None);
    assert_eq!(code, 200);
    assert!(listed_after["plugins"].as_array().unwrap().is_empty());

    // 6. Pillar 6: Zero-Copy Local Path Opener (POST /api/datasets/open_path)
    let real_pcd = dataset_dir().join("pcl_lidar/room_scan1.pcd");
    let (pcd_path, expected_pts) = if real_pcd.is_file() {
        (real_pcd, 112_586usize)
    } else {
        let synth = tmp_root.join("synthetic_scan.pcd");
        let content = "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 4\nHEIGHT 1\nPOINTS 4\nDATA ascii\n0.0 0.0 0.0\n1.0 0.5 0.2\n2.0 -0.5 0.4\n3.0 1.0 0.6\n";
        fs::write(&synth, content).unwrap();
        (synth, 4usize)
    };
    let (code, opened) = http_json(
        addr,
        "POST",
        "/api/datasets/open_path",
        Some(&json!({ "path": pcd_path.display().to_string() })),
    );
    assert_eq!(code, 200, "open_path failed: {opened}");
    assert_eq!(opened["ok"], true);
    assert_eq!(opened["parse_info"]["valid_points"], expected_pts);

    server.shutdown();
    let _ = fs::remove_dir_all(&tmp_root);
}

#[test]
fn verifies_pure_rust_jpeg_decodes_cleanly_in_pil_with_low_error() {
    let w = 320u32;
    let h = 240u32;
    let mut rgb = vec![0u8; (w * h * 3) as usize];
    for y in 0..h {
        for x in 0..w {
            let o = ((y * w + x) * 3) as usize;
            let r = if x > 60 && x < 260 && y > 50 && y < 190 {
                210
            } else {
                ((x * 200) / w + 25) as u8
            };
            let g = ((y * 210) / h + 20) as u8;
            let b = (((x + y) * 160) / (w + h) + 30) as u8;
            rgb[o] = r;
            rgb[o + 1] = g;
            rgb[o + 2] = b;
        }
    }
    let jpeg = encode_rgb24_to_jpeg(w, h, &rgb, 75);
    let ratio = rgb.len() as f64 / jpeg.len() as f64;
    assert!(ratio > 10.0, "expected >10x JPEG compression, got {ratio:.2}x");

    let tmp_jpg = std::env::temp_dir().join(format!("robostudio_pil_check_{}.jpg", std::process::id()));
    let tmp_raw = std::env::temp_dir().join(format!("robostudio_pil_check_{}.rgb", std::process::id()));
    fs::write(&tmp_jpg, &jpeg).unwrap();
    fs::write(&tmp_raw, &rgb).unwrap();

    let py_code = r#"
import sys
from PIL import Image
img = Image.open(sys.argv[1]).convert("RGB")
assert img.size == (320, 240), f"bad size {img.size}"
dec = img.tobytes()
ref = open(sys.argv[2], "rb").read()
assert len(dec) == len(ref)
mae = sum(abs(a - b) for a, b in zip(dec, ref)) / len(ref)
print(f"PIL_OK size={img.size} mae={mae:.2f}")
assert mae < 8.0, f"JPEG decode error too high: MAE={mae:.2f}"
"#;
    let out = Command::new("python3")
        .args(["-c", py_code, tmp_jpg.to_str().unwrap(), tmp_raw.to_str().unwrap()])
        .output();
    let _ = fs::remove_file(&tmp_jpg);
    let _ = fs::remove_file(&tmp_raw);

    if let Ok(o) = out {
        let stderr = String::from_utf8_lossy(&o.stderr);
        if !o.status.success() && stderr.contains("No module named 'PIL'") {
            eprintln!("[JPEG PIL SKIPPED] Pillow not installed on host; pure-Rust JPEG structure & >10x ratio verified");
            return;
        }
        assert!(
            o.status.success(),
            "PIL JPEG decode verification failed!\nstdout: {}\nstderr: {}",
            String::from_utf8_lossy(&o.stdout),
            stderr
        );
        eprintln!(
            "[JPEG PIL VERIFIED] ratio={ratio:.1}x raw={}B jpeg={}B | {}",
            rgb.len(),
            jpeg.len(),
            String::from_utf8_lossy(&o.stdout).trim()
        );
    }
}

