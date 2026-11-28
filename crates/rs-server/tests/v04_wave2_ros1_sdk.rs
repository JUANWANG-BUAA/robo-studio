//! Wave 2 Integration Verification Suite:
//! 1. Pure-Rust ROS 1 `.bag` v2.0 Demo Generation, Parsing & Live Ingestion (`POST /api/ros1/demo_bag`)
//!    + Native `.bag` open via `POST /api/datasets/open_path` & `POST /api/datasets/upload`
//! 2. Native Pure-Std ROS 1 Master XML-RPC Discovery (`GET /api/ros1/status`, `POST /api/ros1/connect`
//!    with both fast-fail offline check and live in-process mock XML-RPC server)
//! 3. Live Multi-Source Scalar Signal Bus (`POST /api/ingest/scalars` -> `GET /api/signals?limit=400`)
//! 4. Live Python SDK Push Ingestion (`POST /api/ingest/points` -> `RSB1 0x01`, `POST /api/ingest/vla` -> `RSB1 0x07`)

use std::fs;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::PathBuf;
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{json, Value};

use rs_core::rosbag1::{build_demo_ros1_bag_bytes_with_compression, ROSBAG_V2_MAGIC};
use rs_core::wire::{decode_rsb1, RsbMessage};
use rs_core::ws_codec::{compute_websocket_accept, read_ws_frame, WS_OP_BINARY};
use rs_server::api::{ServerConfig, StudioServer};

fn http_raw(
    addr: SocketAddr,
    method: &str,
    path: &str,
    content_type: &str,
    body: &[u8],
) -> (u16, String, Vec<u8>) {
    let mut s = TcpStream::connect(addr).expect("tcp connect");
    s.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
    s.set_write_timeout(Some(Duration::from_secs(10))).unwrap();
    let hdr = format!(
        "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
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
    let hdr_str = String::from_utf8_lossy(&raw[..pos]).into_owned();
    let code = hdr_str
        .lines()
        .next()
        .unwrap()
        .split_whitespace()
        .nth(1)
        .unwrap()
        .parse::<u16>()
        .unwrap();
    (code, hdr_str, raw[pos + 4..].to_vec())
}

fn http_json(addr: SocketAddr, method: &str, path: &str, body: Option<&Value>) -> (u16, Value) {
    let bytes = body
        .map(|v| serde_json::to_vec(v).unwrap())
        .unwrap_or_default();
    let (code, _, resp) = http_raw(addr, method, path, "application/json", &bytes);
    let val: Value = serde_json::from_slice(&resp).unwrap_or_else(|_| json!({}));
    (code, val)
}

fn connect_ws_and_drain_initial(addr: SocketAddr) -> TcpStream {
    let mut ws = TcpStream::connect(addr).expect("ws connect");
    ws.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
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

    // Drain initial snapshot up to TelemetryAndTimeline
    for _ in 0..48 {
        let f = read_ws_frame(&mut ws, 8 * 1024 * 1024)
            .expect("read ws")
            .expect("frame");
        if matches!(
            decode_rsb1(&f.payload).expect("decode rsb1"),
            RsbMessage::TelemetryAndTimeline { .. }
        ) {
            break;
        }
    }
    ws
}

#[test]
fn verifies_wave2_ros1_dual_stack_signal_bus_and_sdk_ingest() {
    let tmp_root = std::env::temp_dir().join(format!(
        "robostudio_wave2_test_{}",
        std::process::id()
    ));
    let _ = fs::remove_dir_all(&tmp_root);

    let cfg = ServerConfig {
        bind_addr: "127.0.0.1:0".to_string(),
        dataset_dir: tmp_root.join("datasets"),
        exports_dir: tmp_root.join("exports"),
        plugins_dir: tmp_root.join("plugins"),
        urdf_assets_dir: tmp_root.join("urdf_assets"),
        dds_enabled: false,
        ..ServerConfig::default()
    };
    let server = StudioServer::spawn(cfg).expect("spawn wave2 server");
    let addr = server.local_addr();

    // Pause slam_demo so WS broadcasts from our explicit API calls are crystal clear
    let (code, _) = http_json(
        addr,
        "POST",
        "/api/timeline/control",
        Some(&json!({ "action": "pause" })),
    );
    assert_eq!(code, 200);

    // -----------------------------------------------------------------------
    // 1. POST /api/ros1/demo_bag -> writes & parses #ROSBAG V2.0 + ingests pts & ros1/* signals
    // -----------------------------------------------------------------------
    let (code, bag_resp) = http_json(addr, "POST", "/api/ros1/demo_bag", Some(&json!({})));
    assert_eq!(code, 200, "demo_bag resp: {bag_resp}");
    assert_eq!(bag_resp["ok"], true);
    assert_eq!(bag_resp["connections"], 3);
    assert_eq!(bag_resp["messages"], 45);
    assert!(bag_resp["records"].as_u64().unwrap() >= 48);
    assert!(bag_resp["points_ingested"].as_u64().unwrap() >= 1500);
    let bag_path = PathBuf::from(bag_resp["path"].as_str().unwrap());
    assert!(bag_path.is_file(), "demo bag file missing on disk");
    let disk_bytes = fs::read(&bag_path).expect("read demo bag");
    assert!(disk_bytes.starts_with(ROSBAG_V2_MAGIC));

    // Verify GET /api/ros1/status reflects bag loaded in demo mode
    let (code, ros1_st) = http_json(addr, "GET", "/api/ros1/status", None);
    assert_eq!(code, 200);
    assert_eq!(ros1_st["ok"], true);
    assert_eq!(ros1_st["mode"], "xmlrpc_tcpros");
    assert_eq!(ros1_st["bags_loaded"], 1);
    assert_eq!(ros1_st["demo_mode"], true);
    assert_eq!(ros1_st["topics"].as_array().unwrap().len(), 3);

    // -----------------------------------------------------------------------
    // 2. POST /api/ros1/connect -> fast fail on closed port + real mock XML-RPC success
    // -----------------------------------------------------------------------
    let closed_port = {
        let l = TcpListener::bind("127.0.0.1:0").unwrap();
        l.local_addr().unwrap().port()
    };
    let t0 = Instant::now();
    let (code, fail_resp) = http_json(
        addr,
        "POST",
        "/api/ros1/connect",
        Some(&json!({ "master_uri": format!("http://127.0.0.1:{closed_port}") })),
    );
    assert_eq!(code, 200);
    assert_eq!(fail_resp["connected"], false);
    assert!(fail_resp["last_error"].as_str().is_some());
    assert!(
        t0.elapsed() < Duration::from_millis(1800),
        "offline ros1 connect took too long: {:?}",
        t0.elapsed()
    );

    // Spin up an in-process mock ROS 1 XML-RPC Master
    let mock_listener = TcpListener::bind("127.0.0.1:0").expect("bind mock ros1 master");
    let mock_addr = mock_listener.local_addr().unwrap();
    let mock_jh = thread::spawn(move || {
        for _ in 0..2 {
            let (mut s, _) = mock_listener.accept().expect("accept xmlrpc");
            let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
            let mut buf = [0u8; 4096];
            let n = s.read(&mut buf).unwrap_or(0);
            let req = String::from_utf8_lossy(&buf[..n]);
            let xml = if req.contains("getSystemState") {
                r#"<?xml version="1.0"?><methodResponse><params><param><value><array><data>
                  <value><i4>1</i4></value><value><string>ok</string></value>
                  <value><array><data>
                    <value><array><data>
                      <value><array><data><value><string>/velodyne_points</string></value>
                      <value><array><data><value><string>/velodyne_driver</string></value></data></array></value></data></array></value>
                    </data></array></value>
                    <value><array><data>
                      <value><array><data><value><string>/velodyne_points</string></value>
                      <value><array><data><value><string>/loam_mapping</string></value></data></array></value></data></array></value>
                    </data></array></value>
                    <value><array><data></data></array></value>
                  </data></array></value>
                </data></array></value></param></params></methodResponse>"#
            } else {
                r#"<?xml version="1.0"?><methodResponse><params><param><value><array><data>
                  <value><i4>1</i4></value><value><string>ok</string></value>
                  <value><array><data>
                    <value><array><data><value><string>/velodyne_points</string></value>
                    <value><string>sensor_msgs/PointCloud2</string></value></data></array></value>
                  </data></array></value>
                </data></array></value></param></params></methodResponse>"#
            };
            let resp = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: text/xml\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{xml}",
                xml.len()
            );
            let _ = s.write_all(resp.as_bytes());
            let _ = s.flush();
        }
    });

    let (code, ok_resp) = http_json(
        addr,
        "POST",
        "/api/ros1/connect",
        Some(&json!({ "master_uri": format!("http://{mock_addr}") })),
    );
    mock_jh.join().expect("mock xmlrpc thread");
    assert_eq!(code, 200);
    assert_eq!(ok_resp["connected"], true);
    assert!(ok_resp["nodes"]
        .as_array()
        .unwrap()
        .iter()
        .any(|n| n == "/velodyne_driver"));
    assert!(ok_resp["topics"]
        .as_array()
        .unwrap()
        .iter()
        .any(|t| t["topic"] == "/velodyne_points" && t["msg_type"] == "sensor_msgs/PointCloud2"));

    // -----------------------------------------------------------------------
    // 3. POST /api/ingest/scalars -> GET /api/signals?limit=400 round-trip
    // -----------------------------------------------------------------------
    let (code, ing_s) = http_json(
        addr,
        "POST",
        "/api/ingest/scalars",
        Some(&json!({
            "ts_ns": 12_500_000_000u64,
            "scalars": {
                "sdk/policy_loss": 0.042,
                "sdk/reward": 1.85
            }
        })),
    );
    assert_eq!(code, 200);
    assert_eq!(ing_s["ok"], true);
    assert_eq!(ing_s["ingested"], 2);
    assert!(ing_s["signal_count"].as_u64().unwrap() >= 2);

    let (code, sigs) = http_json(addr, "GET", "/api/signals?limit=400", None);
    assert_eq!(code, 200);
    assert_eq!(sigs["ok"], true);
    let names = sigs["signal_names"].as_array().unwrap();
    assert!(names.iter().any(|n| n == "sdk/policy_loss"));
    assert!(names.iter().any(|n| n == "sdk/reward"));
    assert!(
        names.iter().any(|n| n.as_str().unwrap_or("").starts_with("ros1/")),
        "expected ros1/* signals from demo_bag, got: {names:?}"
    );
    let loss_pts = sigs["signals"]["sdk/policy_loss"].as_array().unwrap();
    assert_eq!(loss_pts.len(), 1);
    assert!((loss_pts[0][0].as_f64().unwrap() - 12.5).abs() < 1e-6);
    assert!((loss_pts[0][1].as_f64().unwrap() - 0.042).abs() < 1e-6);

    // -----------------------------------------------------------------------
    // 4. Live WS + POST /api/ingest/points (RSB1 0x01) + POST /api/ingest/vla (RSB1 0x07)
    // -----------------------------------------------------------------------
    let mut ws = connect_ws_and_drain_initial(addr);

    let (code, ing_p) = http_json(
        addr,
        "POST",
        "/api/ingest/points",
        Some(&json!({
            "frame_id": "map",
            "reset": true,
            "points": [
                [1.0, 2.0, 0.5, 0.9],
                [1.5, 2.5, 0.7, 0.8],
                [2.0, 3.0, 0.9, 0.7]
            ]
        })),
    );
    assert_eq!(code, 200);
    assert_eq!(ing_p["ok"], true);
    assert_eq!(ing_p["ingested"], 3);
    assert_eq!(ing_p["total_points"], 3);

    let mut saw_ingested_pts = false;
    for _ in 0..16 {
        let f = read_ws_frame(&mut ws, 4 * 1024 * 1024)
            .expect("read ws")
            .expect("frame");
        assert_eq!(f.opcode, WS_OP_BINARY);
        if let RsbMessage::VoxelChunkDelta {
            reset_map, points, ..
        } = decode_rsb1(&f.payload).expect("decode rsb1")
        {
            if reset_map && points.len() == 3 {
                saw_ingested_pts = true;
                break;
            }
        }
    }
    assert!(saw_ingested_pts, "expected RSB1 0x01 VoxelChunkDelta from /api/ingest/points");

    let (code, ing_vla) = http_json(
        addr,
        "POST",
        "/api/ingest/vla",
        Some(&json!({
            "prompt": "Pick up the red toolbox from bench A",
            "policy_name": "pi0-fast-sdk",
            "vlm_latency_ms": 18.4,
            "vla_latency_ms": 6.2,
            "action_chunk": [
                { "step": 0, "x": 1.2, "y": 0.4, "z": 0.8, "yaw_rad": 0.1, "vx": 0.3, "yaw_rate": 0.0, "gripper": 1.0 }
            ]
        })),
    );
    assert_eq!(code, 200);
    assert_eq!(ing_vla["ok"], true);

    let mut saw_ingested_vla = false;
    for _ in 0..16 {
        let f = read_ws_frame(&mut ws, 4 * 1024 * 1024)
            .expect("read ws")
            .expect("frame");
        if let RsbMessage::VlaVlmOverlay { payload, .. } =
            decode_rsb1(&f.payload).expect("decode rsb1")
        {
            if payload.policy_name == "pi0-fast-sdk" {
                assert_eq!(payload.prompt, "Pick up the red toolbox from bench A");
                assert_eq!(payload.action_chunk.len(), 1);
                saw_ingested_vla = true;
                break;
            }
        }
    }
    assert!(saw_ingested_vla, "expected RSB1 0x07 VlaVlmOverlay from /api/ingest/vla");
    drop(ws);

    let (code, vla_state) = http_json(addr, "GET", "/api/vla/state", None);
    assert_eq!(code, 200);
    assert_eq!(vla_state["prompt"], "Pick up the red toolbox from bench A");
    assert_eq!(vla_state["overlay"]["policy_name"], "pi0-fast-sdk");

    // -----------------------------------------------------------------------
    // 5. Native `.bag` open via /api/datasets/open_path & /api/datasets/upload (LZ4 chunk!)
    // -----------------------------------------------------------------------
    let (code, opened) = http_json(
        addr,
        "POST",
        "/api/datasets/open_path",
        Some(&json!({ "path": bag_path.display().to_string() })),
    );
    assert_eq!(code, 200, "open_path .bag resp: {opened}");
    assert_eq!(opened["ok"], true);
    assert_eq!(opened["parse_info"]["format"], "rosbag_v2");
    assert_eq!(opened["parse_info"]["messages"], 45);

    let lz4_bag_bytes = build_demo_ros1_bag_bytes_with_compression(true);
    let (code, _, up_body) = http_raw(
        addr,
        "POST",
        "/api/datasets/upload?filename=corridor_lz4.bag",
        "application/octet-stream",
        &lz4_bag_bytes,
    );
    assert_eq!(code, 200);
    let up_json: Value = serde_json::from_slice(&up_body).unwrap();
    assert_eq!(up_json["ok"], true);
    assert_eq!(up_json["dataset"]["format"], "rosbag_v2");
    assert_eq!(up_json["parse_info"]["messages"], 45);

    server.shutdown();
    let _ = fs::remove_dir_all(&tmp_root);
}
