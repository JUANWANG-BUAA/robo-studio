//! v0.5 Architectural Modularity & Core Moat Integration Verification Suite:
//! 1. `GET /api/datasets/stream_stats` — real `McapStreamStats` (`active: true`,
//!    `total_chunks >= 1`, `cached_chunks <= max_cached_chunks`) on a loaded MCAP source.
//! 2. `POST /api/ros2/dds/inject_frag_demo` + `GET /api/ros2/dds/status` — >80 KB
//!    5,200-point `PointCloud2` split into 11 out-of-order `DATA_FRAG` UDP datagrams +
//!    1 `HEARTBEAT` over loopback UDP (`frags_received >= 11`, `frags_reassembled >= 1`,
//!    `heartbeats_received >= 1`).
//! 3. `POST /api/ingest/video` — zero-transcode H.264 Annex-B passthrough (IDR + P-slice
//!    delta + bare IDR SPS/PPS auto-prepend) broadcasting real `RSB1 0x08` frames with
//!    `codec = 0x01` (key) and `codec = 0x81` (delta) over `/ws/bin`.

use std::collections::BTreeMap;
use std::fs;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde_json::{json, Value};

use rs_core::h264::encode_rgb24_to_h264_annexb;
use rs_core::h264_nal::inspect_h264_annexb;
use rs_core::mcap_writer::McapWriter;
use rs_core::wire::{
    decode_rsb1, decode_video_codec_byte, RsbMessage, VIDEO_CODEC_H264_ANNEXB,
    VIDEO_FLAG_DELTA_FRAME,
};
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

fn connect_ws(addr: SocketAddr) -> TcpStream {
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
    ws
}

#[test]
fn v05_mcap_stream_stats_dds_frag_and_video_passthrough() {
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let tmp_root = std::env::temp_dir().join(format!("robostudio_v05_test_{stamp}"));
    let mcap_dir = tmp_root.join("mcap");
    fs::create_dir_all(&mcap_dir).expect("create temp mcap dir");

    // Build a valid MCAP v0 file with timestamped messages on disk
    let mut writer = McapWriter::new("ros2", "robostudio-v0.5-test");
    let s_id = writer.add_schema("foxglove.FrameTransforms", "jsonschema", b"{}");
    let c_id = writer.add_channel(s_id, "/tf", "json", &BTreeMap::new());
    for i in 0..24u64 {
        let ts = 1_700_000_000_000_000_000u64 + i * 100_000_000;
        let payload = serde_json::to_vec(&json!({
            "transforms": [{
                "parent_frame_id": "world",
                "child_frame_id": "base_link",
                "translation": { "x": i as f64 * 0.25, "y": 0.0, "z": 0.0 },
                "rotation": { "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0 }
            }]
        }))
        .unwrap();
        writer.write_message(c_id, i as u32, ts, ts, &payload);
    }
    let mcap_path = mcap_dir.join("stream_test.mcap");
    fs::write(&mcap_path, writer.finish()).expect("write temp mcap");

    let cfg = ServerConfig {
        bind_addr: "127.0.0.1:0".to_string(),
        mcap_dir: mcap_dir.clone(),
        dataset_dir: tmp_root.join("datasets"),
        exports_dir: tmp_root.join("exports"),
        plugins_dir: tmp_root.join("plugins"),
        urdf_assets_dir: tmp_root.join("urdf"),
        dds_enabled: true,
        dds_domain_id: 7,
        ..ServerConfig::default()
    };
    let server = StudioServer::spawn(cfg).expect("spawn v0.5 server");
    let addr = server.local_addr();

    // ------------------------------------------------------------------
    // 1. GET /api/datasets/stream_stats (inactive on slam_demo -> active on MCAP)
    // ------------------------------------------------------------------
    let (code, inactive) = http_json(addr, "GET", "/api/datasets/stream_stats", None);
    assert_eq!(code, 200);
    assert_eq!(inactive["ok"], true);
    assert_eq!(inactive["active"], false);
    assert!(inactive["stats"].is_null());

    let (code, sw) = http_json(
        addr,
        "POST",
        "/api/sources/select",
        Some(&json!({
            "source_id": "mcap_replay",
            "mcap_path": mcap_path.display().to_string(),
        })),
    );
    assert_eq!(code, 200, "select mcap_replay failed: {sw}");
    assert_eq!(sw["active_source"], "mcap_replay");

    let (code, st) = http_json(addr, "GET", "/api/datasets/stream_stats", None);
    assert_eq!(code, 200);
    assert_eq!(st["ok"], true);
    assert_eq!(st["active"], true);
    let stats = &st["stats"];
    let total_chunks = stats["total_chunks"].as_u64().unwrap_or(0);
    let cached_chunks = stats["cached_chunks"].as_u64().unwrap_or(u64::MAX);
    let max_cached = stats["max_cached_chunks"].as_u64().unwrap_or(0);
    assert!(total_chunks >= 1, "expected total_chunks >= 1, got {stats}");
    assert!(
        max_cached >= 1 && cached_chunks <= max_cached,
        "expected cached_chunks <= max_cached_chunks, got {stats}"
    );

    // Pause replay so tick loop doesn't spam unrelated frames while testing WS video ingest
    let (code, _) = http_json(
        addr,
        "POST",
        "/api/timeline/control",
        Some(&json!({ "action": "pause" })),
    );
    assert_eq!(code, 200);

    // ------------------------------------------------------------------
    // 2. POST /api/ros2/dds/inject_frag_demo & GET /api/ros2/dds/status
    // ------------------------------------------------------------------
    let (code, frag_resp) = http_json(addr, "POST", "/api/ros2/dds/inject_frag_demo", None);
    assert_eq!(code, 200, "inject_frag_demo failed: {frag_resp}");
    assert_eq!(frag_resp["ok"], true);
    assert!(
        frag_resp["frags_received"].as_u64().unwrap_or(0) >= 11,
        "expected frags_received >= 11, got {frag_resp}"
    );
    assert!(
        frag_resp["frags_reassembled"].as_u64().unwrap_or(0) >= 1,
        "expected frags_reassembled >= 1, got {frag_resp}"
    );
    assert!(
        frag_resp["heartbeats_received"].as_u64().unwrap_or(0) >= 1,
        "expected heartbeats_received >= 1, got {frag_resp}"
    );

    let (code, status_resp) = http_json(addr, "GET", "/api/ros2/dds/status", None);
    assert_eq!(code, 200);
    assert!(status_resp["frags_received"].as_u64().unwrap_or(0) >= 11);
    assert!(status_resp["frags_reassembled"].as_u64().unwrap_or(0) >= 1);
    assert!(status_resp["heartbeats_received"].as_u64().unwrap_or(0) >= 1);

    // ------------------------------------------------------------------
    // 3. POST /api/ingest/video (real H.264 IDR + P-slice delta + bare IDR) + /ws/bin RSB1 0x08
    // ------------------------------------------------------------------
    let mut ws = connect_ws(addr);
    // Drain initial hydration snapshot before pushing live video frames
    ws.set_read_timeout(Some(Duration::from_millis(120))).unwrap();
    while let Ok(Some(_)) = read_ws_frame(&mut ws, 4 * 1024 * 1024) {}
    ws.set_read_timeout(Some(Duration::from_secs(4))).unwrap();

    // 3a. Real H.264 Annex-B IDR frame with SPS+PPS+IDR
    let rgb = vec![140u8; 64 * 48 * 3];
    let idr_annexb = encode_rgb24_to_h264_annexb(&rgb, 64, 48);
    let (code, _, resp_bytes) = http_raw(
        addr,
        "POST",
        "/api/ingest/video?cam_id=7&width=64&height=48&codec=h264",
        "application/octet-stream",
        &idr_annexb,
    );
    assert_eq!(code, 200);
    let idr_json: Value = serde_json::from_slice(&resp_bytes).expect("idr json");
    assert_eq!(idr_json["ok"], true);
    assert_eq!(idr_json["cam_id"], 7);
    assert_eq!(idr_json["codec"], "h264");
    assert_eq!(idr_json["is_keyframe"], true);
    assert_eq!(idr_json["avc_profile"], "avc1.42001e");
    assert_eq!(idr_json["idr_frames"], 1);
    assert_eq!(idr_json["delta_frames"], 0);
    assert_eq!(idr_json["bytes_out"].as_u64().unwrap() as usize, idr_annexb.len());

    // 3b. P-slice delta NAL (non-IDR)
    let p_slice_nal = [0x00u8, 0x00, 0x00, 0x01, 0x41, 0x9A, 0x11, 0x22, 0x33, 0x44];
    let (code, _, resp_bytes) = http_raw(
        addr,
        "POST",
        "/api/ingest/video?cam_id=7&width=64&height=48&codec=h264",
        "application/octet-stream",
        &p_slice_nal,
    );
    assert_eq!(code, 200);
    let delta_json: Value = serde_json::from_slice(&resp_bytes).expect("delta json");
    assert_eq!(delta_json["ok"], true);
    assert_eq!(delta_json["cam_id"], 7);
    assert_eq!(delta_json["is_keyframe"], false);
    assert_eq!(delta_json["avc_profile"], "avc1.42001e");
    assert_eq!(delta_json["idr_frames"], 1);
    assert_eq!(delta_json["delta_frames"], 1);

    // 3c. Bare IDR without SPS/PPS -> server must auto-prepend cached SPS+PPS!
    let bare_idr = [0x00u8, 0x00, 0x00, 0x01, 0x65, 0x88, 0x84, 0x21];
    let (code, _, resp_bytes) = http_raw(
        addr,
        "POST",
        "/api/ingest/video?cam_id=7&width=64&height=48&codec=h264",
        "application/octet-stream",
        &bare_idr,
    );
    assert_eq!(code, 200);
    let bare_json: Value = serde_json::from_slice(&resp_bytes).expect("bare idr json");
    assert_eq!(bare_json["is_keyframe"], true);
    assert_eq!(bare_json["idr_frames"], 2);
    assert!(
        bare_json["bytes_out"].as_u64().unwrap() as usize > bare_idr.len(),
        "expected cached SPS+PPS to be prepended to bare IDR: {bare_json}"
    );

    // Verify all 3 RSB1 0x08 frames arrived on /ws/bin with exact codec bytes 0x01, 0x81, 0x01
    let mut seen_video: Vec<(u8, u32, u32, Vec<u8>)> = Vec::new();
    for _ in 0..32 {
        let frame = read_ws_frame(&mut ws, 4 * 1024 * 1024)
            .expect("read ws")
            .expect("expected ws frame");
        assert_eq!(frame.opcode, WS_OP_BINARY);
        if let RsbMessage::CompressedVideoFrame {
            cam_id,
            codec,
            width,
            height,
            data,
            ..
        } = decode_rsb1(&frame.payload).expect("decode rsb1")
        {
            if cam_id == 7 {
                seen_video.push((codec, width, height, data));
                if seen_video.len() == 3 {
                    break;
                }
            }
        }
    }

    assert_eq!(seen_video.len(), 3, "expected 3 cam_id=7 RSB1 0x08 frames");
    // Frame 0: Keyframe (codec = 0x01)
    assert_eq!(seen_video[0].0, VIDEO_CODEC_H264_ANNEXB);
    assert_eq!(decode_video_codec_byte(seen_video[0].0), (VIDEO_CODEC_H264_ANNEXB, true));
    assert_eq!((seen_video[0].1, seen_video[0].2), (64, 48));
    // Frame 1: Delta P-frame (codec = 0x81)
    assert_eq!(seen_video[1].0, VIDEO_CODEC_H264_ANNEXB | VIDEO_FLAG_DELTA_FRAME);
    assert_eq!(decode_video_codec_byte(seen_video[1].0), (VIDEO_CODEC_H264_ANNEXB, false));
    // Frame 2: Bare IDR with prepended SPS+PPS (codec = 0x01, NALs = [7, 8, 5])
    assert_eq!(seen_video[2].0, VIDEO_CODEC_H264_ANNEXB);
    let info2 = inspect_h264_annexb(&seen_video[2].3);
    assert_eq!(info2.nal_types, vec![7, 8, 5]);

    server.shutdown();
    let _ = fs::remove_dir_all(&tmp_root);
}
