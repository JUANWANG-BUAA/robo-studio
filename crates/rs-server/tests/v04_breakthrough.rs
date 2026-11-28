//! Comprehensive v0.4 Breakthrough Integration Verification Suite covering all 5 subsystems:
//! 1. Dynamic ROS 2 `.msg` schema parser & OMG CDR reflection (`POST /api/ros2/cdr/decode` + MCAP replay)
//! 2. Native Pure-Std OMG RTPS 2.3 / DDS UDP discovery & CDR listener (`GET /api/ros2/dds/status`,
//!    `POST /api/ros2/dds/configure`, `POST /api/ros2/dds/inject_demo`)
//! 3. Pure-Rust H.264 Baseline Profile Annex-B encoder (`avc1.42001e`) + `GET/POST /api/video/codec`
//!    + live `/ws/bin` `0x08 CompressedVideoFrame` (codec=1) verified by `ffprobe`/`ffmpeg`
//! 4. Procedural High-Detail Binary STL robot meshes & secure `package://` asset server
//!    (`GET /api/urdf/assets`, `GET /api/urdf/assets/<path>`, `POST /api/urdf/assets/upload`, traversal block)
//! 5. Configurable 3DGS Splat density (`GET /api/3dgs/stats`, `POST /api/3dgs/density` 25,000 splats)
//!    + chunked `RSB1 0x0A` streaming (`SPLAT_FLAG_RESET` on chunk 0, append on chunks 1..)

use std::collections::BTreeSet;
use std::fs;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::Path;
use std::process::Command;
use std::time::Duration;

use serde_json::{json, Value};

use rs_core::stl_mesh::BUILTIN_MESH_PATHS;
use rs_core::wire::{decode_rsb1, RsbMessage, VIDEO_CODEC_H264_ANNEXB, VIDEO_CODEC_JPEG};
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

fn verify_h264_with_ffmpeg(bytes: &[u8], expected_w: u32, expected_h: u32, tag: &str) {
    let tmp = std::env::temp_dir().join(format!(
        "robostudio_v04_{}_{}_{}x{}.h264",
        std::process::id(),
        tag,
        expected_w,
        expected_h
    ));
    fs::write(&tmp, bytes).expect("write temp h264");

    let ffprobe_bin = if Path::new("/opt/homebrew/bin/ffprobe").is_file() {
        "/opt/homebrew/bin/ffprobe"
    } else {
        "ffprobe"
    };
    let ffmpeg_bin = if Path::new("/opt/homebrew/bin/ffmpeg").is_file() {
        "/opt/homebrew/bin/ffmpeg"
    } else {
        "ffmpeg"
    };

    let probe = match Command::new(ffprobe_bin)
        .args([
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,width,height",
            "-of",
            "default=noprint_wrappers=1",
        ])
        .arg(&tmp)
        .output()
    {
        Ok(out) => out,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            let _ = fs::remove_file(&tmp);
            return;
        }
        Err(e) => panic!("ffprobe: {e}"),
    };
    assert!(
        probe.status.success() && probe.stderr.is_empty(),
        "ffprobe error: {}",
        String::from_utf8_lossy(&probe.stderr)
    );
    let out = String::from_utf8_lossy(&probe.stdout);
    assert!(out.contains("codec_name=h264"), "probe: {out}");
    assert!(out.contains(&format!("width={expected_w}")), "probe: {out}");
    assert!(out.contains(&format!("height={expected_h}")), "probe: {out}");

    let dec = match Command::new(ffmpeg_bin)
        .args(["-v", "error", "-f", "h264", "-i"])
        .arg(&tmp)
        .args(["-frames:v", "1", "-f", "rawvideo", "-pix_fmt", "rgb24", "-"])
        .output()
    {
        Ok(out) => out,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
            let _ = fs::remove_file(&tmp);
            return;
        }
        Err(e) => panic!("ffmpeg: {e}"),
    };
    let _ = fs::remove_file(&tmp);
    assert!(
        dec.status.success() && dec.stderr.is_empty(),
        "ffmpeg decode error: {}",
        String::from_utf8_lossy(&dec.stderr)
    );
    assert_eq!(dec.stdout.len(), (expected_w * expected_h * 3) as usize);
}

#[test]
fn verifies_all_five_v04_breakthrough_subsystems_end_to_end() {
    let tmp_root =
        std::env::temp_dir().join(format!("robostudio_v04_test_{}", std::process::id()));
    let _ = fs::remove_dir_all(&tmp_root);

    let cfg = ServerConfig {
        bind_addr: "127.0.0.1:0".to_string(),
        exports_dir: tmp_root.join("exports"),
        plugins_dir: tmp_root.join("plugins"),
        urdf_assets_dir: tmp_root.join("urdf_assets"),
        dds_domain_id: 77,
        dds_enabled: true,
        ..ServerConfig::default()
    };
    let server = StudioServer::spawn(cfg).expect("spawn v0.4 server");
    let addr = server.local_addr();

    // -----------------------------------------------------------------------
    // 1. Dynamic ROS 2 .msg Schema Parser & CDR Reflection (/api/ros2/cdr/decode)
    // -----------------------------------------------------------------------
    let schema = r#"
uint8 STATE_READY = 1
std_msgs/Header header
bool enabled
float64[3] imu_accel
SubMetric[] cells
================================================================================
MSG: robostudio_msgs/SubMetric
string name
float32 value
"#;
    let sample_json = json!({
        "header": { "stamp": { "sec": 1700001000, "nanosec": 42000 }, "frame_id": "imu0" },
        "enabled": true,
        "imu_accel": [0.12, -0.05, 9.81],
        "cells": [
            { "name": "cell_a", "value": 3.875 },
            { "name": "cell_b", "value": 3.75 }
        ]
    });
    let (code, cdr_resp) = http_json(
        addr,
        "POST",
        "/api/ros2/cdr/decode",
        Some(&json!({
            "root_type": "robostudio_msgs/msg/CustomDiag",
            "schema": schema,
            "sample_json": sample_json
        })),
    );
    assert_eq!(code, 200);
    assert_eq!(cdr_resp["ok"], true);
    assert_eq!(cdr_resp["decoded"], sample_json);
    let cdr_b64 = cdr_resp["cdr_base64"].as_str().unwrap().to_string();
    let series = cdr_resp["numeric_series"].as_array().unwrap();
    assert!(series
        .iter()
        .any(|item| item[0] == "customdiag.imu_accel[2]" && (item[1].as_f64().unwrap() - 9.81).abs() < 1e-6));

    // Re-decode the raw base64 CDR bytes through the same endpoint
    let (code, cdr_resp2) = http_json(
        addr,
        "POST",
        "/api/ros2/cdr/decode",
        Some(&json!({
            "root_type": "robostudio_msgs/msg/CustomDiag",
            "schema": schema,
            "cdr_base64": cdr_b64
        })),
    );
    assert_eq!(code, 200);
    assert_eq!(cdr_resp2["decoded"], sample_json);

    // -----------------------------------------------------------------------
    // 2. Native Pure-Std OMG RTPS 2.3 / DDS UDP Discovery & Loopback Injection
    // -----------------------------------------------------------------------
    let (code, dds_init) = http_json(addr, "GET", "/api/ros2/dds/status", None);
    assert_eq!(code, 200);
    assert_eq!(dds_init["enabled"], true);
    assert_eq!(dds_init["domain_id"], 77);
    assert_eq!(dds_init["multicast_port"], 7400 + 250 * 77);
    assert_ne!(dds_init["bind_addr"], "unbound");

    let (code, dds_reconf) = http_json(
        addr,
        "POST",
        "/api/ros2/dds/configure",
        Some(&json!({ "domain_id": 88, "enabled": true })),
    );
    assert_eq!(code, 200);
    assert_eq!(dds_reconf["domain_id"], 88);
    assert_eq!(dds_reconf["multicast_port"], 7400 + 250 * 88);

    let (code, dds_after) = http_json(addr, "POST", "/api/ros2/dds/inject_demo", Some(&json!({})));
    assert_eq!(code, 200);
    assert!(dds_after["packets_received"].as_u64().unwrap() >= 1);
    assert!(dds_after["cdr_decoded"].as_u64().unwrap() >= 1);
    assert_eq!(
        dds_after["participants"][0]["vendor_name"],
        "RoboStudio RTPS"
    );
    assert!(dds_after["topics"]
        .as_array()
        .unwrap()
        .iter()
        .any(|t| t["topic"] == "/robot/custom_imu_diag"
            && t["type_name"] == "robostudio_msgs/msg/ImuDiag"));
    assert_eq!(
        dds_after["last_decoded"]["payload"]["status"],
        "NOMINAL_RTPS_LOOPBACK"
    );

    // -----------------------------------------------------------------------
    // 3. Procedural Binary STL Robot Meshes & Secure package:// Asset Server
    // -----------------------------------------------------------------------
    let (code, assets_list) = http_json(addr, "GET", "/api/urdf/assets", None);
    assert_eq!(code, 200);
    let assets_arr = assets_list["assets"].as_array().unwrap();
    assert!(assets_arr.len() >= 9);

    for rel in BUILTIN_MESH_PATHS {
        let (code, hdr, stl_bytes) =
            http_raw(addr, "GET", &format!("/api/urdf/assets/{rel}"), "text/plain", &[]);
        assert_eq!(code, 200, "failed serving {rel}");
        assert!(hdr.to_ascii_lowercase().contains("content-type: model/stl"));
        assert!(stl_bytes.len() >= 84);
        let tri_count =
            u32::from_le_bytes([stl_bytes[80], stl_bytes[81], stl_bytes[82], stl_bytes[83]])
                as usize;
        assert_eq!(stl_bytes.len(), 84 + tri_count * 50);
    }

    // Verify strict path traversal rejection (both literal and percent-encoded)
    let (code, _, _) = http_raw(
        addr,
        "GET",
        "/api/urdf/assets/../etc/passwd",
        "text/plain",
        &[],
    );
    assert_eq!(code, 400);
    let (code, _, _) = http_raw(
        addr,
        "GET",
        "/api/urdf/assets/%2e%2e/secret.stl",
        "text/plain",
        &[],
    );
    assert_eq!(code, 400);

    // Upload a custom STL mesh and fetch it back
    let sample_stl = http_raw(
        addr,
        "GET",
        "/api/urdf/assets/robostudio_models/meshes/so101_gripper.stl",
        "text/plain",
        &[],
    )
    .2;
    let (code, _, up_body) = http_raw(
        addr,
        "POST",
        "/api/urdf/assets/upload?path=custom_pkg/meshes/tool_tip.stl",
        "application/octet-stream",
        &sample_stl,
    );
    assert_eq!(code, 200);
    let up_json: Value = serde_json::from_slice(&up_body).unwrap();
    assert_eq!(up_json["ok"], true);
    assert_eq!(up_json["uri"], "package://custom_pkg/meshes/tool_tip.stl");
    assert_eq!(up_json["url"], "/api/urdf/assets/custom_pkg/meshes/tool_tip.stl");
    assert_eq!(up_json["bytes"], sample_stl.len());

    let (code, _, fetched_custom) = http_raw(
        addr,
        "GET",
        "/api/urdf/assets/custom_pkg/meshes/tool_tip.stl",
        "text/plain",
        &[],
    );
    assert_eq!(code, 200);
    assert_eq!(fetched_custom, sample_stl);

    // Reject disallowed extension on upload
    let (code, _, _) = http_raw(
        addr,
        "POST",
        "/api/urdf/assets/upload?path=bad/script.sh",
        "application/octet-stream",
        b"echo hi",
    );
    assert_eq!(code, 400);

    // -----------------------------------------------------------------------
    // 4. H.264 Baseline Profile Annex-B Codec Toggle & Live /ws/bin Verification
    // -----------------------------------------------------------------------
    let (code, codec_init) = http_json(addr, "GET", "/api/video/codec", None);
    assert_eq!(code, 200);
    assert_eq!(codec_init["codec"], "jpeg");
    assert_eq!(codec_init["codec_id"], VIDEO_CODEC_JPEG);

    let (code, codec_h264) = http_json(
        addr,
        "POST",
        "/api/video/codec",
        Some(&json!({ "codec": "h264" })),
    );
    assert_eq!(code, 200);
    assert_eq!(codec_h264["codec"], "h264");
    assert_eq!(codec_h264["codec_id"], VIDEO_CODEC_H264_ANNEXB);

    let mut ws = connect_ws(addr);

    let mut h264_cams_seen = BTreeSet::new();
    let mut front_h264_frame: Option<(u32, u32, Vec<u8>)> = None;
    let mut sub_h264_frame: Option<(u32, u32, Vec<u8>)> = None;
    for _ in 0..80 {
        let frame = read_ws_frame(&mut ws, 8 * 1024 * 1024)
            .expect("read ws")
            .expect("ws frame");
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
            if codec == VIDEO_CODEC_H264_ANNEXB {
                assert!(data.starts_with(&[0x00, 0x00, 0x00, 0x01, 0x67, 0x42, 0x00, 0x1e]));
                h264_cams_seen.insert(cam_id);
                if cam_id == 0 && front_h264_frame.is_none() {
                    front_h264_frame = Some((width, height, data));
                } else if cam_id == 1 && sub_h264_frame.is_none() {
                    sub_h264_frame = Some((width, height, data));
                }
            }
        }
        if h264_cams_seen.len() == 4 && front_h264_frame.is_some() && sub_h264_frame.is_some() {
            break;
        }
    }
    assert_eq!(h264_cams_seen.len(), 4, "expected all 4 cameras streaming H.264 Annex-B");
    let (fw, fh, fdata) = front_h264_frame.expect("front H.264 frame");
    verify_h264_with_ffmpeg(&fdata, fw, fh, "ws_front");
    let (sw, sh, sdata) = sub_h264_frame.expect("wrist H.264 frame");
    verify_h264_with_ffmpeg(&sdata, sw, sh, "ws_wrist");

    // Switch back to JPEG cleanly and close first WS client
    drop(ws);
    let (code, codec_back) = http_json(
        addr,
        "POST",
        "/api/video/codec",
        Some(&json!({ "codec": "jpeg" })),
    );
    assert_eq!(code, 200);
    assert_eq!(codec_back["codec"], "jpeg");

    // -----------------------------------------------------------------------
    // 5. Configurable 3DGS Splat Density (25,000) + Chunked RSB1 0x0A Streaming
    // -----------------------------------------------------------------------
    let (code, gs_init) = http_json(addr, "GET", "/api/3dgs/stats", None);
    assert_eq!(code, 200);
    assert_eq!(gs_init["count"], 2400);

    // Connect a fresh WS client to observe chunked 25,000-splat streaming cleanly
    let mut ws_gs = connect_ws(addr);
    // Drain initial hydration snapshot quickly until TelemetryAndTimeline
    for _ in 0..40 {
        let f = read_ws_frame(&mut ws_gs, 8 * 1024 * 1024)
            .expect("read ws")
            .expect("frame");
        if matches!(
            decode_rsb1(&f.payload).expect("decode"),
            RsbMessage::TelemetryAndTimeline { .. }
        ) {
            break;
        }
    }

    let (code, gs_25k) = http_json(
        addr,
        "POST",
        "/api/3dgs/density",
        Some(&json!({ "count": 25000 })),
    );
    assert_eq!(code, 200);
    assert_eq!(gs_25k["count"], 25000);
    assert_eq!(gs_25k["chunks_broadcast"], 7); // ceil(25000 / 4000) = 7

    let mut received_chunks = Vec::new();
    let mut received_splats = 0usize;
    for _ in 0..80 {
        let f = read_ws_frame(&mut ws_gs, 8 * 1024 * 1024)
            .expect("read ws")
            .expect("frame");
        if let RsbMessage::GaussianSplatBatch { reset, splats, .. } =
            decode_rsb1(&f.payload).expect("decode rsb1")
        {
            if reset {
                received_chunks.clear();
                received_splats = 0;
            }
            received_chunks.push((reset, splats.len()));
            received_splats += splats.len();
            if received_splats >= 25000 {
                break;
            }
        }
    }
    assert_eq!(received_splats, 25000);
    assert_eq!(received_chunks.len(), 7);
    assert!(received_chunks[0].0, "first 3DGS chunk must have SPLAT_FLAG_RESET=true");
    assert!(
        received_chunks[1..].iter().all(|(reset, _)| !*reset),
        "subsequent 3DGS chunks must have SPLAT_FLAG_RESET=false"
    );

    let (code, gs_stats_after) = http_json(addr, "GET", "/api/3dgs/stats", None);
    assert_eq!(code, 200);
    assert_eq!(gs_stats_after["count"], 25000);
    assert_eq!(gs_stats_after["chunks"], 7);

    // Reject out-of-range splat density
    let (code, _) = http_json(
        addr,
        "POST",
        "/api/3dgs/density",
        Some(&json!({ "count": 100 })),
    );
    assert_eq!(code, 400);

    server.shutdown();
    let _ = fs::remove_dir_all(&tmp_root);
}
