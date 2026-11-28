//! Public facade for `rs-server`, re-exporting server configuration and lifecycle types
//! from [`crate::engine`].

pub use crate::engine::{start_server, ServerConfig, ServerHandle, StudioServer};

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::{SocketAddr, TcpStream};
    use std::time::Duration;

    use serde_json::{json, Value};

    use rs_core::wire::{decode_rsb1, RsbMessage};
    use rs_core::ws_codec::{compute_websocket_accept, read_ws_frame, WS_OP_BINARY};

    fn http_json(addr: SocketAddr, method: &str, path: &str, body: Option<&Value>) -> (u16, Value) {
        let mut s = TcpStream::connect(addr).expect("connect");
        s.set_read_timeout(Some(Duration::from_secs(15))).unwrap();
        let bytes = body.map(|v| serde_json::to_vec(v).unwrap()).unwrap_or_default();
        let req = format!(
            "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            bytes.len()
        );
        s.write_all(req.as_bytes()).unwrap();
        if !bytes.is_empty() {
            s.write_all(&bytes).unwrap();
        }
        let mut raw = Vec::new();
        s.read_to_end(&mut raw).unwrap();
        let pos = raw.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        let code = String::from_utf8_lossy(&raw[..pos])
            .lines().next().unwrap().split_whitespace().nth(1).unwrap()
            .parse::<u16>().unwrap();
        (code, serde_json::from_slice(&raw[pos + 4..]).unwrap())
    }

    #[test]
    fn live_http_and_binary_ws_streaming_integration() {
        let cfg = ServerConfig { bind_addr: "127.0.0.1:0".to_string(), ..ServerConfig::default() };
        let server = StudioServer::spawn(cfg).expect("spawn server");
        let addr = server.local_addr();

        let (code, health) = http_json(addr, "GET", "/api/health", None);
        assert_eq!((code, &health["ok"], &health["active_source"]), (200, &json!(true), &json!("slam_demo")));
        let (code, sources) = http_json(addr, "GET", "/api/sources", None);
        assert!(code == 200 && sources["sources"].as_array().unwrap().len() >= 4);
        let (code, ext) = http_json(addr, "GET", "/api/calibration/extrinsics", None);
        assert!(code == 200 && (ext["tx"].as_f64().unwrap() - 0.12).abs() < 1e-6);
        let (code, updated) = http_json(
            addr, "POST", "/api/calibration/extrinsics",
            Some(&json!({"tx": 0.15, "ty": 0.01, "tz": -0.09, "roll_deg": 0.0, "pitch_deg": 1.0, "yaw_deg": 5.0, "fx": 240.0, "fy": 240.0, "cx": 160.0, "cy": 120.0})),
        );
        assert!(code == 200 && (updated["yaw_deg"].as_f64().unwrap() - 5.0).abs() < 1e-6);

        let mut ws = TcpStream::connect(addr).expect("ws connect");
        ws.set_read_timeout(Some(Duration::from_secs(15))).unwrap();
        let ws_key = "dGhlIHNhbXBsZSBub25jZQ==";
        let upgrade = format!(
            "GET /ws/bin HTTP/1.1\r\nHost: localhost\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {ws_key}\r\nSec-WebSocket-Version: 13\r\n\r\n"
        );
        ws.write_all(upgrade.as_bytes()).unwrap();
        ws.flush().unwrap();
        let (mut hdr, mut one) = (Vec::new(), [0u8; 1]);
        while !hdr.ends_with(b"\r\n\r\n") {
            ws.read_exact(&mut one).unwrap();
            hdr.push(one[0]);
        }
        let hdr_str = String::from_utf8_lossy(&hdr);
        assert!(hdr_str.contains("101 Switching Protocols") && hdr_str.contains(&compute_websocket_accept(ws_key)));

        let mut seen = [false; 7];
        for _ in 0..32 {
            let frame = read_ws_frame(&mut ws, 4 * 1024 * 1024).unwrap().unwrap();
            assert_eq!(frame.opcode, WS_OP_BINARY);
            match decode_rsb1(&frame.payload).expect("decode rsb1") {
                RsbMessage::VoxelChunkDelta { .. } => seen[0] = true,
                RsbMessage::TfBatch { .. } => seen[1] = true,
                RsbMessage::LiveScanPoints { .. } => seen[2] = true,
                RsbMessage::PoseGraph { .. } => seen[3] = true,
                RsbMessage::CameraRgb24 { .. } => seen[4] = true,
                RsbMessage::TelemetryAndTimeline { .. } => seen[5] = true,
                RsbMessage::VlaVlmOverlay { .. } => seen[6] = true,
                _ => {}
            }
            if seen.iter().all(|&x| x) { break; }
        }
        assert!(seen.iter().all(|&x| x), "missing initial RSB1 snapshot frame: {seen:?}");

        let (c, t) = http_json(addr, "POST", "/api/timeline/control", Some(&json!({"action": "pause"})));
        assert_eq!((c, &t["playing"]), (200, &json!(false)));
        let (c, t) = http_json(addr, "POST", "/api/timeline/control", Some(&json!({"action": "seek", "cursor_ns": 15_000_000_000u64})));
        assert_eq!((c, &t["cursor_ns"]), (200, &json!(15_000_000_000u64)));
        let (c, t) = http_json(addr, "POST", "/api/timeline/control", Some(&json!({"action": "set_speed", "speed": 2.0})));
        assert!(c == 200 && (t["speed"].as_f64().unwrap() - 2.0).abs() < 1e-6);

        let (code, mcap_list) = http_json(addr, "GET", "/api/mcap/list", None);
        assert_eq!(code, 200);
        if let Some(p) = mcap_list["files"].as_array().and_then(|a| a.first()).and_then(|f| f["path"].as_str()) {
            let (c1, sw) = http_json(addr, "POST", "/api/sources/select", Some(&json!({"source_id": "mcap_replay", "mcap_path": p})));
            assert_eq!((c1, &sw["active_source"]), (200, &json!("mcap_replay")));
            let (c2, bk) = http_json(addr, "POST", "/api/sources/select", Some(&json!({"source_id": "slam_demo"})));
            assert_eq!((c2, &bk["active_source"]), (200, &json!("slam_demo")));
        }

        server.shutdown();
    }
}
