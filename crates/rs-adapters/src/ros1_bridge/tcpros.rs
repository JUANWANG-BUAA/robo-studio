//! Pure-std TCPROS connection header codec & bounded live topic streaming reader.

use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use rs_core::rosbag1::{decode_ros1_laserscan, decode_ros1_msg_dynamic, decode_ros1_odometry};

use super::{LiveEventsBuffer, Ros1Status, Ros1TopicInfo};

const MAX_TCPROS_HEADER_BYTES: usize = 1024 * 1024;
const MAX_TCPROS_FRAME_BYTES: usize = 8 * 1024 * 1024;
const TCPROS_CONNECT_TIMEOUT: Duration = Duration::from_millis(1200);
const TCPROS_READ_POLL_TIMEOUT: Duration = Duration::from_millis(120);
const MAX_PENDING_POINTS: usize = 65_536;
const MAX_LATEST_POINTS: usize = 4_096;
const MAX_PENDING_SCALARS: usize = 4_096;

/// Encodes a TCPROS connection header:
/// `4-byte LE total_body_len` followed by repeated `(4-byte LE field_len + "key=value")`.
pub fn encode_tcpros_header(fields: &[(&str, &str)]) -> Vec<u8> {
    let mut body = Vec::new();
    for (k, v) in fields {
        let len = (k.len() + 1 + v.len()) as u32;
        body.extend_from_slice(&len.to_le_bytes());
        body.extend_from_slice(k.as_bytes());
        body.push(b'=');
        body.extend_from_slice(v.as_bytes());
    }
    let mut out = Vec::with_capacity(4 + body.len());
    out.extend_from_slice(&(body.len() as u32).to_le_bytes());
    out.extend_from_slice(&body);
    out
}

/// Decodes a TCPROS connection header frame from a byte slice.
pub fn decode_tcpros_header(bytes: &[u8]) -> Result<BTreeMap<String, String>, String> {
    if bytes.len() < 4 {
        return Err("TCPROS header too short (< 4 bytes)".to_string());
    }
    let total_len = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]) as usize;
    if total_len > MAX_TCPROS_HEADER_BYTES {
        return Err(format!("TCPROS header length {total_len} exceeds limit"));
    }
    if bytes.len() < 4 + total_len {
        return Err(format!(
            "TCPROS header truncated: expected {} body bytes, got {}",
            total_len,
            bytes.len() - 4
        ));
    }
    parse_tcpros_body(&bytes[4..4 + total_len])
}

/// Reads and decodes a TCPROS connection header directly from any `Read` stream.
pub fn read_tcpros_header<R: Read>(reader: &mut R) -> Result<BTreeMap<String, String>, String> {
    let mut len_buf = [0u8; 4];
    reader
        .read_exact(&mut len_buf)
        .map_err(|e| format!("TCPROS header len read failed: {e}"))?;
    let total_len = u32::from_le_bytes(len_buf) as usize;
    if total_len > MAX_TCPROS_HEADER_BYTES {
        return Err(format!("TCPROS header length {total_len} exceeds limit"));
    }
    let mut body = vec![0u8; total_len];
    reader
        .read_exact(&mut body)
        .map_err(|e| format!("TCPROS header body read failed: {e}"))?;
    parse_tcpros_body(&body)
}

fn parse_tcpros_body(body: &[u8]) -> Result<BTreeMap<String, String>, String> {
    let mut map = BTreeMap::new();
    let mut pos = 0usize;
    while pos < body.len() {
        if pos + 4 > body.len() {
            return Err(format!("TCPROS field length truncated at offset {pos}"));
        }
        let field_len =
            u32::from_le_bytes([body[pos], body[pos + 1], body[pos + 2], body[pos + 3]]) as usize;
        pos += 4;
        if pos + field_len > body.len() {
            return Err(format!(
                "TCPROS field truncated at offset {pos} (need {field_len}, remain {})",
                body.len().saturating_sub(pos)
            ));
        }
        let raw = &body[pos..pos + field_len];
        pos += field_len;
        let Some(eq) = raw.iter().position(|&b| b == b'=') else {
            return Err("TCPROS field missing '=' separator".to_string());
        };
        let key = String::from_utf8_lossy(&raw[..eq]).into_owned();
        let val = String::from_utf8_lossy(&raw[eq + 1..]).into_owned();
        map.insert(key, val);
    }
    Ok(map)
}

pub(super) struct TcprosHandshake {
    pub stream: TcpStream,
    pub resolved_type: String,
    pub md5sum: String,
    pub message_definition: String,
}

/// Connects to a ROS 1 TCPROS publisher `(host, port)`, sends the spec-compliant
/// subscriber connection header, and validates the publisher response header.
pub(super) fn connect_and_handshake_tcpros(
    host: &str,
    port: u16,
    topic: &str,
    msg_type: &str,
) -> Result<TcprosHandshake, String> {
    let addrs: Vec<_> = (host, port)
        .to_socket_addrs()
        .map_err(|e| format!("failed to resolve TCPROS publisher '{host}:{port}': {e}"))?
        .collect();
    let sock = *addrs
        .first()
        .ok_or_else(|| format!("no address resolved for TCPROS '{host}:{port}'"))?;

    let mut stream = TcpStream::connect_timeout(&sock, TCPROS_CONNECT_TIMEOUT)
        .map_err(|e| format!("TCPROS connect to {host}:{port} failed: {e}"))?;
    let _ = stream.set_nodelay(true);
    let _ = stream.set_read_timeout(Some(TCPROS_CONNECT_TIMEOUT));
    let _ = stream.set_write_timeout(Some(TCPROS_CONNECT_TIMEOUT));

    let req_type = if msg_type.trim().is_empty() {
        "*"
    } else {
        msg_type.trim()
    };
    let req_hdr = encode_tcpros_header(&[
        ("callerid", "/robostudio"),
        ("topic", topic),
        ("type", req_type),
        ("md5sum", "*"),
        ("tcp_nodelay", "1"),
    ]);
    stream
        .write_all(&req_hdr)
        .map_err(|e| format!("TCPROS handshake write failed: {e}"))?;
    stream
        .flush()
        .map_err(|e| format!("TCPROS handshake flush failed: {e}"))?;

    let resp_hdr = read_tcpros_header(&mut stream)?;
    if let Some(err) = resp_hdr.get("error") {
        return Err(format!("TCPROS publisher rejected subscription: {err}"));
    }
    let resolved_type = resp_hdr
        .get("type")
        .cloned()
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| req_type.to_string());
    let md5sum = resp_hdr.get("md5sum").cloned().unwrap_or_default();
    let message_definition = resp_hdr
        .get("message_definition")
        .cloned()
        .unwrap_or_default();

    let _ = stream.set_read_timeout(Some(TCPROS_READ_POLL_TIMEOUT));
    Ok(TcprosHandshake {
        stream,
        resolved_type,
        md5sum,
        message_definition,
    })
}

fn read_exact_stoppable(
    stream: &mut TcpStream,
    buf: &mut [u8],
    stop: &AtomicBool,
) -> Option<bool> {
    let mut filled = 0usize;
    while filled < buf.len() {
        if stop.load(Ordering::Relaxed) {
            return Some(false);
        }
        match stream.read(&mut buf[filled..]) {
            Ok(0) => return None,
            Ok(n) => filled += n,
            Err(e)
                if e.kind() == std::io::ErrorKind::WouldBlock
                    || e.kind() == std::io::ErrorKind::TimedOut =>
            {
                continue;
            }
            Err(_) => return None,
        }
    }
    Some(true)
}

/// Spawns a stop-flag-controlled background TCPROS frame reader thread decoding
/// `sensor_msgs/LaserScan`, `nav_msgs/Odometry`, or dynamic ROS 1 `.msg` frames.
pub(super) fn spawn_tcpros_reader(
    mut stream: TcpStream,
    topic: String,
    msg_type: String,
    message_definition: String,
    stop: Arc<AtomicBool>,
    status: Arc<Mutex<Ros1Status>>,
    live: Arc<Mutex<LiveEventsBuffer>>,
) -> JoinHandle<()> {
    thread::spawn(move || {
        let mut len_buf = [0u8; 4];
        while !stop.load(Ordering::Relaxed) {
            match read_exact_stoppable(&mut stream, &mut len_buf, &stop) {
                Some(true) => {}
                Some(false) | None => break,
            }
            let frame_len = u32::from_le_bytes(len_buf) as usize;
            if frame_len == 0 || frame_len > MAX_TCPROS_FRAME_BYTES {
                break;
            }
            let mut payload = vec![0u8; frame_len];
            match read_exact_stoppable(&mut stream, &mut payload, &stop) {
                Some(true) => {}
                Some(false) | None => break,
            }

            let mut decoded_pts: Vec<[f32; 4]> = Vec::new();
            let mut decoded_scalars: Vec<(String, f64)> = Vec::new();

            match msg_type.as_str() {
                "sensor_msgs/LaserScan" => {
                    if let Ok(scan) = decode_ros1_laserscan(&payload) {
                        decoded_pts = scan.to_points(None, 0.35);
                        decoded_scalars.push((
                            format!("ros1{topic}/points"),
                            decoded_pts.len() as f64,
                        ));
                    }
                }
                "nav_msgs/Odometry" => {
                    if let Ok(odom) = decode_ros1_odometry(&payload) {
                        decoded_scalars.push(("ros1/odom_x".to_string(), odom.position[0]));
                        decoded_scalars.push(("ros1/odom_y".to_string(), odom.position[1]));
                        decoded_scalars.push(("ros1/odom_z".to_string(), odom.position[2]));
                        decoded_scalars.push(("ros1/odom_vx".to_string(), odom.linear_vel[0]));
                        decoded_scalars.push(("ros1/odom_wz".to_string(), odom.angular_vel[2]));
                    }
                }
                _ => {
                    if !message_definition.trim().is_empty() {
                        if let Ok((_val, series)) =
                            decode_ros1_msg_dynamic(&msg_type, &message_definition, &payload)
                        {
                            for (k, v) in series {
                                decoded_scalars.push((format!("ros1/{k}"), v));
                            }
                        }
                    }
                }
            }

            // Update topic msg_count
            if let Ok(mut st) = status.lock() {
                if let Some(info) = st.topics.iter_mut().find(|t| t.topic == topic) {
                    info.msg_count = info.msg_count.saturating_add(1);
                    if info.msg_type == "unknown" || info.msg_type.is_empty() {
                        info.msg_type = msg_type.clone();
                    }
                } else {
                    st.topics.push(Ros1TopicInfo {
                        topic: topic.clone(),
                        msg_type: msg_type.clone(),
                        publishers: Vec::new(),
                        subscribers: vec!["/robostudio".to_string()],
                        msg_count: 1,
                    });
                }
            }

            // Store latest & pending decoded points / scalars with strict bounded caps
            if !decoded_pts.is_empty() || !decoded_scalars.is_empty() {
                if let Ok(mut buf) = live.lock() {
                    if !decoded_pts.is_empty() {
                        let keep_latest = decoded_pts.len().min(MAX_LATEST_POINTS);
                        buf.latest_points = decoded_pts[..keep_latest].to_vec();
                        let avail = MAX_PENDING_POINTS.saturating_sub(buf.pending_points.len());
                        if avail > 0 {
                            let take = decoded_pts.len().min(avail);
                            buf.pending_points.extend_from_slice(&decoded_pts[..take]);
                        }
                    }
                    for (k, v) in decoded_scalars {
                        if v.is_finite() {
                            buf.latest_scalars.insert(k.clone(), v);
                            if buf.pending_scalars.len() < MAX_PENDING_SCALARS {
                                buf.pending_scalars.push((k, v));
                            }
                        }
                    }
                }
            }
        }
    })
}
