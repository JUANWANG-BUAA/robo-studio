//! Pure-Rust ROS 1 `.bag` v2.0 Binary Reader, Message Decoders & Demo Generator.
//!
//! Zero external ROS 1 / C++ dependencies — parses genuine `#ROSBAG V2.0\n` binary
//! record streams including uncompressed and `lz4`-compressed `Chunk` (`0x05`) records,
//! `BagHeader` (`0x03`), `Connection` (`0x07`), and `MessageData` (`0x02`).
//!
//! Implements native ROS 1 packed little-endian binary decoders (no OMG CDR 4-byte
//! encapsulation header and no alignment padding):
//! - `sensor_msgs/LaserScan` -> 3D `(x, y, z, intensity)` points
//! - `nav_msgs/Odometry` -> 6-DOF pose `(x, y, z, qx, qy, qz, qw)` & twist `(vx, vy, wz)`
//! - Dynamic ROS 1 `.msg` reflection (`decode_ros1_msg_dynamic`) -> `serde_json::Value`
//!   + flattened numeric series for plotting custom topics (e.g. `robostudio_msgs/WheelDiag`)

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::io::{Read, Write};
use std::path::Path;

use serde::{Deserialize, Serialize};
use serde_json::{Map, Number, Value};

use crate::cdr_dynamic::extract_numeric_series;
use crate::tf::{euler_zyx_to_quat, rotate_vec3};

pub const ROSBAG_V2_MAGIC: &[u8; 13] = b"#ROSBAG V2.0\n";

pub const OP_MESSAGE_DATA: u8 = 0x02;
pub const OP_BAG_HEADER: u8 = 0x03;
pub const OP_INDEX_DATA: u8 = 0x04;
pub const OP_CHUNK: u8 = 0x05;
pub const OP_CHUNK_INFO: u8 = 0x06;
pub const OP_CONNECTION: u8 = 0x07;

const MAX_CHUNK_DECOMPRESSED_BYTES: usize = 256 * 1024 * 1024;
const MAX_ARRAY_LEN: usize = 4_000_000;
const MAX_RECURSION_DEPTH: usize = 32;

pub const DEMO_WHEEL_DIAG_TYPE: &str = "robostudio_msgs/WheelDiag";
pub const DEMO_WHEEL_DIAG_DEF: &str = "\
Header header
float32 left_rpm
float32 right_rpm
float32 bus_voltage
float32 motor_temp_c
float32 slip_ratio
string mode
";

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1BagHeader {
    pub index_pos: u64,
    pub conn_count: u32,
    pub chunk_count: u32,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1Connection {
    pub conn_id: u32,
    pub topic: String,
    pub msg_type: String,
    pub md5sum: String,
    pub message_definition: String,
    pub callerid: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ros1Message {
    pub conn_id: u32,
    pub topic: String,
    pub msg_type: String,
    pub timestamp_ns: u64,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ros1TopicSummary {
    pub topic: String,
    pub msg_type: String,
    pub message_count: usize,
    pub md5sum: String,
}

#[derive(Debug, Clone)]
pub struct Ros1Bag {
    pub header: Option<Ros1BagHeader>,
    pub connections: BTreeMap<u32, Ros1Connection>,
    pub messages: Vec<Ros1Message>,
    pub record_count: usize,
    pub chunk_count: usize,
    pub start_ns: u64,
    pub end_ns: u64,
    pub size_bytes: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Ros1LaserScan {
    pub seq: u32,
    pub stamp_ns: u64,
    pub frame_id: String,
    pub angle_min: f32,
    pub angle_max: f32,
    pub angle_increment: f32,
    pub time_increment: f32,
    pub scan_time: f32,
    pub range_min: f32,
    pub range_max: f32,
    pub ranges: Vec<f32>,
    pub intensities: Vec<f32>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Ros1Odometry {
    pub seq: u32,
    pub stamp_ns: u64,
    pub frame_id: String,
    pub child_frame_id: String,
    pub position: [f64; 3],
    /// Quaternion `[qx, qy, qz, qw]`
    pub orientation: [f64; 4],
    pub linear_vel: [f64; 3],
    pub angular_vel: [f64; 3],
}

impl Ros1LaserScan {
    /// Projects valid scan ranges into 3D `(x, y, z, intensity)` points.
    /// When `world_pose` is provided as `(position, quat_xyzw)`, points are transformed
    /// into world coordinates.
    pub fn to_points(&self, world_pose: Option<([f64; 3], [f64; 4])>, z_height: f32) -> Vec<[f32; 4]> {
        let mut pts = Vec::with_capacity(self.ranges.len());
        let rmin = self.range_min.max(0.02);
        let rmax = if self.range_max > rmin {
            self.range_max
        } else {
            100.0
        };
        let has_intensities = self.intensities.len() == self.ranges.len();

        for (idx, &r) in self.ranges.iter().enumerate() {
            if !r.is_finite() || r < rmin || r > rmax {
                continue;
            }
            let angle = self.angle_min + (idx as f32) * self.angle_increment;
            let lx = (r * angle.cos()) as f64;
            let ly = (r * angle.sin()) as f64;
            let lz = z_height as f64;
            let raw_i = if has_intensities && self.intensities[idx].is_finite() {
                self.intensities[idx]
            } else {
                (1.0 - (r / rmax)).clamp(0.15, 0.95)
            };
            let norm_i = if raw_i > 1.0 {
                (raw_i / 255.0).clamp(0.0, 1.0)
            } else {
                raw_i.clamp(0.0, 1.0)
            };

            let (wx, wy, wz) = if let Some((pos, q)) = world_pose {
                let rot = rotate_vec3(q, [lx, ly, lz]);
                (pos[0] + rot[0], pos[1] + rot[1], pos[2] + rot[2])
            } else {
                (lx, ly, lz)
            };
            pts.push([wx as f32, wy as f32, wz as f32, norm_i]);
        }
        pts
    }
}

// ---------------------------------------------------------------------------
// ROS 1 Bag v2.0 Binary Record Parsing
// ---------------------------------------------------------------------------

fn parse_header_fields(bytes: &[u8]) -> Result<BTreeMap<String, Vec<u8>>, String> {
    let mut fields = BTreeMap::new();
    let mut pos = 0usize;
    while pos < bytes.len() {
        if pos + 4 > bytes.len() {
            return Err(format!(
                "ROSBAG header truncated reading field_len at offset {pos}"
            ));
        }
        let field_len = u32::from_le_bytes([
            bytes[pos],
            bytes[pos + 1],
            bytes[pos + 2],
            bytes[pos + 3],
        ]) as usize;
        pos += 4;
        if pos + field_len > bytes.len() {
            return Err(format!(
                "ROSBAG header field truncated at offset {pos} (need {field_len}, remain {})",
                bytes.len().saturating_sub(pos)
            ));
        }
        let field = &bytes[pos..pos + field_len];
        pos += field_len;

        let Some(eq_idx) = field.iter().position(|&b| b == b'=') else {
            return Err("ROSBAG header field missing '=' separator".to_string());
        };
        let key = std::str::from_utf8(&field[..eq_idx])
            .map_err(|e| format!("invalid UTF-8 header key: {e}"))?
            .to_string();
        let val = field[eq_idx + 1..].to_vec();
        fields.insert(key, val);
    }
    Ok(fields)
}

fn header_u8(fields: &BTreeMap<String, Vec<u8>>, key: &str) -> Result<u8, String> {
    let v = fields
        .get(key)
        .ok_or_else(|| format!("ROSBAG header missing '{key}'"))?;
    if v.len() != 1 {
        return Err(format!("ROSBAG header '{key}' expected 1 byte, got {}", v.len()));
    }
    Ok(v[0])
}

fn header_u32(fields: &BTreeMap<String, Vec<u8>>, key: &str) -> Result<u32, String> {
    let v = fields
        .get(key)
        .ok_or_else(|| format!("ROSBAG header missing '{key}'"))?;
    if v.len() != 4 {
        return Err(format!("ROSBAG header '{key}' expected 4 bytes, got {}", v.len()));
    }
    Ok(u32::from_le_bytes([v[0], v[1], v[2], v[3]]))
}

fn header_u64(fields: &BTreeMap<String, Vec<u8>>, key: &str) -> Result<u64, String> {
    let v = fields
        .get(key)
        .ok_or_else(|| format!("ROSBAG header missing '{key}'"))?;
    if v.len() != 8 {
        return Err(format!("ROSBAG header '{key}' expected 8 bytes, got {}", v.len()));
    }
    Ok(u64::from_le_bytes([
        v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
    ]))
}

fn header_time_ns(fields: &BTreeMap<String, Vec<u8>>, key: &str) -> Result<u64, String> {
    let v = fields
        .get(key)
        .ok_or_else(|| format!("ROSBAG header missing '{key}'"))?;
    if v.len() != 8 {
        return Err(format!("ROSBAG header '{key}' expected 8-byte ros::Time, got {}", v.len()));
    }
    let sec = u32::from_le_bytes([v[0], v[1], v[2], v[3]]) as u64;
    let nsec = u32::from_le_bytes([v[4], v[5], v[6], v[7]]) as u64;
    Ok(sec.saturating_mul(1_000_000_000).saturating_add(nsec))
}

fn header_string(fields: &BTreeMap<String, Vec<u8>>, key: &str) -> String {
    fields
        .get(key)
        .map(|b| String::from_utf8_lossy(b).into_owned())
        .unwrap_or_default()
}

fn parse_record_stream(
    bytes: &[u8],
    start: usize,
    bag_header: &mut Option<Ros1BagHeader>,
    connections: &mut BTreeMap<u32, Ros1Connection>,
    raw_messages: &mut Vec<(u32, u64, Vec<u8>)>,
    record_count: &mut usize,
    chunk_count: &mut usize,
    depth: usize,
) -> Result<(), String> {
    if depth > 4 {
        return Err("ROSBAG nested chunk recursion limit exceeded".to_string());
    }
    let mut pos = start;
    while pos < bytes.len() {
        if pos + 4 > bytes.len() {
            return Err(format!(
                "ROSBAG record truncated reading header_len at offset {pos}"
            ));
        }
        let header_len = u32::from_le_bytes([
            bytes[pos],
            bytes[pos + 1],
            bytes[pos + 2],
            bytes[pos + 3],
        ]) as usize;
        pos += 4;
        if pos + header_len + 4 > bytes.len() {
            return Err(format!(
                "ROSBAG record header truncated at offset {pos} (header_len={header_len})"
            ));
        }
        let hdr_bytes = &bytes[pos..pos + header_len];
        pos += header_len;

        let data_len = u32::from_le_bytes([
            bytes[pos],
            bytes[pos + 1],
            bytes[pos + 2],
            bytes[pos + 3],
        ]) as usize;
        pos += 4;
        if pos + data_len > bytes.len() {
            return Err(format!(
                "ROSBAG record data truncated at offset {pos} (data_len={data_len}, remain {})",
                bytes.len().saturating_sub(pos)
            ));
        }
        let data_bytes = &bytes[pos..pos + data_len];
        pos += data_len;

        let fields = parse_header_fields(hdr_bytes)?;
        let op = header_u8(&fields, "op")?;
        *record_count += 1;

        match op {
            OP_BAG_HEADER => {
                let index_pos = header_u64(&fields, "index_pos").unwrap_or(0);
                let conn_count = header_u32(&fields, "conn_count").unwrap_or(0);
                let chunks = header_u32(&fields, "chunk_count").unwrap_or(0);
                *bag_header = Some(Ros1BagHeader {
                    index_pos,
                    conn_count,
                    chunk_count: chunks,
                });
            }
            OP_CONNECTION => {
                let conn_id = header_u32(&fields, "conn")?;
                let outer_topic = header_string(&fields, "topic");
                let conn_fields = parse_header_fields(data_bytes)?;
                let topic = if !outer_topic.is_empty() {
                    outer_topic
                } else {
                    header_string(&conn_fields, "topic")
                };
                let msg_type = header_string(&conn_fields, "type");
                let md5sum = header_string(&conn_fields, "md5sum");
                let message_definition = header_string(&conn_fields, "message_definition");
                let callerid = header_string(&conn_fields, "callerid");
                connections.insert(
                    conn_id,
                    Ros1Connection {
                        conn_id,
                        topic,
                        msg_type,
                        md5sum,
                        message_definition,
                        callerid,
                    },
                );
            }
            OP_MESSAGE_DATA => {
                let conn_id = header_u32(&fields, "conn")?;
                let ts_ns = header_time_ns(&fields, "time")?;
                raw_messages.push((conn_id, ts_ns, data_bytes.to_vec()));
            }
            OP_CHUNK => {
                *chunk_count += 1;
                let compression = header_string(&fields, "compression");
                let declared_size = header_u32(&fields, "size").unwrap_or(0) as usize;
                if compression.is_empty() || compression.eq_ignore_ascii_case("none") {
                    parse_record_stream(
                        data_bytes,
                        0,
                        bag_header,
                        connections,
                        raw_messages,
                        record_count,
                        chunk_count,
                        depth + 1,
                    )?;
                } else if compression.eq_ignore_ascii_case("lz4") {
                    let mut decompressed =
                        Vec::with_capacity(declared_size.min(16 * 1024 * 1024));
                    let frame_res = {
                        let mut dec = lz4_flex::frame::FrameDecoder::new(data_bytes);
                        dec.by_ref()
                            .take(MAX_CHUNK_DECOMPRESSED_BYTES as u64)
                            .read_to_end(&mut decompressed)
                    };
                    if frame_res.is_err() || (decompressed.is_empty() && declared_size > 0) {
                        if declared_size > 0 && declared_size <= MAX_CHUNK_DECOMPRESSED_BYTES {
                            decompressed = lz4_flex::block::decompress(data_bytes, declared_size)
                                .map_err(|e| format!("ROSBAG lz4 chunk decode failed: {e}"))?;
                        } else if let Err(e) = frame_res {
                            return Err(format!("ROSBAG lz4 frame decode failed: {e}"));
                        }
                    }
                    parse_record_stream(
                        &decompressed,
                        0,
                        bag_header,
                        connections,
                        raw_messages,
                        record_count,
                        chunk_count,
                        depth + 1,
                    )?;
                } else {
                    return Err(format!(
                        "unsupported ROSBAG chunk compression '{compression}' (supported: none, lz4)"
                    ));
                }
            }
            OP_INDEX_DATA | OP_CHUNK_INFO => {}
            _ => {}
        }
    }
    Ok(())
}

impl Ros1Bag {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let p = path.as_ref();
        let bytes = fs::read(p)
            .map_err(|e| format!("failed to read ROS 1 bag {}: {e}", p.display()))?;
        Self::from_bytes(&bytes)
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() < ROSBAG_V2_MAGIC.len() {
            return Err(format!(
                "ROSBAG buffer too short: {} bytes (min {})",
                bytes.len(),
                ROSBAG_V2_MAGIC.len()
            ));
        }
        if &bytes[..ROSBAG_V2_MAGIC.len()] != ROSBAG_V2_MAGIC {
            return Err("invalid ROS 1 bag magic (expected '#ROSBAG V2.0\\n')".to_string());
        }

        let mut header = None;
        let mut connections = BTreeMap::new();
        let mut raw_messages = Vec::new();
        let mut record_count = 0usize;
        let mut chunk_count = 0usize;

        parse_record_stream(
            bytes,
            ROSBAG_V2_MAGIC.len(),
            &mut header,
            &mut connections,
            &mut raw_messages,
            &mut record_count,
            &mut chunk_count,
            0,
        )?;

        let mut messages = Vec::with_capacity(raw_messages.len());
        let mut start_ns = u64::MAX;
        let mut end_ns = 0u64;
        for (conn_id, timestamp_ns, data) in raw_messages {
            let (topic, msg_type) = connections
                .get(&conn_id)
                .map(|c| (c.topic.clone(), c.msg_type.clone()))
                .unwrap_or_else(|| (format!("/conn_{conn_id}"), "unknown".to_string()));
            if timestamp_ns < start_ns {
                start_ns = timestamp_ns;
            }
            if timestamp_ns > end_ns {
                end_ns = timestamp_ns;
            }
            messages.push(Ros1Message {
                conn_id,
                topic,
                msg_type,
                timestamp_ns,
                data,
            });
        }
        if messages.is_empty() {
            start_ns = 0;
            end_ns = 0;
        } else {
            messages.sort_by_key(|m| m.timestamp_ns);
        }

        Ok(Self {
            header,
            connections,
            messages,
            record_count,
            chunk_count,
            start_ns,
            end_ns,
            size_bytes: bytes.len() as u64,
        })
    }

    pub fn topic_summaries(&self) -> Vec<Ros1TopicSummary> {
        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
        for m in &self.messages {
            *counts.entry(m.topic.clone()).or_insert(0) += 1;
        }
        let mut by_topic: BTreeMap<String, Ros1TopicSummary> = BTreeMap::new();
        for c in self.connections.values() {
            by_topic
                .entry(c.topic.clone())
                .or_insert_with(|| Ros1TopicSummary {
                    topic: c.topic.clone(),
                    msg_type: c.msg_type.clone(),
                    message_count: *counts.get(&c.topic).unwrap_or(&0),
                    md5sum: c.md5sum.clone(),
                });
        }
        by_topic.into_values().collect()
    }
}

// ---------------------------------------------------------------------------
// Packed Little-Endian ROS 1 Binary Reader & Writer (Zero Alignment Padding)
// ---------------------------------------------------------------------------

pub struct Ros1Reader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> Ros1Reader<'a> {
    pub fn new(buf: &'a [u8]) -> Self {
        Self { buf, pos: 0 }
    }

    pub fn remaining(&self) -> usize {
        self.buf.len().saturating_sub(self.pos)
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        if self.pos + n > self.buf.len() {
            return Err(format!(
                "ROS1 payload EOF at offset {} (need {n}, len {})",
                self.pos,
                self.buf.len()
            ));
        }
        let s = &self.buf[self.pos..self.pos + n];
        self.pos += n;
        Ok(s)
    }

    pub fn read_bool(&mut self) -> Result<bool, String> {
        Ok(self.take(1)?[0] != 0)
    }
    pub fn read_u8(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }
    pub fn read_i8(&mut self) -> Result<i8, String> {
        Ok(self.take(1)?[0] as i8)
    }
    pub fn read_i16(&mut self) -> Result<i16, String> {
        let b = self.take(2)?;
        Ok(i16::from_le_bytes([b[0], b[1]]))
    }
    pub fn read_u16(&mut self) -> Result<u16, String> {
        let b = self.take(2)?;
        Ok(u16::from_le_bytes([b[0], b[1]]))
    }
    pub fn read_i32(&mut self) -> Result<i32, String> {
        let b = self.take(4)?;
        Ok(i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    pub fn read_u32(&mut self) -> Result<u32, String> {
        let b = self.take(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    pub fn read_i64(&mut self) -> Result<i64, String> {
        let b = self.take(8)?;
        Ok(i64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }
    pub fn read_u64(&mut self) -> Result<u64, String> {
        let b = self.take(8)?;
        Ok(u64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }
    pub fn read_f32(&mut self) -> Result<f32, String> {
        let b = self.take(4)?;
        Ok(f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    pub fn read_f64(&mut self) -> Result<f64, String> {
        let b = self.take(8)?;
        Ok(f64::from_le_bytes([
            b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
        ]))
    }
    pub fn read_string(&mut self) -> Result<String, String> {
        let len = self.read_u32()? as usize;
        if len > MAX_ARRAY_LEN {
            return Err(format!("ROS1 string length {len} exceeds limit"));
        }
        let b = self.take(len)?;
        Ok(String::from_utf8_lossy(b).into_owned())
    }
    pub fn read_header(&mut self) -> Result<(u32, u64, String), String> {
        let seq = self.read_u32()?;
        let sec = self.read_u32()? as u64;
        let nsec = self.read_u32()? as u64;
        let frame_id = self.read_string()?;
        Ok((
            seq,
            sec.saturating_mul(1_000_000_000).saturating_add(nsec),
            frame_id,
        ))
    }
    pub fn read_f32_vec(&mut self) -> Result<Vec<f32>, String> {
        let count = self.read_u32()? as usize;
        if count > MAX_ARRAY_LEN {
            return Err(format!("ROS1 float32[] length {count} exceeds limit"));
        }
        let raw = self.take(count.checked_mul(4).ok_or("f32[] overflow")?)?;
        let mut out = Vec::with_capacity(count);
        for chunk in raw.chunks_exact(4) {
            out.push(f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
        }
        Ok(out)
    }
}

#[derive(Default)]
pub struct Ros1Writer {
    buf: Vec<u8>,
}

impl Ros1Writer {
    pub fn new() -> Self {
        Self { buf: Vec::new() }
    }
    pub fn write_bool(&mut self, v: bool) {
        self.buf.push(u8::from(v));
    }
    pub fn write_u8(&mut self, v: u8) {
        self.buf.push(v);
    }
    pub fn write_u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn write_f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn write_f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }
    pub fn write_string(&mut self, s: &str) {
        let b = s.as_bytes();
        self.write_u32(b.len() as u32);
        self.buf.extend_from_slice(b);
    }
    pub fn write_header(&mut self, seq: u32, sec: u32, nsec: u32, frame_id: &str) {
        self.write_u32(seq);
        self.write_u32(sec);
        self.write_u32(nsec);
        self.write_string(frame_id);
    }
    pub fn write_f32_slice(&mut self, vals: &[f32]) {
        self.write_u32(vals.len() as u32);
        for &v in vals {
            self.write_f32(v);
        }
    }
    pub fn finish(self) -> Vec<u8> {
        self.buf
    }
}

// ---------------------------------------------------------------------------
// Standard ROS 1 Message Decoders (LaserScan & Odometry)
// ---------------------------------------------------------------------------

pub fn decode_ros1_laserscan(bytes: &[u8]) -> Result<Ros1LaserScan, String> {
    let mut r = Ros1Reader::new(bytes);
    let (seq, stamp_ns, frame_id) = r.read_header()?;
    let angle_min = r.read_f32()?;
    let angle_max = r.read_f32()?;
    let angle_increment = r.read_f32()?;
    let time_increment = r.read_f32()?;
    let scan_time = r.read_f32()?;
    let range_min = r.read_f32()?;
    let range_max = r.read_f32()?;
    let ranges = r.read_f32_vec()?;
    let intensities = r.read_f32_vec()?;
    Ok(Ros1LaserScan {
        seq,
        stamp_ns,
        frame_id,
        angle_min,
        angle_max,
        angle_increment,
        time_increment,
        scan_time,
        range_min,
        range_max,
        ranges,
        intensities,
    })
}

pub fn decode_ros1_odometry(bytes: &[u8]) -> Result<Ros1Odometry, String> {
    let mut r = Ros1Reader::new(bytes);
    let (seq, stamp_ns, frame_id) = r.read_header()?;
    let child_frame_id = r.read_string()?;

    let px = r.read_f64()?;
    let py = r.read_f64()?;
    let pz = r.read_f64()?;
    let qx = r.read_f64()?;
    let qy = r.read_f64()?;
    let qz = r.read_f64()?;
    let qw = r.read_f64()?;
    // Skip 36 * f64 pose covariance
    for _ in 0..36 {
        let _ = r.read_f64()?;
    }

    let vx = r.read_f64()?;
    let vy = r.read_f64()?;
    let vz = r.read_f64()?;
    let wx = r.read_f64()?;
    let wy = r.read_f64()?;
    let wz = r.read_f64()?;
    // Skip 36 * f64 twist covariance (tolerating truncated tail if absent)
    if r.remaining() >= 36 * 8 {
        for _ in 0..36 {
            let _ = r.read_f64()?;
        }
    }

    Ok(Ros1Odometry {
        seq,
        stamp_ns,
        frame_id,
        child_frame_id,
        position: [px, py, pz],
        orientation: [qx, qy, qz, qw],
        linear_vel: [vx, vy, vz],
        angular_vel: [wx, wy, wz],
    })
}

// ---------------------------------------------------------------------------
// Generic Dynamic ROS 1 `.msg` Decoder
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
enum Ros1Prim {
    Bool,
    Int8,
    Uint8,
    Int16,
    Uint16,
    Int32,
    Uint32,
    Int64,
    Uint64,
    Float32,
    Float64,
    String,
    Time,
    Duration,
}

#[derive(Debug, Clone)]
enum Ros1FieldType {
    Prim(Ros1Prim),
    Custom(String),
}

#[derive(Debug, Clone, Copy)]
enum Ros1Card {
    Single,
    Fixed(usize),
    Dynamic,
}

#[derive(Debug, Clone)]
struct Ros1Field {
    name: String,
    ty: Ros1FieldType,
    card: Ros1Card,
}

fn canonicalize_ros1_type(raw: &str) -> String {
    let t = raw.trim().trim_start_matches('/');
    match t {
        "Header" | "std_msgs/Header" | "std_msgs/msg/Header" => "std_msgs/Header".to_string(),
        _ => {
            let parts: Vec<&str> = t.split('/').filter(|s| !s.is_empty()).collect();
            match parts.as_slice() {
                [pkg, "msg", ty] => format!("{pkg}/{ty}"),
                [pkg, ty] => format!("{pkg}/{ty}"),
                _ => t.to_string(),
            }
        }
    }
}

fn parse_ros1_prim(s: &str) -> Option<Ros1Prim> {
    match s {
        "bool" => Some(Ros1Prim::Bool),
        "int8" | "byte" => Some(Ros1Prim::Int8),
        "uint8" | "char" => Some(Ros1Prim::Uint8),
        "int16" => Some(Ros1Prim::Int16),
        "uint16" => Some(Ros1Prim::Uint16),
        "int32" => Some(Ros1Prim::Int32),
        "uint32" => Some(Ros1Prim::Uint32),
        "int64" => Some(Ros1Prim::Int64),
        "uint64" => Some(Ros1Prim::Uint64),
        "float32" => Some(Ros1Prim::Float32),
        "float64" => Some(Ros1Prim::Float64),
        "string" => Some(Ros1Prim::String),
        "time" => Some(Ros1Prim::Time),
        "duration" => Some(Ros1Prim::Duration),
        _ => None,
    }
}

fn strip_ros1_comment(line: &str) -> &str {
    line.split('#').next().unwrap_or("")
}

fn is_ros1_separator(line: &str) -> bool {
    let t = line.trim();
    t.len() >= 3 && t.bytes().all(|b| b == b'=')
}

fn parse_ros1_schema(root_type: &str, def: &str) -> Result<HashMap<String, Vec<Ros1Field>>, String> {
    let root = canonicalize_ros1_type(root_type);
    let mut map: HashMap<String, Vec<Ros1Field>> = HashMap::new();

    // Built-in ROS 1 std_msgs/Header (seq: uint32, stamp: time, frame_id: string)
    map.insert(
        "std_msgs/Header".to_string(),
        vec![
            Ros1Field {
                name: "seq".to_string(),
                ty: Ros1FieldType::Prim(Ros1Prim::Uint32),
                card: Ros1Card::Single,
            },
            Ros1Field {
                name: "stamp".to_string(),
                ty: Ros1FieldType::Prim(Ros1Prim::Time),
                card: Ros1Card::Single,
            },
            Ros1Field {
                name: "frame_id".to_string(),
                ty: Ros1FieldType::Prim(Ros1Prim::String),
                card: Ros1Card::Single,
            },
        ],
    );
    let vec3 = vec![
        Ros1Field {
            name: "x".to_string(),
            ty: Ros1FieldType::Prim(Ros1Prim::Float64),
            card: Ros1Card::Single,
        },
        Ros1Field {
            name: "y".to_string(),
            ty: Ros1FieldType::Prim(Ros1Prim::Float64),
            card: Ros1Card::Single,
        },
        Ros1Field {
            name: "z".to_string(),
            ty: Ros1FieldType::Prim(Ros1Prim::Float64),
            card: Ros1Card::Single,
        },
    ];
    map.insert("geometry_msgs/Vector3".to_string(), vec3.clone());
    map.insert("geometry_msgs/Point".to_string(), vec3);

    let mut cur_name = root.clone();
    let mut cur_fields: Vec<Ros1Field> = Vec::new();
    let mut has_content = false;

    for raw_line in def.lines() {
        if is_ros1_separator(raw_line) {
            if has_content && !cur_name.is_empty() {
                map.insert(cur_name.clone(), std::mem::take(&mut cur_fields));
            }
            cur_name.clear();
            has_content = false;
            continue;
        }
        let line = strip_ros1_comment(raw_line).trim();
        if line.is_empty() {
            continue;
        }
        if let Some(rest) = line.strip_prefix("MSG:") {
            cur_name = canonicalize_ros1_type(rest.trim());
            has_content = true;
            continue;
        }
        if cur_name.is_empty() {
            cur_name = root.clone();
        }
        has_content = true;

        let mut parts = line.splitn(2, char::is_whitespace);
        let type_tok = parts.next().unwrap_or("").trim();
        let rest = parts.next().unwrap_or("").trim();
        if type_tok.is_empty() || rest.is_empty() {
            continue;
        }
        let name_end = rest
            .find(|c: char| c.is_whitespace() || c == '=')
            .unwrap_or(rest.len());
        let name = &rest[..name_end];
        let after = rest[name_end..].trim_start();
        if after.starts_with('=') || name.is_empty() {
            // Constant declaration — skipped on wire
            continue;
        }

        let (base_ty, card) = if let Some(open) = type_tok.find('[') {
            if !type_tok.ends_with(']') {
                return Err(format!("malformed ROS1 array type '{type_tok}'"));
            }
            let inner = type_tok[open + 1..type_tok.len() - 1].trim();
            let c = if inner.is_empty() {
                Ros1Card::Dynamic
            } else {
                let n = inner
                    .parse::<usize>()
                    .map_err(|_| format!("invalid ROS1 fixed array len '{type_tok}'"))?;
                Ros1Card::Fixed(n)
            };
            (&type_tok[..open], c)
        } else {
            (type_tok, Ros1Card::Single)
        };

        let ty = if let Some(p) = parse_ros1_prim(base_ty) {
            Ros1FieldType::Prim(p)
        } else {
            let cur_pkg = cur_name.split('/').next().unwrap_or("");
            let resolved = if !base_ty.contains('/') && base_ty != "Header" && !cur_pkg.is_empty() {
                format!("{cur_pkg}/{base_ty}")
            } else {
                canonicalize_ros1_type(base_ty)
            };
            Ros1FieldType::Custom(resolved)
        };
        cur_fields.push(Ros1Field {
            name: name.to_string(),
            ty,
            card,
        });
    }

    if has_content && !cur_name.is_empty() {
        map.insert(cur_name, cur_fields);
    }
    if !map.contains_key(&root) {
        return Err(format!("ROS1 schema missing root type '{root}'"));
    }
    Ok(map)
}

fn decode_ros1_prim(r: &mut Ros1Reader<'_>, prim: Ros1Prim) -> Result<Value, String> {
    Ok(match prim {
        Ros1Prim::Bool => Value::Bool(r.read_bool()?),
        Ros1Prim::Int8 => Value::from(r.read_i8()?),
        Ros1Prim::Uint8 => Value::from(r.read_u8()?),
        Ros1Prim::Int16 => Value::from(r.read_i16()?),
        Ros1Prim::Uint16 => Value::from(r.read_u16()?),
        Ros1Prim::Int32 => Value::from(r.read_i32()?),
        Ros1Prim::Uint32 => Value::from(r.read_u32()?),
        Ros1Prim::Int64 => Value::from(r.read_i64()?),
        Ros1Prim::Uint64 => Value::from(r.read_u64()?),
        Ros1Prim::Float32 => {
            let v = r.read_f32()? as f64;
            Number::from_f64(v).map(Value::Number).unwrap_or(Value::Null)
        }
        Ros1Prim::Float64 => {
            let v = r.read_f64()?;
            Number::from_f64(v).map(Value::Number).unwrap_or(Value::Null)
        }
        Ros1Prim::String => Value::String(r.read_string()?),
        Ros1Prim::Time => {
            let sec = r.read_u32()?;
            let nsec = r.read_u32()?;
            let mut m = Map::new();
            m.insert("sec".to_string(), Value::from(sec));
            m.insert("nsec".to_string(), Value::from(nsec));
            Value::Object(m)
        }
        Ros1Prim::Duration => {
            let sec = r.read_i32()?;
            let nsec = r.read_i32()?;
            let mut m = Map::new();
            m.insert("sec".to_string(), Value::from(sec));
            m.insert("nsec".to_string(), Value::from(nsec));
            Value::Object(m)
        }
    })
}

fn decode_ros1_struct(
    schema: &HashMap<String, Vec<Ros1Field>>,
    type_name: &str,
    r: &mut Ros1Reader<'_>,
    depth: usize,
) -> Result<Value, String> {
    if depth > MAX_RECURSION_DEPTH {
        return Err(format!("ROS1 decode recursion exceeded at '{type_name}'"));
    }
    let canon = canonicalize_ros1_type(type_name);
    let fields = schema
        .get(&canon)
        .ok_or_else(|| format!("unknown ROS1 message type '{type_name}'"))?;

    let mut obj = Map::with_capacity(fields.len());
    for f in fields {
        let val = match f.card {
            Ros1Card::Single => match &f.ty {
                Ros1FieldType::Prim(p) => decode_ros1_prim(r, *p)?,
                Ros1FieldType::Custom(sub) => decode_ros1_struct(schema, sub, r, depth + 1)?,
            },
            Ros1Card::Fixed(n) => {
                if n > MAX_ARRAY_LEN {
                    return Err(format!("ROS1 fixed array len {n} exceeds limit"));
                }
                let mut arr = Vec::with_capacity(n.min(4096));
                for _ in 0..n {
                    arr.push(match &f.ty {
                        Ros1FieldType::Prim(p) => decode_ros1_prim(r, *p)?,
                        Ros1FieldType::Custom(sub) => {
                            decode_ros1_struct(schema, sub, r, depth + 1)?
                        }
                    });
                }
                Value::Array(arr)
            }
            Ros1Card::Dynamic => {
                let count = r.read_u32()? as usize;
                if count > MAX_ARRAY_LEN {
                    return Err(format!("ROS1 dynamic array len {count} exceeds limit"));
                }
                let mut arr = Vec::with_capacity(count.min(4096));
                for _ in 0..count {
                    arr.push(match &f.ty {
                        Ros1FieldType::Prim(p) => decode_ros1_prim(r, *p)?,
                        Ros1FieldType::Custom(sub) => {
                            decode_ros1_struct(schema, sub, r, depth + 1)?
                        }
                    });
                }
                Value::Array(arr)
            }
        };
        obj.insert(f.name.clone(), val);
    }
    Ok(Value::Object(obj))
}

/// Dynamically decodes an arbitrary ROS 1 packed little-endian message payload using the
/// `.msg` `message_definition` from the bag's `Connection` header, returning both the
/// structured JSON value and flattened `(field_path, f64)` numeric series.
pub fn decode_ros1_msg_dynamic(
    msg_type: &str,
    message_definition: &str,
    payload: &[u8],
) -> Result<(Value, Vec<(String, f64)>), String> {
    let schema = parse_ros1_schema(msg_type, message_definition)?;
    let mut reader = Ros1Reader::new(payload);
    let val = decode_ros1_struct(&schema, msg_type, &mut reader, 0)?;
    let prefix = msg_type
        .rsplit('/')
        .next()
        .unwrap_or("msg")
        .to_ascii_lowercase();
    let series = extract_numeric_series(&prefix, &val);
    Ok((val, series))
}

// ---------------------------------------------------------------------------
// ROS 1 Bag v2.0 Binary Writer & Indoor Corridor Demo Generator
// ---------------------------------------------------------------------------

fn encode_header_block(fields: &[(&str, &[u8])]) -> Vec<u8> {
    let mut out = Vec::new();
    for (k, v) in fields {
        let len = (k.len() + 1 + v.len()) as u32;
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(k.as_bytes());
        out.push(b'=');
        out.extend_from_slice(v);
    }
    out
}

fn write_record(out: &mut Vec<u8>, header_fields: &[(&str, &[u8])], data: &[u8]) {
    let hdr = encode_header_block(header_fields);
    out.extend_from_slice(&(hdr.len() as u32).to_le_bytes());
    out.extend_from_slice(&hdr);
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(data);
}

fn encode_ros1_laserscan_payload(
    seq: u32,
    sec: u32,
    nsec: u32,
    frame_id: &str,
    angle_min: f32,
    angle_max: f32,
    angle_inc: f32,
    ranges: &[f32],
    intensities: &[f32],
) -> Vec<u8> {
    let mut w = Ros1Writer::new();
    w.write_header(seq, sec, nsec, frame_id);
    w.write_f32(angle_min);
    w.write_f32(angle_max);
    w.write_f32(angle_inc);
    w.write_f32(0.0001);
    w.write_f32(0.1);
    w.write_f32(0.12);
    w.write_f32(30.0);
    w.write_f32_slice(ranges);
    w.write_f32_slice(intensities);
    w.finish()
}

fn encode_ros1_odom_payload(
    seq: u32,
    sec: u32,
    nsec: u32,
    pos: [f64; 3],
    quat: [f64; 4],
    vx: f64,
    vy: f64,
    wz: f64,
) -> Vec<u8> {
    let mut w = Ros1Writer::new();
    w.write_header(seq, sec, nsec, "odom");
    w.write_string("base_link");
    for v in pos {
        w.write_f64(v);
    }
    for q in quat {
        w.write_f64(q);
    }
    for i in 0..36 {
        w.write_f64(if i % 7 == 0 { 0.01 } else { 0.0 });
    }
    w.write_f64(vx);
    w.write_f64(vy);
    w.write_f64(0.0);
    w.write_f64(0.0);
    w.write_f64(0.0);
    w.write_f64(wz);
    for i in 0..36 {
        w.write_f64(if i % 7 == 0 { 0.01 } else { 0.0 });
    }
    w.finish()
}

fn encode_wheel_diag_payload(
    seq: u32,
    sec: u32,
    nsec: u32,
    left_rpm: f32,
    right_rpm: f32,
    bus_voltage: f32,
    motor_temp_c: f32,
    slip_ratio: f32,
    mode: &str,
) -> Vec<u8> {
    let mut w = Ros1Writer::new();
    w.write_header(seq, sec, nsec, "base_link");
    w.write_f32(left_rpm);
    w.write_f32(right_rpm);
    w.write_f32(bus_voltage);
    w.write_f32(motor_temp_c);
    w.write_f32(slip_ratio);
    w.write_string(mode);
    w.finish()
}

/// Raycasts a 2D corridor + pillar indoor floorplan from robot pose `(rx, ry, yaw)`.
fn simulate_corridor_scan(rx: f64, ry: f64, yaw: f64, num_beams: usize) -> (Vec<f32>, Vec<f32>) {
    // Rectangular indoor lab corridor: x in [-2.5, 18.5], y in [-4.5, 4.5]
    // Plus 4 interior structural pillars for crisp LiDAR landmarks
    let pillars: [(f64, f64, f64); 4] = [
        (4.0, -2.0, 0.45),
        (4.0, 2.0, 0.45),
        (11.5, -2.0, 0.45),
        (11.5, 2.0, 0.45),
    ];
    let angle_min = -std::f64::consts::PI;
    let angle_inc = std::f64::consts::TAU / num_beams as f64;
    let mut ranges = Vec::with_capacity(num_beams);
    let mut intensities = Vec::with_capacity(num_beams);

    for i in 0..num_beams {
        let local_a = angle_min + (i as f64) * angle_inc;
        let world_a = yaw + local_a;
        let dx = world_a.cos();
        let dy = world_a.sin();
        let mut best_t = 25.0f64;
        let mut hit_pillar = false;

        // Intersect outer walls
        if dx.abs() > 1e-6 {
            for &wx in &[-2.5, 18.5] {
                let t = (wx - rx) / dx;
                if t > 0.15 && t < best_t {
                    let hy = ry + t * dy;
                    if (-4.55..=4.55).contains(&hy) {
                        best_t = t;
                    }
                }
            }
        }
        if dy.abs() > 1e-6 {
            for &wy in &[-4.5, 4.5] {
                let t = (wy - ry) / dy;
                if t > 0.15 && t < best_t {
                    let hx = rx + t * dx;
                    if (-2.55..=18.55).contains(&hx) {
                        best_t = t;
                    }
                }
            }
        }

        // Intersect circular pillars
        for &(px, py, pr) in &pillars {
            let ocx = rx - px;
            let ocy = ry - py;
            let b = ocx * dx + ocy * dy;
            let c = ocx * ocx + ocy * ocy - pr * pr;
            let disc = b * b - c;
            if disc >= 0.0 {
                let t = -b - disc.sqrt();
                if t > 0.15 && t < best_t {
                    best_t = t;
                    hit_pillar = true;
                }
            }
        }

        ranges.push(best_t as f32);
        intensities.push(if hit_pillar { 0.92 } else { 0.45 + 0.3 * (1.0 - (best_t as f32 / 25.0)).clamp(0.0, 1.0) });
    }
    (ranges, intensities)
}

/// Builds a 100% compliant `#ROSBAG V2.0\n` binary bag with `BagHeader`, 3 `Connection` records
/// (`/scan` `sensor_msgs/LaserScan`, `/odom` `nav_msgs/Odometry`, `/robot/wheel_diag`
/// `robostudio_msgs/WheelDiag`), and 45 `MessageData` records representing an indoor corridor
/// LiDAR + odometry loop + wheel telemetry sequence.
pub fn build_demo_ros1_bag_bytes() -> Vec<u8> {
    build_demo_ros1_bag_bytes_with_compression(false)
}

/// Same as [`build_demo_ros1_bag_bytes`], with optional `lz4` Chunk (`0x05`) compression.
pub fn build_demo_ros1_bag_bytes_with_compression(use_lz4_chunk: bool) -> Vec<u8> {
    let mut chunk_body = Vec::with_capacity(64 * 1024);

    // 3 Connection records
    let conn_specs: [(u32, &str, &str, &str, &str); 3] = [
        (
            0,
            "/scan",
            "sensor_msgs/LaserScan",
            "90c7ef2dc6895d81024acba2ac42f369",
            "Header header\nfloat32 angle_min\nfloat32 angle_max\nfloat32 angle_increment\nfloat32 time_increment\nfloat32 scan_time\nfloat32 range_min\nfloat32 range_max\nfloat32[] ranges\nfloat32[] intensities\n",
        ),
        (
            1,
            "/odom",
            "nav_msgs/Odometry",
            "cd5e73d190d741a2f92e81eda573aca7",
            "Header header\nstring child_frame_id\n",
        ),
        (
            2,
            "/robot/wheel_diag",
            DEMO_WHEEL_DIAG_TYPE,
            "a9c4b2f0e8194a5f72e83c10d4b71e22",
            DEMO_WHEEL_DIAG_DEF,
        ),
    ];

    for (cid, topic, msg_type, md5, def) in conn_specs {
        let conn_data = encode_header_block(&[
            ("topic", topic.as_bytes()),
            ("type", msg_type.as_bytes()),
            ("md5sum", md5.as_bytes()),
            ("message_definition", def.as_bytes()),
            ("callerid", b"/robostudio_ros1_noetic_sim"),
        ]);
        let cid_le = cid.to_le_bytes();
        write_record(
            &mut chunk_body,
            &[
                ("op", &[OP_CONNECTION]),
                ("conn", &cid_le),
                ("topic", topic.as_bytes()),
            ],
            &conn_data,
        );
    }

    // 15 steps × 3 topics = 45 MessageData records along a smooth indoor corridor loop
    let steps = 15usize;
    let base_sec: u32 = 1_710_000_000;
    let num_beams = 144usize;
    let angle_min = -std::f32::consts::PI;
    let angle_inc = std::f32::consts::TAU / num_beams as f32;
    let angle_max = angle_min + angle_inc * (num_beams as f32 - 1.0);

    for step in 0..steps {
        let t_frac = step as f64 / (steps as f64);
        let theta = t_frac * std::f64::consts::TAU;
        // Elliptical corridor patrol loop inside x in [1.0, 15.0], y in [-2.2, 2.2]
        let rx = 8.0 + 6.2 * theta.cos();
        let ry = 1.9 * theta.sin();
        let dx = -6.2 * theta.sin();
        let dy = 1.9 * theta.cos();
        let yaw = dy.atan2(dx);
        let speed = (dx * dx + dy * dy).sqrt() * 0.25;
        let wz = 0.28 * (theta * 2.0).cos();
        let quat = euler_zyx_to_quat(yaw, 0.0, 0.0);

        let sec = base_sec + (step as u32 / 2);
        let nsec = (step as u32 % 2) * 500_000_000;
        let mut time_le = [0u8; 8];
        time_le[0..4].copy_from_slice(&sec.to_le_bytes());
        time_le[4..8].copy_from_slice(&nsec.to_le_bytes());

        // 1. /odom
        let odom_payload = encode_ros1_odom_payload(
            step as u32,
            sec,
            nsec,
            [rx, ry, 0.0],
            quat,
            speed,
            0.0,
            wz,
        );
        let c1 = 1u32.to_le_bytes();
        write_record(
            &mut chunk_body,
            &[
                ("op", &[OP_MESSAGE_DATA]),
                ("conn", &c1),
                ("time", &time_le),
            ],
            &odom_payload,
        );

        // 2. /scan
        let (ranges, intensities) = simulate_corridor_scan(rx, ry, yaw, num_beams);
        let scan_payload = encode_ros1_laserscan_payload(
            step as u32,
            sec,
            nsec,
            "laser_link",
            angle_min,
            angle_max,
            angle_inc,
            &ranges,
            &intensities,
        );
        let c0 = 0u32.to_le_bytes();
        write_record(
            &mut chunk_body,
            &[
                ("op", &[OP_MESSAGE_DATA]),
                ("conn", &c0),
                ("time", &time_le),
            ],
            &scan_payload,
        );

        // 3. /robot/wheel_diag
        let left_rpm = (speed * 68.0 - wz * 18.0) as f32;
        let right_rpm = (speed * 68.0 + wz * 18.0) as f32;
        let bus_voltage = 48.6 - (step as f32) * 0.04;
        let motor_temp_c = 38.2 + (step as f32) * 0.35;
        let slip_ratio = 0.015 + 0.01 * (theta * 3.0).sin().abs() as f32;
        let diag_payload = encode_wheel_diag_payload(
            step as u32,
            sec,
            nsec,
            left_rpm,
            right_rpm,
            bus_voltage,
            motor_temp_c,
            slip_ratio,
            "CORRIDOR_AUTONOMOUS",
        );
        let c2 = 2u32.to_le_bytes();
        write_record(
            &mut chunk_body,
            &[
                ("op", &[OP_MESSAGE_DATA]),
                ("conn", &c2),
                ("time", &time_le),
            ],
            &diag_payload,
        );
    }

    let mut out = Vec::with_capacity(chunk_body.len() + 256);
    out.extend_from_slice(ROSBAG_V2_MAGIC);

    // BagHeader (0x03)
    let index_pos = 0u64.to_le_bytes();
    let conn_count = 3u32.to_le_bytes();
    let chunk_count = 1u32.to_le_bytes();
    write_record(
        &mut out,
        &[
            ("op", &[OP_BAG_HEADER]),
            ("index_pos", &index_pos),
            ("conn_count", &conn_count),
            ("chunk_count", &chunk_count),
        ],
        &[],
    );

    // Chunk (0x05) wrapping connections + messages
    let uncomp_size_le = (chunk_body.len() as u32).to_le_bytes();
    if use_lz4_chunk {
        let mut enc = lz4_flex::frame::FrameEncoder::new(Vec::new());
        enc.write_all(&chunk_body).expect("lz4 frame write");
        let compressed = enc.finish().expect("lz4 frame finish");
        write_record(
            &mut out,
            &[
                ("op", &[OP_CHUNK]),
                ("compression", b"lz4"),
                ("size", &uncomp_size_le),
            ],
            &compressed,
        );
    } else {
        write_record(
            &mut out,
            &[
                ("op", &[OP_CHUNK]),
                ("compression", b"none"),
                ("size", &uncomp_size_le),
            ],
            &chunk_body,
        );
    }

    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn verify_demo_bag(bag: &Ros1Bag) {
        assert!(bag.header.is_some());
        let hdr = bag.header.as_ref().unwrap();
        assert_eq!(hdr.conn_count, 3);
        assert_eq!(hdr.chunk_count, 1);
        assert_eq!(bag.connections.len(), 3);
        assert_eq!(bag.messages.len(), 45);
        assert_eq!(bag.chunk_count, 1);
        assert!(bag.end_ns > bag.start_ns);

        let mut last_pose: Option<([f64; 3], [f64; 4])> = None;
        let mut total_pts = 0usize;
        let mut odom_count = 0usize;
        let mut diag_count = 0usize;

        for msg in &bag.messages {
            match msg.msg_type.as_str() {
                "nav_msgs/Odometry" => {
                    let odom = decode_ros1_odometry(&msg.data).expect("decode odom");
                    assert_eq!(odom.frame_id, "odom");
                    assert_eq!(odom.child_frame_id, "base_link");
                    assert!(odom.position[0].is_finite() && odom.position[1].is_finite());
                    assert!(odom.linear_vel[0] > 0.0);
                    last_pose = Some((odom.position, odom.orientation));
                    odom_count += 1;
                }
                "sensor_msgs/LaserScan" => {
                    let scan = decode_ros1_laserscan(&msg.data).expect("decode scan");
                    assert_eq!(scan.frame_id, "laser_link");
                    assert_eq!(scan.ranges.len(), 144);
                    let pts = scan.to_points(last_pose, 0.35);
                    assert!(pts.len() >= 100);
                    total_pts += pts.len();
                }
                DEMO_WHEEL_DIAG_TYPE => {
                    let conn = bag.connections.get(&msg.conn_id).expect("conn");
                    let (val, series) = decode_ros1_msg_dynamic(
                        &conn.msg_type,
                        &conn.message_definition,
                        &msg.data,
                    )
                    .expect("decode custom wheel diag");
                    assert_eq!(val["mode"], "CORRIDOR_AUTONOMOUS");
                    assert!(val["bus_voltage"].as_f64().unwrap() > 40.0);
                    assert!(series
                        .iter()
                        .any(|(k, v)| k == "wheeldiag.motor_temp_c" && *v > 35.0));
                    diag_count += 1;
                }
                other => panic!("unexpected msg_type: {other}"),
            }
        }

        assert_eq!(odom_count, 15);
        assert_eq!(diag_count, 15);
        assert!(total_pts >= 1500, "expected rich corridor scan points, got {total_pts}");
    }

    #[test]
    fn roundtrip_uncompressed_demo_ros1_bag() {
        let bytes = build_demo_ros1_bag_bytes();
        assert!(bytes.starts_with(ROSBAG_V2_MAGIC));
        let bag = Ros1Bag::from_bytes(&bytes).expect("parse uncompressed bag");
        verify_demo_bag(&bag);
    }

    #[test]
    fn roundtrip_lz4_compressed_chunk_ros1_bag() {
        let raw = build_demo_ros1_bag_bytes();
        let lz4 = build_demo_ros1_bag_bytes_with_compression(true);
        assert!(lz4.starts_with(ROSBAG_V2_MAGIC));
        assert!(
            lz4.len() < raw.len(),
            "expected lz4 bag ({}) to be smaller than uncompressed ({})",
            lz4.len(),
            raw.len()
        );
        let bag = Ros1Bag::from_bytes(&lz4).expect("parse lz4 bag");
        verify_demo_bag(&bag);
    }

    #[test]
    fn rejects_invalid_or_truncated_ros1_bag_cleanly() {
        assert!(Ros1Bag::from_bytes(b"not a bag").is_err());
        assert!(Ros1Bag::from_bytes(b"#ROSBAG V2.0\n\xff\xff\xff\xff").is_err());
        assert!(decode_ros1_laserscan(&[0u8; 4]).is_err());
        assert!(decode_ros1_odometry(&[0u8; 8]).is_err());
    }
}
