//! Pure-std MCAP v0 binary reader with O(log N) `BTreeMap` time index.
//!
//! Compatible with `simplecar-rs` unchunked MCAP v0 recordings as well as uncompressed
//! `Chunk` (`0x06`) MCAP files and Foxglove JSON topics.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io::Read;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::ws_codec::base64_decode;

const MAX_CHUNK_DECOMPRESSED_BYTES: usize = 256 * 1024 * 1024;

pub const MCAP_MAGIC: [u8; 8] = [0x89, b'M', b'C', b'A', b'P', 0x30, b'\r', b'\n'];

pub const OP_HEADER: u8 = 0x01;
pub const OP_FOOTER: u8 = 0x02;
pub const OP_SCHEMA: u8 = 0x03;
pub const OP_CHANNEL: u8 = 0x04;
pub const OP_MESSAGE: u8 = 0x05;
pub const OP_CHUNK: u8 = 0x06;
pub const OP_STATISTICS: u8 = 0x0B;
pub const OP_DATA_END: u8 = 0x0F;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct McapSchema {
    pub id: u16,
    pub name: String,
    pub encoding: String,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct McapChannel {
    pub id: u16,
    pub schema_id: u16,
    pub topic: String,
    pub message_encoding: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct McapMessage {
    pub channel_id: u16,
    pub topic: String,
    pub sequence: u32,
    pub log_time_ns: u64,
    pub publish_time_ns: u64,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct McapFileSummary {
    pub name: String,
    pub path: String,
    pub size_bytes: u64,
    pub message_count: usize,
    pub duration_s: f64,
    pub topics: Vec<String>,
}

/// Indexed in-memory MCAP v0 recording supporting O(log N) seeks and range queries.
#[derive(Debug, Clone)]
pub struct McapRecording {
    pub path: Option<PathBuf>,
    pub profile: String,
    pub library: String,
    pub schemas: BTreeMap<u16, McapSchema>,
    pub channels: BTreeMap<u16, McapChannel>,
    pub messages: Vec<McapMessage>,
    /// `log_time_ns -> indices into self.messages`
    pub time_index: BTreeMap<u64, Vec<usize>>,
    pub start_ns: u64,
    pub end_ns: u64,
    pub size_bytes: u64,
}

impl McapRecording {
    /// Reads and indexes an MCAP v0 file from disk.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let p = path.as_ref();
        let bytes = fs::read(p)
            .map_err(|e| format!("failed to read MCAP file {}: {e}", p.display()))?;
        let mut rec = Self::from_bytes(&bytes)?;
        rec.path = Some(p.to_path_buf());
        Ok(rec)
    }

    /// Parses and indexes a complete MCAP v0 byte slice.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() < MCAP_MAGIC.len() * 2 {
            return Err(format!(
                "MCAP buffer too short: {} bytes (min 16)",
                bytes.len()
            ));
        }
        if bytes[..8] != MCAP_MAGIC {
            return Err("invalid leading MCAP v0 magic".to_string());
        }
        let has_trailing_magic = bytes[bytes.len() - 8..] == MCAP_MAGIC;
        let end = if has_trailing_magic {
            bytes.len() - 8
        } else {
            bytes.len()
        };

        let mut profile = String::new();
        let mut library = String::new();
        let mut schemas: BTreeMap<u16, McapSchema> = BTreeMap::new();
        let mut channels: BTreeMap<u16, McapChannel> = BTreeMap::new();
        let mut messages: Vec<McapMessage> = Vec::new();

        parse_records(
            bytes,
            8,
            end,
            &mut profile,
            &mut library,
            &mut schemas,
            &mut channels,
            &mut messages,
        )?;

        // Sort messages monotonically by log_time_ns while preserving file order for ties.
        messages.sort_by_key(|m| m.log_time_ns);

        // Ensure channel topics are populated if messages arrived before summary channel records.
        for msg in &mut messages {
            if msg.topic.is_empty() {
                if let Some(ch) = channels.get(&msg.channel_id) {
                    msg.topic = ch.topic.clone();
                }
            }
        }

        let mut time_index: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
        for (idx, msg) in messages.iter().enumerate() {
            time_index.entry(msg.log_time_ns).or_default().push(idx);
        }

        let start_ns = messages.first().map(|m| m.log_time_ns).unwrap_or(0);
        let end_ns = messages.last().map(|m| m.log_time_ns).unwrap_or(start_ns);

        Ok(Self {
            path: None,
            profile,
            library,
            schemas,
            channels,
            messages,
            time_index,
            start_ns,
            end_ns,
            size_bytes: bytes.len() as u64,
        })
    }

    /// O(log N) seek returning the first message index with `log_time_ns >= ts_ns`
    /// (or `self.messages.len()` if `ts_ns > end_ns`).
    pub fn seek(&self, ts_ns: u64) -> usize {
        if let Some((_, indices)) = self.time_index.range(ts_ns..).next() {
            indices[0]
        } else {
            self.messages.len()
        }
    }

    /// O(log N + K) range query returning all messages with `t0 <= log_time_ns <= t1`.
    pub fn messages_in_range(&self, t0: u64, t1: u64) -> Vec<&McapMessage> {
        if t0 > t1 {
            return Vec::new();
        }
        let mut out = Vec::new();
        for (_, indices) in self.time_index.range(t0..=t1) {
            for &idx in indices {
                if let Some(m) = self.messages.get(idx) {
                    out.push(m);
                }
            }
        }
        out
    }

    /// Returns unique sorted topic names present in this MCAP file.
    pub fn topics(&self) -> Vec<String> {
        let mut set = BTreeSet::new();
        for ch in self.channels.values() {
            set.insert(ch.topic.clone());
        }
        set.into_iter().collect()
    }

    pub fn duration_s(&self) -> f64 {
        self.end_ns.saturating_sub(self.start_ns) as f64 / 1_000_000_000.0
    }

    /// Parent directory of the `.mcap` file (used for resolving sibling KITTI `.bin` / `.ppm` files).
    pub fn session_dir(&self) -> Option<&Path> {
        self.path.as_deref().and_then(Path::parent)
    }

    /// Returns the `message_encoding` (e.g. `"json"` or `"cdr"`) for a given `channel_id`.
    pub fn channel_encoding(&self, channel_id: u16) -> Option<&str> {
        self.channels
            .get(&channel_id)
            .map(|c| c.message_encoding.as_str())
    }

    /// Returns the schema name (e.g. `"sensor_msgs/msg/PointCloud2"`) for a given `channel_id`.
    pub fn schema_name_for_channel(&self, channel_id: u16) -> Option<&str> {
        let ch = self.channels.get(&channel_id)?;
        self.schemas.get(&ch.schema_id).map(|s| s.name.as_str())
    }

    /// Returns the full `McapSchema` (name, encoding, raw schema bytes) for a given `channel_id`.
    pub fn schema_for_channel(&self, channel_id: u16) -> Option<&McapSchema> {
        let ch = self.channels.get(&channel_id)?;
        self.schemas.get(&ch.schema_id)
    }

    pub fn summary(&self, display_name: Option<String>) -> McapFileSummary {
        let path_str = self
            .path
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_default();
        let name = display_name.unwrap_or_else(|| {
            self.path
                .as_ref()
                .and_then(|p| {
                    p.parent()
                        .and_then(|par| par.file_name())
                        .or_else(|| p.file_name())
                })
                .and_then(|s| s.to_str())
                .unwrap_or("recording.mcap")
                .to_string()
        });
        McapFileSummary {
            name,
            path: path_str,
            size_bytes: self.size_bytes,
            message_count: self.messages.len(),
            duration_s: self.duration_s(),
            topics: self.topics(),
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn parse_records(
    bytes: &[u8],
    start: usize,
    end: usize,
    profile: &mut String,
    library: &mut String,
    schemas: &mut BTreeMap<u16, McapSchema>,
    channels: &mut BTreeMap<u16, McapChannel>,
    messages: &mut Vec<McapMessage>,
) -> Result<(), String> {
    let mut pos = start;
    while pos < end {
        if pos + 9 > end {
            return Err(format!(
                "truncated MCAP record header at offset {pos} (remaining {})",
                end - pos
            ));
        }
        let opcode = bytes[pos];
        let rec_len = u64::from_le_bytes([
            bytes[pos + 1],
            bytes[pos + 2],
            bytes[pos + 3],
            bytes[pos + 4],
            bytes[pos + 5],
            bytes[pos + 6],
            bytes[pos + 7],
            bytes[pos + 8],
        ]);
        let payload_start = pos + 9;
        let remaining = (end - payload_start) as u64;
        if rec_len > remaining {
            return Err(format!(
                "MCAP record opcode 0x{opcode:02X} claims {rec_len} bytes, only {remaining} remain"
            ));
        }
        let payload_end = payload_start + rec_len as usize;
        let payload = &bytes[payload_start..payload_end];

        match opcode {
            OP_HEADER => {
                let mut cur = 0usize;
                *profile = read_string(payload, &mut cur)?.to_string();
                *library = read_string(payload, &mut cur)?.to_string();
            }
            OP_SCHEMA => {
                let mut cur = 0usize;
                let id = read_u16_le(payload, &mut cur)?;
                let name = read_string(payload, &mut cur)?.to_string();
                let encoding = read_string(payload, &mut cur)?.to_string();
                let data = read_bytes(payload, &mut cur)?.to_vec();
                schemas.entry(id).or_insert(McapSchema {
                    id,
                    name,
                    encoding,
                    data,
                });
            }
            OP_CHANNEL => {
                let mut cur = 0usize;
                let id = read_u16_le(payload, &mut cur)?;
                let schema_id = read_u16_le(payload, &mut cur)?;
                let topic = read_string(payload, &mut cur)?.to_string();
                let message_encoding = read_string(payload, &mut cur)?.to_string();
                let _meta = read_bytes(payload, &mut cur)?;
                channels.entry(id).or_insert(McapChannel {
                    id,
                    schema_id,
                    topic,
                    message_encoding,
                });
            }
            OP_MESSAGE => {
                if payload.len() < 22 {
                    return Err(format!("MCAP Message record too short: {}", payload.len()));
                }
                let mut cur = 0usize;
                let channel_id = read_u16_le(payload, &mut cur)?;
                let sequence = read_u32_le(payload, &mut cur)?;
                let log_time_ns = read_u64_le(payload, &mut cur)?;
                let publish_time_ns = read_u64_le(payload, &mut cur)?;
                let topic = channels
                    .get(&channel_id)
                    .map(|c| c.topic.clone())
                    .unwrap_or_default();
                messages.push(McapMessage {
                    channel_id,
                    topic,
                    sequence,
                    log_time_ns,
                    publish_time_ns,
                    data: payload[22..].to_vec(),
                });
            }
            OP_CHUNK => {
                // Chunk layout (MCAP v0 spec):
                // message_start_time: u64, message_end_time: u64, uncompressed_size: u64,
                // uncompressed_crc: u32, compression: string, records_len: u64, records: [u8]
                let mut cur = 0usize;
                let _msg_start = read_u64_le(payload, &mut cur)?;
                let _msg_end = read_u64_le(payload, &mut cur)?;
                let uncomp_size = read_u64_le(payload, &mut cur)?;
                let _uncomp_crc = read_u32_le(payload, &mut cur)?;
                let compression = read_string(payload, &mut cur)?;
                let records = read_chunk_records_slice(payload, &mut cur)?;
                if compression.is_empty() || compression.eq_ignore_ascii_case("none") {
                    parse_records(
                        records,
                        0,
                        records.len(),
                        profile,
                        library,
                        schemas,
                        channels,
                        messages,
                    )?;
                } else if compression.eq_ignore_ascii_case("zstd") {
                    let mut dec = ruzstd::StreamingDecoder::new(records)
                        .map_err(|e| format!("MCAP zstd chunk init failed: {e}"))?;
                    let mut decompressed = Vec::with_capacity(
                        (uncomp_size as usize).min(16 * 1024 * 1024),
                    );
                    dec.by_ref()
                        .take(MAX_CHUNK_DECOMPRESSED_BYTES as u64)
                        .read_to_end(&mut decompressed)
                        .map_err(|e| format!("MCAP zstd chunk decode failed: {e}"))?;
                    parse_records(
                        &decompressed,
                        0,
                        decompressed.len(),
                        profile,
                        library,
                        schemas,
                        channels,
                        messages,
                    )?;
                } else if compression.eq_ignore_ascii_case("lz4") {
                    let mut decompressed = Vec::with_capacity(
                        (uncomp_size as usize).min(16 * 1024 * 1024),
                    );
                    let frame_res = {
                        let mut dec = lz4_flex::frame::FrameDecoder::new(records);
                        dec.by_ref()
                            .take(MAX_CHUNK_DECOMPRESSED_BYTES as u64)
                            .read_to_end(&mut decompressed)
                    };
                    if frame_res.is_err() || (decompressed.is_empty() && uncomp_size > 0) {
                        if uncomp_size > 0
                            && (uncomp_size as usize) <= MAX_CHUNK_DECOMPRESSED_BYTES
                        {
                            decompressed =
                                lz4_flex::block::decompress(records, uncomp_size as usize)
                                    .map_err(|e| format!("MCAP lz4 chunk decode failed: {e}"))?;
                        } else if let Err(e) = frame_res {
                            return Err(format!("MCAP lz4 frame decode failed: {e}"));
                        }
                    }
                    parse_records(
                        &decompressed,
                        0,
                        decompressed.len(),
                        profile,
                        library,
                        schemas,
                        channels,
                        messages,
                    )?;
                } else {
                    return Err(format!("unsupported MCAP chunk compression '{compression}'"));
                }
            }
            OP_DATA_END | OP_STATISTICS | OP_FOOTER => {}
            _ => {}
        }

        pos = payload_end;
    }
    Ok(())
}

fn read_u16_le(slice: &[u8], offset: &mut usize) -> Result<u16, String> {
    if *offset + 2 > slice.len() {
        return Err("unexpected EOF reading u16".to_string());
    }
    let v = u16::from_le_bytes([slice[*offset], slice[*offset + 1]]);
    *offset += 2;
    Ok(v)
}

fn read_u32_le(slice: &[u8], offset: &mut usize) -> Result<u32, String> {
    if *offset + 4 > slice.len() {
        return Err("unexpected EOF reading u32".to_string());
    }
    let v = u32::from_le_bytes([
        slice[*offset],
        slice[*offset + 1],
        slice[*offset + 2],
        slice[*offset + 3],
    ]);
    *offset += 4;
    Ok(v)
}

fn read_u64_le(slice: &[u8], offset: &mut usize) -> Result<u64, String> {
    if *offset + 8 > slice.len() {
        return Err("unexpected EOF reading u64".to_string());
    }
    let v = u64::from_le_bytes([
        slice[*offset],
        slice[*offset + 1],
        slice[*offset + 2],
        slice[*offset + 3],
        slice[*offset + 4],
        slice[*offset + 5],
        slice[*offset + 6],
        slice[*offset + 7],
    ]);
    *offset += 8;
    Ok(v)
}

fn read_chunk_records_slice<'a>(slice: &'a [u8], offset: &mut usize) -> Result<&'a [u8], String> {
    if *offset + 8 <= slice.len() {
        let len64 = u64::from_le_bytes(slice[*offset..*offset + 8].try_into().unwrap()) as usize;
        if *offset + 8 + len64 == slice.len() {
            *offset += 8;
            let s = &slice[*offset..*offset + len64];
            *offset += len64;
            return Ok(s);
        }
    }
    if *offset + 4 <= slice.len() {
        let len32 = u32::from_le_bytes(slice[*offset..*offset + 4].try_into().unwrap()) as usize;
        if *offset + 4 + len32 == slice.len() {
            *offset += 4;
            let s = &slice[*offset..*offset + len32];
            *offset += len32;
            return Ok(s);
        }
    }
    let len64 = read_u64_le(slice, offset)? as usize;
    if *offset + len64 > slice.len() {
        return Err(format!("truncated MCAP chunk records ({len64} bytes)"));
    }
    let s = &slice[*offset..*offset + len64];
    *offset += len64;
    Ok(s)
}

fn read_bytes<'a>(slice: &'a [u8], offset: &mut usize) -> Result<&'a [u8], String> {
    let len = read_u32_le(slice, offset)? as usize;
    if *offset + len > slice.len() {
        return Err("MCAP byte field exceeds record bounds".to_string());
    }
    let raw = &slice[*offset..*offset + len];
    *offset += len;
    Ok(raw)
}

fn read_string<'a>(slice: &'a [u8], offset: &mut usize) -> Result<&'a str, String> {
    let raw = read_bytes(slice, offset)?;
    std::str::from_utf8(raw).map_err(|e| format!("invalid UTF-8 in MCAP string: {e}"))
}

// ---------------------------------------------------------------------------
// Decoders for simplecar-rs / Foxglove topic payloads & sibling KITTI assets
// ---------------------------------------------------------------------------

/// Reads a KITTI `.bin` file (`N * 4 * f32` LE = `[x, y, z, intensity]`).
pub fn read_kitti_lidar_bin(path: &Path) -> Result<Vec<[f32; 4]>, String> {
    let raw = fs::read(path).map_err(|e| format!("failed to read {}: {e}", path.display()))?;
    decode_xyzi_bytes(&raw)
}

/// Decodes packed little-endian `f32[4]` points.
pub fn decode_xyzi_bytes(raw: &[u8]) -> Result<Vec<[f32; 4]>, String> {
    let count = raw.len() / 16;
    let mut pts = Vec::with_capacity(count);
    for chunk in raw.chunks_exact(16) {
        let x = f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]);
        let y = f32::from_le_bytes([chunk[4], chunk[5], chunk[6], chunk[7]]);
        let z = f32::from_le_bytes([chunk[8], chunk[9], chunk[10], chunk[11]]);
        let i = f32::from_le_bytes([chunk[12], chunk[13], chunk[14], chunk[15]]);
        if x.is_finite() && y.is_finite() && z.is_finite() {
            let intensity = if i.is_finite() { i.clamp(0.0, 1.0) } else { 0.5 };
            pts.push([x, y, z, intensity]);
        }
    }
    Ok(pts)
}

/// Reads a binary `P6` PPM image into `(width, height, rgb24)`.
pub fn read_ppm_p6(path: &Path) -> Result<(u32, u32, Vec<u8>), String> {
    let raw = fs::read(path).map_err(|e| format!("failed to read PPM {}: {e}", path.display()))?;
    parse_ppm_p6(&raw)
}

pub fn parse_ppm_p6(raw: &[u8]) -> Result<(u32, u32, Vec<u8>), String> {
    if !raw.starts_with(b"P6") {
        return Err("unsupported PPM format (expected P6)".to_string());
    }
    let mut idx = 2usize;
    let mut tokens = Vec::with_capacity(3);
    while tokens.len() < 3 && idx < raw.len() {
        // Skip whitespace and `#` comments
        while idx < raw.len() && raw[idx].is_ascii_whitespace() {
            idx += 1;
        }
        if idx < raw.len() && raw[idx] == b'#' {
            while idx < raw.len() && raw[idx] != b'\n' {
                idx += 1;
            }
            continue;
        }
        let start = idx;
        while idx < raw.len() && !raw[idx].is_ascii_whitespace() {
            idx += 1;
        }
        if start < idx {
            let tok = std::str::from_utf8(&raw[start..idx])
                .map_err(|e| format!("invalid PPM header UTF-8: {e}"))?;
            tokens.push(tok);
        }
    }
    if tokens.len() < 3 {
        return Err("incomplete PPM header".to_string());
    }
    let width: u32 = tokens[0].parse().map_err(|e| format!("invalid PPM width: {e}"))?;
    let height: u32 = tokens[1].parse().map_err(|e| format!("invalid PPM height: {e}"))?;
    let _maxval: u32 = tokens[2].parse().map_err(|e| format!("invalid PPM maxval: {e}"))?;
    // Skip single delimiter whitespace byte after maxval
    if idx < raw.len() && raw[idx].is_ascii_whitespace() {
        idx += 1;
    }
    let expected = (width as usize) * (height as usize) * 3;
    if raw.len() < idx + expected {
        return Err(format!(
            "PPM pixel data truncated: need {expected}, got {}",
            raw.len().saturating_sub(idx)
        ));
    }
    Ok((width, height, raw[idx..idx + expected].to_vec()))
}

/// Decodes a Foxglove `PointCloud` JSON object (with base64 `data` and `point_stride == 16`).
pub fn decode_foxglove_pointcloud_json(val: &Value) -> Option<Vec<[f32; 4]>> {
    let b64 = val.get("data")?.as_str()?;
    let raw = base64_decode(b64).ok()?;
    decode_xyzi_bytes(&raw).ok()
}

/// Decodes a Foxglove `RawImage` JSON object (with `width`, `height`, base64 `data`).
pub fn decode_foxglove_raw_image_json(val: &Value) -> Option<(u32, u32, Vec<u8>)> {
    let width = val.get("width")?.as_u64()? as u32;
    let height = val.get("height")?.as_u64()? as u32;
    let b64 = val.get("data")?.as_str()?;
    let raw = base64_decode(b64).ok()?;
    let expected = (width as usize).checked_mul(height as usize)?.checked_mul(3)?;
    if raw.len() >= expected {
        Some((width, height, raw[..expected].to_vec()))
    } else {
        None
    }
}

/// Lists all `.mcap` recordings inside `root_dir` (direct `*.mcap` or `*/recording.mcap`).
pub fn discover_mcap_files(root_dir: &Path) -> Vec<McapFileSummary> {
    let mut paths = Vec::new();
    if let Ok(rd) = fs::read_dir(root_dir) {
        for entry in rd.flatten() {
            let p = entry.path();
            if p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("mcap") {
                paths.push((
                    p.file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("recording.mcap")
                        .to_string(),
                    p,
                ));
            } else if p.is_dir() {
                let candidate = p.join("recording.mcap");
                if candidate.is_file() {
                    let name = p
                        .file_name()
                        .and_then(|s| s.to_str())
                        .unwrap_or("session")
                        .to_string();
                    paths.push((name, candidate));
                }
            }
        }
    }
    paths.sort_by(|a, b| b.0.cmp(&a.0)); // newest session first

    let mut out = Vec::new();
    for (name, p) in paths {
        if let Ok(rec) = McapRecording::from_file(&p) {
            out.push(rec.summary(Some(name)));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn build_minimal_mcap() -> Vec<u8> {
        let mut out = Vec::new();
        out.extend_from_slice(&MCAP_MAGIC);

        // Header
        let mut hdr = Vec::new();
        for s in ["simplecar", "test-lib"] {
            hdr.extend_from_slice(&(s.len() as u32).to_le_bytes());
            hdr.extend_from_slice(s.as_bytes());
        }
        out.push(OP_HEADER);
        out.extend_from_slice(&(hdr.len() as u64).to_le_bytes());
        out.extend_from_slice(&hdr);

        // Channel 1: /lidar/points
        let mut ch = Vec::new();
        ch.extend_from_slice(&1u16.to_le_bytes());
        ch.extend_from_slice(&1u16.to_le_bytes());
        for s in ["/lidar/points", "json"] {
            ch.extend_from_slice(&(s.len() as u32).to_le_bytes());
            ch.extend_from_slice(s.as_bytes());
        }
        ch.extend_from_slice(&0u32.to_le_bytes()); // metadata len
        out.push(OP_CHANNEL);
        out.extend_from_slice(&(ch.len() as u64).to_le_bytes());
        out.extend_from_slice(&ch);

        // 3 messages at 1000, 2000, 3000 ns
        for (i, ts) in [1000u64, 2000, 3000].iter().enumerate() {
            let body = format!(r#"{{"idx":{i}}}"#);
            let rec_len = 22u64 + body.len() as u64;
            out.push(OP_MESSAGE);
            out.extend_from_slice(&rec_len.to_le_bytes());
            out.extend_from_slice(&1u16.to_le_bytes());
            out.extend_from_slice(&(i as u32).to_le_bytes());
            out.extend_from_slice(&ts.to_le_bytes());
            out.extend_from_slice(&ts.to_le_bytes());
            out.extend_from_slice(body.as_bytes());
        }

        // DataEnd + Footer + trailing magic
        out.push(OP_DATA_END);
        out.extend_from_slice(&4u64.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());

        out.push(OP_FOOTER);
        out.extend_from_slice(&20u64.to_le_bytes());
        out.extend_from_slice(&0u64.to_le_bytes());
        out.extend_from_slice(&0u64.to_le_bytes());
        out.extend_from_slice(&0u32.to_le_bytes());
        out.extend_from_slice(&MCAP_MAGIC);
        out
    }

    #[test]
    fn parses_synthetic_mcap_and_seeks_in_log_n() {
        let raw = build_minimal_mcap();
        let rec = McapRecording::from_bytes(&raw).expect("parse synthetic mcap");
        assert_eq!(rec.profile, "simplecar");
        assert_eq!(rec.messages.len(), 3);
        assert_eq!(rec.start_ns, 1000);
        assert_eq!(rec.end_ns, 3000);
        assert_eq!(rec.seek(500), 0);
        assert_eq!(rec.seek(1500), 1);
        assert_eq!(rec.seek(2000), 1);
        assert_eq!(rec.seek(4000), 3);
        assert_eq!(rec.messages_in_range(1500, 3000).len(), 2);
    }

    #[test]
    fn parses_real_simplecar_rs_mcap_recordings() {
        let dir = Path::new("/Users/juanwang/code/project_python/graduate/simplecar-rs/recordings");
        if !dir.is_dir() {
            return;
        }
        let files = discover_mcap_files(dir);
        assert!(
            !files.is_empty(),
            "expected at least one real .mcap file in {}",
            dir.display()
        );
        for summary in &files {
            assert!(summary.message_count > 0, "empty mcap: {}", summary.name);
            assert!(!summary.topics.is_empty(), "no topics in {}", summary.name);
            let rec = McapRecording::from_file(&summary.path).expect("load real mcap");
            assert_eq!(rec.messages.len(), summary.message_count);
            assert!(rec.end_ns >= rec.start_ns);
            // Verify O(log N) seek to midpoint
            let mid = rec.start_ns + (rec.end_ns - rec.start_ns) / 2;
            let idx = rec.seek(mid);
            assert!(idx <= rec.messages.len());
        }
    }

    #[test]
    fn decodes_lz4_frame_and_block_compressed_mcap_chunks() {
        use crate::cdr::{decode_pointcloud2_cdr, encode_pointcloud2_cdr};
        use crate::mcap_writer::{
            encode_channel_record, encode_message_record, encode_schema_record, verify_mcap_crc,
            McapWriter,
        };
        use std::io::Write;

        let pts = vec![[1.0f32, 2.0, 0.5, 0.8], [-3.0, 4.0, 1.2, 0.4]];
        let cdr_bytes = encode_pointcloud2_cdr("lidar", 10, 0, &pts);

        let mut inner = Vec::new();
        inner.extend_from_slice(&encode_schema_record(
            1,
            "sensor_msgs/msg/PointCloud2",
            "ros2msg",
            b"",
        ));
        inner.extend_from_slice(&encode_channel_record(
            1,
            1,
            "/livox/lidar",
            "cdr",
            &BTreeMap::new(),
        ));
        inner.extend_from_slice(&encode_message_record(1, 0, 10_000_000_000, 10_000_000_000, &cdr_bytes));
        inner.extend_from_slice(&encode_message_record(1, 1, 10_100_000_000, 10_100_000_000, &cdr_bytes));

        // 1. LZ4 Frame compressed chunk
        let mut enc = lz4_flex::frame::FrameEncoder::new(Vec::new());
        enc.write_all(&inner).unwrap();
        let lz4_frame = enc.finish().unwrap();

        let mut ch_counts = BTreeMap::new();
        ch_counts.insert(1u16, 2u64);
        let mut writer = McapWriter::new("ros2", "test-lz4-frame");
        writer.write_chunk(
            "lz4",
            &inner,
            &lz4_frame,
            10_000_000_000,
            10_100_000_000,
            2,
            &ch_counts,
        );
        let mcap_frame = writer.finish();
        assert!(verify_mcap_crc(&mcap_frame).expect("lz4 frame crc"));
        let rec = McapRecording::from_bytes(&mcap_frame).expect("parse lz4 frame mcap");
        assert_eq!(rec.messages.len(), 2);
        assert_eq!(rec.channel_encoding(1), Some("cdr"));
        assert_eq!(
            rec.schema_name_for_channel(1),
            Some("sensor_msgs/msg/PointCloud2")
        );
        let decoded = decode_pointcloud2_cdr(&rec.messages[0].data).expect("decode cdr pc2");
        assert_eq!(decoded, pts);

        // 2. LZ4 Block fallback compressed chunk
        let lz4_block = lz4_flex::block::compress(&inner);
        let mut writer2 = McapWriter::new("ros2", "test-lz4-block");
        writer2.write_chunk(
            "lz4",
            &inner,
            &lz4_block,
            10_000_000_000,
            10_100_000_000,
            2,
            &ch_counts,
        );
        let mcap_block = writer2.finish();
        let rec2 = McapRecording::from_bytes(&mcap_block).expect("parse lz4 block mcap");
        assert_eq!(rec2.messages.len(), 2);
        assert_eq!(
            decode_pointcloud2_cdr(&rec2.messages[1].data).expect("decode cdr pc2 block"),
            pts
        );
    }
}
