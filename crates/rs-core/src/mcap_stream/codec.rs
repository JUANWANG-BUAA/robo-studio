//! Low-level MCAP v0 Summary parser, header-only Data-section scanner, and chunk decoder.

use std::collections::BTreeMap;
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};

use crate::mcap_reader::{
    McapChannel, McapMessage, McapSchema, OP_CHANNEL, OP_CHUNK, OP_DATA_END, OP_FOOTER, OP_MESSAGE,
    OP_SCHEMA,
};

use super::{ChunkIndexEntry, OP_CHUNK_INDEX, RAW_SPAN_COMPRESSION};

const MAX_CHUNK_DECOMPRESSED_BYTES: usize = 256 * 1024 * 1024;
const RAW_SPAN_MAX_MESSAGES: usize = 64;
const RAW_SPAN_MAX_BYTES: u64 = 512 * 1024;

/// Encodes an MCAP v0 `ChunkIndex (0x08)` record for writing into the Summary section.
pub fn encode_chunk_index_record(entry: &ChunkIndexEntry) -> Vec<u8> {
    let mut payload = Vec::with_capacity(64 + entry.compression.len());
    payload.extend_from_slice(&entry.message_start_time.to_le_bytes());
    payload.extend_from_slice(&entry.message_end_time.to_le_bytes());
    payload.extend_from_slice(&entry.chunk_start_offset.to_le_bytes());
    payload.extend_from_slice(&entry.chunk_length.to_le_bytes());
    payload.extend_from_slice(&0u32.to_le_bytes()); // message_index_offsets
    payload.extend_from_slice(&0u64.to_le_bytes()); // message_index_length
    payload.extend_from_slice(&(entry.compression.len() as u32).to_le_bytes());
    payload.extend_from_slice(entry.compression.as_bytes());
    payload.extend_from_slice(&entry.compressed_size.to_le_bytes());
    payload.extend_from_slice(&entry.uncompressed_size.to_le_bytes());

    let mut rec = Vec::with_capacity(9 + payload.len());
    rec.push(OP_CHUNK_INDEX);
    rec.extend_from_slice(&(payload.len() as u64).to_le_bytes());
    rec.extend_from_slice(&payload);
    rec
}

pub(super) fn parse_summary_records(
    bytes: &[u8],
    schemas: &mut BTreeMap<u16, McapSchema>,
    channels: &mut BTreeMap<u16, McapChannel>,
    chunks: &mut Vec<ChunkIndexEntry>,
) -> Result<(), String> {
    let mut pos = 0usize;
    while pos + 9 <= bytes.len() {
        let opcode = bytes[pos];
        let rec_len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
        let payload_start = pos + 9;
        let payload_end = payload_start.saturating_add(rec_len);
        if payload_end > bytes.len() {
            return Err(format!("truncated summary record 0x{opcode:02X}"));
        }
        let payload = &bytes[payload_start..payload_end];
        match opcode {
            OP_SCHEMA => parse_schema_payload(payload, schemas)?,
            OP_CHANNEL => parse_channel_payload(payload, channels)?,
            OP_CHUNK_INDEX => {
                let mut cur = 0usize;
                let message_start_time = read_u64(payload, &mut cur)?;
                let message_end_time = read_u64(payload, &mut cur)?;
                let chunk_start_offset = read_u64(payload, &mut cur)?;
                let chunk_length = read_u64(payload, &mut cur)?;
                let _msg_index_offsets = read_bytes(payload, &mut cur)?;
                let _msg_index_length = read_u64(payload, &mut cur)?;
                let compression = read_string(payload, &mut cur)?.to_string();
                let compressed_size = read_u64(payload, &mut cur)?;
                let uncompressed_size = read_u64(payload, &mut cur)?;
                chunks.push(ChunkIndexEntry {
                    message_start_time,
                    message_end_time,
                    chunk_start_offset,
                    chunk_length,
                    compression,
                    compressed_size,
                    uncompressed_size,
                });
            }
            _ => {}
        }
        pos = payload_end;
    }
    Ok(())
}

pub(super) fn scan_data_section_headers(
    file: &mut File,
    scan_end: u64,
    schemas: &mut BTreeMap<u16, McapSchema>,
    channels: &mut BTreeMap<u16, McapChannel>,
    chunks: &mut Vec<ChunkIndexEntry>,
) -> Result<(), String> {
    let mut pos = 8u64;
    let mut hdr = [0u8; 9];
    let mut raw_span: Option<(u64, u64, u64, u64, usize)> = None;

    let flush_raw = |span: &mut Option<(u64, u64, u64, u64, usize)>,
                     out: &mut Vec<ChunkIndexEntry>| {
        if let Some((off, end_off, min_ts, max_ts, _)) = span.take() {
            let len = end_off.saturating_sub(off);
            out.push(ChunkIndexEntry {
                message_start_time: min_ts,
                message_end_time: max_ts,
                chunk_start_offset: off,
                chunk_length: len,
                compression: RAW_SPAN_COMPRESSION.to_string(),
                compressed_size: len,
                uncompressed_size: len,
            });
        }
    };

    while pos + 9 <= scan_end {
        file.seek(SeekFrom::Start(pos))
            .and_then(|_| file.read_exact(&mut hdr))
            .map_err(|e| format!("scan MCAP header at {pos}: {e}"))?;
        let opcode = hdr[0];
        let rec_len = u64::from_le_bytes(hdr[1..9].try_into().unwrap());
        let payload_end = (pos + 9).saturating_add(rec_len);
        if payload_end > scan_end {
            break;
        }
        match opcode {
            OP_DATA_END | OP_FOOTER => break,
            OP_SCHEMA => {
                flush_raw(&mut raw_span, chunks);
                let mut buf = vec![0u8; rec_len as usize];
                file.read_exact(&mut buf).map_err(|e| format!("read schema: {e}"))?;
                parse_schema_payload(&buf, schemas)?;
            }
            OP_CHANNEL => {
                flush_raw(&mut raw_span, chunks);
                let mut buf = vec![0u8; rec_len as usize];
                file.read_exact(&mut buf).map_err(|e| format!("read channel: {e}"))?;
                parse_channel_payload(&buf, channels)?;
            }
            OP_CHUNK => {
                flush_raw(&mut raw_span, chunks);
                let mut fixed = [0u8; 32];
                file.read_exact(&mut fixed)
                    .map_err(|e| format!("read chunk header at {pos}: {e}"))?;
                let message_start_time = u64::from_le_bytes(fixed[0..8].try_into().unwrap());
                let message_end_time = u64::from_le_bytes(fixed[8..16].try_into().unwrap());
                let uncompressed_size = u64::from_le_bytes(fixed[16..24].try_into().unwrap());
                let comp_len = u32::from_le_bytes(fixed[28..32].try_into().unwrap()) as usize;
                let mut comp_bytes = vec![0u8; comp_len.min(64)];
                file.read_exact(&mut comp_bytes)
                    .map_err(|e| format!("read chunk compression: {e}"))?;
                let compression = String::from_utf8(comp_bytes)
                    .map_err(|e| format!("invalid chunk compression UTF-8: {e}"))?;
                let mut comp_size_buf = [0u8; 8];
                file.read_exact(&mut comp_size_buf)
                    .map_err(|e| format!("read chunk compressed_size: {e}"))?;
                let compressed_size = u64::from_le_bytes(comp_size_buf);
                chunks.push(ChunkIndexEntry {
                    message_start_time,
                    message_end_time,
                    chunk_start_offset: pos,
                    chunk_length: 9 + rec_len,
                    compression,
                    compressed_size,
                    uncompressed_size,
                });
            }
            OP_MESSAGE if rec_len >= 22 => {
                let mut msg_hdr = [0u8; 22];
                file.read_exact(&mut msg_hdr)
                    .map_err(|e| format!("read message header at {pos}: {e}"))?;
                let log_time_ns = u64::from_le_bytes(msg_hdr[6..14].try_into().unwrap());
                let start_new = match raw_span {
                    Some((off, _, _, _, cnt)) => {
                        cnt >= RAW_SPAN_MAX_MESSAGES
                            || payload_end.saturating_sub(off) > RAW_SPAN_MAX_BYTES
                    }
                    None => true,
                };
                if start_new {
                    flush_raw(&mut raw_span, chunks);
                    raw_span = Some((pos, payload_end, log_time_ns, log_time_ns, 1));
                } else if let Some((_, end_off, min_ts, max_ts, cnt)) = raw_span.as_mut() {
                    *end_off = payload_end;
                    *min_ts = (*min_ts).min(log_time_ns);
                    *max_ts = (*max_ts).max(log_time_ns);
                    *cnt += 1;
                }
            }
            _ => flush_raw(&mut raw_span, chunks),
        }
        pos = payload_end;
    }
    flush_raw(&mut raw_span, chunks);
    Ok(())
}

pub(super) fn decode_chunk_record(
    raw: &[u8],
    schemas: &mut BTreeMap<u16, McapSchema>,
    channels: &mut BTreeMap<u16, McapChannel>,
    messages: &mut Vec<McapMessage>,
) -> Result<(), String> {
    if raw.len() < 9 || raw[0] != OP_CHUNK {
        return Err("expected OP_CHUNK record at chunk offset".to_string());
    }
    let rec_len = u64::from_le_bytes(raw[1..9].try_into().unwrap()) as usize;
    if 9 + rec_len > raw.len() {
        return Err("truncated OP_CHUNK payload".to_string());
    }
    let payload = &raw[9..9 + rec_len];
    let mut cur = 0usize;
    let _start = read_u64(payload, &mut cur)?;
    let _end = read_u64(payload, &mut cur)?;
    let uncomp_size = read_u64(payload, &mut cur)?;
    let _crc = read_u32(payload, &mut cur)?;
    let compression = read_string(payload, &mut cur)?;
    let records = read_chunk_records_slice(payload, &mut cur)?;

    if compression.is_empty() || compression.eq_ignore_ascii_case("none") {
        parse_inner_records(records, schemas, channels, messages)
    } else if compression.eq_ignore_ascii_case("zstd") {
        let mut dec = ruzstd::StreamingDecoder::new(records)
            .map_err(|e| format!("zstd chunk init failed: {e}"))?;
        let mut decompressed = Vec::with_capacity((uncomp_size as usize).min(16 * 1024 * 1024));
        dec.by_ref()
            .take(MAX_CHUNK_DECOMPRESSED_BYTES as u64)
            .read_to_end(&mut decompressed)
            .map_err(|e| format!("zstd chunk decode failed: {e}"))?;
        parse_inner_records(&decompressed, schemas, channels, messages)
    } else if compression.eq_ignore_ascii_case("lz4") {
        let mut decompressed = Vec::with_capacity((uncomp_size as usize).min(16 * 1024 * 1024));
        let frame_res = {
            let mut dec = lz4_flex::frame::FrameDecoder::new(records);
            dec.by_ref()
                .take(MAX_CHUNK_DECOMPRESSED_BYTES as u64)
                .read_to_end(&mut decompressed)
        };
        if frame_res.is_err() || (decompressed.is_empty() && uncomp_size > 0) {
            if uncomp_size > 0 && (uncomp_size as usize) <= MAX_CHUNK_DECOMPRESSED_BYTES {
                decompressed = lz4_flex::block::decompress(records, uncomp_size as usize)
                    .map_err(|e| format!("lz4 chunk decode failed: {e}"))?;
            } else if let Err(e) = frame_res {
                return Err(format!("lz4 frame decode failed: {e}"));
            }
        }
        parse_inner_records(&decompressed, schemas, channels, messages)
    } else {
        Err(format!("unsupported MCAP chunk compression '{compression}'"))
    }
}

pub(super) fn parse_inner_records(
    bytes: &[u8],
    schemas: &mut BTreeMap<u16, McapSchema>,
    channels: &mut BTreeMap<u16, McapChannel>,
    messages: &mut Vec<McapMessage>,
) -> Result<(), String> {
    let mut pos = 0usize;
    while pos + 9 <= bytes.len() {
        let opcode = bytes[pos];
        let rec_len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
        let payload_start = pos + 9;
        let payload_end = payload_start.saturating_add(rec_len);
        if payload_end > bytes.len() {
            return Err("truncated inner MCAP record".to_string());
        }
        let payload = &bytes[payload_start..payload_end];
        match opcode {
            OP_SCHEMA => parse_schema_payload(payload, schemas)?,
            OP_CHANNEL => parse_channel_payload(payload, channels)?,
            OP_MESSAGE => {
                if payload.len() < 22 {
                    return Err("MCAP Message record too short".to_string());
                }
                let mut cur = 0usize;
                let channel_id = read_u16(payload, &mut cur)?;
                let sequence = read_u32(payload, &mut cur)?;
                let log_time_ns = read_u64(payload, &mut cur)?;
                let publish_time_ns = read_u64(payload, &mut cur)?;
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
            _ => {}
        }
        pos = payload_end;
    }
    Ok(())
}

fn parse_schema_payload(payload: &[u8], schemas: &mut BTreeMap<u16, McapSchema>) -> Result<(), String> {
    let mut cur = 0usize;
    let id = read_u16(payload, &mut cur)?;
    let name = read_string(payload, &mut cur)?.to_string();
    let encoding = read_string(payload, &mut cur)?.to_string();
    let data = read_bytes(payload, &mut cur)?.to_vec();
    schemas.entry(id).or_insert(McapSchema { id, name, encoding, data });
    Ok(())
}

fn parse_channel_payload(payload: &[u8], channels: &mut BTreeMap<u16, McapChannel>) -> Result<(), String> {
    let mut cur = 0usize;
    let id = read_u16(payload, &mut cur)?;
    let schema_id = read_u16(payload, &mut cur)?;
    let topic = read_string(payload, &mut cur)?.to_string();
    let message_encoding = read_string(payload, &mut cur)?.to_string();
    let _meta = read_bytes(payload, &mut cur)?;
    channels.entry(id).or_insert(McapChannel {
        id,
        schema_id,
        topic,
        message_encoding,
    });
    Ok(())
}

fn read_u16(s: &[u8], cur: &mut usize) -> Result<u16, String> {
    if *cur + 2 > s.len() {
        return Err("unexpected EOF reading u16".to_string());
    }
    let v = u16::from_le_bytes([s[*cur], s[*cur + 1]]);
    *cur += 2;
    Ok(v)
}

fn read_u32(s: &[u8], cur: &mut usize) -> Result<u32, String> {
    if *cur + 4 > s.len() {
        return Err("unexpected EOF reading u32".to_string());
    }
    let v = u32::from_le_bytes([s[*cur], s[*cur + 1], s[*cur + 2], s[*cur + 3]]);
    *cur += 4;
    Ok(v)
}

fn read_u64(s: &[u8], cur: &mut usize) -> Result<u64, String> {
    if *cur + 8 > s.len() {
        return Err("unexpected EOF reading u64".to_string());
    }
    let v = u64::from_le_bytes(s[*cur..*cur + 8].try_into().unwrap());
    *cur += 8;
    Ok(v)
}

fn read_chunk_records_slice<'a>(s: &'a [u8], cur: &mut usize) -> Result<&'a [u8], String> {
    if *cur + 8 <= s.len() {
        let len64 = u64::from_le_bytes(s[*cur..*cur + 8].try_into().unwrap()) as usize;
        if *cur + 8 + len64 == s.len() {
            *cur += 8;
            let out = &s[*cur..*cur + len64];
            *cur += len64;
            return Ok(out);
        }
    }
    if *cur + 4 <= s.len() {
        let len32 = u32::from_le_bytes(s[*cur..*cur + 4].try_into().unwrap()) as usize;
        if *cur + 4 + len32 == s.len() {
            *cur += 4;
            let out = &s[*cur..*cur + len32];
            *cur += len32;
            return Ok(out);
        }
    }
    let len64 = read_u64(s, cur)? as usize;
    if *cur + len64 > s.len() {
        return Err("truncated MCAP chunk records".to_string());
    }
    let out = &s[*cur..*cur + len64];
    *cur += len64;
    Ok(out)
}

fn read_bytes<'a>(s: &'a [u8], cur: &mut usize) -> Result<&'a [u8], String> {
    let len = read_u32(s, cur)? as usize;
    if *cur + len > s.len() {
        return Err("MCAP byte slice out of bounds".to_string());
    }
    let raw = &s[*cur..*cur + len];
    *cur += len;
    Ok(raw)
}

fn read_string<'a>(s: &'a [u8], cur: &mut usize) -> Result<&'a str, String> {
    let raw = read_bytes(s, cur)?;
    std::str::from_utf8(raw).map_err(|e| format!("invalid MCAP UTF-8: {e}"))
}
