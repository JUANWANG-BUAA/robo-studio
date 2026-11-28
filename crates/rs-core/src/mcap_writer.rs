//! Pure-std streaming MCAP v0 binary writer & IEEE 802.3 CRC-32 verifier.
//!
//! Writes spec-compliant MCAP v0 files (`MCAP_MAGIC`, `OP_HEADER`, `OP_SCHEMA`,
//! `OP_CHANNEL`, `OP_MESSAGE` or `OP_CHUNK`, `OP_DATA_END` with real CRC-32,
//! `OP_STATISTICS`, `OP_FOOTER` with real summary CRC-32, trailing `MCAP_MAGIC`).

use std::collections::BTreeMap;

use crate::mcap_reader::{
    McapRecording, MCAP_MAGIC, OP_CHANNEL, OP_CHUNK, OP_DATA_END, OP_FOOTER, OP_HEADER, OP_MESSAGE,
    OP_SCHEMA, OP_STATISTICS,
};

/// Standard IEEE 802.3 CRC-32 (polynomial `0xEDB88320`, reflected), matching the MCAP v0 spec.
pub fn crc32_ieee(data: &[u8]) -> u32 {
    crc32_update(0, data)
}

pub fn crc32_update(current: u32, data: &[u8]) -> u32 {
    let mut crc = !current;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn push_string(buf: &mut Vec<u8>, s: &str) {
    buf.extend_from_slice(&(s.len() as u32).to_le_bytes());
    buf.extend_from_slice(s.as_bytes());
}

fn push_bytes(buf: &mut Vec<u8>, data: &[u8]) {
    buf.extend_from_slice(&(data.len() as u32).to_le_bytes());
    buf.extend_from_slice(data);
}

fn push_record(buf: &mut Vec<u8>, opcode: u8, payload: &[u8]) {
    buf.push(opcode);
    buf.extend_from_slice(&(payload.len() as u64).to_le_bytes());
    buf.extend_from_slice(payload);
}

/// Encodes a single `OP_SCHEMA` record (opcode + length + payload) into `out`.
pub fn encode_schema_record(id: u16, name: &str, encoding: &str, data: &[u8]) -> Vec<u8> {
    let mut payload = Vec::with_capacity(16 + name.len() + encoding.len() + data.len());
    payload.extend_from_slice(&id.to_le_bytes());
    push_string(&mut payload, name);
    push_string(&mut payload, encoding);
    push_bytes(&mut payload, data);
    let mut rec = Vec::with_capacity(9 + payload.len());
    push_record(&mut rec, OP_SCHEMA, &payload);
    rec
}

/// Encodes a single `OP_CHANNEL` record (opcode + length + payload).
pub fn encode_channel_record(
    id: u16,
    schema_id: u16,
    topic: &str,
    message_encoding: &str,
    metadata: &BTreeMap<String, String>,
) -> Vec<u8> {
    let mut meta_buf = Vec::new();
    for (k, v) in metadata {
        push_string(&mut meta_buf, k);
        push_string(&mut meta_buf, v);
    }
    let mut payload =
        Vec::with_capacity(16 + topic.len() + message_encoding.len() + meta_buf.len());
    payload.extend_from_slice(&id.to_le_bytes());
    payload.extend_from_slice(&schema_id.to_le_bytes());
    push_string(&mut payload, topic);
    push_string(&mut payload, message_encoding);
    push_bytes(&mut payload, &meta_buf);
    let mut rec = Vec::with_capacity(9 + payload.len());
    push_record(&mut rec, OP_CHANNEL, &payload);
    rec
}

/// Encodes a single `OP_MESSAGE` record (opcode + length + payload).
pub fn encode_message_record(
    channel_id: u16,
    sequence: u32,
    log_time_ns: u64,
    publish_time_ns: u64,
    data: &[u8],
) -> Vec<u8> {
    let mut payload = Vec::with_capacity(22 + data.len());
    payload.extend_from_slice(&channel_id.to_le_bytes());
    payload.extend_from_slice(&sequence.to_le_bytes());
    payload.extend_from_slice(&log_time_ns.to_le_bytes());
    payload.extend_from_slice(&publish_time_ns.to_le_bytes());
    payload.extend_from_slice(data);
    let mut rec = Vec::with_capacity(9 + payload.len());
    push_record(&mut rec, OP_MESSAGE, &payload);
    rec
}

/// Streaming MCAP v0 writer producing spec-compliant recordings with IEEE 802.3 CRCs.
pub struct McapWriter {
    buf: Vec<u8>,
    data_crc: u32,
    next_schema_id: u16,
    next_channel_id: u16,
    schema_count: u16,
    channel_count: u32,
    chunk_count: u32,
    message_count: u64,
    min_log_time_ns: Option<u64>,
    max_log_time_ns: Option<u64>,
    channel_message_counts: BTreeMap<u16, u64>,
}

impl McapWriter {
    pub fn new(profile: &str, library: &str) -> Self {
        let mut buf = Vec::with_capacity(4096);
        buf.extend_from_slice(&MCAP_MAGIC);

        let mut hdr = Vec::new();
        push_string(&mut hdr, profile);
        push_string(&mut hdr, library);
        let mut hdr_rec = Vec::with_capacity(9 + hdr.len());
        push_record(&mut hdr_rec, OP_HEADER, &hdr);
        buf.extend_from_slice(&hdr_rec);

        // Per MCAP v0 spec, DataEnd.data_section_crc covers all bytes from the leading magic
        // up to (but not including) the DataEnd record!
        let data_crc = crc32_ieee(&buf);

        Self {
            buf,
            data_crc,
            next_schema_id: 1,
            next_channel_id: 1,
            schema_count: 0,
            channel_count: 0,
            chunk_count: 0,
            message_count: 0,
            min_log_time_ns: None,
            max_log_time_ns: None,
            channel_message_counts: BTreeMap::new(),
        }
    }

    fn append_data_record(&mut self, rec: &[u8]) {
        self.data_crc = crc32_update(self.data_crc, rec);
        self.buf.extend_from_slice(rec);
    }

    pub fn add_schema(&mut self, name: &str, encoding: &str, data: &[u8]) -> u16 {
        let id = self.next_schema_id;
        self.next_schema_id = self.next_schema_id.wrapping_add(1);
        let rec = encode_schema_record(id, name, encoding, data);
        self.append_data_record(&rec);
        self.schema_count += 1;
        id
    }

    pub fn add_channel(
        &mut self,
        schema_id: u16,
        topic: &str,
        message_encoding: &str,
        metadata: &BTreeMap<String, String>,
    ) -> u16 {
        let id = self.next_channel_id;
        self.next_channel_id = self.next_channel_id.wrapping_add(1);
        let rec = encode_channel_record(id, schema_id, topic, message_encoding, metadata);
        self.append_data_record(&rec);
        self.channel_count += 1;
        id
    }

    pub fn write_message(
        &mut self,
        channel_id: u16,
        sequence: u32,
        log_time_ns: u64,
        publish_time_ns: u64,
        data: &[u8],
    ) {
        let rec = encode_message_record(channel_id, sequence, log_time_ns, publish_time_ns, data);
        self.append_data_record(&rec);
        self.record_message_stats(channel_id, log_time_ns);
    }

    /// Writes a pre-assembled (optionally compressed) `OP_CHUNK (0x06)` record.
    #[allow(clippy::too_many_arguments)]
    pub fn write_chunk(
        &mut self,
        compression: &str,
        uncompressed_records: &[u8],
        compressed_payload: &[u8],
        msg_start_ns: u64,
        msg_end_ns: u64,
        msg_count_in_chunk: u64,
        channel_counts: &BTreeMap<u16, u64>,
    ) {
        let uncomp_crc = crc32_ieee(uncompressed_records);
        let mut payload = Vec::with_capacity(40 + compression.len() + compressed_payload.len());
        payload.extend_from_slice(&msg_start_ns.to_le_bytes());
        payload.extend_from_slice(&msg_end_ns.to_le_bytes());
        payload.extend_from_slice(&(uncompressed_records.len() as u64).to_le_bytes());
        payload.extend_from_slice(&uncomp_crc.to_le_bytes());
        push_string(&mut payload, compression);
        // Per MCAP v0 spec (§Chunk, op=0x06), `records` is prefixed by a 64-bit length (`u64 LE`).
        payload.extend_from_slice(&(compressed_payload.len() as u64).to_le_bytes());
        payload.extend_from_slice(compressed_payload);

        let mut rec = Vec::with_capacity(9 + payload.len());
        push_record(&mut rec, OP_CHUNK, &payload);
        self.append_data_record(&rec);

        self.chunk_count += 1;
        self.message_count += msg_count_in_chunk;
        if msg_count_in_chunk > 0 {
            self.min_log_time_ns = Some(
                self.min_log_time_ns
                    .map_or(msg_start_ns, |cur| cur.min(msg_start_ns)),
            );
            self.max_log_time_ns = Some(
                self.max_log_time_ns
                    .map_or(msg_end_ns, |cur| cur.max(msg_end_ns)),
            );
        }
        for (&ch, &cnt) in channel_counts {
            *self.channel_message_counts.entry(ch).or_insert(0) += cnt;
        }
    }

    fn record_message_stats(&mut self, channel_id: u16, log_time_ns: u64) {
        self.message_count += 1;
        self.min_log_time_ns = Some(
            self.min_log_time_ns
                .map_or(log_time_ns, |cur| cur.min(log_time_ns)),
        );
        self.max_log_time_ns = Some(
            self.max_log_time_ns
                .map_or(log_time_ns, |cur| cur.max(log_time_ns)),
        );
        *self.channel_message_counts.entry(channel_id).or_insert(0) += 1;
    }

    /// Finalizes the MCAP file by writing `DataEnd`, `Statistics`, `Footer` (with real CRCs),
    /// and trailing `MCAP_MAGIC`.
    pub fn finish(mut self) -> Vec<u8> {
        // DataEnd
        push_record(&mut self.buf, OP_DATA_END, &self.data_crc.to_le_bytes());

        // Summary section starts here
        let summary_start = self.buf.len() as u64;

        // Statistics record
        let mut stats = Vec::with_capacity(64 + self.channel_message_counts.len() * 10);
        stats.extend_from_slice(&self.message_count.to_le_bytes());
        stats.extend_from_slice(&self.schema_count.to_le_bytes());
        stats.extend_from_slice(&self.channel_count.to_le_bytes());
        stats.extend_from_slice(&0u32.to_le_bytes()); // attachment_count
        stats.extend_from_slice(&0u32.to_le_bytes()); // metadata_count
        stats.extend_from_slice(&self.chunk_count.to_le_bytes());
        stats.extend_from_slice(&self.min_log_time_ns.unwrap_or(0).to_le_bytes());
        stats.extend_from_slice(&self.max_log_time_ns.unwrap_or(0).to_le_bytes());
        let map_bytes_len = (self.channel_message_counts.len() * 10) as u32;
        stats.extend_from_slice(&map_bytes_len.to_le_bytes());
        for (&ch_id, &cnt) in &self.channel_message_counts {
            stats.extend_from_slice(&ch_id.to_le_bytes());
            stats.extend_from_slice(&cnt.to_le_bytes());
        }
        push_record(&mut self.buf, OP_STATISTICS, &stats);

        // Footer: summary_start (u64), summary_offset_start (u64), summary_crc (u32)
        // Per MCAP v0 spec, summary_crc covers all bytes from summary_start through the
        // first 16 bytes of the Footer payload (i.e. up to summary_crc itself).
        let summary_offset_start: u64 = 0;
        let mut footer_prefix = Vec::with_capacity(9 + 16);
        footer_prefix.push(OP_FOOTER);
        footer_prefix.extend_from_slice(&20u64.to_le_bytes());
        footer_prefix.extend_from_slice(&summary_start.to_le_bytes());
        footer_prefix.extend_from_slice(&summary_offset_start.to_le_bytes());

        let mut summary_crc = crc32_ieee(&self.buf[summary_start as usize..]);
        summary_crc = crc32_update(summary_crc, &footer_prefix);

        self.buf.extend_from_slice(&footer_prefix);
        self.buf.extend_from_slice(&summary_crc.to_le_bytes());
        self.buf.extend_from_slice(&MCAP_MAGIC);
        self.buf
    }
}

/// Verifies MCAP v0 structure, leading/trailing magic, `DataEnd` CRC-32, and `Footer` summary CRC-32.
pub fn verify_mcap_crc(bytes: &[u8]) -> Result<bool, String> {
    if bytes.len() < 16 || bytes[..8] != MCAP_MAGIC || bytes[bytes.len() - 8..] != MCAP_MAGIC {
        return Err("missing leading or trailing MCAP v0 magic".to_string());
    }
    let end = bytes.len() - 8;
    let mut pos = 8usize;
    let mut data_end_ok = false;
    let mut footer_ok = false;

    while pos + 9 <= end {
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
        ]) as usize;
        let payload_start = pos + 9;
        let payload_end = payload_start + rec_len;
        if payload_end > end {
            return Err("truncated record during CRC verification".to_string());
        }
        if opcode == OP_DATA_END && rec_len == 4 {
            let stored = u32::from_le_bytes([
                bytes[payload_start],
                bytes[payload_start + 1],
                bytes[payload_start + 2],
                bytes[payload_start + 3],
            ]);
            let computed = crc32_ieee(&bytes[..pos]);
            if stored != 0 && stored != computed {
                return Err(format!(
                    "DataEnd CRC-32 mismatch: stored 0x{stored:08X}, computed 0x{computed:08X}"
                ));
            }
            data_end_ok = stored == computed;
        } else if opcode == OP_FOOTER && rec_len == 20 {
            let summary_start = u64::from_le_bytes([
                bytes[payload_start],
                bytes[payload_start + 1],
                bytes[payload_start + 2],
                bytes[payload_start + 3],
                bytes[payload_start + 4],
                bytes[payload_start + 5],
                bytes[payload_start + 6],
                bytes[payload_start + 7],
            ]) as usize;
            let stored = u32::from_le_bytes([
                bytes[payload_start + 16],
                bytes[payload_start + 17],
                bytes[payload_start + 18],
                bytes[payload_start + 19],
            ]);
            if summary_start > 0 && summary_start <= pos {
                let computed = crc32_ieee(&bytes[summary_start..payload_start + 16]);
                if stored != 0 && stored != computed {
                    return Err(format!(
                        "Footer summary CRC-32 mismatch: stored 0x{stored:08X}, computed 0x{computed:08X}"
                    ));
                }
                footer_ok = stored == computed;
            }
        }
        pos = payload_end;
    }

    // Also confirm full parse succeeds
    let _ = McapRecording::from_bytes(bytes)?;
    Ok(data_end_ok && footer_ok)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writer_roundtrips_with_valid_ieee_crc32() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);

        let mut writer = McapWriter::new("ros2", "robostudio-v0.3");
        let s_id = writer.add_schema("foxglove.PointCloud", "jsonschema", b"{}");
        let c_id = writer.add_channel(s_id, "/lidar/points", "json", &BTreeMap::new());
        writer.write_message(c_id, 1, 1_000_000, 1_000_000, br#"{"x":1.0}"#);
        writer.write_message(c_id, 2, 2_000_000, 2_000_000, br#"{"x":2.0}"#);
        let bytes = writer.finish();

        assert!(verify_mcap_crc(&bytes).expect("verify crc"));
        let rec = McapRecording::from_bytes(&bytes).expect("parse written mcap");
        assert_eq!(rec.profile, "ros2");
        assert_eq!(rec.library, "robostudio-v0.3");
        assert_eq!(rec.messages.len(), 2);
        assert_eq!(rec.messages[0].topic, "/lidar/points");
        assert_eq!(rec.start_ns, 1_000_000);
        assert_eq!(rec.end_ns, 2_000_000);
    }
}
