//! OMG RTPS 2.3 submessage parsers & wire builders for `DATA_FRAG (0x16)`, `HEARTBEAT (0x07)`,
//! and `ACKNACK (0x06)`.

use crate::dds_rtps::{PID_SENTINEL, PID_TOPIC_NAME, PID_TYPE_NAME, RTPS_MAGIC};

use super::{DataFragHeader, HeartbeatMsg, SUBMSG_ACKNACK, SUBMSG_DATA_FRAG, SUBMSG_HEARTBEAT};

fn read_u16_end(b: &[u8], le: bool) -> u16 {
    if le {
        u16::from_le_bytes([b[0], b[1]])
    } else {
        u16::from_be_bytes([b[0], b[1]])
    }
}

fn read_i32_end(b: &[u8], le: bool) -> i32 {
    if le {
        i32::from_le_bytes([b[0], b[1], b[2], b[3]])
    } else {
        i32::from_be_bytes([b[0], b[1], b[2], b[3]])
    }
}

fn read_u32_end(b: &[u8], le: bool) -> u32 {
    if le {
        u32::from_le_bytes([b[0], b[1], b[2], b[3]])
    } else {
        u32::from_be_bytes([b[0], b[1], b[2], b[3]])
    }
}

fn parse_inline_qos(bytes: &[u8], le: bool) -> (Option<String>, Option<String>, usize) {
    let mut topic = None;
    let mut ty = None;
    let mut pos = 0usize;
    while pos + 4 <= bytes.len() {
        let pid = read_u16_end(&bytes[pos..pos + 2], le);
        let len = read_u16_end(&bytes[pos + 2..pos + 4], le) as usize;
        pos += 4;
        if pid == PID_SENTINEL {
            break;
        }
        if pid == 0x0000 {
            continue;
        }
        if pos + len > bytes.len() {
            break;
        }
        let val = &bytes[pos..pos + len];
        if (pid == PID_TOPIC_NAME || pid == PID_TYPE_NAME) && val.len() >= 4 {
            let slen = read_u32_end(&val[0..4], le) as usize;
            if slen > 0 && 4 + slen <= val.len() {
                let raw = &val[4..4 + slen];
                let trimmed = raw.strip_suffix(&[0]).unwrap_or(raw);
                if let Ok(s) = std::str::from_utf8(trimmed) {
                    if pid == PID_TOPIC_NAME {
                        topic = Some(s.to_string());
                    } else {
                        ty = Some(s.to_string());
                    }
                }
            }
        }
        let padded = (len + 3) & !3;
        pos = (pos + padded).min(bytes.len());
    }
    (topic, ty, pos)
}

/// Parses an OMG RTPS 2.3 `DATA_FRAG (0x16)` submessage body.
pub fn parse_data_frag_body(flags: u8, body: &[u8]) -> Result<DataFragHeader, String> {
    if body.len() < 32 {
        return Err(format!(
            "DATA_FRAG submessage too short: {} bytes (need >= 32)",
            body.len()
        ));
    }
    let le = (flags & 0x01) != 0;
    let has_inline_qos = (flags & 0x02) != 0;

    let extra_flags = read_u16_end(&body[0..2], le);
    let octets_to_inline_qos = read_u16_end(&body[2..4], le);
    let reader_entity_id: [u8; 4] = body[4..8].try_into().unwrap();
    let writer_entity_id: [u8; 4] = body[8..12].try_into().unwrap();
    let writer_seq_num = ((read_i32_end(&body[12..16], le) as i64) << 32)
        | (read_u32_end(&body[16..20], le) as i64);
    let fragment_starting_num = read_u32_end(&body[20..24], le);
    let fragments_in_submessage = read_u16_end(&body[24..26], le);
    let fragment_size = read_u16_end(&body[26..28], le);
    let sample_size = read_u32_end(&body[28..32], le);

    let mut cursor = (4 + octets_to_inline_qos as usize).min(body.len());
    let (inline_topic, inline_type) = if has_inline_qos && cursor < body.len() {
        let (t, ty, consumed) = parse_inline_qos(&body[cursor..], le);
        cursor = (cursor + consumed).min(body.len());
        (t, ty)
    } else {
        (None, None)
    };

    Ok(DataFragHeader {
        little_endian: le,
        extra_flags,
        octets_to_inline_qos,
        reader_entity_id,
        writer_entity_id,
        writer_seq_num,
        fragment_starting_num,
        fragments_in_submessage,
        fragment_size,
        sample_size,
        inline_topic,
        inline_type,
        payload: body[cursor..].to_vec(),
    })
}

/// Parses an OMG RTPS 2.3 `HEARTBEAT (0x07)` submessage body.
pub fn parse_heartbeat_body(flags: u8, body: &[u8]) -> Result<HeartbeatMsg, String> {
    if body.len() < 28 {
        return Err(format!(
            "HEARTBEAT submessage too short: {} bytes (need >= 28)",
            body.len()
        ));
    }
    let le = (flags & 0x01) != 0;
    let first_sn = ((read_i32_end(&body[8..12], le) as i64) << 32)
        | (read_u32_end(&body[12..16], le) as i64);
    let last_sn = ((read_i32_end(&body[16..20], le) as i64) << 32)
        | (read_u32_end(&body[20..24], le) as i64);
    let count = read_i32_end(&body[24..28], le);

    Ok(HeartbeatMsg {
        little_endian: le,
        final_flag: (flags & 0x02) != 0,
        liveliness_flag: (flags & 0x04) != 0,
        reader_entity_id: body[0..4].try_into().unwrap(),
        writer_entity_id: body[4..8].try_into().unwrap(),
        first_sn,
        last_sn,
        count,
    })
}

/// Builds a spec-compliant OMG RTPS 2.3 `HEARTBEAT (0x07)` submessage (header + 28-byte body).
pub fn build_heartbeat_submessage(
    reader_entity_id: [u8; 4],
    writer_entity_id: [u8; 4],
    first_sn: i64,
    last_sn: i64,
    count: i32,
    final_flag: bool,
) -> Vec<u8> {
    let mut out = Vec::with_capacity(32);
    out.push(SUBMSG_HEARTBEAT);
    out.push(0x01u8 | if final_flag { 0x02 } else { 0x00 });
    out.extend_from_slice(&28u16.to_le_bytes());
    out.extend_from_slice(&reader_entity_id);
    out.extend_from_slice(&writer_entity_id);
    out.extend_from_slice(&((first_sn >> 32) as i32).to_le_bytes());
    out.extend_from_slice(&((first_sn & 0xFFFF_FFFF) as u32).to_le_bytes());
    out.extend_from_slice(&((last_sn >> 32) as i32).to_le_bytes());
    out.extend_from_slice(&((last_sn & 0xFFFF_FFFF) as u32).to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out
}

/// Builds a spec-compliant OMG RTPS 2.3 `ACKNACK (0x06)` submessage with MSB-first SequenceNumberSet bitmap.
pub fn build_acknack_submessage(
    reader_entity_id: [u8; 4],
    writer_entity_id: [u8; 4],
    bitmap_base: i64,
    missing_sns: &[i64],
    count: i32,
    final_flag: bool,
) -> Vec<u8> {
    let mut max_delta: Option<u32> = None;
    for &sn in missing_sns {
        if sn >= bitmap_base {
            let delta = (sn - bitmap_base) as u64;
            if delta < 256 {
                max_delta = Some(max_delta.map_or(delta as u32, |cur| cur.max(delta as u32)));
            }
        }
    }
    let num_bits = max_delta.map_or(0u32, |d| d + 1);
    let num_words = num_bits.div_ceil(32) as usize;
    let mut bitmap = vec![0u32; num_words];
    for &sn in missing_sns {
        if sn >= bitmap_base {
            let delta = (sn - bitmap_base) as u64;
            if delta < num_bits as u64 {
                let d = delta as usize;
                bitmap[d / 32] |= 1u32 << (31 - (d % 32));
            }
        }
    }

    let body_len = 24 + num_words * 4;
    let mut out = Vec::with_capacity(4 + body_len);
    out.push(SUBMSG_ACKNACK);
    out.push(0x01u8 | if final_flag { 0x02 } else { 0x00 });
    out.extend_from_slice(&(body_len as u16).to_le_bytes());
    out.extend_from_slice(&reader_entity_id);
    out.extend_from_slice(&writer_entity_id);
    out.extend_from_slice(&((bitmap_base >> 32) as i32).to_le_bytes());
    out.extend_from_slice(&((bitmap_base & 0xFFFF_FFFF) as u32).to_le_bytes());
    out.extend_from_slice(&num_bits.to_le_bytes());
    for word in bitmap {
        out.extend_from_slice(&word.to_le_bytes());
    }
    out.extend_from_slice(&count.to_le_bytes());
    out
}

fn encode_inline_qos(topic: Option<&str>, type_name: Option<&str>) -> Option<Vec<u8>> {
    if topic.is_none() && type_name.is_none() {
        return None;
    }
    let mut qos = Vec::new();
    for (pid, text) in [(PID_TOPIC_NAME, topic), (PID_TYPE_NAME, type_name)] {
        if let Some(s) = text {
            let raw_len = 4 + s.len() + 1;
            let padded = (raw_len + 3) & !3;
            qos.extend_from_slice(&pid.to_le_bytes());
            qos.extend_from_slice(&(padded as u16).to_le_bytes());
            qos.extend_from_slice(&((s.len() + 1) as u32).to_le_bytes());
            qos.extend_from_slice(s.as_bytes());
            qos.push(0);
            qos.resize(qos.len() + (padded - raw_len), 0);
        }
    }
    qos.extend_from_slice(&PID_SENTINEL.to_le_bytes());
    qos.extend_from_slice(&0u16.to_le_bytes());
    Some(qos)
}

/// Splits an arbitrarily large CDR payload into valid OMG RTPS 2.3 UDP packets carrying `DATA_FRAG (0x16)`.
#[allow(clippy::too_many_arguments)]
pub fn build_data_frag_rtps_packets(
    guid_prefix: [u8; 12],
    vendor_id: [u8; 2],
    reader_entity_id: [u8; 4],
    writer_entity_id: [u8; 4],
    writer_seq_num: i64,
    topic_name: Option<&str>,
    type_name: Option<&str>,
    cdr_payload: &[u8],
    fragment_size: u16,
) -> Vec<Vec<u8>> {
    let fsize = (fragment_size as usize).max(64);
    let inline_qos = encode_inline_qos(topic_name, type_name);
    let mut packets = Vec::with_capacity(cdr_payload.len().div_ceil(fsize));

    for (idx, chunk) in cdr_payload.chunks(fsize).enumerate() {
        let use_qos = idx == 0 && inline_qos.is_some();
        let qos_bytes = if use_qos { inline_qos.as_deref().unwrap() } else { &[] };
        let mut body = Vec::with_capacity(32 + qos_bytes.len() + chunk.len());
        body.extend_from_slice(&0u16.to_le_bytes());
        body.extend_from_slice(&28u16.to_le_bytes());
        body.extend_from_slice(&reader_entity_id);
        body.extend_from_slice(&writer_entity_id);
        body.extend_from_slice(&((writer_seq_num >> 32) as i32).to_le_bytes());
        body.extend_from_slice(&((writer_seq_num & 0xFFFF_FFFF) as u32).to_le_bytes());
        body.extend_from_slice(&((idx as u32) + 1).to_le_bytes());
        body.extend_from_slice(&1u16.to_le_bytes());
        body.extend_from_slice(&(fsize as u16).to_le_bytes());
        body.extend_from_slice(&(cdr_payload.len() as u32).to_le_bytes());
        body.extend_from_slice(qos_bytes);
        body.extend_from_slice(chunk);

        let padded_len = (body.len() + 3) & !3;
        let mut pkt = Vec::with_capacity(24 + padded_len);
        pkt.extend_from_slice(&RTPS_MAGIC);
        pkt.extend_from_slice(&[2u8, 3u8]);
        pkt.extend_from_slice(&vendor_id);
        pkt.extend_from_slice(&guid_prefix);
        pkt.push(SUBMSG_DATA_FRAG);
        pkt.push(0x01 | if use_qos { 0x02 } else { 0x00 });
        pkt.extend_from_slice(&(padded_len as u16).to_le_bytes());
        pkt.extend_from_slice(&body);
        pkt.resize(pkt.len() + (padded_len - body.len()), 0);
        packets.push(pkt);
    }
    packets
}
