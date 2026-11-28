//! Native Pure-Std OMG RTPS 2.3 / DDS UDP Discovery & CDR Listener.
//!
//! Zero external DDS/C dependencies — uses `std::net::UdpSocket` directly to:
//! - Bind standard DDS domain multicast (`239.255.0.1`, port `7400 + 250 * domain_id`) via
//!   `join_multicast_v4`, gracefully falling back to an ephemeral unicast loopback socket
//!   (`127.0.0.1:0`) if the multicast port is unavailable or restricted.
//! - Parse real OMG RTPS 2.3 packets (20-byte header + `INFO_TS 0x09`, `INFO_DST 0x0E`,
//!   `DATA 0x15` submessages).
//! - Discover SPDP participants (`writerEntityId = [0x00, 0x01, 0x00, 0xC2]`), SEDP
//!   publications (`writerEntityId = [0x00, 0x00, 0x03, 0xC2]`, `PL_CDR_LE 0x0003`
//!   `PID_TOPIC_NAME 0x0005` / `PID_TYPE_NAME 0x0007`), and decode user CDR payloads via
//!   `rs_core::cdr` or `rs_core::cdr_dynamic`.

use std::collections::{BTreeMap, HashMap};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use rs_core::cdr::{
    decode_compressed_image_cdr, decode_joint_state_cdr, decode_laserscan_cdr, decode_odometry_cdr,
    decode_pointcloud2_cdr, decode_tf_message_cdr, encode_pointcloud2_cdr,
};
use rs_core::cdr_dynamic::{
    canonicalize_type_name, decode_cdr_dynamic, encode_cdr_dynamic, extract_numeric_series,
    parse_ros2_msg_schema, SchemaRegistry,
};

use crate::dds_frag::{
    build_data_frag_rtps_packets, build_heartbeat_submessage, parse_data_frag_body,
    parse_heartbeat_body, DataFragHeader, FragReassembler, HeartbeatMsg, SUBMSG_DATA_FRAG,
    SUBMSG_HEARTBEAT,
};

pub const DDS_MULTICAST_ADDR: Ipv4Addr = Ipv4Addr::new(239, 255, 0, 1);
pub const RTPS_MAGIC: [u8; 4] = *b"RTPS";

pub const SUBMSG_PAD: u8 = 0x01;
pub const SUBMSG_INFO_TS: u8 = 0x09;
pub const SUBMSG_INFO_DST: u8 = 0x0E;
pub const SUBMSG_DATA: u8 = 0x15;

pub const ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER: [u8; 4] = [0x00, 0x01, 0x00, 0xC2];
pub const ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER: [u8; 4] = [0x00, 0x01, 0x00, 0xC7];
pub const ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER: [u8; 4] = [0x00, 0x00, 0x03, 0xC2];
pub const ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER: [u8; 4] = [0x00, 0x00, 0x03, 0xC7];
pub const ENTITYID_DEMO_USER_WRITER: [u8; 4] = [0x00, 0x00, 0x01, 0x02];
pub const ENTITYID_UNKNOWN: [u8; 4] = [0x00, 0x00, 0x00, 0x00];

pub const PID_PAD: u16 = 0x0000;
pub const PID_SENTINEL: u16 = 0x0001;
pub const PID_TOPIC_NAME: u16 = 0x0005;
pub const PID_TYPE_NAME: u16 = 0x0007;
pub const PID_PROTOCOL_VERSION: u16 = 0x0015;
pub const PID_VENDORID: u16 = 0x0016;
pub const PID_PARTICIPANT_GUID: u16 = 0x0050;
pub const PID_ENDPOINT_GUID: u16 = 0x005A;

pub const DEMO_TOPIC_NAME: &str = "/robot/custom_imu_diag";
pub const DEMO_TYPE_NAME: &str = "robostudio_msgs/msg/ImuDiag";
pub const DEMO_IMU_DIAG_SCHEMA: &str = r#"
std_msgs/Header header
float64 accel_x
float64 accel_y
float64 accel_z
float64 gyro_z
float32 temp_c
uint32 seq_counter
string status
"#;

/// Maps OMG RTPS 2-byte vendor IDs to human-readable DDS middleware names.
pub fn vendor_name_from_id(vendor_id: [u8; 2]) -> String {
    match vendor_id {
        [0x01, 0x0F] => "eProsima FastDDS".to_string(),
        [0x01, 0x10] => "Eclipse CycloneDDS".to_string(),
        [0x01, 0x01] => "RTI Connext".to_string(),
        [0x01, 0x02] => "ADLink OpenSplice".to_string(),
        [0x01, 0x12] => "GurumDDS".to_string(),
        [0x01, 0xFF] => "RoboStudio RTPS".to_string(),
        [a, b] => format!("Unknown (0x{a:02X}{b:02X})"),
    }
}

/// Computes the standard OMG RTPS SPDP multicast discovery port (`7400 + 250 * domain_id`).
pub fn rtps_spdp_multicast_port(domain_id: u16) -> u16 {
    7400u16.saturating_add(250u16.saturating_mul(domain_id))
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DdsParticipantInfo {
    pub guid_prefix: String,
    pub vendor_id: [u8; 2],
    pub vendor_name: String,
    pub protocol_version: [u8; 2],
    pub source_ip: String,
    pub last_seen_ns: u64,
    pub packets_seen: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DdsTopicInfo {
    pub topic: String,
    pub type_name: String,
    pub writer_guid: String,
    pub vendor_name: String,
    pub last_seen_ns: u64,
    pub samples_seen: u64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DdsDecodedSample {
    pub topic: String,
    pub type_name: String,
    pub timestamp_ns: u64,
    pub writer_seq: i64,
    pub payload: Value,
    pub numeric_series: Vec<(String, f64)>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DdsDiscoverySnapshot {
    pub enabled: bool,
    pub domain_id: u16,
    pub multicast_group: String,
    pub multicast_port: u16,
    pub bind_addr: String,
    pub multicast_active: bool,
    pub packets_received: u64,
    pub cdr_decoded: u64,
    pub frags_received: u64,
    pub frags_reassembled: u64,
    pub heartbeats_received: u64,
    pub participants: Vec<DdsParticipantInfo>,
    pub topics: Vec<DdsTopicInfo>,
    pub last_decoded: Option<DdsDecodedSample>,
}

#[derive(Debug, Clone)]
pub struct ParsedRtpsHeader {
    pub protocol_version: (u8, u8),
    pub vendor_id: [u8; 2],
    pub vendor_name: String,
    pub guid_prefix: [u8; 12],
}

#[derive(Debug, Clone)]
pub enum ParsedRtpsSubmessage {
    InfoTs {
        timestamp_ns: Option<u64>,
    },
    InfoDst {
        guid_prefix: [u8; 12],
    },
    Data {
        little_endian: bool,
        reader_entity_id: [u8; 4],
        writer_entity_id: [u8; 4],
        writer_seq_num: i64,
        inline_topic: Option<String>,
        inline_type: Option<String>,
        payload: Vec<u8>,
    },
    DataFrag(DataFragHeader),
    Heartbeat(HeartbeatMsg),
}

#[derive(Debug, Clone)]
pub struct ParsedRtpsPacket {
    pub header: ParsedRtpsHeader,
    pub submessages: Vec<ParsedRtpsSubmessage>,
}

fn hex_encode(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        use std::fmt::Write as _;
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

fn now_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0)
}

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

/// Parses a CDR string inside a ParameterList value (`u32 len` + UTF-8 bytes + optional NUL).
fn parse_pl_cdr_string(bytes: &[u8], le: bool) -> Option<String> {
    if bytes.len() < 4 {
        return None;
    }
    let len = read_u32_end(&bytes[0..4], le) as usize;
    if len == 0 || 4 + len > bytes.len() {
        return None;
    }
    let raw = &bytes[4..4 + len];
    let trimmed = if raw.last() == Some(&0) {
        &raw[..raw.len() - 1]
    } else {
        raw
    };
    std::str::from_utf8(trimmed).ok().map(ToString::to_string)
}

/// Parses an OMG RTPS ParameterList (starting at parameter entries, without encapsulation header)
/// returning `(entries, bytes_consumed)`.
fn parse_parameter_list_entries(bytes: &[u8], le: bool) -> (Vec<(u16, Vec<u8>)>, usize) {
    let mut entries = Vec::new();
    let mut pos = 0usize;
    while pos + 4 <= bytes.len() {
        let pid = read_u16_end(&bytes[pos..pos + 2], le);
        let len = read_u16_end(&bytes[pos + 2..pos + 4], le) as usize;
        pos += 4;
        if pid == PID_SENTINEL {
            break;
        }
        if pid == PID_PAD {
            continue;
        }
        if pos + len > bytes.len() {
            break;
        }
        entries.push((pid, bytes[pos..pos + len].to_vec()));
        // Align to 4-byte boundary per RTPS 2.3 §9.4.2.11
        let padded = (len + 3) & !3;
        pos = (pos + padded).min(bytes.len());
    }
    (entries, pos)
}

/// Parses an encapsulated `PL_CDR_LE (0x0003)` / `PL_CDR_BE (0x0002)` payload into `(pid, bytes)`.
pub fn parse_pl_cdr_payload(payload: &[u8]) -> Result<(bool, Vec<(u16, Vec<u8>)>), String> {
    if payload.len() < 4 {
        return Err("PL_CDR payload shorter than 4-byte encapsulation header".to_string());
    }
    let rep_id = u16::from_be_bytes([payload[0], payload[1]]);
    let le = match rep_id {
        0x0003 | 0x0001 | 0x0007 | 0x0009 => true,
        0x0002 | 0x0000 | 0x0006 | 0x0008 => false,
        other => {
            return Err(format!(
                "unsupported PL_CDR representation ID 0x{other:04X}"
            ));
        }
    };
    let (entries, _) = parse_parameter_list_entries(&payload[4..], le);
    Ok((le, entries))
}

/// Parses a complete OMG RTPS 2.3 UDP datagram.
pub fn parse_rtps_packet(datagram: &[u8]) -> Result<ParsedRtpsPacket, String> {
    if datagram.len() < 20 {
        return Err(format!(
            "RTPS packet too short: {} bytes (need >= 20)",
            datagram.len()
        ));
    }
    if datagram[0..4] != RTPS_MAGIC {
        return Err("invalid RTPS magic header".to_string());
    }
    let protocol_version = (datagram[4], datagram[5]);
    let vendor_id = [datagram[6], datagram[7]];
    let vendor_name = vendor_name_from_id(vendor_id);
    let mut guid_prefix = [0u8; 12];
    guid_prefix.copy_from_slice(&datagram[8..20]);

    let header = ParsedRtpsHeader {
        protocol_version,
        vendor_id,
        vendor_name,
        guid_prefix,
    };

    let mut submessages = Vec::new();
    let mut pos = 20usize;

    while pos + 4 <= datagram.len() {
        let submsg_id = datagram[pos];
        let flags = datagram[pos + 1];
        let le = (flags & 0x01) != 0;
        let octets_to_next = read_u16_end(&datagram[pos + 2..pos + 4], le) as usize;
        pos += 4;

        let body_end = if octets_to_next == 0 && submsg_id != SUBMSG_PAD {
            // RTPS 2.3 §8.3.3.2.3: 0 means submessage extends to end of packet (except PAD / invalid INFO_TS)
            if submsg_id == SUBMSG_INFO_TS && (flags & 0x02) != 0 {
                pos
            } else {
                datagram.len()
            }
        } else {
            (pos + octets_to_next).min(datagram.len())
        };
        let body = &datagram[pos..body_end];
        pos = body_end;

        match submsg_id {
            SUBMSG_INFO_TS => {
                let invalidate = (flags & 0x02) != 0;
                if !invalidate && body.len() >= 8 {
                    let secs = read_i32_end(&body[0..4], le).max(0) as u64;
                    let frac = read_u32_end(&body[4..8], le) as u64;
                    let nanos = (frac.saturating_mul(1_000_000_000)) >> 32;
                    submessages.push(ParsedRtpsSubmessage::InfoTs {
                        timestamp_ns: Some(secs.saturating_mul(1_000_000_000).saturating_add(nanos)),
                    });
                } else {
                    submessages.push(ParsedRtpsSubmessage::InfoTs { timestamp_ns: None });
                }
            }
            SUBMSG_INFO_DST => {
                if body.len() >= 12 {
                    let mut dst = [0u8; 12];
                    dst.copy_from_slice(&body[0..12]);
                    submessages.push(ParsedRtpsSubmessage::InfoDst { guid_prefix: dst });
                }
            }
            SUBMSG_DATA => {
                if body.len() < 20 {
                    continue;
                }
                let _extra_flags = read_u16_end(&body[0..2], le);
                let octets_to_inline_qos = read_u16_end(&body[2..4], le) as usize;
                let mut reader_entity_id = [0u8; 4];
                reader_entity_id.copy_from_slice(&body[4..8]);
                let mut writer_entity_id = [0u8; 4];
                writer_entity_id.copy_from_slice(&body[8..12]);
                let seq_high = read_i32_end(&body[12..16], le) as i64;
                let seq_low = read_u32_end(&body[16..20], le) as i64;
                let writer_seq_num = (seq_high << 32) | seq_low;

                let has_inline_qos = (flags & 0x02) != 0;
                let has_data = (flags & 0x04) != 0 || (flags & 0x08) != 0;
                let mut cursor = (4 + octets_to_inline_qos).min(body.len());

                let mut inline_topic = None;
                let mut inline_type = None;
                if has_inline_qos && cursor < body.len() {
                    let (qos_entries, consumed) = parse_parameter_list_entries(&body[cursor..], le);
                    for (pid, val) in qos_entries {
                        if pid == PID_TOPIC_NAME {
                            inline_topic = parse_pl_cdr_string(&val, le);
                        } else if pid == PID_TYPE_NAME {
                            inline_type = parse_pl_cdr_string(&val, le);
                        }
                    }
                    cursor = (cursor + consumed).min(body.len());
                }

                let payload = if has_data && cursor < body.len() {
                    body[cursor..].to_vec()
                } else {
                    Vec::new()
                };

                submessages.push(ParsedRtpsSubmessage::Data {
                    little_endian: le,
                    reader_entity_id,
                    writer_entity_id,
                    writer_seq_num,
                    inline_topic,
                    inline_type,
                    payload,
                });
            }
            SUBMSG_DATA_FRAG => {
                if let Ok(frag) = parse_data_frag_body(flags, body) {
                    submessages.push(ParsedRtpsSubmessage::DataFrag(frag));
                }
            }
            SUBMSG_HEARTBEAT => {
                if let Ok(hb) = parse_heartbeat_body(flags, body) {
                    submessages.push(ParsedRtpsSubmessage::Heartbeat(hb));
                }
            }
            _ => {}
        }
    }

    Ok(ParsedRtpsPacket {
        header,
        submessages,
    })
}

fn append_pl_entry(out: &mut Vec<u8>, pid: u16, value: &[u8]) {
    let padded_len = (value.len() + 3) & !3;
    out.extend_from_slice(&pid.to_le_bytes());
    out.extend_from_slice(&(padded_len as u16).to_le_bytes());
    out.extend_from_slice(value);
    for _ in value.len()..padded_len {
        out.push(0);
    }
}

fn encode_pl_cdr_string(s: &str) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 + s.len() + 1);
    out.extend_from_slice(&((s.len() + 1) as u32).to_le_bytes());
    out.extend_from_slice(s.as_bytes());
    out.push(0);
    out
}

fn append_pl_sentinel(out: &mut Vec<u8>) {
    out.extend_from_slice(&PID_SENTINEL.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
}

fn append_rtps_submsg(out: &mut Vec<u8>, submsg_id: u8, flags: u8, body: &[u8]) {
    let padded_len = (body.len() + 3) & !3;
    out.push(submsg_id);
    out.push(flags);
    out.extend_from_slice(&(padded_len as u16).to_le_bytes());
    out.extend_from_slice(body);
    for _ in body.len()..padded_len {
        out.push(0);
    }
}

fn build_data_submsg_body(
    reader_entity_id: [u8; 4],
    writer_entity_id: [u8; 4],
    seq_num: i64,
    inline_qos: Option<&[u8]>,
    serialized_payload: &[u8],
) -> Vec<u8> {
    let mut body = Vec::with_capacity(
        20 + inline_qos.map_or(0, <[u8]>::len) + serialized_payload.len(),
    );
    body.extend_from_slice(&0u16.to_le_bytes()); // extraFlags
    body.extend_from_slice(&16u16.to_le_bytes()); // octetsToInlineQos (4 + 4 + 8)
    body.extend_from_slice(&reader_entity_id);
    body.extend_from_slice(&writer_entity_id);
    body.extend_from_slice(&((seq_num >> 32) as i32).to_le_bytes());
    body.extend_from_slice(&((seq_num & 0xFFFF_FFFF) as u32).to_le_bytes());
    if let Some(qos) = inline_qos {
        body.extend_from_slice(qos);
    }
    body.extend_from_slice(serialized_payload);
    body
}

/// Crafts a 100% spec-compliant OMG RTPS 2.3 UDP datagram containing:
/// 1. `INFO_TS` submessage with current timestamp
/// 2. SPDP participant announcement `DATA(p)` (`writerEntityId = [0x00, 0x01, 0x00, 0xC2]`)
/// 3. SEDP publication announcement `DATA(w)` (`topic = "/robot/custom_imu_diag"`, `type = "robostudio_msgs/msg/ImuDiag"`)
/// 4. User `DATA` submessage carrying a real CDR-encoded `robostudio_msgs/msg/ImuDiag` payload
pub fn build_demo_rtps_packet(seq_counter: u32) -> Result<Vec<u8>, String> {
    let mut pkt = Vec::with_capacity(512);
    let guid_prefix: [u8; 12] = [
        0x01, 0xFF, 0x52, 0x53, 0x20, 0x26, 0x04, 0x00, 0xAA, 0xBB, 0xCC, 0x01,
    ];

    // 20-byte OMG RTPS 2.3 Header
    pkt.extend_from_slice(&RTPS_MAGIC);
    pkt.extend_from_slice(&[2u8, 3u8]); // RTPS 2.3
    pkt.extend_from_slice(&[0x01, 0xFF]); // RoboStudio RTPS vendor ID
    pkt.extend_from_slice(&guid_prefix);

    // 1. INFO_TS (0x09)
    let ts = now_ns();
    let secs = (ts / 1_000_000_000) as i32;
    let nsec = (ts % 1_000_000_000) as u32;
    let frac = (((nsec as u64) << 32) / 1_000_000_000) as u32;
    let mut ts_body = Vec::with_capacity(8);
    ts_body.extend_from_slice(&secs.to_le_bytes());
    ts_body.extend_from_slice(&frac.to_le_bytes());
    append_rtps_submsg(&mut pkt, SUBMSG_INFO_TS, 0x01, &ts_body);

    // 2. SPDP DATA(p)
    let mut spdp_pl = vec![0x00, 0x03, 0x00, 0x00]; // PL_CDR_LE encapsulation
    append_pl_entry(&mut spdp_pl, PID_PROTOCOL_VERSION, &[2, 3, 0, 0]);
    append_pl_entry(&mut spdp_pl, PID_VENDORID, &[0x01, 0xFF, 0, 0]);
    let mut part_guid = [0u8; 16];
    part_guid[..12].copy_from_slice(&guid_prefix);
    part_guid[12..16].copy_from_slice(&[0x00, 0x00, 0x01, 0xC1]);
    append_pl_entry(&mut spdp_pl, PID_PARTICIPANT_GUID, &part_guid);
    append_pl_sentinel(&mut spdp_pl);
    let spdp_body = build_data_submsg_body(
        ENTITYID_SPDP_BUILTIN_PARTICIPANT_READER,
        ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER,
        1,
        None,
        &spdp_pl,
    );
    // flags: bit0=LE (0x01), bit2=D (0x04)
    append_rtps_submsg(&mut pkt, SUBMSG_DATA, 0x05, &spdp_body);

    // 3. SEDP DATA(w) announcing `/robot/custom_imu_diag` (`robostudio_msgs/msg/ImuDiag`)
    let mut sedp_pl = vec![0x00, 0x03, 0x00, 0x00]; // PL_CDR_LE encapsulation
    append_pl_entry(
        &mut sedp_pl,
        PID_TOPIC_NAME,
        &encode_pl_cdr_string(DEMO_TOPIC_NAME),
    );
    append_pl_entry(
        &mut sedp_pl,
        PID_TYPE_NAME,
        &encode_pl_cdr_string(DEMO_TYPE_NAME),
    );
    let mut ep_guid = [0u8; 16];
    ep_guid[..12].copy_from_slice(&guid_prefix);
    ep_guid[12..16].copy_from_slice(&ENTITYID_DEMO_USER_WRITER);
    append_pl_entry(&mut sedp_pl, PID_ENDPOINT_GUID, &ep_guid);
    append_pl_sentinel(&mut sedp_pl);
    let sedp_body = build_data_submsg_body(
        ENTITYID_SEDP_BUILTIN_PUBLICATIONS_READER,
        ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER,
        1,
        None,
        &sedp_pl,
    );
    append_rtps_submsg(&mut pkt, SUBMSG_DATA, 0x05, &sedp_body);

    // 4. User DATA submessage carrying real CDR-encoded `robostudio_msgs/msg/ImuDiag`
    let reg = parse_ros2_msg_schema(DEMO_TYPE_NAME, DEMO_IMU_DIAG_SCHEMA)?;
    let phase = (seq_counter as f64) * 0.35;
    let sample_val = json!({
        "header": {
            "stamp": { "sec": secs, "nanosec": nsec },
            "frame_id": "imu_link"
        },
        "accel_x": (0.12 + 0.08 * phase.sin() * 1000.0).round() / 1000.0,
        "accel_y": (-0.04 + 0.05 * phase.cos() * 1000.0).round() / 1000.0,
        "accel_z": 9.81,
        "gyro_z": 0.145 * phase.sin(),
        "temp_c": 38.5,
        "seq_counter": seq_counter,
        "status": "NOMINAL_RTPS_LOOPBACK"
    });
    let user_cdr = encode_cdr_dynamic(&reg, DEMO_TYPE_NAME, &sample_val)?;

    let mut inline_qos = Vec::new();
    append_pl_entry(
        &mut inline_qos,
        PID_TOPIC_NAME,
        &encode_pl_cdr_string(DEMO_TOPIC_NAME),
    );
    append_pl_entry(
        &mut inline_qos,
        PID_TYPE_NAME,
        &encode_pl_cdr_string(DEMO_TYPE_NAME),
    );
    append_pl_sentinel(&mut inline_qos);

    let user_body = build_data_submsg_body(
        ENTITYID_UNKNOWN,
        ENTITYID_DEMO_USER_WRITER,
        seq_counter as i64,
        Some(&inline_qos),
        &user_cdr,
    );
    // flags: bit0=LE (0x01), bit1=Q (0x02), bit2=D (0x04) => 0x07
    append_rtps_submsg(&mut pkt, SUBMSG_DATA, 0x07, &user_body);

    Ok(pkt)
}

struct DdsState {
    enabled: bool,
    domain_id: u16,
    bind_addr: Option<SocketAddr>,
    multicast_active: bool,
    packets_received: u64,
    cdr_decoded: u64,
    frags_received: u64,
    frags_reassembled: u64,
    heartbeats_received: u64,
    demo_seq: u32,
    participants: BTreeMap<String, DdsParticipantInfo>,
    topics: BTreeMap<String, DdsTopicInfo>,
    /// Maps `(guid_prefix, writer_entity_id)` -> `(topic, type_name)`
    writer_map: HashMap<([u8; 12], [u8; 4]), (String, String)>,
    schemas: HashMap<String, SchemaRegistry>,
    frag_reassembler: FragReassembler,
    last_decoded: Option<DdsDecodedSample>,
}

impl DdsState {
    fn new(domain_id: u16, enabled: bool) -> Self {
        let mut schemas = HashMap::new();
        if let Ok(reg) = parse_ros2_msg_schema(DEMO_TYPE_NAME, DEMO_IMU_DIAG_SCHEMA) {
            schemas.insert(canonicalize_type_name(DEMO_TYPE_NAME), reg);
        }
        Self {
            enabled,
            domain_id,
            bind_addr: None,
            multicast_active: false,
            packets_received: 0,
            cdr_decoded: 0,
            frags_received: 0,
            frags_reassembled: 0,
            heartbeats_received: 0,
            demo_seq: 0,
            participants: BTreeMap::new(),
            topics: BTreeMap::new(),
            writer_map: HashMap::new(),
            schemas,
            frag_reassembler: FragReassembler::default(),
            last_decoded: None,
        }
    }

    fn snapshot(&self) -> DdsDiscoverySnapshot {
        DdsDiscoverySnapshot {
            enabled: self.enabled,
            domain_id: self.domain_id,
            multicast_group: DDS_MULTICAST_ADDR.to_string(),
            multicast_port: rtps_spdp_multicast_port(self.domain_id),
            bind_addr: self
                .bind_addr
                .map(|a| a.to_string())
                .unwrap_or_else(|| "unbound".to_string()),
            multicast_active: self.multicast_active,
            packets_received: self.packets_received,
            cdr_decoded: self.cdr_decoded,
            frags_received: self.frags_received,
            frags_reassembled: self.frags_reassembled,
            heartbeats_received: self.heartbeats_received,
            participants: self.participants.values().cloned().collect(),
            topics: self.topics.values().cloned().collect(),
            last_decoded: self.last_decoded.clone(),
        }
    }

    fn ingest_packet(&mut self, datagram: &[u8], src: SocketAddr) {
        let Ok(pkt) = parse_rtps_packet(datagram) else {
            return;
        };
        self.packets_received += 1;
        let mut cur_ts = now_ns();
        let guid_hex = hex_encode(&pkt.header.guid_prefix);

        for sub in pkt.submessages {
            match sub {
                ParsedRtpsSubmessage::InfoTs { timestamp_ns } => {
                    if let Some(ts) = timestamp_ns {
                        cur_ts = ts;
                    }
                }
                ParsedRtpsSubmessage::InfoDst { .. } => {}
                ParsedRtpsSubmessage::Data {
                    writer_entity_id,
                    writer_seq_num,
                    inline_topic,
                    inline_type,
                    payload,
                    ..
                } => {
                    if writer_entity_id == ENTITYID_SPDP_BUILTIN_PARTICIPANT_WRITER {
                        let entry = self
                            .participants
                            .entry(guid_hex.clone())
                            .or_insert_with(|| DdsParticipantInfo {
                                guid_prefix: guid_hex.clone(),
                                vendor_id: pkt.header.vendor_id,
                                vendor_name: pkt.header.vendor_name.clone(),
                                protocol_version: [
                                    pkt.header.protocol_version.0,
                                    pkt.header.protocol_version.1,
                                ],
                                source_ip: src.ip().to_string(),
                                last_seen_ns: cur_ts,
                                packets_seen: 0,
                            });
                        entry.last_seen_ns = cur_ts;
                        entry.source_ip = src.ip().to_string();
                        entry.packets_seen += 1;
                    } else if writer_entity_id == ENTITYID_SEDP_BUILTIN_PUBLICATIONS_WRITER {
                        if let Ok((le, entries)) = parse_pl_cdr_payload(&payload) {
                            let mut topic = None;
                            let mut type_name = None;
                            let mut endpoint_writer_id = None;
                            for (pid, val) in entries {
                                match pid {
                                    PID_TOPIC_NAME => {
                                        topic = parse_pl_cdr_string(&val, le);
                                    }
                                    PID_TYPE_NAME => {
                                        type_name = parse_pl_cdr_string(&val, le);
                                    }
                                    PID_ENDPOINT_GUID if val.len() >= 16 => {
                                        let mut eid = [0u8; 4];
                                        eid.copy_from_slice(&val[12..16]);
                                        endpoint_writer_id = Some(eid);
                                    }
                                    _ => {}
                                }
                            }
                            if let (Some(t), Some(ty)) = (topic, type_name) {
                                let w_eid = endpoint_writer_id.unwrap_or(ENTITYID_DEMO_USER_WRITER);
                                let writer_guid =
                                    format!("{}:{}", guid_hex, hex_encode(&w_eid));
                                self.writer_map
                                    .insert((pkt.header.guid_prefix, w_eid), (t.clone(), ty.clone()));
                                let entry = self.topics.entry(t.clone()).or_insert_with(|| {
                                    DdsTopicInfo {
                                        topic: t,
                                        type_name: ty.clone(),
                                        writer_guid: writer_guid.clone(),
                                        vendor_name: pkt.header.vendor_name.clone(),
                                        last_seen_ns: cur_ts,
                                        samples_seen: 0,
                                    }
                                });
                                entry.type_name = ty;
                                entry.writer_guid = writer_guid;
                                entry.last_seen_ns = cur_ts;
                            }
                        }
                    } else if !payload.is_empty() {
                        self.handle_user_sample(
                            pkt.header.guid_prefix,
                            &guid_hex,
                            &pkt.header.vendor_name,
                            writer_entity_id,
                            writer_seq_num,
                            cur_ts,
                            inline_topic,
                            inline_type,
                            &payload,
                        );
                    }
                }
                ParsedRtpsSubmessage::DataFrag(frag) => {
                    self.frags_received += 1;
                    if let Ok(Some(sample)) = self
                        .frag_reassembler
                        .push_fragment_with_meta(pkt.header.guid_prefix, &frag)
                    {
                        self.frags_reassembled += 1;
                        self.handle_user_sample(
                            pkt.header.guid_prefix,
                            &guid_hex,
                            &pkt.header.vendor_name,
                            frag.writer_entity_id,
                            frag.writer_seq_num,
                            cur_ts,
                            sample.inline_topic,
                            sample.inline_type,
                            &sample.data,
                        );
                    }
                }
                ParsedRtpsSubmessage::Heartbeat(_hb) => {
                    self.heartbeats_received += 1;
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn handle_user_sample(
        &mut self,
        guid_prefix: [u8; 12],
        guid_hex: &str,
        vendor_name: &str,
        writer_entity_id: [u8; 4],
        writer_seq_num: i64,
        cur_ts: u64,
        inline_topic: Option<String>,
        inline_type: Option<String>,
        payload: &[u8],
    ) {
        let mapped = self.writer_map.get(&(guid_prefix, writer_entity_id)).cloned();
        let topic = inline_topic
            .or_else(|| mapped.as_ref().map(|(t, _)| t.clone()))
            .unwrap_or_else(|| format!("/dds/writer_{}", hex_encode(&writer_entity_id)));
        let type_name = inline_type
            .or_else(|| mapped.as_ref().map(|(_, ty)| ty.clone()))
            .unwrap_or_else(|| "unknown".to_string());

        if let Some(decoded) = self.decode_user_cdr(&type_name, payload) {
            let prefix = topic.trim_start_matches('/').replace('/', ".");
            let numeric_series = extract_numeric_series(&prefix, &decoded);
            self.cdr_decoded += 1;
            let writer_guid = format!("{guid_hex}:{}", hex_encode(&writer_entity_id));
            let tinfo = self
                .topics
                .entry(topic.clone())
                .or_insert_with(|| DdsTopicInfo {
                    topic: topic.clone(),
                    type_name: type_name.clone(),
                    writer_guid,
                    vendor_name: vendor_name.to_string(),
                    last_seen_ns: cur_ts,
                    samples_seen: 0,
                });
            tinfo.samples_seen += 1;
            tinfo.last_seen_ns = cur_ts;
            self.last_decoded = Some(DdsDecodedSample {
                topic,
                type_name,
                timestamp_ns: cur_ts,
                writer_seq: writer_seq_num,
                payload: decoded,
                numeric_series,
            });
        }
    }

    fn decode_user_cdr(&self, type_name: &str, payload: &[u8]) -> Option<Value> {
        let canon = canonicalize_type_name(type_name);
        // 1. Dynamic registered schema (highest priority for custom messages)
        if let Some(reg) = self.schemas.get(&canon) {
            if let Ok(val) = decode_cdr_dynamic(reg, &canon, payload) {
                return Some(val);
            }
        }
        // 2. Standard ROS 2 fast-path decoders from rs_core::cdr
        match canon.as_str() {
            "sensor_msgs/msg/PointCloud2" => decode_pointcloud2_cdr(payload)
                .ok()
                .map(|pts| json!({ "point_count": pts.len() })),
            "sensor_msgs/msg/LaserScan" => decode_laserscan_cdr(payload)
                .ok()
                .map(|pts| json!({ "ray_count": pts.len() })),
            "tf2_msgs/msg/TFMessage" => decode_tf_message_cdr(payload)
                .ok()
                .and_then(|tf| serde_json::to_value(tf).ok()),
            "nav_msgs/msg/Odometry" => {
                decode_odometry_cdr(payload)
                    .ok()
                    .map(|(x, y, z, yaw, vx, vy, wz)| {
                        json!({ "x": x, "y": y, "z": z, "yaw": yaw, "vx": vx, "vy": vy, "wz": wz })
                    })
            }
            "sensor_msgs/msg/JointState" => decode_joint_state_cdr(payload)
                .ok()
                .and_then(|js| serde_json::to_value(js).ok()),
            "sensor_msgs/msg/CompressedImage" => decode_compressed_image_cdr(payload)
                .ok()
                .map(|(fmt, data)| json!({ "format": fmt, "bytes": data.len() })),
            _ => None,
        }
    }
}

struct ListenerHandle {
    stop: Arc<AtomicBool>,
    join: JoinHandle<()>,
}

/// Thread-safe native RTPS 2.3 UDP discovery & CDR decoding service.
pub struct DdsRtpsService {
    state: Arc<Mutex<DdsState>>,
    listener: Mutex<Option<ListenerHandle>>,
}

impl DdsRtpsService {
    pub fn new(domain_id: u16, enabled: bool) -> Self {
        let svc = Self {
            state: Arc::new(Mutex::new(DdsState::new(domain_id, enabled))),
            listener: Mutex::new(None),
        };
        if enabled {
            svc.start_listener(domain_id);
        }
        svc
    }

    fn stop_listener(&self) {
        if let Some(handle) = self.listener.lock().unwrap().take() {
            handle.stop.store(true, Ordering::SeqCst);
            let _ = handle.join.join();
        }
        let mut st = self.state.lock().unwrap();
        st.bind_addr = None;
        st.multicast_active = false;
    }

    fn bind_rtps_socket(domain_id: u16) -> Option<(UdpSocket, SocketAddr, bool)> {
        let port = rtps_spdp_multicast_port(domain_id);
        if let Ok(s2) = socket2::Socket::new(
            socket2::Domain::IPV4,
            socket2::Type::DGRAM,
            Some(socket2::Protocol::UDP),
        ) {
            // OMG RTPS SPDP multicast discovery requires SO_REUSEADDR (+ SO_REUSEPORT on Unix)
            // so RoboStudio coexists peacefully with local FastDDS & CycloneDDS ROS 2 nodes.
            let _ = s2.set_reuse_address(true);
            #[cfg(all(unix, not(target_os = "solaris"), not(target_os = "illumos")))]
            {
                let _ = s2.set_reuse_port(true);
            }
            let bind_sa: SocketAddr = (Ipv4Addr::UNSPECIFIED, port).into();
            if s2.bind(&bind_sa.into()).is_ok() {
                let sock: UdpSocket = s2.into();
                let _ = sock.set_multicast_loop_v4(true);
                if sock
                    .join_multicast_v4(&DDS_MULTICAST_ADDR, &Ipv4Addr::UNSPECIFIED)
                    .is_ok()
                {
                    if let Ok(addr) = sock.local_addr() {
                        return Some((sock, addr, true));
                    }
                }
            }
        }
        // Graceful fallback to ephemeral unicast loopback socket (never crashes!)
        if let Ok(sock) = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0)) {
            if let Ok(addr) = sock.local_addr() {
                return Some((sock, addr, false));
            }
        }
        None
    }

    fn start_listener(&self, domain_id: u16) {
        self.stop_listener();
        let Some((socket, bind_addr, multicast_active)) = Self::bind_rtps_socket(domain_id) else {
            return;
        };
        let _ = socket.set_read_timeout(Some(Duration::from_millis(40)));
        {
            let mut st = self.state.lock().unwrap();
            st.enabled = true;
            st.domain_id = domain_id;
            st.bind_addr = Some(bind_addr);
            st.multicast_active = multicast_active;
        }

        let stop = Arc::new(AtomicBool::new(false));
        let stop_bg = Arc::clone(&stop);
        let state_bg = Arc::clone(&self.state);
        if let Ok(join) = thread::Builder::new()
            .name(format!("rs-dds-rtps-d{domain_id}"))
            .spawn(move || {
                let mut buf = [0u8; 65536];
                while !stop_bg.load(Ordering::Acquire) {
                    match socket.recv_from(&mut buf) {
                        Ok((n, src)) if n >= 20 => {
                            let mut st = state_bg.lock().unwrap();
                            st.ingest_packet(&buf[..n], src);
                        }
                        Ok(_) => {}
                        Err(e)
                            if matches!(
                                e.kind(),
                                std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                            ) => {}
                        Err(_) => {
                            thread::sleep(Duration::from_millis(10));
                        }
                    }
                }
            })
        {
            *self.listener.lock().unwrap() = Some(ListenerHandle { stop, join });
        }
    }

    pub fn status(&self) -> DdsDiscoverySnapshot {
        self.state.lock().unwrap().snapshot()
    }

    pub fn configure(&self, domain_id: u16, enabled: bool) -> DdsDiscoverySnapshot {
        self.stop_listener();
        {
            let mut st = self.state.lock().unwrap();
            st.domain_id = domain_id;
            st.enabled = enabled;
        }
        if enabled {
            self.start_listener(domain_id);
        }
        self.status()
    }

    pub fn register_schema(&self, root_type: &str, schema_text: &str) -> Result<(), String> {
        let reg = parse_ros2_msg_schema(root_type, schema_text)?;
        let mut st = self.state.lock().unwrap();
        st.schemas.insert(canonicalize_type_name(root_type), reg);
        Ok(())
    }

    /// Crafts a spec-compliant OMG RTPS 2.3 UDP datagram (SPDP + SEDP + user CDR DATA)
    /// and transmits it over real loopback UDP to the listener's bound port.
    pub fn inject_demo_packet(&self) -> Result<DdsDiscoverySnapshot, String> {
        let (target_addr, prev_packets, seq) = {
            let mut st = self.state.lock().unwrap();
            if !st.enabled {
                return Err("DDS RTPS listener is disabled; enable it first".to_string());
            }
            let bind = st
                .bind_addr
                .ok_or_else(|| "DDS RTPS listener socket is not bound".to_string())?;
            st.demo_seq = st.demo_seq.wrapping_add(1);
            let target = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), bind.port());
            (target, st.packets_received, st.demo_seq)
        };

        let datagram = build_demo_rtps_packet(seq)?;
        let sender = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
            .map_err(|e| format!("bind loopback UDP sender: {e}"))?;
        sender
            .send_to(&datagram, target_addr)
            .map_err(|e| format!("send RTPS datagram to {target_addr}: {e}"))?;

        for _ in 0..80 {
            let snap = self.status();
            if snap.packets_received > prev_packets {
                return Ok(snap);
            }
            thread::sleep(Duration::from_millis(5));
        }

        Err(format!(
            "RTPS listener on {target_addr} did not receive injected UDP packet within timeout"
        ))
    }

    /// Builds a real >80 KB `sensor_msgs/msg/PointCloud2` CDR payload (5,200 3D points),
    /// fragments it into 11 OMG RTPS 2.3 `DATA_FRAG (0x16)` UDP datagrams + 1 `HEARTBEAT (0x07)`,
    /// sends them out-of-order over loopback UDP, reassembles & decodes via `FragReassembler` + `cdr.rs`.
    pub fn inject_frag_demo(&self) -> Result<DdsDiscoverySnapshot, String> {
        let (target_addr, prev_reassembled, prev_hb, seq) = {
            let mut st = self.state.lock().unwrap();
            if !st.enabled {
                return Err("DDS RTPS listener is disabled; enable it first".to_string());
            }
            let bind = st
                .bind_addr
                .ok_or_else(|| "DDS RTPS listener socket is not bound".to_string())?;
            st.demo_seq = st.demo_seq.wrapping_add(1);
            let target = SocketAddr::new(IpAddr::V4(Ipv4Addr::LOCALHOST), bind.port());
            (
                target,
                st.frags_reassembled,
                st.heartbeats_received,
                st.demo_seq,
            )
        };

        let ts = now_ns();
        let secs = (ts / 1_000_000_000) as i32;
        let nsec = (ts % 1_000_000_000) as u32;
        let points: Vec<[f32; 4]> = (0..5200usize)
            .map(|i| {
                let a = (i as f32) * 0.015;
                let r = 3.0 + (i % 40) as f32 * 0.25;
                [r * a.cos(), r * a.sin(), ((i % 16) as f32) * 0.12 - 0.5, 0.75]
            })
            .collect();
        let cdr_payload = encode_pointcloud2_cdr("lidar_link", secs, nsec, &points);

        let guid_prefix: [u8; 12] = [
            0x01, 0xFF, 0x52, 0x53, 0x46, 0x52, 0x41, 0x47, 0x00, 0x00, 0x00, 0x02,
        ];
        let frag_writer: [u8; 4] = [0x00, 0x00, 0x02, 0x02];
        let packets = build_data_frag_rtps_packets(
            guid_prefix,
            [0x01, 0xFF],
            ENTITYID_UNKNOWN,
            frag_writer,
            seq as i64,
            Some("/livox/lidar_frag"),
            Some("sensor_msgs/msg/PointCloud2"),
            &cdr_payload,
            8192,
        );

        let mut hb_pkt = Vec::with_capacity(52);
        hb_pkt.extend_from_slice(&RTPS_MAGIC);
        hb_pkt.extend_from_slice(&[2u8, 3u8, 0x01, 0xFF]);
        hb_pkt.extend_from_slice(&guid_prefix);
        hb_pkt.extend_from_slice(&build_heartbeat_submessage(
            ENTITYID_UNKNOWN,
            frag_writer,
            1,
            seq as i64,
            seq as i32,
            true,
        ));

        let sender = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))
            .map_err(|e| format!("bind loopback UDP sender: {e}"))?;
        // Send fragments intentionally out-of-order (odds first, then evens reversed)
        let mut order: Vec<usize> = (0..packets.len()).filter(|i| i % 2 == 1).collect();
        let mut evens: Vec<usize> = (0..packets.len()).filter(|i| i % 2 == 0).collect();
        evens.reverse();
        order.extend(evens);
        for idx in order {
            sender
                .send_to(&packets[idx], target_addr)
                .map_err(|e| format!("send DATA_FRAG #{idx} to {target_addr}: {e}"))?;
        }
        sender
            .send_to(&hb_pkt, target_addr)
            .map_err(|e| format!("send HEARTBEAT to {target_addr}: {e}"))?;

        for _ in 0..100 {
            let snap = self.status();
            if snap.frags_reassembled > prev_reassembled && snap.heartbeats_received > prev_hb {
                return Ok(snap);
            }
            thread::sleep(Duration::from_millis(5));
        }

        Err(format!(
            "RTPS listener on {target_addr} did not complete DATA_FRAG reassembly within timeout"
        ))
    }

    pub fn shutdown(&self) {
        self.stop_listener();
    }
}

impl Drop for DdsRtpsService {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_all_known_omg_rtps_vendor_ids() {
        assert_eq!(vendor_name_from_id([0x01, 0x0F]), "eProsima FastDDS");
        assert_eq!(vendor_name_from_id([0x01, 0x10]), "Eclipse CycloneDDS");
        assert_eq!(vendor_name_from_id([0x01, 0x01]), "RTI Connext");
        assert_eq!(vendor_name_from_id([0x01, 0x02]), "ADLink OpenSplice");
        assert_eq!(vendor_name_from_id([0x01, 0x12]), "GurumDDS");
        assert_eq!(vendor_name_from_id([0x01, 0xFF]), "RoboStudio RTPS");
    }

    #[test]
    fn parses_demo_rtps_packet_and_discovers_over_real_loopback_udp() {
        let pkt = build_demo_rtps_packet(7).expect("build demo packet");
        let parsed = parse_rtps_packet(&pkt).expect("parse rtps packet");
        assert_eq!(parsed.header.protocol_version, (2, 3));
        assert_eq!(parsed.header.vendor_name, "RoboStudio RTPS");
        assert_eq!(parsed.submessages.len(), 4);

        // Use high domain ID to avoid colliding with any local ROS 2 daemon while testing multicast/fallback
        let svc = DdsRtpsService::new(42, true);
        let init = svc.status();
        assert!(init.enabled);
        assert_eq!(init.domain_id, 42);
        assert_eq!(init.multicast_port, 7400 + 250 * 42);
        assert_ne!(init.bind_addr, "unbound");

        let after = svc.inject_demo_packet().expect("inject demo UDP packet");
        assert!(after.packets_received >= 1);
        assert!(after.cdr_decoded >= 1);
        assert_eq!(after.participants.len(), 1);
        assert_eq!(after.participants[0].vendor_name, "RoboStudio RTPS");
        assert!(after
            .topics
            .iter()
            .any(|t| t.topic == DEMO_TOPIC_NAME && t.type_name == DEMO_TYPE_NAME));
        let last = after.last_decoded.expect("last decoded CDR sample");
        assert_eq!(last.topic, DEMO_TOPIC_NAME);
        assert_eq!(last.payload["seq_counter"], 1);
        assert_eq!(last.payload["status"], "NOMINAL_RTPS_LOOPBACK");
        assert!(last
            .numeric_series
            .iter()
            .any(|(k, v)| k.ends_with(".accel_z") && (*v - 9.81).abs() < 1e-6));

        let frag_snap = svc.inject_frag_demo().expect("inject fragmented PointCloud2 demo");
        assert!(frag_snap.frags_received >= 11);
        assert_eq!(frag_snap.frags_reassembled, 1);
        assert!(frag_snap.heartbeats_received >= 1);
        let pc_last = frag_snap.last_decoded.expect("reassembled PointCloud2 sample");
        assert_eq!(pc_last.topic, "/livox/lidar_frag");
        assert_eq!(pc_last.type_name, "sensor_msgs/msg/PointCloud2");
        assert_eq!(pc_last.payload["point_count"], 5200);

        svc.shutdown();
    }
}
