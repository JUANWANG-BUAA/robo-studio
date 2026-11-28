//! Industrial OMG RTPS 2.3 `DATA_FRAG (0x16)` reassembly + `HEARTBEAT (0x07)` / `ACKNACK (0x06)`.
//!
//! Enables zero-dependency reception of multi-datagram DDS payloads such as >64 KB
//! `sensor_msgs/msg/PointCloud2` LiDAR frames, with bounded memory and TTL eviction against DoS.

mod wire;

use std::collections::HashMap;
use std::time::{Duration, Instant};

pub use wire::{
    build_acknack_submessage, build_data_frag_rtps_packets, build_heartbeat_submessage,
    parse_data_frag_body, parse_heartbeat_body,
};

pub const SUBMSG_ACKNACK: u8 = 0x06;
pub const SUBMSG_HEARTBEAT: u8 = 0x07;
pub const SUBMSG_DATA_FRAG: u8 = 0x16;

pub const DEFAULT_MAX_ACTIVE_MESSAGES: usize = 64;
pub const DEFAULT_FRAG_TTL_SECS: u64 = 5;
pub const MAX_SINGLE_SAMPLE_BYTES: usize = 16 * 1024 * 1024;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DataFragHeader {
    pub little_endian: bool,
    pub extra_flags: u16,
    pub octets_to_inline_qos: u16,
    pub reader_entity_id: [u8; 4],
    pub writer_entity_id: [u8; 4],
    pub writer_seq_num: i64,
    pub fragment_starting_num: u32,
    pub fragments_in_submessage: u16,
    pub fragment_size: u16,
    pub sample_size: u32,
    pub inline_topic: Option<String>,
    pub inline_type: Option<String>,
    pub payload: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HeartbeatMsg {
    pub little_endian: bool,
    pub final_flag: bool,
    pub liveliness_flag: bool,
    pub reader_entity_id: [u8; 4],
    pub writer_entity_id: [u8; 4],
    pub first_sn: i64,
    pub last_sn: i64,
    pub count: i32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReassembledSample {
    pub data: Vec<u8>,
    pub inline_topic: Option<String>,
    pub inline_type: Option<String>,
}

type FragKey = ([u8; 12], [u8; 4], i64);

struct PartialSample {
    buffer: Vec<u8>,
    fragment_size: usize,
    total_fragments: usize,
    received_bitmap: Vec<u64>,
    received_count: usize,
    inline_topic: Option<String>,
    inline_type: Option<String>,
    last_updated: Instant,
}

/// Bounded OMG RTPS 2.3 `DATA_FRAG` reassembly table with TTL and max-sample-size guards.
pub struct FragReassembler {
    entries: HashMap<FragKey, PartialSample>,
    max_active: usize,
    ttl: Duration,
    max_sample_bytes: usize,
}

impl Default for FragReassembler {
    fn default() -> Self {
        Self::new(
            DEFAULT_MAX_ACTIVE_MESSAGES,
            Duration::from_secs(DEFAULT_FRAG_TTL_SECS),
            MAX_SINGLE_SAMPLE_BYTES,
        )
    }
}

impl FragReassembler {
    pub fn new(max_active: usize, ttl: Duration, max_sample_bytes: usize) -> Self {
        Self {
            entries: HashMap::new(),
            max_active: max_active.max(1),
            ttl,
            max_sample_bytes,
        }
    }

    pub fn active_count(&self) -> usize {
        self.entries.len()
    }

    /// Inserts a parsed `DATA_FRAG` submessage and returns `Some(Vec<u8>)` once all fragments arrive.
    pub fn push_fragment(
        &mut self,
        guid_prefix: [u8; 12],
        frag: &DataFragHeader,
    ) -> Result<Option<Vec<u8>>, String> {
        Ok(self
            .push_fragment_with_meta(guid_prefix, frag)?
            .map(|s| s.data))
    }

    /// Inserts a parsed `DATA_FRAG` submessage and returns the reassembled payload plus inline QoS metadata.
    pub fn push_fragment_with_meta(
        &mut self,
        guid_prefix: [u8; 12],
        frag: &DataFragHeader,
    ) -> Result<Option<ReassembledSample>, String> {
        let sample_size = frag.sample_size as usize;
        let frag_size = frag.fragment_size as usize;
        if sample_size == 0 || sample_size > self.max_sample_bytes {
            return Err(format!(
                "DATA_FRAG sample_size {sample_size} outside 1..={}",
                self.max_sample_bytes
            ));
        }
        if frag_size == 0 || frag.fragment_starting_num == 0 || frag.fragments_in_submessage == 0 {
            return Err("invalid DATA_FRAG geometry (zero size/start/count)".to_string());
        }

        let total_fragments = sample_size.div_ceil(frag_size);
        let now = Instant::now();
        self.evict_expired(now);

        let key: FragKey = (guid_prefix, frag.writer_entity_id, frag.writer_seq_num);
        if !self.entries.contains_key(&key) {
            if self.entries.len() >= self.max_active {
                if let Some((&oldest_key, _)) =
                    self.entries.iter().min_by_key(|(_, e)| e.last_updated)
                {
                    self.entries.remove(&oldest_key);
                }
            }
            self.entries.insert(
                key,
                PartialSample {
                    buffer: vec![0u8; sample_size],
                    fragment_size: frag_size,
                    total_fragments,
                    received_bitmap: vec![0u64; total_fragments.div_ceil(64)],
                    received_count: 0,
                    inline_topic: frag.inline_topic.clone(),
                    inline_type: frag.inline_type.clone(),
                    last_updated: now,
                },
            );
        }

        let entry = self.entries.get_mut(&key).unwrap();
        if entry.buffer.len() != sample_size || entry.fragment_size != frag_size {
            return Err("conflicting DATA_FRAG sampleSize/fragmentSize for active sequence".to_string());
        }
        entry.last_updated = now;
        if entry.inline_topic.is_none() && frag.inline_topic.is_some() {
            entry.inline_topic = frag.inline_topic.clone();
        }
        if entry.inline_type.is_none() && frag.inline_type.is_some() {
            entry.inline_type = frag.inline_type.clone();
        }

        let mut payload_off = 0usize;
        for k in 0..(frag.fragments_in_submessage as usize) {
            let frag_idx = (frag.fragment_starting_num - 1) as usize + k;
            if frag_idx >= entry.total_fragments {
                return Err(format!(
                    "DATA_FRAG index {} out of range (total {})",
                    frag_idx + 1,
                    entry.total_fragments
                ));
            }
            let dst_start = frag_idx * frag_size;
            let dst_end = (dst_start + frag_size).min(sample_size);
            let need = dst_end - dst_start;
            if payload_off + need > frag.payload.len() {
                return Err(format!(
                    "DATA_FRAG payload truncated: need {need} bytes at offset {payload_off}, len {}",
                    frag.payload.len()
                ));
            }
            entry.buffer[dst_start..dst_end]
                .copy_from_slice(&frag.payload[payload_off..payload_off + need]);
            payload_off += need;

            let word = frag_idx / 64;
            let bit = 1u64 << (frag_idx % 64);
            if (entry.received_bitmap[word] & bit) == 0 {
                entry.received_bitmap[word] |= bit;
                entry.received_count += 1;
            }
        }

        if entry.received_count == entry.total_fragments {
            let done = self.entries.remove(&key).unwrap();
            return Ok(Some(ReassembledSample {
                data: done.buffer,
                inline_topic: done.inline_topic,
                inline_type: done.inline_type,
            }));
        }
        Ok(None)
    }

    fn evict_expired(&mut self, now: Instant) {
        let ttl = self.ttl;
        self.entries
            .retain(|_, e| now.saturating_duration_since(e.last_updated) < ttl);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reassembles_out_of_order_data_frag_and_guards_bounds() {
        let payload: Vec<u8> = (0..85_000usize).map(|i| (i % 251) as u8).collect();
        let guid = [0xAA; 12];
        let pkts = build_data_frag_rtps_packets(
            guid,
            [0x01, 0xFF],
            [0, 0, 0, 0],
            [0, 0, 1, 2],
            7,
            Some("/livox/lidar"),
            Some("sensor_msgs/msg/PointCloud2"),
            &payload,
            8192,
        );
        assert_eq!(pkts.len(), 11);

        let mut reasm = FragReassembler::default();
        let mut result = None;
        for pkt in pkts.iter().rev() {
            let frag = parse_data_frag_body(pkt[21], &pkt[24..]).expect("parse data_frag");
            result = reasm
                .push_fragment_with_meta(guid, &frag)
                .expect("push fragment");
        }
        let sample = result.expect("expected completed sample");
        assert_eq!(sample.data, payload);
        assert_eq!(sample.inline_topic.as_deref(), Some("/livox/lidar"));
        assert_eq!(reasm.active_count(), 0);

        let bad = DataFragHeader {
            little_endian: true,
            extra_flags: 0,
            octets_to_inline_qos: 28,
            reader_entity_id: [0; 4],
            writer_entity_id: [1; 4],
            writer_seq_num: 1,
            fragment_starting_num: 1,
            fragments_in_submessage: 1,
            fragment_size: 1024,
            sample_size: (MAX_SINGLE_SAMPLE_BYTES + 1) as u32,
            inline_topic: None,
            inline_type: None,
            payload: vec![0; 1024],
        };
        assert!(reasm.push_fragment(guid, &bad).is_err());
    }

    #[test]
    fn parses_heartbeat_and_builds_acknack_bitmap() {
        let hb_sub = build_heartbeat_submessage([1, 2, 3, 4], [5, 6, 7, 8], 10, 42, 3, true);
        assert_eq!(hb_sub[0], SUBMSG_HEARTBEAT);
        let hb = parse_heartbeat_body(hb_sub[1], &hb_sub[4..]).expect("parse heartbeat");
        assert!(hb.final_flag && !hb.liveliness_flag);
        assert_eq!(hb.first_sn, 10);
        assert_eq!(hb.last_sn, 42);
        assert_eq!(hb.count, 3);

        let ack = build_acknack_submessage([1, 2, 3, 4], [5, 6, 7, 8], 10, &[10, 12], 5, false);
        assert_eq!(ack[0], SUBMSG_ACKNACK);
        assert_eq!(u32::from_le_bytes(ack[20..24].try_into().unwrap()), 3);
        assert_eq!(u32::from_le_bytes(ack[24..28].try_into().unwrap()), 0xA000_0000);
        assert_eq!(i32::from_le_bytes(ack[28..32].try_into().unwrap()), 5);
    }
}
