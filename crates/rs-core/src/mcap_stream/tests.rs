use std::collections::BTreeMap;
use std::fs;

use super::*;
use crate::mcap_reader::{OP_CHUNK, OP_DATA_END, OP_HEADER};
use crate::mcap_writer::{
    crc32_ieee, encode_channel_record, encode_message_record, encode_schema_record,
};

fn encode_zstd_raw_frame(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(input.len() + 16);
    out.extend_from_slice(&[0x28, 0xB5, 0x2F, 0xFD, 0x00, 0x00]);
    let mut offset = 0usize;
    loop {
        let block_len = input.len().saturating_sub(offset).min(64 * 1024);
        let is_last = offset + block_len >= input.len();
        let header: u32 = ((block_len as u32) << 3) | u32::from(is_last);
        out.extend_from_slice(&header.to_le_bytes()[..3]);
        out.extend_from_slice(&input[offset..offset + block_len]);
        offset += block_len;
        if is_last {
            break;
        }
    }
    out
}

fn build_chunked_zstd_mcap(num_chunks: usize, include_summary_index: bool) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&MCAP_MAGIC);
    let mut hdr = Vec::new();
    for s in ["ros2", "mcap-stream-test"] {
        hdr.extend_from_slice(&(s.len() as u32).to_le_bytes());
        hdr.extend_from_slice(s.as_bytes());
    }
    out.push(OP_HEADER);
    out.extend_from_slice(&(hdr.len() as u64).to_le_bytes());
    out.extend_from_slice(&hdr);

    let schema_rec = encode_schema_record(1, "std_msgs/msg/String", "jsonschema", b"{}");
    let chan_rec = encode_channel_record(1, 1, "/telemetry/state", "json", &BTreeMap::new());
    out.extend_from_slice(&schema_rec);
    out.extend_from_slice(&chan_rec);

    let mut chunk_indices = Vec::new();
    for c in 0..num_chunks {
        let base_ns = (c as u64 + 1) * 1_000_000_000;
        let mut inner = Vec::new();
        for m in 0..4u64 {
            let ts = base_ns + m * 100_000_000;
            let body = format!(r#"{{"chunk":{c},"msg":{m}}}"#);
            inner.extend_from_slice(&encode_message_record(
                1,
                (c * 4 + m as usize) as u32,
                ts,
                ts,
                body.as_bytes(),
            ));
        }
        let zstd_payload = encode_zstd_raw_frame(&inner);
        let mut chunk_payload = Vec::new();
        chunk_payload.extend_from_slice(&base_ns.to_le_bytes());
        chunk_payload.extend_from_slice(&(base_ns + 300_000_000).to_le_bytes());
        chunk_payload.extend_from_slice(&(inner.len() as u64).to_le_bytes());
        chunk_payload.extend_from_slice(&crc32_ieee(&inner).to_le_bytes());
        chunk_payload.extend_from_slice(&4u32.to_le_bytes());
        chunk_payload.extend_from_slice(b"zstd");
        chunk_payload.extend_from_slice(&(zstd_payload.len() as u32).to_le_bytes());
        chunk_payload.extend_from_slice(&zstd_payload);

        let chunk_start_offset = out.len() as u64;
        out.push(OP_CHUNK);
        out.extend_from_slice(&(chunk_payload.len() as u64).to_le_bytes());
        out.extend_from_slice(&chunk_payload);
        chunk_indices.push(ChunkIndexEntry {
            message_start_time: base_ns,
            message_end_time: base_ns + 300_000_000,
            chunk_start_offset,
            chunk_length: 9 + chunk_payload.len() as u64,
            compression: "zstd".to_string(),
            compressed_size: zstd_payload.len() as u64,
            uncompressed_size: inner.len() as u64,
        });
    }
    out.push(OP_DATA_END);
    out.extend_from_slice(&4u64.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());

    let summary_start = if include_summary_index {
        let s_start = out.len() as u64;
        out.extend_from_slice(&schema_rec);
        out.extend_from_slice(&chan_rec);
        for ci in &chunk_indices {
            out.extend_from_slice(&encode_chunk_index_record(ci));
        }
        s_start
    } else {
        0
    };
    out.push(OP_FOOTER);
    out.extend_from_slice(&20u64.to_le_bytes());
    out.extend_from_slice(&summary_start.to_le_bytes());
    out.extend_from_slice(&0u64.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&MCAP_MAGIC);
    out
}

#[test]
fn streams_12_zstd_chunks_with_bounded_lru_and_log_n_seek() {
    let path = std::env::temp_dir().join(format!("rs_stream_12_{}.mcap", std::process::id()));
    fs::write(&path, build_chunked_zstd_mcap(12, true)).expect("write temp mcap");
    let mut reader = McapStreamReader::open(&path, 3).expect("open indexed stream");
    assert!(reader.stats().indexed_via_summary);
    assert_eq!(reader.stats().total_chunks, 12);

    for c in 0..12usize {
        assert_eq!(
            reader.chunk_index_for_time((c as u64 + 1) * 1_000_000_000 + 150_000_000),
            Some(c)
        );
    }
    for c in 0..5usize {
        let msgs = reader.load_chunk(c).expect("load zstd chunk");
        assert_eq!(msgs.len(), 4);
        assert!(reader.stats().cached_chunks <= 3);
    }
    assert_eq!(reader.stats().cache_misses, 5);
    assert_eq!(reader.stats().cache_hits, 0);

    let _ = reader.load_chunk(4).expect("hot hit");
    assert_eq!(reader.stats().cache_hits, 1);
    let _ = reader.load_chunk(0).expect("cold re-read");
    assert_eq!(reader.stats().cache_misses, 6);
    assert_eq!(reader.stats().cached_chunks, 3);

    let win = reader
        .read_window(6_100_000_000, 8_200_000_000, 50)
        .expect("window");
    assert_eq!(win.len(), 10);
    let _ = fs::remove_file(&path);
}

#[test]
fn falls_back_to_header_only_scan_when_summary_index_missing() {
    let path = std::env::temp_dir().join(format!("rs_stream_fb_{}.mcap", std::process::id()));
    fs::write(&path, build_chunked_zstd_mcap(6, false)).expect("write fallback mcap");
    let mut reader = McapStreamReader::open(&path, 2).expect("open unindexed mcap");
    assert!(!reader.stats().indexed_via_summary);
    assert_eq!(reader.stats().total_chunks, 6);
    assert_eq!(reader.chunk_index_for_time(4_150_000_000), Some(3));
    assert_eq!(reader.load_chunk(3).expect("load scanned").len(), 4);
    let _ = fs::remove_file(&path);
}
