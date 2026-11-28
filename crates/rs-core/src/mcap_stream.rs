//! Out-of-core streaming MCAP v0 disk indexer with a bounded LRU chunk cache.
//!
//! Opens multi-gigabyte `.mcap` recordings in `O(summary)` or `O(chunks)` I/O without loading the
//! file into RAM, locates chunks in `O(log N)` time via binary search over `ChunkIndex` entries,
//! and streams/decompresses (`none` / `zstd` / `lz4`) only active chunks through a bounded LRU
//! cache.

mod codec;

use std::collections::{BTreeMap, HashMap};
use std::fs::File;
use std::io::{Read, Seek, SeekFrom};
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::mcap_reader::{McapChannel, McapMessage, McapSchema, MCAP_MAGIC, OP_FOOTER};

pub use codec::encode_chunk_index_record;
use codec::{
    decode_chunk_record, parse_inner_records, parse_summary_records, scan_data_section_headers,
};

pub const OP_CHUNK_INDEX: u8 = 0x08;
pub const DEFAULT_MAX_CACHED_CHUNKS: usize = 8;

const MAX_SUMMARY_BYTES: u64 = 128 * 1024 * 1024;
pub(crate) const RAW_SPAN_COMPRESSION: &str = "__raw_span__";

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChunkIndexEntry {
    pub message_start_time: u64,
    pub message_end_time: u64,
    pub chunk_start_offset: u64,
    pub chunk_length: u64,
    pub compression: String,
    pub compressed_size: u64,
    pub uncompressed_size: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct McapStreamStats {
    pub file_path: String,
    pub file_bytes: u64,
    pub total_chunks: usize,
    pub cached_chunks: usize,
    pub max_cached_chunks: usize,
    pub cache_hits: u64,
    pub cache_misses: u64,
    pub estimated_cache_bytes: usize,
    pub total_uncompressed_bytes: u64,
    pub duration_ns: u64,
    pub start_ns: u64,
    pub end_ns: u64,
    pub indexed_via_summary: bool,
}

struct CachedChunk {
    messages: Vec<McapMessage>,
    last_used_tick: u64,
    approx_bytes: usize,
}

/// Out-of-core MCAP v0 streaming reader backed by a disk index and bounded LRU chunk cache.
pub struct McapStreamReader {
    file: File,
    path: PathBuf,
    file_bytes: u64,
    schemas: BTreeMap<u16, McapSchema>,
    channels: BTreeMap<u16, McapChannel>,
    chunks: Vec<ChunkIndexEntry>,
    prefix_max_end: Vec<u64>,
    max_cached_chunks: usize,
    cache: HashMap<usize, CachedChunk>,
    access_tick: u64,
    cache_hits: u64,
    cache_misses: u64,
    total_uncompressed_bytes: u64,
    start_ns: u64,
    end_ns: u64,
    indexed_via_summary: bool,
}

impl McapStreamReader {
    /// Opens an MCAP v0 file on disk without reading the full file into memory.
    pub fn open(path: &Path, max_cached_chunks: usize) -> Result<Self, String> {
        let mut file = File::open(path)
            .map_err(|e| format!("failed to open MCAP {}: {e}", path.display()))?;
        let file_bytes = file
            .metadata()
            .map_err(|e| format!("failed to stat MCAP {}: {e}", path.display()))?
            .len();
        if file_bytes < 45 {
            return Err(format!(
                "MCAP file {} too small ({file_bytes} bytes, need >= 45)",
                path.display()
            ));
        }

        let mut magic = [0u8; 8];
        file.seek(SeekFrom::Start(0))
            .and_then(|_| file.read_exact(&mut magic))
            .map_err(|e| format!("read leading MCAP magic: {e}"))?;
        if magic != MCAP_MAGIC {
            return Err("invalid leading MCAP v0 magic".to_string());
        }
        file.seek(SeekFrom::Start(file_bytes - 8))
            .and_then(|_| file.read_exact(&mut magic))
            .map_err(|e| format!("read trailing MCAP magic: {e}"))?;
        if magic != MCAP_MAGIC {
            return Err("invalid trailing MCAP v0 magic".to_string());
        }

        let footer_offset = file_bytes - 37;
        let mut footer_buf = [0u8; 29];
        file.seek(SeekFrom::Start(footer_offset))
            .and_then(|_| file.read_exact(&mut footer_buf))
            .map_err(|e| format!("read MCAP Footer record: {e}"))?;
        if footer_buf[0] != OP_FOOTER {
            return Err(format!(
                "expected OP_FOOTER (0x02) at offset {footer_offset}, got 0x{:02X}",
                footer_buf[0]
            ));
        }
        let footer_len = u64::from_le_bytes(footer_buf[1..9].try_into().unwrap());
        if footer_len != 20 {
            return Err(format!("invalid MCAP Footer length {footer_len} (expected 20)"));
        }
        let summary_start = u64::from_le_bytes(footer_buf[9..17].try_into().unwrap());

        let mut schemas = BTreeMap::new();
        let mut channels = BTreeMap::new();
        let mut chunks = Vec::new();
        let mut indexed_via_summary = false;

        if summary_start > 0 && summary_start < footer_offset {
            let summary_len = footer_offset - summary_start;
            if summary_len > MAX_SUMMARY_BYTES {
                return Err(format!("MCAP summary too large ({summary_len} bytes)"));
            }
            let mut summary_buf = vec![0u8; summary_len as usize];
            file.seek(SeekFrom::Start(summary_start))
                .and_then(|_| file.read_exact(&mut summary_buf))
                .map_err(|e| format!("read MCAP summary section: {e}"))?;
            parse_summary_records(&summary_buf, &mut schemas, &mut channels, &mut chunks)?;
            indexed_via_summary = !chunks.is_empty();
        }

        if chunks.is_empty() {
            let scan_end = if summary_start > 8 && summary_start < footer_offset {
                summary_start
            } else {
                footer_offset
            };
            scan_data_section_headers(&mut file, scan_end, &mut schemas, &mut channels, &mut chunks)?;
        }

        chunks.sort_by_key(|c| (c.message_start_time, c.chunk_start_offset));
        let mut prefix_max_end = Vec::with_capacity(chunks.len());
        let mut running_max = 0u64;
        let mut total_uncompressed_bytes = 0u64;
        for c in &chunks {
            running_max = running_max.max(c.message_end_time);
            prefix_max_end.push(running_max);
            total_uncompressed_bytes = total_uncompressed_bytes.saturating_add(c.uncompressed_size);
        }
        let start_ns = chunks.first().map(|c| c.message_start_time).unwrap_or(0);
        let end_ns = running_max.max(start_ns);

        Ok(Self {
            file,
            path: path.to_path_buf(),
            file_bytes,
            schemas,
            channels,
            chunks,
            prefix_max_end,
            max_cached_chunks: max_cached_chunks.max(1),
            cache: HashMap::new(),
            access_tick: 0,
            cache_hits: 0,
            cache_misses: 0,
            total_uncompressed_bytes,
            start_ns,
            end_ns,
            indexed_via_summary,
        })
    }

    pub fn chunks(&self) -> &[ChunkIndexEntry] {
        &self.chunks
    }

    pub fn schemas(&self) -> &BTreeMap<u16, McapSchema> {
        &self.schemas
    }

    pub fn channels(&self) -> &BTreeMap<u16, McapChannel> {
        &self.channels
    }

    /// `O(log N)` binary search returning the chunk index covering (or first starting after) `ts_ns`.
    pub fn chunk_index_for_time(&self, ts_ns: u64) -> Option<usize> {
        if self.chunks.is_empty() {
            return None;
        }
        let idx = self.chunks.partition_point(|c| c.message_start_time <= ts_ns);
        if idx > 0 && ts_ns <= self.chunks[idx - 1].message_end_time {
            return Some(idx - 1);
        }
        if idx < self.chunks.len() {
            return Some(idx);
        }
        if self.prefix_max_end.last().copied().unwrap_or(0) >= ts_ns {
            let pos = self.prefix_max_end.partition_point(|&mx| mx < ts_ns);
            if pos < self.chunks.len() {
                return Some(pos);
            }
        }
        None
    }

    /// Loads chunk `chunk_idx` via the bounded LRU cache, reading only `chunk_length` bytes on miss.
    pub fn load_chunk(&mut self, chunk_idx: usize) -> Result<&[McapMessage], String> {
        if chunk_idx >= self.chunks.len() {
            return Err(format!(
                "chunk index {chunk_idx} out of bounds (total {})",
                self.chunks.len()
            ));
        }
        self.access_tick = self.access_tick.wrapping_add(1);
        let tick = self.access_tick;

        if let Some(entry) = self.cache.get_mut(&chunk_idx) {
            entry.last_used_tick = tick;
            self.cache_hits += 1;
            return Ok(&self.cache[&chunk_idx].messages);
        }

        let meta = self.chunks[chunk_idx].clone();
        let mut raw = vec![0u8; meta.chunk_length as usize];
        self.file
            .seek(SeekFrom::Start(meta.chunk_start_offset))
            .and_then(|_| self.file.read_exact(&mut raw))
            .map_err(|e| format!("read chunk {chunk_idx}: {e}"))?;

        let mut messages = Vec::new();
        if meta.compression == RAW_SPAN_COMPRESSION {
            parse_inner_records(&raw, &mut self.schemas, &mut self.channels, &mut messages)?;
        } else {
            decode_chunk_record(&raw, &mut self.schemas, &mut self.channels, &mut messages)?;
        }
        for m in &mut messages {
            if m.topic.is_empty() {
                if let Some(ch) = self.channels.get(&m.channel_id) {
                    m.topic = ch.topic.clone();
                }
            }
        }
        messages.sort_by_key(|m| m.log_time_ns);

        if self.cache.len() >= self.max_cached_chunks {
            if let Some((&evict_key, _)) = self
                .cache
                .iter()
                .min_by_key(|(_, cached)| cached.last_used_tick)
            {
                self.cache.remove(&evict_key);
            }
        }

        let approx_bytes = messages
            .iter()
            .map(|m| m.data.len() + m.topic.len() + std::mem::size_of::<McapMessage>())
            .sum();
        self.cache.insert(
            chunk_idx,
            CachedChunk {
                messages,
                last_used_tick: tick,
                approx_bytes,
            },
        );
        self.cache_misses += 1;
        Ok(&self.cache[&chunk_idx].messages)
    }

    /// Streams all messages overlapping `[start_ns, end_ns]` through the LRU cache up to `max_messages`.
    pub fn read_window(
        &mut self,
        start_ns: u64,
        end_ns: u64,
        max_messages: usize,
    ) -> Result<Vec<McapMessage>, String> {
        if start_ns > end_ns || max_messages == 0 || self.chunks.is_empty() {
            return Ok(Vec::new());
        }
        let first_idx = self.prefix_max_end.partition_point(|&mx| mx < start_ns);
        let end_idx = self.chunks.partition_point(|c| c.message_start_time <= end_ns);
        let mut out = Vec::new();
        for idx in first_idx..end_idx {
            if self.chunks[idx].message_end_time < start_ns {
                continue;
            }
            for m in self.load_chunk(idx)? {
                if m.log_time_ns >= start_ns && m.log_time_ns <= end_ns {
                    out.push(m.clone());
                    if out.len() >= max_messages {
                        return Ok(out);
                    }
                }
            }
        }
        Ok(out)
    }

    /// Returns a serializable snapshot of streaming index and LRU cache telemetry.
    pub fn stats(&self) -> McapStreamStats {
        McapStreamStats {
            file_path: self.path.display().to_string(),
            file_bytes: self.file_bytes,
            total_chunks: self.chunks.len(),
            cached_chunks: self.cache.len(),
            max_cached_chunks: self.max_cached_chunks,
            cache_hits: self.cache_hits,
            cache_misses: self.cache_misses,
            estimated_cache_bytes: self.cache.values().map(|c| c.approx_bytes).sum(),
            total_uncompressed_bytes: self.total_uncompressed_bytes,
            duration_ns: self.end_ns.saturating_sub(self.start_ns),
            start_ns: self.start_ns,
            end_ns: self.end_ns,
            indexed_via_summary: self.indexed_via_summary,
        }
    }
}

#[cfg(test)]
mod tests;
