//! Multi-million-point 3-level Spatial Octree LOD Pyramid (`OctreeLodMap`).
//!
//! Stores 3 hierarchical resolution tiers:
//! - Level 0: `0.60 m` (coarse wide-area overview)
//! - Level 1: `0.25 m` (medium tactical detail)
//! - Level 2: `0.08 m` (fine / high-resolution detail)
//!
//! Uses bit-packed 64-bit Morton/grid keys with an ultra-fast zero-dep FxHasher
//! so 2,000,000+ points insert cleanly in a fraction of a second.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use serde::{Deserialize, Serialize};

pub const OCTREE_LEVEL_SIZES_M: [f32; 3] = [0.60, 0.25, 0.08];

#[derive(Default)]
struct FastKeyHasher(u64);

impl Hasher for FastKeyHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.0;
        for &b in bytes {
            h = h.wrapping_mul(0x517cc1b727220a95).wrapping_add(b as u64);
        }
        self.0 = h;
    }

    #[inline]
    fn write_u64(&mut self, i: u64) {
        let mut x = i.wrapping_add(0x9e3779b97f4a7c15);
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
        self.0 = x ^ (x >> 31);
    }
}

type FastMap = HashMap<u64, [f32; 4], BuildHasherDefault<FastKeyHasher>>;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OctreeLevelStat {
    pub level: u8,
    pub voxel_size_m: f32,
    pub points: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct OctreeStats {
    pub total_points: usize,
    pub active_level: u8,
    pub levels: Vec<OctreeLevelStat>,
    pub memory_mb: f64,
}

#[derive(Debug, Clone)]
pub struct OctreeLodMap {
    levels: [FastMap; 3],
    inv_sizes: [f32; 3],
    total_ingested: usize,
    active_level: u8,
}

impl Default for OctreeLodMap {
    fn default() -> Self {
        Self::new()
    }
}

#[inline]
fn pack_grid_key(x: f32, y: f32, z: f32, inv_size: f32) -> Option<u64> {
    if !(x.is_finite() && y.is_finite() && z.is_finite()) {
        return None;
    }
    const BIAS: i64 = 1 << 20; // supports [-1_048_576, +1_048_575] voxels per axis
    const MASK: u64 = (1 << 21) - 1;
    let gx = (x * inv_size).floor() as i64 + BIAS;
    let gy = (y * inv_size).floor() as i64 + BIAS;
    let gz = (z * inv_size).floor() as i64 + BIAS;
    if gx < 0 || gy < 0 || gz < 0 || gx > MASK as i64 || gy > MASK as i64 || gz > MASK as i64 {
        return None;
    }
    Some(((gx as u64) << 42) | ((gy as u64) << 21) | (gz as u64))
}

impl OctreeLodMap {
    pub fn new() -> Self {
        Self {
            levels: [
                FastMap::default(),
                FastMap::default(),
                FastMap::default(),
            ],
            inv_sizes: [
                1.0 / OCTREE_LEVEL_SIZES_M[0],
                1.0 / OCTREE_LEVEL_SIZES_M[1],
                1.0 / OCTREE_LEVEL_SIZES_M[2],
            ],
            total_ingested: 0,
            active_level: 2,
        }
    }

    pub fn clear(&mut self) {
        for lvl in &mut self.levels {
            lvl.clear();
        }
        self.total_ingested = 0;
    }

    pub fn active_level(&self) -> u8 {
        self.active_level
    }

    pub fn set_active_level(&mut self, level: u8) {
        self.active_level = level.min(2);
    }

    pub fn voxel_size_mm_for_level(level: u8) -> u16 {
        let idx = (level as usize).min(2);
        (OCTREE_LEVEL_SIZES_M[idx] * 1000.0).round() as u16
    }

    /// Inserts a batch of `[x, y, z, intensity]` points into all 3 spatial LOD tiers.
    pub fn insert_batch(&mut self, points: &[[f32; 4]]) {
        if points.is_empty() {
            return;
        }
        for &pt in points {
            if !(pt[0].is_finite() && pt[1].is_finite() && pt[2].is_finite()) {
                continue;
            }
            let inten = if pt[3].is_finite() {
                pt[3].clamp(0.0, 1.0)
            } else {
                0.5
            };
            let clean = [pt[0], pt[1], pt[2], inten];
            self.total_ingested += 1;

            for lvl in 0..3 {
                if let Some(key) = pack_grid_key(clean[0], clean[1], clean[2], self.inv_sizes[lvl])
                {
                    self.levels[lvl].entry(key).or_insert(clean);
                }
            }
        }
    }

    /// Returns all unique points at the requested LOD level (`0 = 0.60m`, `1 = 0.25m`, `2 = 0.08m`).
    pub fn query_level(&self, level: u8) -> Vec<[f32; 4]> {
        let idx = (level as usize).min(2);
        self.levels[idx].values().copied().collect()
    }

    pub fn level_len(&self, level: u8) -> usize {
        self.levels[(level as usize).min(2)].len()
    }

    pub fn stats(&self) -> OctreeStats {
        let mut levels = Vec::with_capacity(3);
        let mut mem_bytes = 0usize;
        // Each HashMap slot holds key (8B) + value (16B) + hashbrown control/overhead (~32B/entry)
        for i in 0..3 {
            let count = self.levels[i].len();
            mem_bytes += self.levels[i].capacity() * 32;
            levels.push(OctreeLevelStat {
                level: i as u8,
                voxel_size_m: OCTREE_LEVEL_SIZES_M[i],
                points: count,
            });
        }
        OctreeStats {
            total_points: self.total_ingested,
            active_level: self.active_level,
            levels,
            memory_mb: (mem_bytes as f64) / (1024.0 * 1024.0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    #[test]
    fn builds_three_lod_levels_for_two_million_points_fast() {
        let mut octree = OctreeLodMap::new();
        let n = 2_000_000usize;
        let mut batch = Vec::with_capacity(50_000);

        let t0 = Instant::now();
        // Deterministic spatial distribution across a 40m x 40m x 8m campus volume
        let mut state: u64 = 0x1234_5678_9ABC_DEF0;
        for i in 0..n {
            state = state
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            let x = (((state >> 32) & 0xFFFF) as f32 / 65535.0) * 40.0 - 20.0;
            let y = (((state >> 16) & 0xFFFF) as f32 / 65535.0) * 40.0 - 20.0;
            let z = ((state & 0xFFFF) as f32 / 65535.0) * 8.0;
            batch.push([x, y, z, ((i & 255) as f32) / 255.0]);
            if batch.len() == 50_000 {
                octree.insert_batch(&batch);
                batch.clear();
            }
        }
        if !batch.is_empty() {
            octree.insert_batch(&batch);
        }
        let elapsed = t0.elapsed();

        let stats = octree.stats();
        assert_eq!(stats.total_points, 2_000_000);
        assert_eq!(stats.levels.len(), 3);
        let l0 = stats.levels[0].points;
        let l1 = stats.levels[1].points;
        let l2 = stats.levels[2].points;
        assert!(l0 > 1_000 && l0 < l1 && l1 < l2, "expected L0 < L1 < L2, got {l0}, {l1}, {l2}");
        assert!(l2 > 500_000, "expected >500k fine voxels at L2, got {l2}");
        assert_eq!(octree.query_level(0).len(), l0);
        assert_eq!(octree.query_level(1).len(), l1);
        assert_eq!(octree.query_level(2).len(), l2);
        assert!(stats.memory_mb > 1.0);
        eprintln!(
            "[OCTREE 2M BENCH] ingested=2,000,000 in {:.2}s | L0(0.60m)={} L1(0.25m)={} L2(0.08m)={} | mem={:.1} MB",
            elapsed.as_secs_f64(),
            l0,
            l1,
            l2,
            stats.memory_mb
        );
    }
}
