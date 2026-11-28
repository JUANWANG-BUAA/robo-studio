//! Incremental 3D `VoxelHashMap` quantized by `voxel_size_m` for zero-duplication delta streaming.

use std::collections::HashMap;

pub const DEFAULT_VOXEL_SIZE_M: f32 = 0.12;

/// 3D spatial hash map storing unique quantized `[x, y, z, intensity]` voxels.
#[derive(Debug, Clone)]
pub struct VoxelHashMap {
    voxel_size_m: f32,
    inv_voxel_size: f32,
    voxels: HashMap<(i32, i32, i32), [f32; 4]>,
    pending_dirty: Vec<[f32; 4]>,
}

impl Default for VoxelHashMap {
    fn default() -> Self {
        Self::new(DEFAULT_VOXEL_SIZE_M)
    }
}

impl VoxelHashMap {
    pub fn new(voxel_size_m: f32) -> Self {
        let size = if voxel_size_m.is_finite() && voxel_size_m > 1e-4 {
            voxel_size_m
        } else {
            DEFAULT_VOXEL_SIZE_M
        };
        Self {
            voxel_size_m: size,
            inv_voxel_size: 1.0 / size,
            voxels: HashMap::new(),
            pending_dirty: Vec::new(),
        }
    }

    #[inline]
    pub fn voxel_size_m(&self) -> f32 {
        self.voxel_size_m
    }

    #[inline]
    pub fn voxel_size_mm(&self) -> u16 {
        (self.voxel_size_m * 1000.0).round().clamp(1.0, u16::MAX as f32) as u16
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.voxels.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.voxels.is_empty()
    }

    #[inline]
    fn key_for(&self, pt: [f32; 4]) -> Option<(i32, i32, i32)> {
        if !(pt[0].is_finite() && pt[1].is_finite() && pt[2].is_finite() && pt[3].is_finite()) {
            return None;
        }
        let gx = (pt[0] * self.inv_voxel_size).floor();
        let gy = (pt[1] * self.inv_voxel_size).floor();
        let gz = (pt[2] * self.inv_voxel_size).floor();
        if gx.abs() > 1e8 || gy.abs() > 1e8 || gz.abs() > 1e8 {
            return None;
        }
        Some((gx as i32, gy as i32, gz as i32))
    }

    /// Inserts points and returns ONLY newly created unique voxels (zero duplication!).
    /// Newly added voxels are also appended to the internal dirty list until `take_dirty()` is called.
    pub fn insert_points(&mut self, points: &[[f32; 4]]) -> Vec<[f32; 4]> {
        let mut newly_added = Vec::new();
        for &pt in points {
            let Some(key) = self.key_for(pt) else {
                continue;
            };
            let clamped = [pt[0], pt[1], pt[2], pt[3].clamp(0.0, 1.0)];
            if let std::collections::hash_map::Entry::Vacant(e) = self.voxels.entry(key) {
                e.insert(clamped);
                newly_added.push(clamped);
                self.pending_dirty.push(clamped);
            }
        }
        newly_added
    }

    /// Inserts points directly without retaining them in `pending_dirty` (useful during bulk preload).
    pub fn insert_points_bulk(&mut self, points: &[[f32; 4]]) -> usize {
        let mut added = 0usize;
        for &pt in points {
            let Some(key) = self.key_for(pt) else {
                continue;
            };
            let clamped = [pt[0], pt[1], pt[2], pt[3].clamp(0.0, 1.0)];
            if let std::collections::hash_map::Entry::Vacant(e) = self.voxels.entry(key) {
                e.insert(clamped);
                added += 1;
            }
        }
        added
    }

    /// Drains any voxels inserted since the last flush.
    pub fn take_dirty(&mut self) -> Vec<[f32; 4]> {
        std::mem::take(&mut self.pending_dirty)
    }

    /// Returns a full snapshot of all accumulated voxels (for newly connected WebSocket clients).
    pub fn snapshot_all(&self) -> Vec<[f32; 4]> {
        self.voxels.values().copied().collect()
    }

    /// Clears all voxels and pending dirty entries.
    pub fn clear(&mut self) {
        self.voxels.clear();
        self.pending_dirty.clear();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deduplicates_within_voxel_and_emits_only_new_deltas() {
        let mut map = VoxelHashMap::new(0.12);
        assert_eq!(map.voxel_size_mm(), 120);
        assert!(map.is_empty());

        let batch1 = [
            [0.01, 0.02, 0.03, 0.5],
            [0.05, 0.06, 0.07, 0.9], // Same (0,0,0) voxel as first point!
            [1.00, 2.00, 0.50, 0.7],
            [f32::NAN, 0.0, 0.0, 0.5], // Invalid point ignored
        ];
        let delta1 = map.insert_points(&batch1);
        assert_eq!(delta1.len(), 2);
        assert_eq!(map.len(), 2);

        // Re-inserting same voxels emits empty delta
        let delta2 = map.insert_points(&[[0.02, 0.02, 0.02, 0.4], [1.01, 2.01, 0.51, 0.8]]);
        assert!(delta2.is_empty());
        assert_eq!(map.len(), 2);

        // New voxel emits 1 point
        let delta3 = map.insert_points(&[[-1.0, -2.0, 3.0, 1.5]]);
        assert_eq!(delta3.len(), 1);
        assert_eq!(delta3[0][3], 1.0); // intensity clamped to [0, 1]
        assert_eq!(map.len(), 3);

        assert_eq!(map.snapshot_all().len(), 3);
        assert_eq!(map.take_dirty().len(), 3);
        assert!(map.take_dirty().is_empty());

        map.clear();
        assert!(map.is_empty());
    }
}
