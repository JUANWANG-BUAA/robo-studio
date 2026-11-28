//! Procedural 3D campus geometry, dense voxel map, 3D Gaussian Splats,
//! figure-8 trajectory, and pose graph builder for `slam_demo`.

use std::f64::consts::PI;

use rs_core::slam::{compute_ate_rpe, PoseGraph, PoseGraphEdge, PoseGraphNode, PoseGraphStats};
use rs_core::voxel::VoxelHashMap;
use rs_core::wire::{GaussianSplat, TimelineMark};

use super::{
    SceneBox, TrajectorySample, KEYFRAME_STRIDE, LOOP_DURATION_NS, LOOP_DURATION_S,
    MAX_SPLAT_COUNT, MIN_SPLAT_COUNT, POSE_SAMPLES, VOXEL_SIZE_M,
};

#[inline]
fn sbox(
    min: [f32; 3],
    max: [f32; 3],
    color: [u8; 3],
    intensity: f32,
    windowed: bool,
    step: f32,
) -> SceneBox {
    SceneBox {
        min,
        max,
        color,
        intensity,
        windowed,
        step,
    }
}

pub(super) fn build_campus_scene() -> Vec<SceneBox> {
    let mut boxes = Vec::with_capacity(96);

    // 1. North Research Tower (stepped 3-story + balconies + rooftop mechanical block)
    boxes.push(sbox([-22.0, 18.0, 0.0], [22.0, 26.5, 7.4], [170, 182, 198], 0.72, true, 0.16));
    boxes.push(sbox([-15.0, 19.2, 7.4], [15.0, 26.5, 10.6], [148, 166, 190], 0.82, true, 0.18));
    boxes.push(sbox([-6.5, 20.8, 10.6], [6.5, 25.0, 11.8], [118, 132, 148], 0.65, false, 0.22));
    for &z in &[3.4f32, 6.8] {
        boxes.push(sbox([-20.5, 16.6, z], [20.5, 18.1, z + 0.35], [205, 210, 218], 0.90, false, 0.18));
    }

    // 2. South Robotics Lab (stepped 2-story + entrance glass canopy)
    boxes.push(sbox([-22.0, -26.5, 0.0], [22.0, -18.0, 6.4], [176, 178, 186], 0.70, true, 0.16));
    boxes.push(sbox([-13.0, -26.5, 6.4], [13.0, -19.5, 9.0], [146, 160, 180], 0.80, true, 0.18));
    boxes.push(sbox([-8.5, -18.0, 3.3], [8.5, -15.4, 3.65], [120, 185, 215], 0.88, false, 0.20));

    // 3. West Atrium Wing (stepped terraces + louvers)
    boxes.push(sbox([-25.5, -16.5, 0.0], [-17.0, 16.5, 8.8], [164, 174, 190], 0.74, true, 0.16));
    boxes.push(sbox([-25.5, -10.0, 8.8], [-18.5, 10.0, 11.2], [138, 152, 174], 0.84, true, 0.18));
    for &z in &[3.2f32, 6.1] {
        boxes.push(sbox([-17.1, -15.0, z], [-15.8, 15.0, z + 0.32], [204, 208, 214], 0.88, false, 0.20));
    }

    // 4. East Glass Corridor Wing (long low-feature facade triggering SLAM degeneracy)
    boxes.push(sbox([17.0, -16.5, 0.0], [25.0, 16.5, 8.2], [152, 168, 186], 0.68, true, 0.16));
    boxes.push(sbox([18.5, -9.0, 8.2], [24.5, 9.0, 10.4], [134, 152, 172], 0.78, true, 0.20));

    // 5. Overhead Pedestrian Skybridge spanning X in [-17, 17], Y in [-2.1, 2.1]
    boxes.push(sbox([-17.0, -2.1, 4.6], [17.0, 2.1, 5.05], [212, 218, 226], 0.94, false, 0.16));
    boxes.push(sbox([-16.8, 1.9, 5.05], [16.8, 2.15, 6.25], [98, 178, 218], 0.85, false, 0.20));
    boxes.push(sbox([-16.8, -2.15, 5.05], [16.8, -1.9, 6.25], [98, 178, 218], 0.85, false, 0.20));
    boxes.push(sbox([-16.8, -2.2, 6.45], [16.8, 2.2, 6.8], [182, 190, 200], 0.90, false, 0.20));
    for x_i in -5..=5 {
        let x = x_i as f32 * 3.0;
        for &sy in &[-2.05f32, 2.05] {
            boxes.push(sbox([x - 0.14, sy - 0.14, 5.05], [x + 0.14, sy + 0.14, 6.45], [74, 88, 106], 0.96, false, 0.18));
        }
    }
    for &sx in &[-5.5f32, 5.5] {
        for &sy in &[-2.4f32, 2.4] {
            boxes.push(sbox([sx - 0.42, sy - 0.42, 0.0], [sx + 0.42, sy + 0.42, 4.65], [194, 198, 206], 0.95, false, 0.14));
        }
    }

    // 6. Colonnade Archway Pillars along West/East & North/South promenades
    for i in -3..=3 {
        let y = i as f32 * 4.4;
        if y.abs() < 2.8 {
            continue;
        }
        boxes.push(sbox([-15.8, y - 0.36, 0.0], [-15.1, y + 0.36, 4.4], [198, 194, 186], 0.92, false, 0.15));
        boxes.push(sbox([15.1, y - 0.36, 0.0], [15.8, y + 0.36, 4.4], [198, 194, 186], 0.92, false, 0.15));
    }
    for i in -3..=3 {
        let x = i as f32 * 5.2;
        for &y in &[-15.6f32, 15.6] {
            boxes.push(sbox([x - 0.35, y - 0.35, 0.0], [x + 0.35, y + 0.35, 3.8], [192, 196, 202], 0.90, false, 0.16));
        }
    }

    // 7. Central Loop Architectural Sculptures / Stepped Plinths at (±8.2, 0.0)
    for &cx in &[-8.2f32, 8.2] {
        boxes.push(sbox([cx - 2.0, -2.0, 0.0], [cx + 2.0, 2.0, 0.65], [138, 146, 158], 0.78, false, 0.15));
        boxes.push(sbox([cx - 1.2, -1.2, 0.65], [cx + 1.2, 1.2, 1.4], [96, 165, 202], 0.86, false, 0.15));
        boxes.push(sbox([cx - 0.45, -0.45, 1.4], [cx + 0.45, 0.45, 3.2], [224, 158, 76], 0.96, false, 0.14));
    }

    // 8. Four Parked Autonomous Shuttles in Courtyard Bays
    let vehicles = [
        (-10.5f32, -13.6f32, [215u8, 86, 72]),
        (-4.5, -13.6, [72, 150, 212]),
        (4.5, 13.6, [224, 178, 68]),
        (10.5, 13.6, [84, 176, 138]),
    ];
    for (vx, vy, col) in vehicles {
        boxes.push(sbox([vx - 1.9, vy - 0.85, 0.22], [vx + 1.9, vy + 0.85, 1.05], col, 0.84, false, 0.15));
        boxes.push(sbox([vx - 1.1, vy - 0.75, 1.05], [vx + 0.9, vy + 0.75, 1.75], [68, 84, 102], 0.76, false, 0.15));
        boxes.push(sbox([vx - 0.25, vy - 0.25, 1.75], [vx + 0.25, vy + 0.25, 2.02], [230, 236, 244], 0.98, false, 0.12));
    }

    // 9. Architectural Planters & Courtyard Trees
    let trees = [
        (-8.2f32, 6.2f32),
        (-8.2, -6.2),
        (8.2, 6.2),
        (8.2, -6.2),
        (-2.2, 13.6),
        (2.2, -13.6),
        (-13.8, 12.0),
        (-13.8, -12.0),
    ];
    for (tx, ty) in trees {
        boxes.push(sbox([tx - 0.95, ty - 0.95, 0.0], [tx + 0.95, ty + 0.95, 0.65], [166, 160, 152], 0.66, false, 0.18));
        boxes.push(sbox([tx - 0.18, ty - 0.18, 0.65], [tx + 0.18, ty + 0.18, 2.55], [110, 78, 56], 0.55, false, 0.16));
        boxes.push(sbox([tx - 1.35, ty - 1.35, 2.55], [tx + 1.35, ty + 1.35, 3.85], [66, 136, 86], 0.48, false, 0.20));
        boxes.push(sbox([tx - 0.85, ty - 0.85, 3.85], [tx + 0.85, ty + 0.85, 4.75], [82, 158, 98], 0.52, false, 0.20));
    }

    boxes
}

pub(super) fn sample_campus_voxels(boxes: &[SceneBox]) -> Vec<[f32; 4]> {
    let mut map = VoxelHashMap::new(VOXEL_SIZE_M);
    let mut raw = Vec::with_capacity(220_000);

    // 1. Courtyard ground paver grid (x,y in [-26, 26] at 0.28m)
    let g_step = 0.28f32;
    let mut gx = -26.0f32;
    while gx <= 26.0 {
        let mut gy = -26.0f32;
        while gy <= 26.0 {
            let seam_x = (gx / 2.4).rem_euclid(1.0) < 0.06;
            let seam_y = (gy / 2.4).rem_euclid(1.0) < 0.06;
            let lane_ring = (gx.abs() < 14.2 && gy.abs() < 12.8)
                && ((gx / 1.2).rem_euclid(1.0) < 0.05 || (gy / 1.2).rem_euclid(1.0) < 0.05);
            let intensity = if seam_x || seam_y {
                0.56
            } else if lane_ring {
                0.42
            } else {
                0.24
            };
            raw.push([gx, gy, 0.0, intensity]);
            gy += g_step;
        }
        gx += g_step;
    }

    // 2. Crisp surface sampling of every architectural SceneBox
    for b in boxes {
        let step = b.step.max(VOXEL_SIZE_M);
        let [x0, y0, z0] = b.min;
        let [x1, y1, z1] = b.max;

        let facade_intensity = |u: f32, z: f32| -> f32 {
            if !b.windowed {
                return b.intensity;
            }
            let floor_slab = (z % 3.2) < 0.35;
            let mullion = (u.rem_euclid(2.2)) < 0.22;
            if floor_slab || mullion {
                (b.intensity + 0.18).min(1.0)
            } else {
                (b.intensity - 0.28).max(0.15)
            }
        };

        let mut x = x0;
        while x <= x1 {
            let mut z = z0;
            while z <= z1 {
                let i = facade_intensity(x, z);
                raw.push([x, y0, z, i]);
                raw.push([x, y1, z, i]);
                z += step;
            }
            x += step;
        }

        let mut y = y0;
        while y <= y1 {
            let mut z = z0;
            while z <= z1 {
                let i = facade_intensity(y, z);
                raw.push([x0, y, z, i]);
                raw.push([x1, y, z, i]);
                z += step;
            }
            y += step;
        }

        let roof_step = (step * 1.35).max(0.18);
        let mut x = x0;
        while x <= x1 {
            let mut y = y0;
            while y <= y1 {
                raw.push([x, y, z1, (b.intensity + 0.08).min(1.0)]);
                if z0 > 0.5 {
                    raw.push([x, y, z0, (b.intensity - 0.12).max(0.2)]);
                }
                y += roof_step;
            }
            x += roof_step;
        }
    }

    map.insert_points_bulk(&raw);
    let mut voxels = map.snapshot_all();
    voxels.sort_by(|a, b| {
        let ra = a[0] * a[0] + a[1] * a[1];
        let rb = b[0] * b[0] + b[1] * b[1];
        ra.total_cmp(&rb)
    });
    voxels
}

#[inline]
fn hash_u32(mut x: u32) -> u32 {
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb_352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846c_a68b);
    x ^= x >> 16;
    x
}

#[inline]
fn hash_f32(seed: u32) -> f32 {
    (hash_u32(seed) & 0x00FF_FFFF) as f32 / 16_777_215.0
}

/// Samples `target_count` (`2,400..=200,000`) spatially coherent anisotropic 3D Gaussian Splats.
pub(super) fn sample_campus_gaussian_splats_with_count(
    boxes: &[SceneBox],
    target_count: usize,
) -> Vec<GaussianSplat> {
    let target = target_count.clamp(MIN_SPLAT_COUNT, MAX_SPLAT_COUNT);
    let mut splats = Vec::with_capacity(target);

    let ground_budget = (target * 14) / 100;
    let lamp_ugv_budget = (target * 6) / 100;
    let scene_budget = target.saturating_sub(ground_budget + lamp_ugv_budget);

    // 1. Courtyard pavers + road markings
    let g_side = ((ground_budget as f32).sqrt().ceil() as usize).max(12);
    let g_step = 44.0 / (g_side as f32);
    let g_scale = (g_step * 0.62).clamp(0.14, 1.55);
    'ground: for ix in 0..g_side {
        let x = -22.0 + (ix as f32 + 0.5) * g_step;
        for iy in 0..g_side {
            if splats.len() >= ground_budget {
                break 'ground;
            }
            let y = -22.0 + (iy as f32 + 0.5) * g_step;
            let on_crosswalk = y.abs() < 2.2
                && x.abs() > 1.8
                && x.abs() < 4.5
                && ((y * 2.5).floor() as i32 & 1 == 0);
            let on_lane = (y.abs() - 9.8).abs() < 0.35 && ((x * 0.8).floor() as i32 & 1 == 0);
            let on_bay = (y.abs() - 13.6).abs() < 1.2 && (x.abs() - 7.5).abs() < 4.8;
            let checker = ((ix + iy) & 1) == 0;
            let (r, g, b, op) = if on_crosswalk {
                (0.88, 0.90, 0.92, 0.88)
            } else if on_lane {
                (0.92, 0.76, 0.24, 0.85)
            } else if on_bay {
                (0.28, 0.34, 0.44, 0.78)
            } else if checker {
                (0.20, 0.25, 0.32, 0.72)
            } else {
                (0.26, 0.31, 0.39, 0.72)
            };
            splats.push([x, y, 0.03, g_scale, g_scale, 0.05, 0.0, 0.0, 0.0, 1.0, r, g, b, op]);
        }
    }

    // 2. Courtyard Street Lamps & UGV + SO-101 Arm Neighborhood
    let lamp_coords = [
        (-13.5f32, -8.5f32),
        (-13.5, 8.5),
        (13.5, -8.5),
        (13.5, 8.5),
        (-4.8, -11.5),
        (4.8, -11.5),
        (-4.8, 11.5),
        (4.8, 11.5),
    ];
    let per_lamp = (lamp_ugv_budget / 2 / lamp_coords.len()).max(6);
    for (li, &(lx, ly)) in lamp_coords.iter().enumerate() {
        let post_n = (per_lamp * 2) / 3;
        let globe_n = per_lamp.saturating_sub(post_n).max(2);
        let post_s = (3.6 / (post_n as f32)).clamp(0.08, 0.38);
        for k in 0..post_n {
            let z = 0.15 + (k as f32 + 0.5) * (3.6 / post_n as f32);
            splats.push([lx, ly, z, 0.09, 0.09, post_s, 0.0, 0.0, 0.0, 1.0, 0.32, 0.36, 0.42, 0.92]);
        }
        for k in 0..globe_n {
            let h = (li * 997 + k * 37) as u32;
            let a = hash_f32(h) * std::f32::consts::TAU;
            let r_off = hash_f32(h + 1) * 0.22;
            let z_off = (hash_f32(h + 2) - 0.5) * 0.22;
            splats.push([
                lx + r_off * a.cos(),
                ly + r_off * a.sin(),
                3.85 + z_off,
                0.24,
                0.24,
                0.22,
                0.0,
                0.0,
                0.0,
                1.0,
                1.00,
                0.86,
                0.56,
                0.90,
            ]);
        }
    }
    let ugv_remaining = (ground_budget + lamp_ugv_budget).saturating_sub(splats.len());
    for k in 0..ugv_remaining {
        let h = (0x5010_0000u32).wrapping_add((k as u32).wrapping_mul(17));
        let x = (hash_f32(h) - 0.5) * 1.4;
        let y = (hash_f32(h + 1) - 0.5) * 0.9;
        let z = 0.14 + hash_f32(h + 2) * 0.95;
        let is_arm = z > 0.48 && x.abs() < 0.38 && y.abs() < 0.35;
        let (r, g, b, sx, sy, sz) = if is_arm {
            (0.95, 0.56, 0.18, 0.07, 0.07, 0.07)
        } else {
            (0.22, 0.62, 0.92, 0.11, 0.09, 0.08)
        };
        splats.push([x, y, z, sx, sy, sz, 0.0, 0.0, 0.0, 1.0, r, g, b, 0.88]);
    }

    // 3. Proportional high-detail sampling of every architectural SceneBox & tree canopy
    let mut areas = Vec::with_capacity(boxes.len());
    let mut total_area = 0.0f32;
    for b in boxes {
        let dx = (b.max[0] - b.min[0]).max(0.2);
        let dy = (b.max[1] - b.min[1]).max(0.2);
        let dz = (b.max[2] - b.min[2]).max(0.2);
        let area = 2.0 * (dx * dy + dx * dz + dy * dz);
        areas.push((dx, dy, dz, area));
        total_area += area;
    }
    let inv_total_area = 1.0 / total_area.max(1.0);

    for (bi, b) in boxes.iter().enumerate() {
        let (dx, dy, dz, area) = areas[bi];
        let box_budget = ((scene_budget as f32) * (area * inv_total_area)).round() as usize;
        if box_budget == 0 {
            continue;
        }
        let base_r = (b.color[0] as f32) / 255.0;
        let base_g = (b.color[1] as f32) / 255.0;
        let base_b = (b.color[2] as f32) / 255.0;
        let is_foliage = b.color[1] > b.color[0].saturating_add(30) && b.color[1] > b.color[2];

        let cell_area = area / (box_budget as f32);
        let radius = (cell_area.sqrt() * 0.66).clamp(0.06, 1.45);
        let thin = if is_foliage {
            radius * 0.90
        } else {
            (radius * 0.34).clamp(0.04, 0.38)
        };
        let w_roof = (dx * dy) / area;
        let w_y_faces = (2.0 * dx * dz) / area;

        for k in 0..box_budget {
            if splats.len() >= target {
                break;
            }
            let seed = ((bi as u32).wrapping_mul(1_000_003))
                .wrapping_add((k as u32).wrapping_mul(265_443_5761u32));
            let face_pick = hash_f32(seed);
            let u = hash_f32(seed.wrapping_add(1));
            let v = hash_f32(seed.wrapping_add(2));
            let jitter = (hash_f32(seed.wrapping_add(3)) - 0.5) * 0.10;

            let (x, y, z, sx, sy, sz, shade) = if is_foliage {
                let w = hash_f32(seed.wrapping_add(4));
                (b.min[0] + u * dx, b.min[1] + v * dy, b.min[2] + w * dz, radius, radius, radius * 0.85, 0.82 + 0.32 * w)
            } else if face_pick < w_roof {
                (b.min[0] + u * dx, b.min[1] + v * dy, b.max[2], radius, radius, thin, 1.08)
            } else if face_pick < w_roof + w_y_faces {
                let pos_side = face_pick >= w_roof + w_y_faces * 0.5;
                (
                    b.min[0] + u * dx,
                    if pos_side { b.max[1] } else { b.min[1] },
                    b.min[2] + v * dz,
                    radius,
                    thin,
                    radius,
                    if pos_side { 0.96 } else { 0.88 },
                )
            } else {
                let pos_side = (seed & 1) == 0;
                (
                    if pos_side { b.max[0] } else { b.min[0] },
                    b.min[1] + u * dy,
                    b.min[2] + v * dz,
                    thin,
                    radius,
                    radius,
                    if pos_side { 1.03 } else { 0.91 },
                )
            };

            let z_frac = ((z - b.min[2]) / dz).clamp(0.0, 1.0);
            let is_window = b.windowed
                && z < b.max[2] - 0.25
                && ((z % 3.2) > 0.55)
                && ((z % 3.2) < 2.65)
                && (((x + y).rem_euclid(2.2)) > 0.35);

            let (r, g, bl) = if is_window {
                (
                    (0.22 + 0.14 * z_frac + jitter * 0.4).clamp(0.05, 1.0),
                    (0.46 + 0.18 * z_frac + jitter * 0.4).clamp(0.05, 1.0),
                    (0.72 + 0.16 * z_frac + jitter * 0.4).clamp(0.05, 1.0),
                )
            } else if is_foliage {
                (
                    (base_r * shade + jitter).clamp(0.08, 0.92),
                    (base_g * shade + jitter).clamp(0.18, 0.96),
                    (base_b * shade + jitter * 0.5).clamp(0.08, 0.85),
                )
            } else {
                let warm_base = if b.windowed && z_frac < 0.28 { 0.06 } else { 0.0 };
                (
                    (base_r * (0.86 + 0.22 * z_frac) * shade + warm_base + jitter * 0.5).clamp(0.05, 1.0),
                    (base_g * (0.86 + 0.20 * z_frac) * shade + jitter * 0.5).clamp(0.05, 1.0),
                    (base_b * (0.88 + 0.18 * z_frac) * shade - warm_base * 0.4 + jitter * 0.5).clamp(0.05, 1.0),
                )
            };
            splats.push([x, y, z, sx, sy, sz, 0.0, 0.0, 0.0, 1.0, r, g, bl, 0.88]);
        }
    }

    let mut fill_idx = 0u32;
    while splats.len() < target {
        let seed = 0x9E37_79B9u32.wrapping_add(fill_idx.wrapping_mul(16_645_25));
        let x = (hash_f32(seed) - 0.5) * 40.0;
        let y = (hash_f32(seed + 1) - 0.5) * 40.0;
        splats.push([x, y, 0.04, 0.28, 0.28, 0.05, 0.0, 0.0, 0.0, 1.0, 0.24, 0.30, 0.38, 0.72]);
        fill_idx = fill_idx.wrapping_add(1);
    }
    splats.truncate(target);
    splats
}

pub(super) fn build_figure8_trajectory() -> (
    Vec<TrajectorySample>,
    Vec<(usize, usize, f64, String)>,
    Vec<TimelineMark>,
) {
    let mut samples = Vec::with_capacity(POSE_SAMPLES);

    for i in 0..POSE_SAMPLES {
        let frac = i as f64 / POSE_SAMPLES as f64;
        let ts_ns = (frac * LOOP_DURATION_NS as f64) as u64;
        let u = 2.0 * PI * frac;

        let gt_x = 12.6 * u.sin();
        let gt_y = 10.6 * (2.0 * u).sin();
        let gt_z = 0.0;

        let dx_du = 12.6 * u.cos();
        let dy_du = 21.2 * (2.0 * u).cos();
        let yaw_rad = dy_du.atan2(dx_du);

        let d2x_du2 = -12.6 * u.sin();
        let d2y_du2 = -42.4 * (2.0 * u).sin();
        let speed_du = (dx_du * dx_du + dy_du * dy_du).sqrt();
        let speed_mps = speed_du * (2.0 * PI / LOOP_DURATION_S);
        let curvature = (dx_du * d2y_du2 - dy_du * d2x_du2) / (speed_du.powi(3).max(1e-6));
        let steering_deg = (curvature * 0.65).atan().to_degrees().clamp(-30.0, 30.0);

        let east_corridor_dist = ((u - PI * 0.5).abs()).min((u - 2.5 * PI).abs());
        let corridor_spike = (-east_corridor_dist.powi(2) / 0.14).exp() * 0.56;
        let degeneracy = (0.09 + 0.04 * (3.0 * u).sin().abs() + corridor_spike).clamp(0.05, 0.85);

        let drift_env = 0.045 + 0.065 * (2.0 * u - 0.5).sin().abs() + 0.055 * corridor_spike;
        let est_x = gt_x + drift_env * (3.0 * u + 0.4).cos();
        let est_y = gt_y + drift_env * (2.0 * u - 0.8).sin();
        let est_z = gt_z + 0.015 * (4.0 * u).sin();

        let cov_xy = 0.045 + 0.11 * corridor_spike + 0.025 * (2.0 * u).sin().abs();
        let cov_z = 0.022 + 0.028 * corridor_spike;

        samples.push(TrajectorySample {
            ts_ns,
            gt_pos: [gt_x, gt_y, gt_z],
            est_pos: [est_x, est_y, est_z],
            yaw_rad,
            speed_mps,
            steering_deg,
            degeneracy,
            cov: [cov_xy, cov_xy * 1.08, cov_z],
        });
    }

    let loop_closures = vec![
        (24usize, 4usize, 0.018, "loop_closure_1_east_entry".to_string()),
        (50, 0, 0.014, "loop_closure_2_skybridge_cross".to_string()),
        (62, 14, 0.021, "loop_closure_3_north_atrium".to_string()),
        (76, 26, 0.245, "loop_closure_4_corridor_warn".to_string()),
        (88, 38, 0.019, "loop_closure_5_west_colonnade".to_string()),
        (98, 2, 0.012, "loop_closure_6_global_closure".to_string()),
    ];

    let mut marks = Vec::new();
    for (from_kf, _, residual, label) in &loop_closures {
        let ts_ns = samples[(from_kf * KEYFRAME_STRIDE).min(POSE_SAMPLES - 1)].ts_ns;
        marks.push(TimelineMark {
            ts_ns,
            label: label.clone(),
            kind: if *residual > 0.15 {
                "warn".to_string()
            } else {
                "loop".to_string()
            },
        });
    }
    marks.push(TimelineMark {
        ts_ns: 15_000_000_000,
        label: "east_corridor_degeneracy".to_string(),
        kind: "warn".to_string(),
    });
    marks.sort_by_key(|m| m.ts_ns);

    (samples, loop_closures, marks)
}

pub(super) fn build_pose_graph_at(
    trajectory: &[TrajectorySample],
    loop_closures: &[(usize, usize, f64, String)],
    streamed_voxel_cursor: usize,
    sample_idx: usize,
) -> PoseGraph {
    let active_kfs = ((sample_idx / KEYFRAME_STRIDE) + 1).max(2);
    let max_kfs = POSE_SAMPLES / KEYFRAME_STRIDE;
    let kf_count = active_kfs.min(max_kfs);

    let mut nodes = Vec::with_capacity(kf_count);
    let mut edges = Vec::with_capacity(kf_count + loop_closures.len());
    let mut est_pts = Vec::with_capacity(kf_count);
    let mut gt_pts = Vec::with_capacity(kf_count);

    for kf in 0..kf_count {
        let s = trajectory[kf * KEYFRAME_STRIDE];
        let dx = s.est_pos[0] - s.gt_pos[0];
        let dy = s.est_pos[1] - s.gt_pos[1];
        let dz = s.est_pos[2] - s.gt_pos[2];
        let ate_m = (dx * dx + dy * dy + dz * dz).sqrt();
        nodes.push(PoseGraphNode {
            id: kf as u32,
            ts_ns: s.ts_ns,
            x: s.est_pos[0],
            y: s.est_pos[1],
            z: s.est_pos[2],
            yaw: s.yaw_rad,
            cov: s.cov,
            ate_m,
        });
        est_pts.push(s.est_pos);
        gt_pts.push(s.gt_pos);

        if kf > 0 {
            edges.push(PoseGraphEdge {
                from: (kf - 1) as u32,
                to: kf as u32,
                kind: "odom".to_string(),
                residual: 0.012 + 0.018 * s.degeneracy,
            });
        }
    }

    for kf in (10..kf_count).step_by(20) {
        edges.push(PoseGraphEdge {
            from: kf as u32,
            to: kf as u32,
            kind: "gps".to_string(),
            residual: 0.025,
        });
    }

    let mut active_loops = 0u32;
    for (from_kf, to_kf, residual, _) in loop_closures {
        if *from_kf < kf_count && *to_kf < kf_count {
            edges.push(PoseGraphEdge {
                from: *from_kf as u32,
                to: *to_kf as u32,
                kind: "loop".to_string(),
                residual: *residual,
            });
            active_loops += 1;
        }
    }

    let (ate_rmse_m, ate_max_m, rpe_rmse_m) = compute_ate_rpe(&est_pts, &gt_pts);
    let cur = trajectory[sample_idx];
    PoseGraph {
        nodes,
        edges,
        gt_path: gt_pts,
        stats: PoseGraphStats {
            ate_rmse_m,
            ate_max_m,
            rpe_rmse_m,
            loop_closures: active_loops,
            degeneracy: cur.degeneracy,
            map_points: streamed_voxel_cursor.max(1) as u64,
        },
    }
}
