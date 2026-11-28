//! Synthetic multi-camera rasterizer, JPEG/H.264 video encoder, spinning LiDAR
//! raycaster, and TF batch builder for `slam_demo`.

use std::f32::consts::PI as PI32;

use rs_core::h264::encode_rgb24_to_h264_annexb;
use rs_core::jpeg::encode_rgb24_to_jpeg;
use rs_core::store::ExtrinsicsConfig;
use rs_core::tf::euler_zyx_deg_to_quat;
use rs_core::wire::{
    NavGoal, TfBatchPayload, TfTransformWire, VIDEO_CODEC_H264_ANNEXB, VIDEO_CODEC_JPEG,
};

use crate::traits::AdapterEvent;

use super::{SceneBox, TrajectorySample, CAM_H, CAM_W, LIDAR_HEIGHT_M, SUB_CAM_H, SUB_CAM_W};

pub(super) fn build_tf_batch(sample: &TrajectorySample) -> TfBatchPayload {
    let yaw_deg = sample.yaw_rad.to_degrees();
    let t_sec = sample.ts_ns as f64 * 1e-9;
    let lift_mm = 180.0 + 120.0 * (t_sec * 0.25).sin();
    let gimbal_yaw = 14.0 * (t_sec * 0.45).sin();
    let gimbal_pitch = -4.0 + 3.0 * (t_sec * 0.3).cos();
    let gimbal_roll = 1.5 * (t_sec * 0.6).sin();

    TfBatchPayload {
        transforms: vec![
            TfTransformWire {
                parent: "world".to_string(),
                child: "base_link".to_string(),
                t: [sample.est_pos[0], sample.est_pos[1], sample.est_pos[2]],
                q: euler_zyx_deg_to_quat(yaw_deg, 0.0, 0.0),
            },
            TfTransformWire {
                parent: "base_link".to_string(),
                child: "lift".to_string(),
                t: [0.0, 0.0, lift_mm * 0.001],
                q: [0.0, 0.0, 0.0, 1.0],
            },
            TfTransformWire {
                parent: "lift".to_string(),
                child: "gimbal".to_string(),
                t: [0.0, 0.0, 0.0],
                q: euler_zyx_deg_to_quat(gimbal_yaw, gimbal_pitch, gimbal_roll),
            },
            TfTransformWire {
                parent: "base_link".to_string(),
                child: "lidar".to_string(),
                t: [0.0, 0.0, LIDAR_HEIGHT_M as f64],
                q: [0.0, 0.0, 0.0, 1.0],
            },
        ],
    }
}

/// Casts 1,440 analytical spinning multi-ring LiDAR rays (12 rings × 120 azimuths)
/// against the campus `SceneBox` primitives and ground plane in the LiDAR sensor frame.
pub(super) fn simulate_lidar_scan(boxes: &[SceneBox], sample: &TrajectorySample) -> Vec<[f32; 4]> {
    const RINGS: usize = 12;
    const AZIMUTHS: usize = 120;
    const MAX_RANGE: f32 = 36.0;

    let ox = sample.est_pos[0] as f32;
    let oy = sample.est_pos[1] as f32;
    let oz = sample.est_pos[2] as f32 + LIDAR_HEIGHT_M;
    let yaw = sample.yaw_rad as f32;
    let (sin_y, cos_y) = yaw.sin_cos();

    let mut pts = Vec::with_capacity(RINGS * AZIMUTHS);
    let mut ring_elevs = [0.0f32; RINGS];
    for (r, elev) in ring_elevs.iter_mut().enumerate() {
        let deg = -12.0 + (r as f32) * (33.0 / (RINGS as f32 - 1.0));
        *elev = deg.to_radians();
    }

    for &elev in &ring_elevs {
        let (sin_e, cos_e) = elev.sin_cos();
        for a in 0..AZIMUTHS {
            let az = (a as f32) * (2.0 * PI32 / AZIMUTHS as f32);
            let (sin_a, cos_a) = az.sin_cos();
            let lx = cos_e * cos_a;
            let ly = cos_e * sin_a;
            let lz = sin_e;

            let wx = cos_y * lx - sin_y * ly;
            let wy = sin_y * lx + cos_y * ly;
            let wz = lz;

            let mut best_t = MAX_RANGE;
            let mut best_intensity = 0.25f32;

            if wz < -1e-4 {
                let t_g = -oz / wz;
                if t_g > 0.35 && t_g < best_t {
                    best_t = t_g;
                    let gx = ox + wx * t_g;
                    let gy = oy + wy * t_g;
                    let seam = ((gx / 2.4).fract().abs() < 0.06)
                        || ((gy / 2.4).fract().abs() < 0.06);
                    best_intensity = if seam { 0.58 } else { 0.30 };
                }
            }

            let inv_x = if wx.abs() > 1e-6 { 1.0 / wx } else { 1e9 };
            let inv_y = if wy.abs() > 1e-6 { 1.0 / wy } else { 1e9 };
            let inv_z = if wz.abs() > 1e-6 { 1.0 / wz } else { 1e9 };

            for b in boxes {
                let t1 = (b.min[0] - ox) * inv_x;
                let t2 = (b.max[0] - ox) * inv_x;
                let t3 = (b.min[1] - oy) * inv_y;
                let t4 = (b.max[1] - oy) * inv_y;
                let t5 = (b.min[2] - oz) * inv_z;
                let t6 = (b.max[2] - oz) * inv_z;

                let tmin = t1.min(t2).max(t3.min(t4)).max(t5.min(t6));
                let tmax = t1.max(t2).min(t3.max(t4)).min(t5.max(t6));
                if tmax >= 0.0 && tmin <= tmax && tmin > 0.35 && tmin < best_t {
                    best_t = tmin;
                    best_intensity = b.intensity;
                }
            }

            if best_t < MAX_RANGE - 0.05 {
                pts.push([lx * best_t, ly * best_t, lz * best_t, best_intensity]);
            }
        }
    }
    pts
}

pub(super) fn render_synthetic_camera(
    boxes: &[SceneBox],
    extrinsics: &ExtrinsicsConfig,
    sample: &TrajectorySample,
) -> Vec<u8> {
    render_perspective_camera(
        boxes,
        sample,
        CAM_W,
        CAM_H,
        [extrinsics.tx as f32, extrinsics.ty as f32, extrinsics.tz as f32],
        0.0,
        0.0,
        extrinsics.fx as f32,
        extrinsics.fy as f32,
    )
}

#[allow(clippy::too_many_arguments)]
pub(super) fn render_perspective_camera(
    boxes: &[SceneBox],
    sample: &TrajectorySample,
    cam_w: usize,
    cam_h: usize,
    body_offset: [f32; 3],
    yaw_offset: f32,
    pitch_offset: f32,
    fx: f32,
    fy: f32,
) -> Vec<u8> {
    let mut rgb = vec![0u8; cam_w * cam_h * 3];
    let mut zbuf = vec![f32::INFINITY; cam_w * cam_h];

    let cx = cam_w as f32 * 0.5;
    let cy = cam_h as f32 * 0.5;

    let base_yaw = sample.yaw_rad as f32;
    let (sin_by, cos_by) = base_yaw.sin_cos();
    let cam_wx = sample.est_pos[0] as f32 + cos_by * body_offset[0] - sin_by * body_offset[1];
    let cam_wy = sample.est_pos[1] as f32 + sin_by * body_offset[0] + cos_by * body_offset[1];
    let cam_wz = (sample.est_pos[2] as f32 + LIDAR_HEIGHT_M + body_offset[2]).max(0.25);

    let yaw = base_yaw + yaw_offset;
    let (sin_y, cos_y) = yaw.sin_cos();
    let (sin_p, cos_p) = pitch_offset.sin_cos();

    let horizon_v = cy - fy * pitch_offset.tan();
    for py in 0..cam_h {
        let v = py as f32 + 0.5;
        if v < horizon_v {
            let t = (v / horizon_v.max(1.0)).clamp(0.0, 1.0);
            let r = (22.0 + 38.0 * t) as u8;
            let g = (34.0 + 54.0 * t) as u8;
            let b = (58.0 + 68.0 * t) as u8;
            for px in 0..cam_w {
                let o = (py * cam_w + px) * 3;
                rgb[o] = r;
                rgb[o + 1] = g;
                rgb[o + 2] = b;
            }
        } else {
            let dy = (v - horizon_v).max(0.5);
            let depth = cam_wz * fy / dy;
            let fog = (1.0 - (depth / 45.0).clamp(0.0, 1.0)).powf(1.2);
            for px in 0..cam_w {
                let x_cam = ((px as f32 + 0.5) - cx) * depth / fx;
                let rx = depth;
                let ry = -x_cam;
                let gx = cam_wx + cos_y * rx - sin_y * ry;
                let gy = cam_wy + sin_y * rx + cos_y * ry;

                let tile_x = (gx / 2.4).rem_euclid(1.0);
                let tile_y = (gy / 2.4).rem_euclid(1.0);
                let is_seam = tile_x < 0.045 || tile_y < 0.045;
                let base = if is_seam { 78.0 } else { 44.0 };
                let r = (24.0 + (base - 24.0) * fog) as u8;
                let g = (30.0 + (base + 4.0 - 30.0) * fog) as u8;
                let b = (40.0 + (base + 12.0 - 40.0) * fog) as u8;

                let idx = py * cam_w + px;
                zbuf[idx] = depth;
                let o = idx * 3;
                rgb[o] = r;
                rgb[o + 1] = g;
                rgb[o + 2] = b;
            }
        }
    }

    let world_to_cam = |p: [f32; 3]| -> [f32; 3] {
        let dx = p[0] - cam_wx;
        let dy = p[1] - cam_wy;
        let dz = p[2] - cam_wz;
        let rx0 = cos_y * dx + sin_y * dy;
        let ry = -sin_y * dx + cos_y * dy;
        let rz0 = dz;
        let rx = cos_p * rx0 - sin_p * rz0;
        let rz = sin_p * rx0 + cos_p * rz0;
        [-ry, -rz, rx]
    };

    const FACE_INDICES: [[usize; 4]; 6] = [
        [0, 1, 5, 4],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
        [1, 2, 6, 5],
        [4, 5, 6, 7],
        [3, 2, 1, 0],
    ];
    const FACE_SHADE: [f32; 6] = [0.76, 0.92, 0.68, 1.00, 1.08, 0.52];

    for b in boxes {
        let corners_w = [
            [b.min[0], b.min[1], b.min[2]],
            [b.max[0], b.min[1], b.min[2]],
            [b.max[0], b.max[1], b.min[2]],
            [b.min[0], b.max[1], b.min[2]],
            [b.min[0], b.min[1], b.max[2]],
            [b.max[0], b.min[1], b.max[2]],
            [b.max[0], b.max[1], b.max[2]],
            [b.min[0], b.max[1], b.max[2]],
        ];
        let corners_c: [[f32; 3]; 8] = corners_w.map(world_to_cam);
        if corners_c.iter().all(|c| c[2] <= 0.25) {
            continue;
        }

        for (fi, quad) in FACE_INDICES.iter().enumerate() {
            let shade = FACE_SHADE[fi];
            let base_col = [
                ((b.color[0] as f32) * shade).clamp(0.0, 255.0) as u8,
                ((b.color[1] as f32) * shade).clamp(0.0, 255.0) as u8,
                ((b.color[2] as f32) * shade).clamp(0.0, 255.0) as u8,
            ];
            let q = [
                corners_c[quad[0]],
                corners_c[quad[1]],
                corners_c[quad[2]],
                corners_c[quad[3]],
            ];
            let win = b.windowed && fi < 4;
            rasterize_clipped_tri([q[0], q[1], q[2]], base_col, win, cam_w, cam_h, fx, fy, cx, cy, &mut zbuf, &mut rgb);
            rasterize_clipped_tri([q[0], q[2], q[3]], base_col, win, cam_w, cam_h, fx, fy, cx, cy, &mut zbuf, &mut rgb);
        }
    }

    rgb
}

pub(super) fn render_overhead_bev(
    boxes: &[SceneBox],
    nav_goal: Option<NavGoal>,
    sample: &TrajectorySample,
    w: usize,
    h: usize,
) -> Vec<u8> {
    let mut rgb = vec![0u8; w * h * 3];
    let rx = sample.est_pos[0] as f32;
    let ry = sample.est_pos[1] as f32;
    let yaw = sample.yaw_rad as f32;
    let (sy, cy) = yaw.sin_cos();
    let meters_per_px = 32.0 / (h as f32);
    let half_w = w as f32 * 0.5;
    let half_h = h as f32 * 0.5;

    for py in 0..h {
        let local_fwd = (half_h - (py as f32 + 0.5)) * meters_per_px;
        for px in 0..w {
            let local_left = (half_w - (px as f32 + 0.5)) * meters_per_px;
            let wx = rx + cy * local_fwd - sy * local_left;
            let wy = ry + sy * local_fwd + cy * local_left;

            let tile_x = (wx / 2.4).rem_euclid(1.0);
            let tile_y = (wy / 2.4).rem_euclid(1.0);
            let is_seam = tile_x < 0.05 || tile_y < 0.05;
            let mut col = if is_seam { [58u8, 66, 78] } else { [30u8, 36, 46] };

            let mut best_z = 0.0f32;
            for b in boxes {
                if wx >= b.min[0] && wx <= b.max[0] && wy >= b.min[1] && wy <= b.max[1] && b.max[2] > best_z {
                    best_z = b.max[2];
                    let h_tint = (0.72 + (b.max[2] / 14.0).min(0.35)).min(1.08);
                    col = [
                        ((b.color[0] as f32) * h_tint).clamp(0.0, 255.0) as u8,
                        ((b.color[1] as f32) * h_tint).clamp(0.0, 255.0) as u8,
                        ((b.color[2] as f32) * h_tint).clamp(0.0, 255.0) as u8,
                    ];
                }
            }

            if local_fwd.abs() < 0.75 && local_left.abs() < 0.45 {
                col = if local_fwd > 0.3 { [72, 232, 180] } else { [56, 152, 248] };
            }
            if let Some(goal) = nav_goal {
                if (wx - goal.x).hypot(wy - goal.y) < 0.85 {
                    col = [255, 196, 48];
                }
            }

            let o = (py * w + px) * 3;
            rgb[o] = col[0];
            rgb[o + 1] = col[1];
            rgb[o + 2] = col[2];
        }
    }
    rgb
}

pub(super) fn encode_camera_frame(
    video_codec: u8,
    rgb: &[u8],
    width: usize,
    height: usize,
    jpeg_q: u8,
) -> (u8, Vec<u8>) {
    if video_codec == VIDEO_CODEC_H264_ANNEXB {
        (VIDEO_CODEC_H264_ANNEXB, encode_rgb24_to_h264_annexb(rgb, width, height))
    } else {
        (VIDEO_CODEC_JPEG, encode_rgb24_to_jpeg(width as u32, height as u32, rgb, jpeg_q))
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn emit_camera_events(
    boxes: &[SceneBox],
    extrinsics: &ExtrinsicsConfig,
    nav_goal: Option<NavGoal>,
    video_codec: u8,
    cam_seq: u32,
    sample: &TrajectorySample,
    events: &mut Vec<AdapterEvent>,
) {
    // cam_id=0: front_wide (320x240)
    let front_rgb = render_synthetic_camera(boxes, extrinsics, sample);
    let (codec, front_data) = encode_camera_frame(video_codec, &front_rgb, CAM_W, CAM_H, 72);
    events.push(AdapterEvent::CompressedVideoFrame {
        timestamp_ns: sample.ts_ns,
        cam_id: 0,
        codec,
        raw_kb: ((CAM_W * CAM_H * 3) / 1024) as u16,
        width: CAM_W as u32,
        height: CAM_H as u32,
        frame_seq: cam_seq,
        data: front_data,
    });
    events.push(AdapterEvent::CameraRgb24 {
        timestamp_ns: sample.ts_ns,
        width: CAM_W as u32,
        height: CAM_H as u32,
        frame_seq: cam_seq,
        rgb24: front_rgb,
    });

    let sub_raw_kb = ((SUB_CAM_W * SUB_CAM_H * 3) / 1024) as u16;
    // cam_id=1: wrist_left (240x180)
    let wl_rgb = render_perspective_camera(
        boxes, sample, SUB_CAM_W, SUB_CAM_H, [0.32, 0.36, 0.14], -0.38, 0.22, 180.0, 180.0,
    );
    let (codec, wl_data) = encode_camera_frame(video_codec, &wl_rgb, SUB_CAM_W, SUB_CAM_H, 70);
    events.push(AdapterEvent::CompressedVideoFrame {
        timestamp_ns: sample.ts_ns,
        cam_id: 1,
        codec,
        raw_kb: sub_raw_kb,
        width: SUB_CAM_W as u32,
        height: SUB_CAM_H as u32,
        frame_seq: cam_seq,
        data: wl_data,
    });

    // cam_id=2: wrist_right (240x180)
    let wr_rgb = render_perspective_camera(
        boxes, sample, SUB_CAM_W, SUB_CAM_H, [0.32, -0.36, 0.14], 0.38, 0.22, 180.0, 180.0,
    );
    let (codec, wr_data) = encode_camera_frame(video_codec, &wr_rgb, SUB_CAM_W, SUB_CAM_H, 70);
    events.push(AdapterEvent::CompressedVideoFrame {
        timestamp_ns: sample.ts_ns,
        cam_id: 2,
        codec,
        raw_kb: sub_raw_kb,
        width: SUB_CAM_W as u32,
        height: SUB_CAM_H as u32,
        frame_seq: cam_seq,
        data: wr_data,
    });

    // cam_id=3: overhead_bev (240x180)
    let bev_rgb = render_overhead_bev(boxes, nav_goal, sample, SUB_CAM_W, SUB_CAM_H);
    let (codec, bev_data) = encode_camera_frame(video_codec, &bev_rgb, SUB_CAM_W, SUB_CAM_H, 72);
    events.push(AdapterEvent::CompressedVideoFrame {
        timestamp_ns: sample.ts_ns,
        cam_id: 3,
        codec,
        raw_kb: sub_raw_kb,
        width: SUB_CAM_W as u32,
        height: SUB_CAM_H as u32,
        frame_seq: cam_seq,
        data: bev_data,
    });
}

#[allow(clippy::too_many_arguments)]
fn rasterize_clipped_tri(
    tri: [[f32; 3]; 3],
    color: [u8; 3],
    windowed: bool,
    cam_w: usize,
    cam_h: usize,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    zbuf: &mut [f32],
    rgb: &mut [u8],
) {
    const NEAR: f32 = 0.28;
    let mut clipped = [[0.0f32; 3]; 4];
    let mut count = 0usize;

    for i in 0..3 {
        let a = tri[i];
        let b = tri[(i + 1) % 3];
        let a_in = a[2] >= NEAR;
        let b_in = b[2] >= NEAR;
        if a_in && count < 4 {
            clipped[count] = a;
            count += 1;
        }
        if a_in != b_in && count < 4 {
            let t = (NEAR - a[2]) / (b[2] - a[2]);
            clipped[count] = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), NEAR];
            count += 1;
        }
    }

    if count < 3 {
        return;
    }
    rasterize_screen_tri([clipped[0], clipped[1], clipped[2]], color, windowed, cam_w, cam_h, fx, fy, cx, cy, zbuf, rgb);
    if count == 4 {
        rasterize_screen_tri([clipped[0], clipped[2], clipped[3]], color, windowed, cam_w, cam_h, fx, fy, cx, cy, zbuf, rgb);
    }
}

#[allow(clippy::too_many_arguments)]
fn rasterize_screen_tri(
    tri: [[f32; 3]; 3],
    color: [u8; 3],
    windowed: bool,
    cam_w: usize,
    cam_h: usize,
    fx: f32,
    fy: f32,
    cx: f32,
    cy: f32,
    zbuf: &mut [f32],
    rgb: &mut [u8],
) {
    let p0 = [fx * tri[0][0] / tri[0][2] + cx, fy * tri[0][1] / tri[0][2] + cy];
    let p1 = [fx * tri[1][0] / tri[1][2] + cx, fy * tri[1][1] / tri[1][2] + cy];
    let p2 = [fx * tri[2][0] / tri[2][2] + cx, fy * tri[2][1] / tri[2][2] + cy];

    let area = edge_fn(p0, p1, p2);
    if area.abs() < 0.25 {
        return;
    }
    let inv_area = 1.0 / area;

    let min_x = p0[0].min(p1[0]).min(p2[0]).floor().max(0.0) as i32;
    let max_x = p0[0].max(p1[0]).max(p2[0]).ceil().min((cam_w - 1) as f32) as i32;
    let min_y = p0[1].min(p1[1]).min(p2[1]).floor().max(0.0) as i32;
    let max_y = p0[1].max(p1[1]).max(p2[1]).ceil().min((cam_h - 1) as f32) as i32;
    if min_x > max_x || min_y > max_y {
        return;
    }

    let iz0 = 1.0 / tri[0][2];
    let iz1 = 1.0 / tri[1][2];
    let iz2 = 1.0 / tri[2][2];

    for py in min_y..=max_y {
        let fy_p = py as f32 + 0.5;
        for px in min_x..=max_x {
            let p = [px as f32 + 0.5, fy_p];
            let w0 = edge_fn(p1, p2, p) * inv_area;
            let w1 = edge_fn(p2, p0, p) * inv_area;
            let w2 = 1.0 - w0 - w1;
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            let inv_z = w0 * iz0 + w1 * iz1 + w2 * iz2;
            if inv_z <= 0.0 {
                continue;
            }
            let z = 1.0 / inv_z;
            let idx = (py as usize) * cam_w + (px as usize);
            if z < zbuf[idx] {
                zbuf[idx] = z;
                let fog = (1.0 - (z / 52.0).clamp(0.0, 0.72)).max(0.28);
                let mut r = color[0] as f32 * fog;
                let mut g = color[1] as f32 * fog;
                let mut b = color[2] as f32 * fog;
                if windowed && ((py % 14) > 3 && (py % 14) < 11) && ((px % 10) > 1 && (px % 10) < 8) {
                    r = r * 0.45 + 34.0;
                    g = g * 0.52 + 54.0;
                    b = b * 0.65 + 78.0;
                }
                let o = idx * 3;
                rgb[o] = r.clamp(0.0, 255.0) as u8;
                rgb[o + 1] = g.clamp(0.0, 255.0) as u8;
                rgb[o + 2] = b.clamp(0.0, 255.0) as u8;
            }
        }
    }
}

#[inline]
fn edge_fn(a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> f32 {
    (c[0] - a[0]) * (b[1] - a[1]) - (c[1] - a[1]) * (b[0] - a[0])
}
