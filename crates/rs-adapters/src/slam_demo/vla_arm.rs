//! SO-101 6-DoF robotic arm joint kinematics (sharing `rs_core::ik::forward_kinematics_so101`),
//! VLA 16-step action chunk generator, VLM 2D/3D detections, and interactive NavGoal steering.

use std::f32::consts::PI as PI32;
use std::f64::consts::PI;

use rs_core::ik::{forward_kinematics_so101, SO101_JOINT_NAMES};
use rs_core::store::ExtrinsicsConfig;
use rs_core::wire::{
    JointStatesPayload, NavGoal, VlaActionStep, VlaVlmOverlayPayload, VlmBbox3D, VlmDetection2D,
};

use super::{TrajectorySample, CAM_H, CAM_W, LIDAR_HEIGHT_M, POSE_SAMPLES};

/// Builds articulated 6-DoF `so101_arm` joint states with exact FK end-effector coordinates
/// shared with `rs_core::ik::forward_kinematics_so101`.
pub(super) fn build_joint_states(
    sample: &TrajectorySample,
    joint_override: Option<&[f32]>,
    nav_goal: Option<NavGoal>,
) -> JointStatesPayload {
    let t = sample.ts_ns as f32 * 1e-9;
    let q_arr: [f32; 6] = if let Some(ov) = joint_override {
        let mut p = [0.0f32; 6];
        for (i, dst) in p.iter_mut().enumerate() {
            *dst = ov.get(i).copied().unwrap_or(0.0);
        }
        p
    } else {
        [
            0.55 * (t * 0.45).sin(),
            -0.35 + 0.28 * (t * 0.65).cos(),
            0.75 + 0.32 * (t * 0.55).sin(),
            -0.42 + 0.25 * (t * 0.80).cos(),
            0.40 * (t * 0.90).sin(),
            0.45 + 0.35 * (t * 0.50).sin().abs(),
        ]
    };
    let positions = q_arr.to_vec();
    let velocities = if joint_override.is_some() {
        vec![0.0; 6]
    } else {
        vec![
            0.25 * (t * 0.45).cos(),
            -0.18 * (t * 0.65).sin(),
            0.18 * (t * 0.55).cos(),
            -0.20 * (t * 0.80).sin(),
            0.36 * (t * 0.90).cos(),
            0.15 * (t * 0.50).cos(),
        ]
    };
    let efforts = vec![
        1.4 + 0.6 * q_arr[0].abs(),
        3.2 + 1.1 * q_arr[1].cos().abs(),
        2.1 + 0.8 * q_arr[2].sin().abs(),
        0.9 + 0.3 * q_arr[3].abs(),
        0.5 + 0.2 * q_arr[4].abs(),
        0.4 + 0.7 * q_arr[5],
    ];
    let ee_target = forward_kinematics_so101(&q_arr);

    JointStatesPayload {
        robot_id: "so101_arm".to_string(),
        names: SO101_JOINT_NAMES.iter().map(|s| (*s).to_string()).collect(),
        positions,
        velocities,
        efforts,
        ee_target,
        nav_goal,
    }
}

/// Builds live VLA/VLM semantic 3D bounding boxes, exact camera-projected 2D detections,
/// and a 16-step future trajectory action chunk along the campus figure-8 path (or NavGoal).
pub(super) fn build_vla_vlm_overlay(
    trajectory: &[TrajectorySample],
    sample_idx: usize,
    extrinsics: &ExtrinsicsConfig,
    vla_prompt: &str,
    nav_goal: Option<NavGoal>,
) -> VlaVlmOverlayPayload {
    let sample = trajectory[sample_idx];
    let fx = extrinsics.fx as f32;
    let fy = extrinsics.fy as f32;
    let cx = extrinsics.cx as f32;
    let cy = extrinsics.cy as f32;

    let yaw = sample.yaw_rad as f32;
    let (sin_y, cos_y) = yaw.sin_cos();
    let cam_wx =
        sample.est_pos[0] as f32 + cos_y * (extrinsics.tx as f32) - sin_y * (extrinsics.ty as f32);
    let cam_wy =
        sample.est_pos[1] as f32 + sin_y * (extrinsics.tx as f32) + cos_y * (extrinsics.ty as f32);
    let cam_wz = sample.est_pos[2] as f32 + LIDAR_HEIGHT_M + (extrinsics.tz as f32);

    let bboxes_3d = vec![
        VlmBbox3D {
            id: 1,
            label: "autonomous_shuttle_sw".to_string(),
            confidence: 0.96,
            center: [-10.5, -13.6, 1.12],
            size: [3.8, 1.7, 1.8],
            yaw_rad: 0.0,
        },
        VlmBbox3D {
            id: 2,
            label: "autonomous_shuttle_ne".to_string(),
            confidence: 0.94,
            center: [4.5, 13.6, 1.12],
            size: [3.8, 1.7, 1.8],
            yaw_rad: 0.0,
        },
        VlmBbox3D {
            id: 3,
            label: "skybridge_overpass".to_string(),
            confidence: 0.92,
            center: [0.0, 0.0, 5.7],
            size: [34.0, 4.3, 2.2],
            yaw_rad: 0.0,
        },
        VlmBbox3D {
            id: 4,
            label: "east_courtyard_plinth".to_string(),
            confidence: 0.91,
            center: [8.2, 0.0, 1.6],
            size: [4.0, 4.0, 3.2],
            yaw_rad: 0.0,
        },
        VlmBbox3D {
            id: 5,
            label: "north_research_tower".to_string(),
            confidence: 0.89,
            center: [0.0, 22.25, 5.3],
            size: [44.0, 8.5, 10.6],
            yaw_rad: 0.0,
        },
    ];

    let mut detections_2d = Vec::new();
    for b in &bboxes_3d {
        let hx = b.size[0] * 0.5;
        let hy = b.size[1] * 0.5;
        let hz = b.size[2] * 0.5;
        let mut min_u = f32::INFINITY;
        let mut min_v = f32::INFINITY;
        let mut max_u = f32::NEG_INFINITY;
        let mut max_v = f32::NEG_INFINITY;
        let mut front_corners = 0usize;

        for &sx in &[-1.0f32, 1.0] {
            for &sy in &[-1.0f32, 1.0] {
                for &sz in &[-1.0f32, 1.0] {
                    let wx = b.center[0] + sx * hx;
                    let wy = b.center[1] + sy * hy;
                    let wz = b.center[2] + sz * hz;
                    let dx = wx - cam_wx;
                    let dy = wy - cam_wy;
                    let dz = wz - cam_wz;
                    let rx = cos_y * dx + sin_y * dy;
                    let ry = -sin_y * dx + cos_y * dy;
                    let rz = dz;
                    if rx > 0.5 {
                        front_corners += 1;
                        let u = fx * (-ry / rx) + cx;
                        let v = fy * (-rz / rx) + cy;
                        min_u = min_u.min(u);
                        min_v = min_v.min(v);
                        max_u = max_u.max(u);
                        max_v = max_v.max(v);
                    }
                }
            }
        }
        if front_corners >= 2 {
            let x1 = (min_u / CAM_W as f32).clamp(0.0, 1.0);
            let y1 = (min_v / CAM_H as f32).clamp(0.0, 1.0);
            let x2 = (max_u / CAM_W as f32).clamp(0.0, 1.0);
            let y2 = (max_v / CAM_H as f32).clamp(0.0, 1.0);
            if x2 - x1 > 0.025 && y2 - y1 > 0.025 {
                detections_2d.push(VlmDetection2D {
                    id: b.id,
                    label: b.label.clone(),
                    confidence: b.confidence,
                    bbox_norm: [x1, y1, x2, y2],
                });
            }
        }
    }

    let mut action_chunk = Vec::with_capacity(16);
    if let Some(goal) = nav_goal {
        let sx = sample.est_pos[0] as f32;
        let sy = sample.est_pos[1] as f32;
        let sz = sample.est_pos[2] as f32;
        let dx = goal.x - sx;
        let dy = goal.y - sy;
        let dist = dx.hypot(dy).max(0.05);
        let heading = dy.atan2(dx);
        for step in 0..16u32 {
            let frac = (step as f32 + 1.0) / 16.0;
            let ease = 1.0 - (1.0 - frac).powi(2);
            let px = sx + dx * ease;
            let py = sy + dy * ease;
            let step_yaw = if step >= 12 { goal.yaw } else { heading };
            let vx = (dist / 3.2).clamp(0.3, 2.2) * (1.0 - 0.55 * frac);
            let mut dyaw = step_yaw - sample.yaw_rad as f32;
            while dyaw > PI32 {
                dyaw -= 2.0 * PI32;
            }
            while dyaw < -PI32 {
                dyaw += 2.0 * PI32;
            }
            action_chunk.push(VlaActionStep {
                step,
                x: px,
                y: py,
                z: sz,
                yaw_rad: step_yaw,
                vx,
                yaw_rate: (dyaw * 0.4).clamp(-1.2, 1.2),
                gripper: 0.85,
            });
        }
    } else {
        let step_stride = 4usize;
        for step in 0..16u32 {
            let idx = (sample_idx + (step as usize + 1) * step_stride) % POSE_SAMPLES;
            let prev_idx = (idx + POSE_SAMPLES - 1) % POSE_SAMPLES;
            let cur = trajectory[idx];
            let prev = trajectory[prev_idx];
            let mut dyaw = cur.yaw_rad - prev.yaw_rad;
            while dyaw > PI {
                dyaw -= 2.0 * PI;
            }
            while dyaw < -PI {
                dyaw += 2.0 * PI;
            }
            let yaw_rate = (dyaw / 0.05) as f32;
            action_chunk.push(VlaActionStep {
                step,
                x: cur.est_pos[0] as f32,
                y: cur.est_pos[1] as f32,
                z: cur.est_pos[2] as f32,
                yaw_rad: cur.yaw_rad as f32,
                vx: cur.speed_mps as f32,
                yaw_rate,
                gripper: if cur.degeneracy > 0.35 { 0.25 } else { 0.85 },
            });
        }
    }

    let phase = sample.ts_ns as f64 * 1e-9;
    VlaVlmOverlayPayload {
        prompt: vla_prompt.to_string(),
        policy_name: "RoboVLA-7B-FlowMatch".to_string(),
        vlm_latency_ms: 34.5 + 6.2 * (phase * 0.7).sin() as f32,
        vla_latency_ms: 14.2 + 3.1 * (phase * 1.1).cos() as f32,
        detections_2d,
        bboxes_3d,
        action_chunk,
    }
}
