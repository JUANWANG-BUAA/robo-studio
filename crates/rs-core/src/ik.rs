//! Pure-Rust 6-DoF Damped-Least-Squares (Levenberg-Marquardt) Inverse Kinematics
//! solver for the built-in SO-101 robotic arm (`ik`).
//!
//! Kinematic model (ROS Z-up `base_link` frame):
//! - Deck mount at `z = 0.36 m`, base pedestal height `0.09 m` => shoulder pivot at `[0.0, 0.0, 0.45]`.
//! - `shoulder_pan`  (`q0`): revolute about +Z, limits `[-2.2, 2.2]` rad.
//! - `shoulder_lift` (`q1`): revolute about +Y, limits `[-1.8, 1.8]` rad, upper arm `L1 = 0.28 m` along +Z.
//! - `elbow_flex`    (`q2`): revolute about +Y, limits `[-2.2, 2.2]` rad, forearm `L2 = 0.24 m` along +Z.
//! - `wrist_flex`    (`q3`): revolute about +Y, limits `[-1.8, 1.8]` rad, wrist+gripper `L3 = 0.14 m` along +Z.
//! - `wrist_roll`    (`q4`): revolute about tool +Z, limits `[-3.14, 3.14]` rad.
//! - `gripper`       (`q5`): jaw opening, limits `[-0.2, 1.25]` rad (preserved from seed).
//!
//! Both robot-base-frame (`forward_kinematics_so101`, `solve_ik_so101`) and world-relative
//! (`forward_kinematics_so101_world`, `solve_ik_so101_world`) entry points are provided.

use serde::{Deserialize, Serialize};

pub const SO101_JOINT_NAMES: [&str; 6] = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
];

pub const SO101_JOINT_LIMITS: [(f32, f32); 6] = [
    (-2.2, 2.2),
    (-1.8, 1.8),
    (-2.2, 2.2),
    (-1.8, 1.8),
    (-3.14, 3.14),
    (-0.2, 1.25),
];

pub const SO101_DECK_Z_M: f32 = 0.36;
pub const SO101_BASE_HEIGHT_M: f32 = 0.09;
pub const SO101_SHOULDER_Z_M: f32 = SO101_DECK_Z_M + SO101_BASE_HEIGHT_M;
pub const SO101_L1_M: f32 = 0.28;
pub const SO101_L2_M: f32 = 0.24;
pub const SO101_L3_M: f32 = 0.14;

const CONVERGE_TOL_M: f64 = 0.0005; // 0.5 mm internal early-stop target
const CONVERGE_REPORT_MM: f32 = 2.0;
const MAX_STEP_RAD: f64 = 0.45;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IkSolution {
    pub joints: [f32; 6],
    pub names: Vec<String>,
    pub achieved_ee: [f32; 3],
    pub target_ee: [f32; 3],
    pub pos_error_mm: f32,
    pub iterations: usize,
    pub converged: bool,
    pub manipulability: f32,
}

#[inline]
pub fn clamp_so101_joints(joints: &[f32; 6]) -> [f32; 6] {
    let mut out = [0.0f32; 6];
    for i in 0..6 {
        let v = if joints[i].is_finite() {
            joints[i]
        } else {
            0.0
        };
        let (lo, hi) = SO101_JOINT_LIMITS[i];
        out[i] = v.clamp(lo, hi);
    }
    out
}

/// Forward kinematics for the 6-DoF SO-101 arm returning the end-effector `[x, y, z]`
/// position (meters) in the robot `base_link` frame.
#[inline]
pub fn forward_kinematics_so101(joints: &[f32; 6]) -> [f32; 3] {
    let p = fk_f64(&[
        joints[0] as f64,
        joints[1] as f64,
        joints[2] as f64,
        joints[3] as f64,
        joints[4] as f64,
    ]);
    [p[0] as f32, p[1] as f32, p[2] as f32]
}

/// Forward kinematics transformed into the world frame given the mobile base pose
/// `(base_pos, base_yaw_rad)`.
#[inline]
pub fn forward_kinematics_so101_world(
    joints: &[f32; 6],
    base_pos: [f32; 3],
    base_yaw_rad: f32,
) -> [f32; 3] {
    let local = forward_kinematics_so101(joints);
    let (sy, cy) = base_yaw_rad.sin_cos();
    [
        base_pos[0] + cy * local[0] - sy * local[1],
        base_pos[1] + sy * local[0] + cy * local[1],
        base_pos[2] + local[2],
    ]
}

/// Transforms a world-frame `[x, y, z]` target into the robot `base_link` frame.
#[inline]
pub fn world_to_base_frame(
    world_target: [f32; 3],
    base_pos: [f32; 3],
    base_yaw_rad: f32,
) -> [f32; 3] {
    let dx = world_target[0] - base_pos[0];
    let dy = world_target[1] - base_pos[1];
    let dz = world_target[2] - base_pos[2];
    let (sy, cy) = base_yaw_rad.sin_cos();
    [cy * dx + sy * dy, -sy * dx + cy * dy, dz]
}

#[inline]
fn fk_f64(q: &[f64; 5]) -> [f64; 3] {
    let q0 = q[0];
    let t1 = q[1];
    let t2 = q[1] + q[2];
    let t3 = t2 + q[3];
    let l1 = SO101_L1_M as f64;
    let l2 = SO101_L2_M as f64;
    let l3 = SO101_L3_M as f64;
    let z0 = SO101_SHOULDER_Z_M as f64;

    let r = l1 * t1.sin() + l2 * t2.sin() + l3 * t3.sin();
    let z = z0 + l1 * t1.cos() + l2 * t2.cos() + l3 * t3.cos();
    let (s0, c0) = q0.sin_cos();
    [r * c0, r * s0, z]
}

#[inline]
fn jacobian_f64(q: &[f64; 5]) -> [[f64; 5]; 3] {
    let q0 = q[0];
    let t1 = q[1];
    let t2 = q[1] + q[2];
    let t3 = t2 + q[3];
    let l1 = SO101_L1_M as f64;
    let l2 = SO101_L2_M as f64;
    let l3 = SO101_L3_M as f64;

    let (s0, c0) = q0.sin_cos();
    let (s1, c1) = t1.sin_cos();
    let (s2, c2) = t2.sin_cos();
    let (s3, c3) = t3.sin_cos();

    let r = l1 * s1 + l2 * s2 + l3 * s3;
    let dr3 = l3 * c3;
    let dz3 = -l3 * s3;
    let dr2 = l2 * c2 + dr3;
    let dz2 = -l2 * s2 + dz3;
    let dr1 = l1 * c1 + dr2;
    let dz1 = -l1 * s1 + dz2;

    [
        [-r * s0, dr1 * c0, dr2 * c0, dr3 * c0, 0.0],
        [r * c0, dr1 * s0, dr2 * s0, dr3 * s0, 0.0],
        [0.0, dz1, dz2, dz3, 0.0],
    ]
}

/// Analytical 3×5 position Jacobian `J = d(ee_pos)/d(q0..q4)` in `base_link` frame.
pub fn compute_position_jacobian_so101(joints: &[f32; 6]) -> [[f32; 5]; 3] {
    let j = jacobian_f64(&[
        joints[0] as f64,
        joints[1] as f64,
        joints[2] as f64,
        joints[3] as f64,
        joints[4] as f64,
    ]);
    let mut out = [[0.0f32; 5]; 3];
    for r in 0..3 {
        for c in 0..5 {
            out[r][c] = j[r][c] as f32;
        }
    }
    out
}

/// Computes `J * J^T` (symmetric 3×3 matrix) for a 3×5 Jacobian.
#[inline]
fn jjt_3x3(j: &[[f64; 5]; 3]) -> [[f64; 3]; 3] {
    let mut m = [[0.0f64; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            let mut sum = 0.0;
            for k in 0..5 {
                sum += j[r][k] * j[c][k];
            }
            m[r][c] = sum;
        }
    }
    m
}

/// Analytic 3×3 determinant.
#[inline]
fn det_3x3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// Analytic 3×3 matrix inverse using exact cofactors. Returns `None` if singular.
#[inline]
fn invert_3x3(m: &[[f64; 3]; 3]) -> Option<[[f64; 3]; 3]> {
    let c00 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
    let c01 = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]);
    let c02 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
    let det = m[0][0] * c00 + m[0][1] * c01 + m[0][2] * c02;
    if !det.is_finite() || det.abs() < 1e-18 {
        return None;
    }
    let inv = 1.0 / det;
    let c10 = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]);
    let c11 = m[0][0] * m[2][2] - m[0][2] * m[2][0];
    let c12 = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]);
    let c20 = m[0][1] * m[1][2] - m[0][2] * m[1][1];
    let c21 = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]);
    let c22 = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    Some([
        [c00 * inv, c10 * inv, c20 * inv],
        [c01 * inv, c11 * inv, c21 * inv],
        [c02 * inv, c12 * inv, c22 * inv],
    ])
}

/// Yoshikawa manipulability index `sqrt(det(J * J^T))` for a 3×5 position Jacobian.
pub fn yoshikawa_manipulability(j: &[[f32; 5]; 3]) -> f32 {
    let mut jf = [[0.0f64; 5]; 3];
    for r in 0..3 {
        for c in 0..5 {
            jf[r][c] = j[r][c] as f64;
        }
    }
    let det = det_3x3(&jjt_3x3(&jf));
    if det.is_finite() && det > 0.0 {
        det.sqrt() as f32
    } else {
        0.0
    }
}

#[inline]
fn err_norm(target: [f64; 3], cur: [f64; 3]) -> ([f64; 3], f64) {
    let e = [target[0] - cur[0], target[1] - cur[1], target[2] - cur[2]];
    let n = (e[0] * e[0] + e[1] * e[1] + e[2] * e[2]).sqrt();
    (e, n)
}

#[inline]
fn clamp_q5(q: &mut [f64; 5]) {
    for i in 0..5 {
        let (lo, hi) = SO101_JOINT_LIMITS[i];
        q[i] = if q[i].is_finite() {
            q[i].clamp(lo as f64, hi as f64)
        } else {
            0.0
        };
    }
}

/// Runs a single Levenberg-Marquardt (DLS) pass from `init_q` for up to `budget` iterations.
/// Returns `(best_q, best_err_m, iters_used)`.
fn run_dls_pass(target: [f64; 3], init_q: [f64; 5], budget: usize) -> ([f64; 5], f64, usize) {
    let mut q = init_q;
    clamp_q5(&mut q);
    let mut cur = fk_f64(&q);
    let (mut e, mut err) = err_norm(target, cur);
    let mut lambda = 0.04f64;
    let mut iters = 0usize;

    while iters < budget && err > CONVERGE_TOL_M {
        iters += 1;
        let j = jacobian_f64(&q);
        let jjt = jjt_3x3(&j);
        let lam2 = lambda * lambda;
        let a = [
            [jjt[0][0] + lam2, jjt[0][1], jjt[0][2]],
            [jjt[1][0], jjt[1][1] + lam2, jjt[1][2]],
            [jjt[2][0], jjt[2][1], jjt[2][2] + lam2],
        ];
        let Some(a_inv) = invert_3x3(&a) else {
            lambda = (lambda * 4.0).min(10.0);
            continue;
        };

        // w = (J J^T + lambda^2 I)^(-1) * e
        let w = [
            a_inv[0][0] * e[0] + a_inv[0][1] * e[1] + a_inv[0][2] * e[2],
            a_inv[1][0] * e[0] + a_inv[1][1] * e[1] + a_inv[1][2] * e[2],
            a_inv[2][0] * e[0] + a_inv[2][1] * e[1] + a_inv[2][2] * e[2],
        ];

        // dq = J^T * w
        let mut dq = [0.0f64; 5];
        let mut max_abs = 0.0f64;
        for col in 0..5 {
            let v = j[0][col] * w[0] + j[1][col] * w[1] + j[2][col] * w[2];
            dq[col] = v;
            max_abs = max_abs.max(v.abs());
        }
        if max_abs > MAX_STEP_RAD {
            let scale = MAX_STEP_RAD / max_abs;
            for v in &mut dq {
                *v *= scale;
            }
        }

        let mut cand = q;
        for i in 0..5 {
            cand[i] += dq[i];
        }
        clamp_q5(&mut cand);

        let cand_ee = fk_f64(&cand);
        let (cand_e, cand_err) = err_norm(target, cand_ee);
        if cand_err < err {
            let progress = err - cand_err;
            q = cand;
            cur = cand_ee;
            e = cand_e;
            err = cand_err;
            lambda = (lambda * 0.5).max(1e-4);
            if progress < 1e-7 && err > 0.01 && lambda <= 2e-4 {
                // Local minimum or workspace boundary reached cleanly
                break;
            }
        } else {
            lambda = (lambda * 2.5).min(10.0);
            if lambda >= 9.99 {
                break;
            }
        }
        let _ = cur;
    }

    (q, err, iters)
}

/// Solves 6-DoF position IK for the SO-101 arm in `base_link` frame using Damped Least Squares
/// (Levenberg-Marquardt) with adaptive damping and joint-limit clamping.
///
/// Preserves the seed `gripper` opening (`joints[5]`, clamped to its valid limit).
pub fn solve_ik_so101(
    target: [f32; 3],
    seed_joints: &[f32; 6],
    max_iters: usize,
) -> IkSolution {
    let safe_target = [
        if target[0].is_finite() { target[0] } else { 0.0 },
        if target[1].is_finite() { target[1] } else { 0.0 },
        if target[2].is_finite() {
            target[2]
        } else {
            SO101_SHOULDER_Z_M
        },
    ];
    let target_f64 = [
        safe_target[0] as f64,
        safe_target[1] as f64,
        safe_target[2] as f64,
    ];
    let seed = clamp_so101_joints(seed_joints);
    let gripper = seed[5];
    let budget = max_iters.max(1);

    // Detect exact straight-up singularity in the seed (r == 0) so DLS has non-zero yaw gradient
    let mut seed5 = [
        seed[0] as f64,
        seed[1] as f64,
        seed[2] as f64,
        seed[3] as f64,
        seed[4] as f64,
    ];
    let target_r = target_f64[0].hypot(target_f64[1]);
    let seed_ee = fk_f64(&seed5);
    let seed_r = seed_ee[0].hypot(seed_ee[1]);
    if seed_r < 1e-3 && target_r > 1e-3 {
        let pan = target_f64[1].atan2(target_f64[0]);
        let (lo0, hi0) = SO101_JOINT_LIMITS[0];
        if pan >= lo0 as f64 && pan <= hi0 as f64 {
            seed5[0] = pan;
            seed5[1] = 0.25;
            seed5[2] = 0.35;
        } else {
            seed5[0] = (-target_f64[1]).atan2(-target_f64[0]).clamp(lo0 as f64, hi0 as f64);
            seed5[1] = -0.25;
            seed5[2] = -0.35;
        }
    }

    // Pass 1: primary seed (uses full budget if converging; splits budget on fallback)
    let first_budget = if budget >= 24 {
        (budget * 2) / 3
    } else {
        budget
    };
    let (mut best_q, mut best_err, mut total_iters) =
        run_dls_pass(target_f64, seed5, first_budget);

    // Optional deterministic geometric warm-start fallback if Pass 1 hit a local minimum or wrong branch
    if best_err > CONVERGE_TOL_M && total_iters < budget {
        let (lo0, hi0) = SO101_JOINT_LIMITS[0];
        let fwd_pan = target_f64[1].atan2(target_f64[0]);
        let rev_pan = (-target_f64[1]).atan2(-target_f64[0]);
        let dz = target_f64[2] - SO101_SHOULDER_Z_M as f64;
        let elev_angle = target_r.atan2(dz).clamp(-1.4, 1.4);

        let mut alt_seeds: Vec<[f64; 5]> = Vec::with_capacity(2);
        if fwd_pan >= lo0 as f64 && fwd_pan <= hi0 as f64 {
            alt_seeds.push([
                fwd_pan,
                (elev_angle - 0.35).clamp(-1.6, 1.6),
                0.75,
                0.15,
                seed5[4],
            ]);
        }
        if rev_pan >= lo0 as f64 && rev_pan <= hi0 as f64 {
            alt_seeds.push([
                rev_pan,
                (-elev_angle + 0.35).clamp(-1.6, 1.6),
                -0.75,
                -0.15,
                seed5[4],
            ]);
        }

        for alt in alt_seeds {
            if best_err <= CONVERGE_TOL_M || total_iters >= budget {
                break;
            }
            let rem = budget - total_iters;
            let (cand_q, cand_err, used) = run_dls_pass(target_f64, alt, rem);
            total_iters += used;
            if cand_err < best_err {
                best_q = cand_q;
                best_err = cand_err;
            }
        }
    }

    let final_joints = clamp_so101_joints(&[
        best_q[0] as f32,
        best_q[1] as f32,
        best_q[2] as f32,
        best_q[3] as f32,
        best_q[4] as f32,
        gripper,
    ]);
    let achieved_ee = forward_kinematics_so101(&final_joints);
    let dx = achieved_ee[0] - safe_target[0];
    let dy = achieved_ee[1] - safe_target[1];
    let dz = achieved_ee[2] - safe_target[2];
    let pos_error_mm = (dx * dx + dy * dy + dz * dz).sqrt() * 1000.0;
    let j = compute_position_jacobian_so101(&final_joints);
    let manipulability = yoshikawa_manipulability(&j);

    IkSolution {
        joints: final_joints,
        names: SO101_JOINT_NAMES.iter().map(|s| (*s).to_string()).collect(),
        achieved_ee,
        target_ee: safe_target,
        pos_error_mm,
        iterations: total_iters,
        converged: pos_error_mm <= CONVERGE_REPORT_MM,
        manipulability,
    }
}

/// Solves 6-DoF SO-101 IK for a world-frame target given the mobile base `(base_pos, base_yaw_rad)`.
/// The returned `achieved_ee` and `target_ee` are expressed in the world frame.
pub fn solve_ik_so101_world(
    world_target: [f32; 3],
    base_pos: [f32; 3],
    base_yaw_rad: f32,
    seed_joints: &[f32; 6],
    max_iters: usize,
) -> IkSolution {
    let local_target = world_to_base_frame(world_target, base_pos, base_yaw_rad);
    let mut sol = solve_ik_so101(local_target, seed_joints, max_iters);
    sol.achieved_ee = forward_kinematics_so101_world(&sol.joints, base_pos, base_yaw_rad);
    sol.target_ee = world_target;
    sol
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analytical_jacobian_matches_central_finite_differences() {
        let q = [0.42f32, 0.55, 0.68, -0.35, 0.25, 0.60];
        let j = compute_position_jacobian_so101(&q);
        let eps = 1e-4f32;
        for col in 0..5 {
            let mut qp = q;
            let mut qm = q;
            qp[col] += eps;
            qm[col] -= eps;
            let fp = forward_kinematics_so101(&qp);
            let fm = forward_kinematics_so101(&qm);
            for row in 0..3 {
                let fd = (fp[row] - fm[row]) / (2.0 * eps);
                assert!(
                    (j[row][col] - fd).abs() < 2e-3,
                    "Jacobian mismatch at ({row},{col}): analytical={} fd={fd}",
                    j[row][col]
                );
            }
        }
        assert!(yoshikawa_manipulability(&j) > 0.0);
    }

    #[test]
    fn fk_then_ik_roundtrip_converges_across_ten_diverse_targets() {
        let ground_truth_configs: [[f32; 6]; 10] = [
            [0.0, 0.45, 0.65, 0.20, 0.0, 0.55],
            [0.55, 0.35, 0.85, -0.25, 0.30, 0.80],
            [-0.75, 0.60, 0.50, 0.40, -0.50, 0.20],
            [1.25, 0.25, 1.05, -0.45, 0.80, 0.65],
            [-1.40, 0.70, 0.40, 0.35, -1.10, 0.10],
            [0.20, -0.35, -0.70, -0.25, 0.15, 0.95],
            [1.85, 0.50, 0.60, 0.10, 0.0, 0.45],
            [-1.95, 0.40, 0.90, -0.30, 0.40, 0.75],
            [0.85, 0.95, 0.35, -0.50, -0.20, 0.30],
            [-0.35, 0.15, 1.35, 0.55, 1.20, 1.10],
        ];
        let seed = [0.1f32, 0.3, 0.5, 0.1, 0.0, 0.77];

        for (idx, cfg) in ground_truth_configs.iter().enumerate() {
            let target = forward_kinematics_so101(cfg);
            let sol = solve_ik_so101(target, &seed, 40);
            assert!(
                sol.converged,
                "target #{idx} ({target:?}) failed to converge: err={:.3}mm iters={}",
                sol.pos_error_mm, sol.iterations
            );
            assert!(
                sol.pos_error_mm < 2.0,
                "target #{idx} error {:.3}mm >= 2.0mm",
                sol.pos_error_mm
            );
            assert!(
                sol.iterations < 40,
                "target #{idx} took {} iterations (expected < 40)",
                sol.iterations
            );
            assert!((sol.joints[5] - seed[5]).abs() < 1e-6, "gripper must be preserved");
            assert_eq!(sol.names.len(), 6);
            for j in 0..6 {
                let (lo, hi) = SO101_JOINT_LIMITS[j];
                assert!(
                    sol.joints[j].is_finite() && sol.joints[j] >= lo && sol.joints[j] <= hi,
                    "joint {j} out of bounds: {}",
                    sol.joints[j]
                );
            }
            let fk_check = forward_kinematics_so101(&sol.joints);
            let fk_diff_mm = ((fk_check[0] - sol.achieved_ee[0]).powi(2)
                + (fk_check[1] - sol.achieved_ee[1]).powi(2)
                + (fk_check[2] - sol.achieved_ee[2]).powi(2))
            .sqrt()
                * 1000.0;
            assert!(fk_diff_mm < 0.01);
        }

        // Also test starting from exact [0; 6] straight-up singularity
        let target = forward_kinematics_so101(&ground_truth_configs[3]);
        let sol_zero_seed = solve_ik_so101(target, &[0.0; 6], 40);
        assert!(sol_zero_seed.converged && sol_zero_seed.pos_error_mm < 2.0);
    }

    #[test]
    fn world_frame_ik_roundtrips_with_base_pose() {
        let base_pos = [3.5f32, -2.1, 0.0];
        let base_yaw = 1.15f32;
        let q_true = [0.6f32, 0.5, 0.7, -0.2, 0.0, 0.5];
        let world_target = forward_kinematics_so101_world(&q_true, base_pos, base_yaw);
        let sol = solve_ik_so101_world(world_target, base_pos, base_yaw, &[0.0; 6], 40);
        assert!(sol.converged && sol.pos_error_mm < 2.0);
        let dist_mm = ((sol.achieved_ee[0] - world_target[0]).powi(2)
            + (sol.achieved_ee[1] - world_target[1]).powi(2)
            + (sol.achieved_ee[2] - world_target[2]).powi(2))
        .sqrt()
            * 1000.0;
        assert!(dist_mm < 2.0);
    }

    #[test]
    fn unreachable_target_clamps_cleanly_without_nan_or_limit_violation() {
        let far_target = [4.5f32, -3.2, 2.8];
        let seed = [0.2f32, 0.3, 0.4, 0.1, 0.0, 0.5];
        let sol = solve_ik_so101(far_target, &seed, 60);

        assert!(!sol.converged);
        assert!(sol.pos_error_mm.is_finite() && sol.pos_error_mm > 1000.0);
        assert!(sol.manipulability.is_finite() && sol.manipulability >= 0.0);
        for v in sol.achieved_ee {
            assert!(v.is_finite());
        }
        for i in 0..6 {
            let (lo, hi) = SO101_JOINT_LIMITS[i];
            assert!(
                sol.joints[i].is_finite() && sol.joints[i] >= lo && sol.joints[i] <= hi,
                "joint {i} violated limit: {}",
                sol.joints[i]
            );
        }
        // End effector must remain within the physical max reach sphere around shoulder pivot
        let max_reach = SO101_L1_M + SO101_L2_M + SO101_L3_M + 1e-4;
        let dist_from_shoulder = (sol.achieved_ee[0].powi(2)
            + sol.achieved_ee[1].powi(2)
            + (sol.achieved_ee[2] - SO101_SHOULDER_Z_M).powi(2))
        .sqrt();
        assert!(dist_from_shoulder <= max_reach);
    }
}
