//! SLAM PoseGraph structures and trajectory accuracy evaluation (ATE / RPE).

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseGraphNode {
    pub id: u32,
    pub ts_ns: u64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
    /// 1-sigma standard deviation `[sx, sy, sz]` in meters
    pub cov: [f64; 3],
    pub ate_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PoseGraphEdge {
    pub from: u32,
    pub to: u32,
    /// `"odom"` | `"loop"` | `"gps"`
    pub kind: String,
    pub residual: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseGraphStats {
    pub ate_rmse_m: f64,
    pub ate_max_m: f64,
    pub rpe_rmse_m: f64,
    pub loop_closures: u32,
    pub degeneracy: f64,
    pub map_points: u64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PoseGraph {
    pub nodes: Vec<PoseGraphNode>,
    pub edges: Vec<PoseGraphEdge>,
    pub gt_path: Vec<[f64; 3]>,
    pub stats: PoseGraphStats,
}

/// Computes Absolute Trajectory Error (`ate_rmse`, `ate_max`) and Relative Pose Error (`rpe_rmse`)
/// between aligned `estimated` and `gt` 3D trajectories.
pub fn compute_ate_rpe(estimated: &[[f64; 3]], gt: &[[f64; 3]]) -> (f64, f64, f64) {
    let n = estimated.len().min(gt.len());
    if n == 0 {
        return (0.0, 0.0, 0.0);
    }

    let mut ate_sq_sum = 0.0f64;
    let mut ate_max = 0.0f64;
    for i in 0..n {
        let dx = estimated[i][0] - gt[i][0];
        let dy = estimated[i][1] - gt[i][1];
        let dz = estimated[i][2] - gt[i][2];
        let err = (dx * dx + dy * dy + dz * dz).sqrt();
        ate_sq_sum += err * err;
        if err > ate_max {
            ate_max = err;
        }
    }
    let ate_rmse = (ate_sq_sum / n as f64).sqrt();

    if n < 2 {
        return (ate_rmse, ate_max, 0.0);
    }

    let mut rpe_sq_sum = 0.0f64;
    for i in 1..n {
        let est_dx = estimated[i][0] - estimated[i - 1][0];
        let est_dy = estimated[i][1] - estimated[i - 1][1];
        let est_dz = estimated[i][2] - estimated[i - 1][2];

        let gt_dx = gt[i][0] - gt[i - 1][0];
        let gt_dy = gt[i][1] - gt[i - 1][1];
        let gt_dz = gt[i][2] - gt[i - 1][2];

        let ex = est_dx - gt_dx;
        let ey = est_dy - gt_dy;
        let ez = est_dz - gt_dz;
        rpe_sq_sum += ex * ex + ey * ey + ez * ez;
    }
    let rpe_rmse = (rpe_sq_sum / (n - 1) as f64).sqrt();
    (ate_rmse, ate_max, rpe_rmse)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ate_rpe_matches_exact_analytical_values() {
        let gt = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]];
        let est = vec![[0.0, 0.1, 0.0], [1.0, 0.1, 0.0], [2.0, 0.1, 0.0]];
        let (ate_rmse, ate_max, rpe_rmse) = compute_ate_rpe(&est, &gt);
        assert!((ate_rmse - 0.1).abs() < 1e-9);
        assert!((ate_max - 0.1).abs() < 1e-9);
        assert!(rpe_rmse.abs() < 1e-9); // Constant offset -> 0 relative error!

        let drifting = vec![[0.0, 0.0, 0.0], [1.0, 0.05, 0.0], [2.0, 0.10, 0.0]];
        let (ate2, max2, rpe2) = compute_ate_rpe(&drifting, &gt);
        assert!(ate2 > 0.05 && ate2 < 0.07);
        assert!((max2 - 0.10).abs() < 1e-9);
        assert!((rpe2 - 0.05).abs() < 1e-9);
    }
}
