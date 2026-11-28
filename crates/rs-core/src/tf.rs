//! SE(3) rigid transforms, ZYX Euler <-> Quaternion math, SLERP, and kinematic `TfTree`.

use std::collections::{BTreeMap, HashMap, VecDeque};

use serde::{Deserialize, Serialize};

use crate::wire::TfTransformWire;

/// Rigid 3D transform `T_parent_child` with translation `[x, y, z]` and unit quaternion `[x, y, z, w]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TransformSe3 {
    pub translation: [f64; 3],
    /// Unit quaternion `[x, y, z, w]`
    pub quat_xyzw: [f64; 4],
}

impl Default for TransformSe3 {
    fn default() -> Self {
        Self::identity()
    }
}

impl TransformSe3 {
    pub const fn identity() -> Self {
        Self {
            translation: [0.0, 0.0, 0.0],
            quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        }
    }

    pub fn from_translation_euler_zyx(
        translation: [f64; 3],
        yaw_rad: f64,
        pitch_rad: f64,
        roll_rad: f64,
    ) -> Self {
        Self {
            translation,
            quat_xyzw: euler_zyx_to_quat(yaw_rad, pitch_rad, roll_rad),
        }
    }

    pub fn from_translation_euler_zyx_deg(
        translation: [f64; 3],
        yaw_deg: f64,
        pitch_deg: f64,
        roll_deg: f64,
    ) -> Self {
        Self {
            translation,
            quat_xyzw: euler_zyx_deg_to_quat(yaw_deg, pitch_deg, roll_deg),
        }
    }

    /// Composes `self * rhs` (`T_a_b * T_b_c = T_a_c`).
    pub fn compose(&self, rhs: &Self) -> Self {
        let rotated = rotate_vec3(self.quat_xyzw, rhs.translation);
        Self {
            translation: [
                self.translation[0] + rotated[0],
                self.translation[1] + rotated[1],
                self.translation[2] + rotated[2],
            ],
            quat_xyzw: quat_normalize(quat_mul(self.quat_xyzw, rhs.quat_xyzw)),
        }
    }

    /// Returns inverse transform `T_child_parent`.
    pub fn inverse(&self) -> Self {
        let q_inv = quat_conjugate(quat_normalize(self.quat_xyzw));
        let neg_t = [-self.translation[0], -self.translation[1], -self.translation[2]];
        Self {
            translation: rotate_vec3(q_inv, neg_t),
            quat_xyzw: q_inv,
        }
    }

    /// Linearly interpolates translation and SLERPs rotation (`alpha` clamped to `0..=1`).
    pub fn interpolate(&self, other: &Self, alpha: f64) -> Self {
        let t = alpha.clamp(0.0, 1.0);
        Self {
            translation: [
                self.translation[0] + (other.translation[0] - self.translation[0]) * t,
                self.translation[1] + (other.translation[1] - self.translation[1]) * t,
                self.translation[2] + (other.translation[2] - self.translation[2]) * t,
            ],
            quat_xyzw: quat_slerp(self.quat_xyzw, other.quat_xyzw, t),
        }
    }

    /// Transforms a 3D point `[x, y, z]` (`R * p + t`).
    #[inline]
    pub fn transform_point(&self, p: [f32; 3]) -> [f32; 3] {
        let r = rotate_vec3(self.quat_xyzw, [p[0] as f64, p[1] as f64, p[2] as f64]);
        [
            (r[0] + self.translation[0]) as f32,
            (r[1] + self.translation[1]) as f32,
            (r[2] + self.translation[2]) as f32,
        ]
    }
}

/// Converts intrinsic ZYX Euler angles (yaw, pitch, roll in radians) to `[x, y, z, w]` quaternion.
pub fn euler_zyx_to_quat(yaw_rad: f64, pitch_rad: f64, roll_rad: f64) -> [f64; 4] {
    let (sy, cy) = (yaw_rad * 0.5).sin_cos();
    let (sp, cp) = (pitch_rad * 0.5).sin_cos();
    let (sr, cr) = (roll_rad * 0.5).sin_cos();

    let w = cr * cp * cy + sr * sp * sy;
    let x = sr * cp * cy - cr * sp * sy;
    let y = cr * sp * cy + sr * cp * sy;
    let z = cr * cp * sy - sr * sp * cy;
    quat_normalize([x, y, z, w])
}

/// Converts ZYX Euler angles in degrees to `[x, y, z, w]` quaternion.
pub fn euler_zyx_deg_to_quat(yaw_deg: f64, pitch_deg: f64, roll_deg: f64) -> [f64; 4] {
    euler_zyx_to_quat(
        yaw_deg.to_radians(),
        pitch_deg.to_radians(),
        roll_deg.to_radians(),
    )
}

/// Converts unit quaternion `[x, y, z, w]` to ZYX Euler angles `(yaw, pitch, roll)` in radians.
pub fn quat_to_euler_zyx(q: [f64; 4]) -> (f64, f64, f64) {
    let [x, y, z, w] = quat_normalize(q);
    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll = sinr_cosp.atan2(cosr_cosp);

    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();

    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    let yaw = siny_cosp.atan2(cosy_cosp);

    (yaw, pitch, roll)
}

pub fn quat_normalize(q: [f64; 4]) -> [f64; 4] {
    let norm = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if norm < 1e-12 || !norm.is_finite() {
        [0.0, 0.0, 0.0, 1.0]
    } else {
        [q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm]
    }
}

pub fn quat_conjugate(q: [f64; 4]) -> [f64; 4] {
    [-q[0], -q[1], -q[2], q[3]]
}

pub fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// Shortest-arc spherical linear interpolation between unit quaternions `[x, y, z, w]`.
pub fn quat_slerp(q0: [f64; 4], q1: [f64; 4], alpha: f64) -> [f64; 4] {
    let t = alpha.clamp(0.0, 1.0);
    let a = quat_normalize(q0);
    let mut b = quat_normalize(q1);

    let mut dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    if dot < 0.0 {
        dot = -dot;
        b = [-b[0], -b[1], -b[2], -b[3]];
    }
    if dot > 0.9995 {
        return quat_normalize([
            a[0] + t * (b[0] - a[0]),
            a[1] + t * (b[1] - a[1]),
            a[2] + t * (b[2] - a[2]),
            a[3] + t * (b[3] - a[3]),
        ]);
    }

    let theta = dot.clamp(-1.0, 1.0).acos();
    let sin_theta = theta.sin();
    let w0 = ((1.0 - t) * theta).sin() / sin_theta;
    let w1 = (t * theta).sin() / sin_theta;
    quat_normalize([
        w0 * a[0] + w1 * b[0],
        w0 * a[1] + w1 * b[1],
        w0 * a[2] + w1 * b[2],
        w0 * a[3] + w1 * b[3],
    ])
}

/// Rotates a 3D vector by quaternion `[x, y, z, w]`.
#[inline]
pub fn rotate_vec3(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [qx, qy, qz, qw] = q;
    let tx = 2.0 * (qy * v[2] - qz * v[1]);
    let ty = 2.0 * (qz * v[0] - qx * v[2]);
    let tz = 2.0 * (qx * v[1] - qy * v[0]);
    [
        v[0] + qw * tx + (qy * tz - qz * ty),
        v[1] + qw * ty + (qz * tx - qx * tz),
        v[2] + qw * tz + (qx * ty - qy * tx),
    ]
}

/// Kinematic transform tree supporting arbitrary `parent -> child` lookups via BFS.
#[derive(Debug, Clone, Default)]
pub struct TfTree {
    edges: BTreeMap<(String, String), TransformSe3>,
}

impl TfTree {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_transform(
        &mut self,
        parent: impl Into<String>,
        child: impl Into<String>,
        tf: TransformSe3,
    ) {
        self.edges.insert((parent.into(), child.into()), tf);
    }

    pub fn clear(&mut self) {
        self.edges.clear();
    }

    /// Computes `T_target_source` (transforms a point expressed in `source` into `target`).
    pub fn lookup(&self, target: &str, source: &str) -> Option<TransformSe3> {
        if target == source {
            return Some(TransformSe3::identity());
        }
        // Build undirected adjacency: for each (p, c) -> T_p_c,
        // edge p -> c carries T_p_c and edge c -> p carries T_c_p = inv(T_p_c).
        let mut adj: HashMap<&str, Vec<(&str, TransformSe3)>> = HashMap::new();
        for ((p, c), &tf) in &self.edges {
            adj.entry(p.as_str()).or_default().push((c.as_str(), tf));
            adj.entry(c.as_str())
                .or_default()
                .push((p.as_str(), tf.inverse()));
        }

        let mut visited: HashMap<&str, TransformSe3> = HashMap::new();
        let mut queue = VecDeque::new();
        visited.insert(target, TransformSe3::identity());
        queue.push_back(target);

        while let Some(curr) = queue.pop_front() {
            let t_target_curr = visited[curr];
            if let Some(neighbors) = adj.get(curr) {
                for &(next, t_curr_next) in neighbors {
                    if !visited.contains_key(next) {
                        let t_target_next = t_target_curr.compose(&t_curr_next);
                        if next == source {
                            return Some(t_target_next);
                        }
                        visited.insert(next, t_target_next);
                        queue.push_back(next);
                    }
                }
            }
        }
        None
    }

    pub fn to_wire_transforms(&self) -> Vec<TfTransformWire> {
        self.edges
            .iter()
            .map(|((parent, child), tf)| TfTransformWire {
                parent: parent.clone(),
                child: child.clone(),
                t: tf.translation,
                q: tf.quat_xyzw,
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn euler_quat_roundtrip_and_slerp() {
        let q = euler_zyx_deg_to_quat(45.0, -15.0, 10.0);
        let (yaw, pitch, roll) = quat_to_euler_zyx(q);
        assert!((yaw.to_degrees() - 45.0).abs() < 1e-6);
        assert!((pitch.to_degrees() + 15.0).abs() < 1e-6);
        assert!((roll.to_degrees() - 10.0).abs() < 1e-6);

        let t0 = TransformSe3::from_translation_euler_zyx_deg([0.0, 0.0, 0.0], 0.0, 0.0, 0.0);
        let t1 = TransformSe3::from_translation_euler_zyx_deg([10.0, 0.0, 2.0], 90.0, 0.0, 0.0);
        let mid = t0.interpolate(&t1, 0.5);
        assert!((mid.translation[0] - 5.0).abs() < 1e-6);
        assert!((mid.translation[2] - 1.0).abs() < 1e-6);
        let (mid_yaw, _, _) = quat_to_euler_zyx(mid.quat_xyzw);
        assert!((mid_yaw.to_degrees() - 45.0).abs() < 1e-6);
    }

    #[test]
    fn tf_tree_chain_lookup_and_transform_point() {
        let mut tree = TfTree::new();
        tree.set_transform(
            "world",
            "base_link",
            TransformSe3::from_translation_euler_zyx_deg([10.0, 0.0, 0.0], 90.0, 0.0, 0.0),
        );
        tree.set_transform(
            "base_link",
            "lidar",
            TransformSe3::from_translation_euler_zyx_deg([1.0, 0.0, 1.0], 0.0, 0.0, 0.0),
        );

        let t_world_lidar = tree.lookup("world", "lidar").expect("lookup");
        // Base is at (10, 0, 0) facing +Y (90 deg yaw), so +1m local X is +1m world Y
        let pt = t_world_lidar.transform_point([0.0, 0.0, 0.0]);
        assert!((pt[0] - 10.0).abs() < 1e-4);
        assert!((pt[1] - 1.0).abs() < 1e-4);
        assert!((pt[2] - 1.0).abs() < 1e-4);
    }
}
