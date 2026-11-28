//! Procedural High-Detail Binary STL Robot Mesh Generator for `robostudio_models/meshes/`.
//!
//! Generates cleanly triangulated Binary STL meshes (80-byte header + `u32` LE triangle count +
//! 50-byte triangles with outward unit normals) for RoboStudio's SO-101 6-DoF robotic arm,
//! Ackermann UGV chassis, ribbed wheel assemblies, and multi-tier 3D LiDAR turret.

use std::collections::BTreeMap;
use std::f32::consts::TAU;
use std::sync::OnceLock;

use serde::Serialize;

#[derive(Debug, Clone, Serialize)]
pub struct BuiltinStlAssetInfo {
    pub path: String,
    pub uri: String,
    pub url: String,
    pub bytes: usize,
    pub triangles: u32,
}

pub const BUILTIN_MESH_PATHS: [&str; 9] = [
    "robostudio_models/meshes/so101_base.stl",
    "robostudio_models/meshes/so101_shoulder.stl",
    "robostudio_models/meshes/so101_upper_arm.stl",
    "robostudio_models/meshes/so101_forearm.stl",
    "robostudio_models/meshes/so101_wrist.stl",
    "robostudio_models/meshes/so101_gripper.stl",
    "robostudio_models/meshes/chassis_hull.stl",
    "robostudio_models/meshes/wheel_assembly.stl",
    "robostudio_models/meshes/lidar_turret.stl",
];

struct StlBuilder {
    header: String,
    tris: Vec<[[f32; 3]; 3]>,
}

impl StlBuilder {
    fn new(name: &str) -> Self {
        Self {
            header: format!("RoboStudio v0.4 Procedural Binary STL: {name}"),
            tris: Vec::with_capacity(512),
        }
    }

    #[inline]
    fn add_tri(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3]) {
        self.tris.push([a, b, c]);
    }

    #[inline]
    fn add_quad(&mut self, a: [f32; 3], b: [f32; 3], c: [f32; 3], d: [f32; 3]) {
        self.add_tri(a, b, c);
        self.add_tri(a, c, d);
    }

    /// Axis-aligned box `[x0..x1, y0..y1, z0..z1]` with outward CCW winding.
    fn add_box(&mut self, min: [f32; 3], max: [f32; 3]) {
        let [x0, y0, z0] = min;
        let [x1, y1, z1] = max;
        // +Z top
        self.add_quad([x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]);
        // -Z bottom
        self.add_quad([x0, y1, z0], [x1, y1, z0], [x1, y0, z0], [x0, y0, z0]);
        // +X right
        self.add_quad([x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]);
        // -X left
        self.add_quad([x0, y1, z0], [x0, y0, z0], [x0, y0, z1], [x0, y1, z1]);
        // +Y front
        self.add_quad([x1, y1, z0], [x0, y1, z0], [x0, y1, z1], [x1, y1, z1]);
        // -Y back
        self.add_quad([x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]);
    }

    /// Tapered frustum / prism between bottom rectangle `(bx, by)` at `z0` and top rectangle `(tx, ty)` at `z1`.
    #[allow(clippy::too_many_arguments)]
    fn add_tapered_prism(
        &mut self,
        cx: f32,
        cy: f32,
        z0: f32,
        z1: f32,
        bx: f32,
        by: f32,
        tx: f32,
        ty: f32,
    ) {
        let b0 = [cx - bx, cy - by, z0];
        let b1 = [cx + bx, cy - by, z0];
        let b2 = [cx + bx, cy + by, z0];
        let b3 = [cx - bx, cy + by, z0];

        let t0 = [cx - tx, cy - ty, z1];
        let t1 = [cx + tx, cy - ty, z1];
        let t2 = [cx + tx, cy + ty, z1];
        let t3 = [cx - tx, cy + ty, z1];

        self.add_quad(t0, t1, t2, t3); // top +Z
        self.add_quad(b3, b2, b1, b0); // bottom -Z
        self.add_quad(b0, b1, t1, t0); // -Y
        self.add_quad(b1, b2, t2, t1); // +X
        self.add_quad(b2, b3, t3, t2); // +Y
        self.add_quad(b3, b0, t0, t3); // -X
    }

    /// Cylinder or truncated cone aligned with Z axis centered at `(cx, cy)`.
    fn add_frustum_z(
        &mut self,
        cx: f32,
        cy: f32,
        z0: f32,
        z1: f32,
        r0: f32,
        r1: f32,
        segs: usize,
        cap_bottom: bool,
        cap_top: bool,
    ) {
        let mut ring0 = Vec::with_capacity(segs);
        let mut ring1 = Vec::with_capacity(segs);
        for i in 0..segs {
            let a = (i as f32) * TAU / (segs as f32);
            let (s, c) = a.sin_cos();
            ring0.push([cx + r0 * c, cy + r0 * s, z0]);
            ring1.push([cx + r1 * c, cy + r1 * s, z1]);
        }
        for i in 0..segs {
            let next = (i + 1) % segs;
            self.add_quad(ring0[i], ring0[next], ring1[next], ring1[i]);
            if cap_top && r1 > 1e-5 {
                self.add_tri([cx, cy, z1], ring1[i], ring1[next]);
            }
            if cap_bottom && r0 > 1e-5 {
                self.add_tri([cx, cy, z0], ring0[next], ring0[i]);
            }
        }
    }

    /// Cylinder aligned with Y axis centered at `(cx, cz)` spanning `[y0, y1]`.
    fn add_cylinder_y(
        &mut self,
        cx: f32,
        cz: f32,
        y0: f32,
        y1: f32,
        r0: f32,
        r1: f32,
        segs: usize,
    ) {
        let mut ring0 = Vec::with_capacity(segs);
        let mut ring1 = Vec::with_capacity(segs);
        for i in 0..segs {
            let a = (i as f32) * TAU / (segs as f32);
            let (s, c) = a.sin_cos();
            ring0.push([cx + r0 * c, y0, cz + r0 * s]);
            ring1.push([cx + r1 * c, y1, cz + r1 * s]);
        }
        for i in 0..segs {
            let next = (i + 1) % segs;
            // Outward winding around +Y axis
            self.add_quad(ring0[next], ring0[i], ring1[i], ring1[next]);
            self.add_tri([cx, y1, cz], ring1[next], ring1[i]);
            self.add_tri([cx, y0, cz], ring0[i], ring0[next]);
        }
    }

    /// Cylinder aligned with X axis centered at `(cy, cz)` spanning `[x0, x1]`.
    fn add_cylinder_x(
        &mut self,
        cy: f32,
        cz: f32,
        x0: f32,
        x1: f32,
        r0: f32,
        r1: f32,
        segs: usize,
    ) {
        let mut ring0 = Vec::with_capacity(segs);
        let mut ring1 = Vec::with_capacity(segs);
        for i in 0..segs {
            let a = (i as f32) * TAU / (segs as f32);
            let (s, c) = a.sin_cos();
            ring0.push([x0, cy + r0 * c, cz + r0 * s]);
            ring1.push([x1, cy + r1 * c, cz + r1 * s]);
        }
        for i in 0..segs {
            let next = (i + 1) % segs;
            self.add_quad(ring0[i], ring0[next], ring1[next], ring1[i]);
            self.add_tri([x1, cy, cz], ring1[i], ring1[next]);
            self.add_tri([x0, cy, cz], ring0[next], ring0[i]);
        }
    }

    /// Serializes into strict Binary STL format: 80-byte header + u32 count + 50 bytes/tri.
    fn finish(self) -> Vec<u8> {
        let tri_count = self.tris.len() as u32;
        let mut out = Vec::with_capacity(84 + self.tris.len() * 50);

        let mut hdr = [b' '; 80];
        let src = self.header.as_bytes();
        let n = src.len().min(80);
        hdr[..n].copy_from_slice(&src[..n]);
        out.extend_from_slice(&hdr);
        out.extend_from_slice(&tri_count.to_le_bytes());

        for [a, b, c] in &self.tris {
            let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let nx = ab[1] * ac[2] - ab[2] * ac[1];
            let ny = ab[2] * ac[0] - ab[0] * ac[2];
            let nz = ab[0] * ac[1] - ab[1] * ac[0];
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            let normal = if len > 1e-12 {
                [nx / len, ny / len, nz / len]
            } else {
                [0.0, 0.0, 1.0]
            };

            for v in normal {
                out.extend_from_slice(&v.to_le_bytes());
            }
            for pt in [a, b, c] {
                for v in pt {
                    out.extend_from_slice(&v.to_le_bytes());
                }
            }
            out.extend_from_slice(&0u16.to_le_bytes());
        }
        out
    }
}

/// 1. `so101_base.stl`: flanged circular turret pedestal + bolt collar + bearing ring.
fn gen_so101_base() -> Vec<u8> {
    let mut b = StlBuilder::new("so101_base");
    // Mounting flange
    b.add_frustum_z(0.0, 0.0, 0.0, 0.016, 0.088, 0.084, 32, true, true);
    // Chamfered pedestal barrel
    b.add_frustum_z(0.0, 0.0, 0.016, 0.068, 0.064, 0.056, 32, false, true);
    // Upper bearing collar
    b.add_frustum_z(0.0, 0.0, 0.068, 0.084, 0.060, 0.052, 28, true, true);
    // 8 perimeter hex mounting bolts on flange
    for i in 0..8 {
        let a = (i as f32) * TAU / 8.0;
        let (s, c) = a.sin_cos();
        b.add_frustum_z(0.074 * c, 0.074 * s, 0.016, 0.025, 0.006, 0.006, 6, false, true);
    }
    // Rear cable-gland boss
    b.add_box([-0.078, -0.018, 0.018], [-0.052, 0.018, 0.052]);
    b.finish()
}

/// 2. `so101_shoulder.stl`: sculpted servo housing + dual yoke bracket + pivot bosses.
fn gen_so101_shoulder() -> Vec<u8> {
    let mut b = StlBuilder::new("so101_shoulder");
    // Turret rotary hub
    b.add_frustum_z(0.0, 0.0, 0.0, 0.032, 0.050, 0.048, 28, true, true);
    // Central servo housing block
    b.add_tapered_prism(0.0, 0.0, 0.028, 0.076, 0.044, 0.036, 0.038, 0.032);
    // Left & right sculpted yoke arms rising to shoulder pitch axis
    b.add_tapered_prism(0.0, 0.034, 0.050, 0.118, 0.030, 0.010, 0.024, 0.009);
    b.add_tapered_prism(0.0, -0.034, 0.050, 0.118, 0.030, 0.010, 0.024, 0.009);
    // Cross-axis servo drum & endcaps
    b.add_cylinder_y(0.0, 0.104, -0.048, 0.048, 0.024, 0.024, 24);
    b.add_cylinder_y(0.0, 0.104, 0.048, 0.054, 0.018, 0.015, 16);
    b.add_cylinder_y(0.0, 0.104, -0.054, -0.048, 0.015, 0.018, 16);
    b.finish()
}

/// 3. `so101_upper_arm.stl`: tapered dual-rib structural arm link with pivot knuckles.
fn gen_so101_upper_arm() -> Vec<u8> {
    let mut b = StlBuilder::new("so101_upper_arm");
    // Lower pivot knuckle
    b.add_cylinder_y(0.0, 0.0, -0.032, 0.032, 0.026, 0.026, 24);
    // Main tapered spine
    b.add_tapered_prism(0.0, 0.0, 0.010, 0.230, 0.024, 0.016, 0.018, 0.013);
    // Dual side stiffening ribs
    b.add_tapered_prism(0.0, 0.020, 0.018, 0.222, 0.018, 0.005, 0.013, 0.004);
    b.add_tapered_prism(0.0, -0.020, 0.018, 0.222, 0.018, 0.005, 0.013, 0.004);
    // Cross braces along link
    for &z in &[0.065f32, 0.120, 0.175] {
        b.add_box([-0.022, -0.024, z - 0.006], [0.022, 0.024, z + 0.006]);
    }
    // Upper elbow pivot knuckle
    b.add_cylinder_y(0.0, 0.240, -0.028, 0.028, 0.022, 0.022, 24);
    b.finish()
}

/// 4. `so101_forearm.stl`: sleek chamfered forearm link + elbow drive pod + wrist mount.
fn gen_so101_forearm() -> Vec<u8> {
    let mut b = StlBuilder::new("so101_forearm");
    // Elbow actuator drum
    b.add_cylinder_y(0.0, 0.0, -0.026, 0.026, 0.021, 0.021, 24);
    // Chamfered forearm boom along +Z
    b.add_tapered_prism(0.0, 0.0, 0.008, 0.195, 0.020, 0.017, 0.015, 0.014);
    // Top dorsal cable channel
    b.add_tapered_prism(0.016, 0.0, 0.025, 0.185, 0.006, 0.011, 0.005, 0.009);
    // Wrist flange collar & pitch clevis
    b.add_frustum_z(0.0, 0.0, 0.195, 0.215, 0.021, 0.019, 24, true, true);
    b.add_cylinder_y(0.0, 0.220, -0.022, 0.022, 0.016, 0.016, 20);
    b.finish()
}

/// 5. `so101_wrist.stl`: compact 2-axis gimbal wrist cuff + roll servo barrel.
fn gen_so101_wrist() -> Vec<u8> {
    let mut b = StlBuilder::new("so101_wrist");
    // Pitch clevis hub
    b.add_cylinder_y(0.0, 0.0, -0.020, 0.020, 0.016, 0.016, 20);
    // Gimbal cuff body
    b.add_tapered_prism(0.0, 0.0, 0.006, 0.048, 0.018, 0.019, 0.016, 0.016);
    // Roll actuator cylinder + slip-ring flange
    b.add_frustum_z(0.0, 0.0, 0.048, 0.082, 0.018, 0.018, 24, true, true);
    b.add_frustum_z(0.0, 0.0, 0.082, 0.092, 0.022, 0.020, 24, true, true);
    // Side encoder bosses
    b.add_box([-0.022, -0.009, 0.018], [0.022, 0.009, 0.044]);
    b.finish()
}

/// 6. `so101_gripper.stl`: parallel-jaw gripper palm + actuator rail + angled finger housings.
fn gen_so101_gripper() -> Vec<u8> {
    let mut b = StlBuilder::new("so101_gripper");
    // Wrist mounting collar
    b.add_frustum_z(0.0, 0.0, 0.0, 0.016, 0.020, 0.019, 20, true, true);
    // Gripper palm gearbox housing
    b.add_tapered_prism(0.0, 0.0, 0.016, 0.056, 0.024, 0.036, 0.020, 0.042);
    // Linear guide rail
    b.add_cylinder_y(0.0, 0.054, -0.044, 0.044, 0.005, 0.005, 12);
    // Left & right parallel finger bases + tapered jaw tips
    for &sign in &[-1.0f32, 1.0] {
        let y_mid = sign * 0.028;
        let y_tip = sign * 0.020;
        // Finger carriage
        b.add_box(
            [-0.012, y_mid - 0.007, 0.052],
            [0.012, y_mid + 0.007, 0.082],
        );
        // Angled jaw blade
        b.add_tapered_prism(0.0, y_mid, 0.082, 0.118, 0.010, 0.0055, 0.008, 0.004);
        // High-friction fingertip pad
        b.add_box(
            [-0.009, y_tip - 0.004, 0.104],
            [0.009, y_tip + 0.004, 0.128],
        );
    }
    b.finish()
}

/// 7. `chassis_hull.stl`: beveled Ackermann UGV chassis shell + sensor deck + front bumper.
fn gen_chassis_hull() -> Vec<u8> {
    let mut b = StlBuilder::new("chassis_hull");
    // Lower armored belly pan
    b.add_tapered_prism(0.0, 0.0, 0.12, 0.24, 0.42, 0.24, 0.46, 0.28);
    // Main upper chassis body
    b.add_tapered_prism(0.0, 0.0, 0.24, 0.40, 0.46, 0.28, 0.40, 0.25);
    // Elevated sensor/compute deck + cooling louvers
    b.add_tapered_prism(-0.04, 0.0, 0.40, 0.48, 0.30, 0.20, 0.26, 0.18);
    for i in 0..4 {
        let x = -0.22 + (i as f32) * 0.075;
        b.add_box([x, -0.17, 0.48], [x + 0.032, 0.17, 0.495]);
    }
    // Front tubular bumper & stereo camera visor
    b.add_box([0.44, -0.25, 0.16], [0.51, 0.25, 0.24]);
    b.add_cylinder_y(0.51, 0.20, -0.24, 0.24, 0.022, 0.022, 16);
    b.add_box([0.36, -0.11, 0.34], [0.44, 0.11, 0.42]);
    // Rear battery pack + bumper rail
    b.add_box([-0.50, -0.22, 0.17], [-0.42, 0.22, 0.30]);
    // Wheel arch fender flares (4 corners)
    for &sx in &[-0.30f32, 0.30] {
        for &sy in &[-0.29f32, 0.29] {
            b.add_box([sx - 0.10, sy - 0.035, 0.24], [sx + 0.10, sy + 0.035, 0.33]);
        }
    }
    b.finish()
}

/// 8. `wheel_assembly.stl`: ribbed all-terrain tire + recessed rim + hubcap + 6 spokes.
fn gen_wheel_assembly() -> Vec<u8> {
    let mut b = StlBuilder::new("wheel_assembly");
    let tire_r = 0.155f32;
    let half_w = 0.052f32;
    // Tire sidewall bevels & main tread carcass (axis along Y)
    b.add_cylinder_y(0.0, 0.0, -half_w, -half_w + 0.012, tire_r - 0.014, tire_r, 32);
    b.add_cylinder_y(0.0, 0.0, -half_w + 0.012, half_w - 0.012, tire_r, tire_r, 32);
    b.add_cylinder_y(0.0, 0.0, half_w - 0.012, half_w, tire_r, tire_r - 0.014, 32);
    // 16 raised tread lugs around circumference
    for i in 0..16 {
        let a = (i as f32) * TAU / 16.0;
        let (s, c) = a.sin_cos();
        let lx = (tire_r + 0.005) * c;
        let lz = (tire_r + 0.005) * s;
        b.add_box([lx - 0.010, -half_w + 0.010, lz - 0.010], [lx + 0.010, half_w - 0.010, lz + 0.010]);
    }
    // Inner alloy hub + hubcap + 6 radial spokes
    b.add_cylinder_y(0.0, 0.0, -half_w - 0.004, half_w + 0.004, 0.042, 0.042, 20);
    for i in 0..6 {
        let a = (i as f32) * TAU / 6.0;
        let (s, c) = a.sin_cos();
        let mx = 0.068 * c;
        let mz = 0.068 * s;
        b.add_cylinder_x(mx, mz, -0.014, 0.014, 0.010, 0.010, 8);
        b.add_box([mx - 0.012, -half_w + 0.004, mz - 0.012], [mx + 0.012, half_w - 0.004, mz + 0.012]);
    }
    b.finish()
}

/// 9. `lidar_turret.stl`: multi-tier spinning 3D LiDAR puck with optical window collar + heatsink fins.
fn gen_lidar_turret() -> Vec<u8> {
    let mut b = StlBuilder::new("lidar_turret");
    // Mounting pedestal flange
    b.add_frustum_z(0.0, 0.0, 0.0, 0.012, 0.058, 0.056, 32, true, true);
    // Lower heatsink base cylinder
    b.add_frustum_z(0.0, 0.0, 0.012, 0.036, 0.054, 0.054, 32, false, true);
    // 12 radial heatsink cooling fins
    for i in 0..12 {
        let a = (i as f32) * TAU / 12.0;
        let (s, c) = a.sin_cos();
        let fx = 0.056 * c;
        let fy = 0.056 * s;
        b.add_box([fx - 0.004, fy - 0.004, 0.014], [fx + 0.004, fy + 0.004, 0.034]);
    }
    // Recessed optical window collar
    b.add_frustum_z(0.0, 0.0, 0.036, 0.072, 0.050, 0.050, 36, true, true);
    // Upper protective crown cap with bevel
    b.add_frustum_z(0.0, 0.0, 0.072, 0.088, 0.054, 0.048, 32, true, true);
    b.add_frustum_z(0.0, 0.0, 0.088, 0.095, 0.048, 0.036, 28, false, true);
    b.finish()
}

fn cache() -> &'static BTreeMap<&'static str, Vec<u8>> {
    static CACHE: OnceLock<BTreeMap<&'static str, Vec<u8>>> = OnceLock::new();
    CACHE.get_or_init(|| {
        let mut m = BTreeMap::new();
        m.insert("robostudio_models/meshes/so101_base.stl", gen_so101_base());
        m.insert(
            "robostudio_models/meshes/so101_shoulder.stl",
            gen_so101_shoulder(),
        );
        m.insert(
            "robostudio_models/meshes/so101_upper_arm.stl",
            gen_so101_upper_arm(),
        );
        m.insert(
            "robostudio_models/meshes/so101_forearm.stl",
            gen_so101_forearm(),
        );
        m.insert("robostudio_models/meshes/so101_wrist.stl", gen_so101_wrist());
        m.insert(
            "robostudio_models/meshes/so101_gripper.stl",
            gen_so101_gripper(),
        );
        m.insert(
            "robostudio_models/meshes/chassis_hull.stl",
            gen_chassis_hull(),
        );
        m.insert(
            "robostudio_models/meshes/wheel_assembly.stl",
            gen_wheel_assembly(),
        );
        m.insert(
            "robostudio_models/meshes/lidar_turret.stl",
            gen_lidar_turret(),
        );
        m
    })
}

/// Returns the cached Binary STL bytes for a built-in `robostudio_models/meshes/*.stl` asset path.
pub fn get_builtin_stl(rel_path: &str) -> Option<&'static [u8]> {
    let key = rel_path.trim_start_matches('/');
    cache().get(key).map(Vec::as_slice)
}

/// Lists all built-in procedural Binary STL robot meshes with sizes and triangle counts.
pub fn list_builtin_stl_assets() -> Vec<BuiltinStlAssetInfo> {
    cache()
        .iter()
        .map(|(&path, bytes)| {
            let triangles = if bytes.len() >= 84 {
                u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]])
            } else {
                0
            };
            BuiltinStlAssetInfo {
                path: path.to_string(),
                uri: format!("package://{path}"),
                url: format!("/api/urdf/assets/{path}"),
                bytes: bytes.len(),
                triangles,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generates_all_nine_valid_binary_stl_meshes_with_unit_normals() {
        let list = list_builtin_stl_assets();
        assert_eq!(list.len(), 9);

        for path in BUILTIN_MESH_PATHS {
            let stl = get_builtin_stl(path).expect("built-in STL missing");
            assert!(stl.len() >= 84, "{path} too short");
            let tri_count = u32::from_le_bytes([stl[80], stl[81], stl[82], stl[83]]) as usize;
            assert!(
                tri_count >= 100,
                "{path} expected >= 100 triangles, got {tri_count}"
            );
            assert_eq!(
                stl.len(),
                84 + tri_count * 50,
                "{path} invalid binary STL byte length"
            );

            for t in 0..tri_count {
                let off = 84 + t * 50;
                let nx = f32::from_le_bytes([stl[off], stl[off + 1], stl[off + 2], stl[off + 3]]);
                let ny = f32::from_le_bytes([
                    stl[off + 4],
                    stl[off + 5],
                    stl[off + 6],
                    stl[off + 7],
                ]);
                let nz = f32::from_le_bytes([
                    stl[off + 8],
                    stl[off + 9],
                    stl[off + 10],
                    stl[off + 11],
                ]);
                let norm = (nx * nx + ny * ny + nz * nz).sqrt();
                assert!(
                    (norm - 1.0).abs() < 1e-4,
                    "{path} triangle {t} normal not unit length: {norm}"
                );
            }
        }
    }
}
