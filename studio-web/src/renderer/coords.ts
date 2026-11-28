import * as THREE from 'three'

/**
 * ROS Z-up (+X forward, +Y left, +Z up) -> Three.js Y-up (+X right/forward, +Y up, -Z left)
 * Mapping: tx = rx, ty = rz, tz = -ry
 */
export function rosToThreePos(
  x: number,
  y: number,
  z: number,
  out: THREE.Vector3 = new THREE.Vector3()
): THREE.Vector3 {
  return out.set(x, z, -y)
}

/**
 * Inverse mapping: Three.js Y-up (tx, ty, tz) -> ROS Z-up [rx, ry, rz]
 */
export function threeToRosPos(tx: number, ty: number, tz: number): [number, number, number] {
  return [tx, -tz, ty]
}

/**
 * ROS quaternion (qx, qy, qz, qw) -> Three.js quaternion (qx, qz, -qy, qw)
 */
export function rosToThreeQuat(
  qx: number,
  qy: number,
  qz: number,
  qw: number,
  out: THREE.Quaternion = new THREE.Quaternion()
): THREE.Quaternion {
  out.set(qx, qz, -qy, qw)
  const lenSq = out.lengthSq()
  if (lenSq > 1e-12) {
    out.normalize()
  } else {
    out.identity()
  }
  return out
}

/**
 * ROS yaw around +Z maps directly to Three.js yaw around +Y.
 */
export function rosYawToThreeYaw(yawRad: number): number {
  return yawRad
}

const SCIENTIFIC_STOPS: ReadonlyArray<{ t: number; color: THREE.Color }> = [
  { t: 0.0, color: new THREE.Color('#4e6e94') }, // deep slate-blue
  { t: 0.28, color: new THREE.Color('#598b8d') }, // mineral teal
  { t: 0.55, color: new THREE.Color('#7ea882') }, // sage
  { t: 0.8, color: new THREE.Color('#c8a45d') }, // warm ochre
  { t: 1.0, color: new THREE.Color('#c26e5a') } // terracotta
]

/**
 * Calibrated Ink-Editorial scientific ramp (slate-blue -> teal -> sage -> ochre -> terracotta).
 */
export function sampleScientificRamp(
  t: number,
  target: THREE.Color = new THREE.Color()
): THREE.Color {
  const clamped = Math.max(0, Math.min(1, t))
  for (let i = 0; i < SCIENTIFIC_STOPS.length - 1; i++) {
    const a = SCIENTIFIC_STOPS[i]
    const b = SCIENTIFIC_STOPS[i + 1]
    if (clamped <= b.t) {
      const local = (clamped - a.t) / Math.max(1e-6, b.t - a.t)
      return target.copy(a.color).lerp(b.color, local)
    }
  }
  return target.copy(SCIENTIFIC_STOPS[SCIENTIFIC_STOPS.length - 1].color)
}

const ATE_LOW = new THREE.Color('#6da684') // 0 cm sage green
const ATE_MID = new THREE.Color('#c8a45d') // 10 cm warm ochre
const ATE_HIGH = new THREE.Color('#c26e5a') // 25 cm+ terracotta

/**
 * Per-vertex ATE error heatmap color: 0.00m green -> 0.10m ochre -> 0.25m+ terracotta.
 */
export function sampleAteErrorColor(
  ateMeters: number,
  target: THREE.Color = new THREE.Color()
): THREE.Color {
  if (ateMeters <= 0.1) {
    const t = Math.max(0, Math.min(1, ateMeters / 0.1))
    return target.copy(ATE_LOW).lerp(ATE_MID, t)
  }
  const t = Math.max(0, Math.min(1, (ateMeters - 0.1) / 0.15))
  return target.copy(ATE_MID).lerp(ATE_HIGH, t)
}
