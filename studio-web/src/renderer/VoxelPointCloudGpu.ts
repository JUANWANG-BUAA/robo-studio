import * as THREE from 'three'
import { threeToRosPos } from './coords'

export const MAX_MAP_POINTS = 2_000_000

const POINT_VERTEX_SHADER = /* glsl */ `
attribute vec2 aMeta; // x = intensity [0..1+], y = rosZ (meters)

uniform float uPointSize;
uniform float uZMin;
uniform float uZMax;
uniform float uZColorMin;
uniform float uZColorMax;
uniform int uColorMode; // 0 = height, 1 = intensity, 2 = warm elevation/contour
uniform float uAlpha;
uniform float uPixelRatio;
uniform vec3 uHighlightColor;
uniform float uUseHighlight;

varying vec3 vColor;
varying float vClipped;

vec3 scientificRamp(float t) {
  vec3 c0 = vec3(0.306, 0.431, 0.580); // #4e6e94 deep slate-blue
  vec3 c1 = vec3(0.349, 0.545, 0.553); // #598b8d mineral teal
  vec3 c2 = vec3(0.494, 0.659, 0.510); // #7ea882 sage
  vec3 c3 = vec3(0.784, 0.643, 0.365); // #c8a45d warm ochre
  vec3 c4 = vec3(0.761, 0.431, 0.353); // #c26e5a terracotta

  float x = clamp(t, 0.0, 1.0);
  if (x < 0.28) {
    return mix(c0, c1, x / 0.28);
  } else if (x < 0.55) {
    return mix(c1, c2, (x - 0.28) / 0.27);
  } else if (x < 0.80) {
    return mix(c2, c3, (x - 0.55) / 0.25);
  }
  return mix(c3, c4, (x - 0.80) / 0.20);
}

vec3 intensityRamp(float v) {
  vec3 i0 = vec3(0.247, 0.329, 0.420); // muted slate
  vec3 i1 = vec3(0.424, 0.557, 0.659); // steel blue
  vec3 i2 = vec3(0.718, 0.788, 0.835); // misty mineral
  vec3 i3 = vec3(0.898, 0.851, 0.714); // warm parchment ivory

  float x = clamp(v, 0.0, 1.0);
  if (x < 0.35) {
    return mix(i0, i1, x / 0.35);
  } else if (x < 0.75) {
    return mix(i1, i2, (x - 0.35) / 0.40);
  }
  return mix(i2, i3, (x - 0.75) / 0.25);
}

void main() {
  float intensity = aMeta.x;
  float rosZ = aMeta.y;

  // Discard points outside active Z-slice range by pushing behind clip plane
  if (rosZ < uZMin || rosZ > uZMax) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    gl_PointSize = 0.0;
    vClipped = 1.0;
    vColor = vec3(0.0);
    return;
  }

  vClipped = 0.0;
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPosition;

  float dist = max(1.0, -mvPosition.z);
  float attenuated = uPointSize * uPixelRatio * (18.0 / dist);
  gl_PointSize = clamp(attenuated, 1.5, 16.0);

  // Normalize intensity defensively whether source sends [0..1] or [0..255]
  float normIntensity = intensity > 1.5 ? clamp(intensity / 255.0, 0.0, 1.0) : clamp(intensity, 0.0, 1.0);

  if (uUseHighlight > 0.5) {
    vColor = mix(uHighlightColor, vec3(0.97, 0.94, 0.85), normIntensity * 0.45);
  } else if (uColorMode == 1) {
    vColor = intensityRamp(normIntensity);
  } else if (uColorMode == 2) {
    float zNorm = clamp((rosZ - uZColorMin) / max(0.05, uZColorMax - uZColorMin), 0.0, 1.0);
    vec3 base = scientificRamp(zNorm);
    // Subtle 1.0m contour band highlight for architectural elevation reading
    float bandDist = abs(fract(rosZ) - 0.5);
    float contour = smoothstep(0.43, 0.49, bandDist);
    vColor = mix(base, vec3(0.92, 0.88, 0.78), contour * 0.42);
  } else {
    float zNorm = clamp((rosZ - uZColorMin) / max(0.05, uZColorMax - uZColorMin), 0.0, 1.0);
    vec3 base = scientificRamp(zNorm);
    vColor = base * (0.84 + 0.18 * normIntensity);
  }
}
`

const POINT_FRAGMENT_SHADER = /* glsl */ `
precision highp float;

uniform float uAlpha;

varying vec3 vColor;
varying float vClipped;

void main() {
  if (vClipped > 0.5) {
    discard;
  }

  vec2 centered = gl_PointCoord - vec2(0.5);
  float r2 = dot(centered, centered);
  if (r2 > 0.25) {
    discard;
  }

  // Crisp anti-aliased circular disc with subtle radial depth darkening
  float r = sqrt(r2) * 2.0;
  float radialShade = 1.0 - 0.20 * r * r;
  float edgeAlpha = 1.0 - smoothstep(0.82, 1.0, r);

  gl_FragColor = vec4(vColor * radialShade, uAlpha * edgeAlpha);
}
`

export type PointColorModeCode = 0 | 1 | 2

export interface VoxelPointCloudOptions {
  maxPoints?: number
  pointSize?: number
  colorMode?: PointColorModeCode
  alpha?: number
  highlightColor?: THREE.ColorRepresentation | null
  zClipRange?: [number, number]
  zColorRange?: [number, number]
}

export interface PointPickHit {
  threePos: THREE.Vector3
  rosPos: [number, number, number]
  distanceToRay: number
  depthAlongRay: number
}

/**
 * Zero-GC high-density GPU VBO point cloud with ring-buffer incremental upload,
 * GPU Z-slice clipping, Ink-Editorial scientific ramps, and fast strided ray picking.
 */
export class VoxelPointCloudGpu {
  public readonly maxPoints: number
  public readonly geometry: THREE.BufferGeometry
  public readonly material: THREE.ShaderMaterial
  public readonly points: THREE.Points

  private readonly positions: Float32Array
  private readonly meta: Float32Array
  private readonly posAttr: THREE.BufferAttribute
  private readonly metaAttr: THREE.BufferAttribute

  private writeCursor = 0
  private activeCount = 0

  // Scratch objects for zero-GC picking
  private readonly scratchLocalRay = new THREE.Ray()
  private readonly scratchInvMatrix = new THREE.Matrix4()
  private readonly scratchPoint = new THREE.Vector3()
  private readonly scratchClosest = new THREE.Vector3()

  constructor(options: VoxelPointCloudOptions = {}) {
    this.maxPoints = Math.max(1024, options.maxPoints ?? MAX_MAP_POINTS)

    this.positions = new Float32Array(this.maxPoints * 3)
    this.meta = new Float32Array(this.maxPoints * 2)

    this.posAttr = new THREE.BufferAttribute(this.positions, 3)
    this.posAttr.setUsage(THREE.DynamicDrawUsage)

    this.metaAttr = new THREE.BufferAttribute(this.meta, 2)
    this.metaAttr.setUsage(THREE.DynamicDrawUsage)

    this.geometry = new THREE.BufferGeometry()
    this.geometry.setAttribute('position', this.posAttr)
    this.geometry.setAttribute('aMeta', this.metaAttr)
    this.geometry.setDrawRange(0, 0)

    const zClip = options.zClipRange ?? [-100.0, 100.0]
    const zColor = options.zColorRange ?? [-0.5, 8.0]
    const highlight =
      options.highlightColor != null ? new THREE.Color(options.highlightColor) : new THREE.Color(1, 1, 1)

    this.material = new THREE.ShaderMaterial({
      vertexShader: POINT_VERTEX_SHADER,
      fragmentShader: POINT_FRAGMENT_SHADER,
      transparent: (options.alpha ?? 0.96) < 0.999,
      depthTest: true,
      depthWrite: true,
      toneMapped: false,
      uniforms: {
        uPointSize: { value: options.pointSize ?? 3.0 },
        uZMin: { value: zClip[0] },
        uZMax: { value: zClip[1] },
        uZColorMin: { value: zColor[0] },
        uZColorMax: { value: zColor[1] },
        uColorMode: { value: options.colorMode ?? 0 },
        uAlpha: { value: options.alpha ?? 0.96 },
        uPixelRatio: { value: Math.min(window.devicePixelRatio || 1, 2) },
        uHighlightColor: { value: highlight },
        uUseHighlight: { value: options.highlightColor != null ? 1.0 : 0.0 }
      }
    })

    this.points = new THREE.Points(this.geometry, this.material)
    this.points.frustumCulled = false
  }

  public getActiveCount(): number {
    return this.activeCount
  }

  public clear(): void {
    this.writeCursor = 0
    this.activeCount = 0
    this.geometry.setDrawRange(0, 0)
  }

  /**
   * Appends packed ROS Z-up [x, y, z, intensity] floats directly into pre-allocated VBOs.
   * Zero per-frame array allocations.
   */
  public appendDelta(xyzi: Float32Array, reset: boolean): void {
    if (reset) {
      this.writeCursor = 0
      this.activeCount = 0
    }

    const totalIncoming = Math.floor(xyzi.length / 4)
    if (totalIncoming <= 0) {
      this.geometry.setDrawRange(0, this.activeCount)
      return
    }

    // If a single batch exceeds maxPoints, keep the tail that fits
    const countToWrite = Math.min(totalIncoming, this.maxPoints)
    const srcStartPoint = totalIncoming - countToWrite

    const startSlot = this.writeCursor
    const firstChunk = Math.min(countToWrite, this.maxPoints - startSlot)
    const secondChunk = countToWrite - firstChunk

    const pos = this.positions
    const meta = this.meta

    let srcIdx = srcStartPoint * 4
    let dstPosIdx = startSlot * 3
    let dstMetaIdx = startSlot * 2

    for (let i = 0; i < firstChunk; i++) {
      const rx = xyzi[srcIdx]
      const ry = xyzi[srcIdx + 1]
      const rz = xyzi[srcIdx + 2]
      const intensity = xyzi[srcIdx + 3]
      srcIdx += 4

      // ROS Z-up -> Three.js Y-up: (rx, rz, -ry)
      pos[dstPosIdx] = rx
      pos[dstPosIdx + 1] = rz
      pos[dstPosIdx + 2] = -ry
      dstPosIdx += 3

      meta[dstMetaIdx] = intensity
      meta[dstMetaIdx + 1] = rz
      dstMetaIdx += 2
    }

    if (secondChunk > 0) {
      dstPosIdx = 0
      dstMetaIdx = 0
      for (let i = 0; i < secondChunk; i++) {
        const rx = xyzi[srcIdx]
        const ry = xyzi[srcIdx + 1]
        const rz = xyzi[srcIdx + 2]
        const intensity = xyzi[srcIdx + 3]
        srcIdx += 4

        pos[dstPosIdx] = rx
        pos[dstPosIdx + 1] = rz
        pos[dstPosIdx + 2] = -ry
        dstPosIdx += 3

        meta[dstMetaIdx] = intensity
        meta[dstMetaIdx + 1] = rz
        dstMetaIdx += 2
      }
    }

    this.writeCursor = (startSlot + countToWrite) % this.maxPoints
    this.activeCount = Math.min(this.maxPoints, this.activeCount + countToWrite)

    this.posAttr.clearUpdateRanges()
    this.metaAttr.clearUpdateRanges()

    if (firstChunk > 0) {
      this.posAttr.addUpdateRange(startSlot * 3, firstChunk * 3)
      this.metaAttr.addUpdateRange(startSlot * 2, firstChunk * 2)
    }
    if (secondChunk > 0) {
      this.posAttr.addUpdateRange(0, secondChunk * 3)
      this.metaAttr.addUpdateRange(0, secondChunk * 2)
    }

    this.posAttr.needsUpdate = true
    this.metaAttr.needsUpdate = true
    this.geometry.setDrawRange(0, this.activeCount)
  }

  public setPoints(xyzi: Float32Array): void {
    this.appendDelta(xyzi, true)
  }

  public setClipZ(zMin: number, zMax: number): void {
    this.material.uniforms.uZMin.value = zMin
    this.material.uniforms.uZMax.value = zMax
  }

  public setZColorRange(zMin: number, zMax: number): void {
    this.material.uniforms.uZColorMin.value = zMin
    this.material.uniforms.uZColorMax.value = zMax
  }

  public setColorMode(mode: PointColorModeCode): void {
    this.material.uniforms.uColorMode.value = mode
  }

  public setPointSize(px: number): void {
    this.material.uniforms.uPointSize.value = Math.max(0.5, Math.min(14.0, px))
  }

  public setPixelRatio(pixelRatio: number): void {
    this.material.uniforms.uPixelRatio.value = Math.min(Math.max(1, pixelRatio), 2)
  }

  /**
   * Fast strided ray-to-point distance search over active points (respects Z-slice clipping
   * and optional object world transform).
   */
  public pickNearestPoint(ray: THREE.Ray, maxDistM: number): PointPickHit | null {
    const count = this.activeCount
    if (count === 0 || !this.points.visible) return null

    this.points.updateMatrixWorld()
    this.scratchInvMatrix.copy(this.points.matrixWorld).invert()
    this.scratchLocalRay.copy(ray).applyMatrix4(this.scratchInvMatrix)

    const zMin = this.material.uniforms.uZMin.value as number
    const zMax = this.material.uniforms.uZMax.value as number
    const pos = this.positions
    const meta = this.meta

    const maxDistSq = maxDistM * maxDistM
    const stride = count > 60_000 ? Math.max(1, Math.floor(count / 60_000)) : 1

    let bestIndex = -1
    let bestScore = Number.POSITIVE_INFINITY
    let bestDistSq = maxDistSq
    let bestDepth = Number.POSITIVE_INFINITY

    const testIndex = (idx: number): void => {
      const rosZ = meta[idx * 2 + 1]
      if (rosZ < zMin || rosZ > zMax) return

      const pIdx = idx * 3
      this.scratchPoint.set(pos[pIdx], pos[pIdx + 1], pos[pIdx + 2])
      this.scratchLocalRay.closestPointToPoint(this.scratchPoint, this.scratchClosest)

      const orig = this.scratchLocalRay.origin
      const dir = this.scratchLocalRay.direction
      const depth =
        (this.scratchClosest.x - orig.x) * dir.x +
        (this.scratchClosest.y - orig.y) * dir.y +
        (this.scratchClosest.z - orig.z) * dir.z
      if (depth < 0.05) return

      const dSq = this.scratchPoint.distanceToSquared(this.scratchClosest)
      if (dSq > maxDistSq) return

      // Favor closer to ray while preferring foreground points slightly
      const score = Math.sqrt(dSq) + depth * 0.008
      if (score < bestScore) {
        bestScore = score
        bestIndex = idx
        bestDistSq = dSq
        bestDepth = depth
      }
    }

    for (let i = 0; i < count; i += stride) {
      testIndex(i)
    }

    // Local refinement around coarse hit
    if (bestIndex >= 0 && stride > 1) {
      const lo = Math.max(0, bestIndex - stride * 2)
      const hi = Math.min(count - 1, bestIndex + stride * 2)
      for (let i = lo; i <= hi; i++) {
        testIndex(i)
      }
    }

    if (bestIndex < 0) return null

    const pIdx = bestIndex * 3
    const worldPos = new THREE.Vector3(pos[pIdx], pos[pIdx + 1], pos[pIdx + 2]).applyMatrix4(
      this.points.matrixWorld
    )

    return {
      threePos: worldPos,
      rosPos: threeToRosPos(worldPos.x, worldPos.y, worldPos.z),
      distanceToRay: Math.sqrt(bestDistSq),
      depthAlongRay: bestDepth
    }
  }

  public dispose(): void {
    this.geometry.dispose()
    this.material.dispose()
  }
}
