import * as THREE from 'three'
import type {
  GaussianSplatBatch,
  GaussianSplatStats,
  SceneLayerContext,
  SceneLayerPlugin
} from '@/sdk/types'

export const MAX_SPLATS = 500_000
const INITIAL_CAPACITY = 16_384
const CAMERA_ROT_DOT_THRESHOLD = 0.999 // cos(2.56 deg)

interface WorkerSortedMessage {
  type: 'sorted'
  indices: Uint32Array
  count: number
  version: number
  jobId: number
  sortMs: number
}

const SPLAT_VERTEX_SHADER = /* glsl */ `
attribute vec3 aCenter;
attribute vec3 aScale;
attribute vec4 aQuat;
attribute vec4 aColorOpacity;

uniform float uZMin;
uniform float uZMax;
uniform float uSplatScale;
uniform float uShStrength;

varying vec2 vUv;
varying vec4 vColorOpacity;
varying float vClipped;

mat3 quatToMat3(vec4 q) {
  float x = q.x;
  float y = q.y;
  float z = q.z;
  float w = q.w;
  float x2 = x + x;
  float y2 = y + y;
  float z2 = z + z;

  float xx = x * x2;
  float xy = x * y2;
  float xz = x * z2;
  float yy = y * y2;
  float yz = y * z2;
  float zz = z * z2;
  float wx = w * x2;
  float wy = w * y2;
  float wz = w * z2;

  return mat3(
    1.0 - (yy + zz), xy + wz, xz - wy,
    xy - wz, 1.0 - (xx + zz), yz + wx,
    xz + wy, yz - wx, 1.0 - (xx + yy)
  );
}

void main() {
  // aCenter.y equals ROS Z in Three.js Y-up mapping
  if (aCenter.y < uZMin || aCenter.y > uZMax || aColorOpacity.a < 0.01) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    vUv = vec2(0.0);
    vColorOpacity = vec4(0.0);
    vClipped = 1.0;
    return;
  }

  vec4 viewCenter = modelViewMatrix * vec4(aCenter, 1.0);
  // Behind camera near plane
  if (viewCenter.z > -0.12) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    vUv = vec2(0.0);
    vColorOpacity = vec4(0.0);
    vClipped = 1.0;
    return;
  }

  vClipped = 0.0;
  vUv = position.xy;

  // Build world-space 3D Gaussian covariance: Sigma_w = R * diag(s^2) * R^T
  mat3 rotW = quatToMat3(normalize(aQuat));

  // Degree-1 Spherical Harmonics (SH) view-dependent directional color modulation
  const float SH_C1 = 0.4886025119;
  vec3 viewDir = normalize(cameraPosition - aCenter);
  vec3 localView = transpose(rotW) * viewDir;
  vec3 shBasis1 = SH_C1 * localView;
  vec3 shCoeffR = vec3(0.14, 0.20, -0.10) * (0.45 + 0.55 * aColorOpacity.r);
  vec3 shCoeffG = vec3(0.11, 0.19, -0.08) * (0.45 + 0.55 * aColorOpacity.g);
  vec3 shCoeffB = vec3(0.08, 0.22, -0.12) * (0.45 + 0.55 * aColorOpacity.b);
  vec3 shDelta = vec3(
    dot(shCoeffR, shBasis1),
    dot(shCoeffG, shBasis1),
    dot(shCoeffB, shBasis1)
  );
  float specularAlign = pow(clamp(abs(localView.y), 0.0, 1.0), 3.0);
  vec3 shColor = clamp(
    aColorOpacity.rgb + uShStrength * (shDelta + vec3(0.07) * specularAlign * aColorOpacity.rgb),
    0.0,
    1.0
  );
  vColorOpacity = vec4(shColor, aColorOpacity.a);

  vec3 s = max(aScale * uSplatScale, vec3(0.015));
  mat3 RS = mat3(
    rotW[0] * s.x,
    rotW[1] * s.y,
    rotW[2] * s.z
  );

  // Transform ellipsoid basis to view space: M_v = mat3(modelViewMatrix) * R * S
  mat3 Mv = mat3(modelViewMatrix) * RS;
  mat3 covV = Mv * transpose(Mv);

  // Extract 2D view-plane covariance [[a, b], [b, c]] (orthographic tangent approximation)
  float a = covV[0][0] + 1e-5;
  float b = covV[0][1];
  float c = covV[1][1] + 1e-5;

  float mid = 0.5 * (a + c);
  float det = max(0.0, a * c - b * b);
  float disc = sqrt(max(0.0, mid * mid - det));
  float lambda1 = max(1e-5, mid + disc);
  float lambda2 = max(1e-5, mid - disc);

  vec2 axis1;
  if (abs(b) > 1e-6) {
    axis1 = normalize(vec2(lambda1 - c, b));
  } else {
    axis1 = a >= c ? vec2(1.0, 0.0) : vec2(0.0, 1.0);
  }
  vec2 axis2 = vec2(-axis1.y, axis1.x);

  // 2.6 sigma covers smooth Gaussian falloff cleanly without popping
  float r1 = clamp(2.6 * sqrt(lambda1), 0.02, 4.5);
  float r2 = clamp(2.6 * sqrt(lambda2), 0.02, 4.5);

  vec2 viewOffset = axis1 * (position.x * r1) + axis2 * (position.y * r2);
  vec4 viewPos = viewCenter;
  viewPos.xy += viewOffset;

  gl_Position = projectionMatrix * viewPos;
}
`

const SPLAT_FRAGMENT_SHADER = /* glsl */ `
precision highp float;

varying vec2 vUv;
varying vec4 vColorOpacity;
varying float vClipped;

void main() {
  if (vClipped > 0.5) {
    discard;
  }

  float alpha = vColorOpacity.a * exp(-0.5 * dot(vUv, vUv) * 6.2);
  if (alpha < 0.02) {
    discard;
  }

  gl_FragColor = vec4(vColorOpacity.rgb, clamp(alpha, 0.0, 0.96));
}
`

/**
 * WebGL2 Instanced 3D Gaussian Splatting (3DGS) Volumetric Renderer Layer.
 * Scales dynamically up to 500,000 splats with multi-chunk streaming, Web Worker
 * 16-bit counting-sort back-to-front depth ordering, and degree-1 SH shading.
 */
export class GaussianSplatLayer implements SceneLayerPlugin {
  public readonly id = 'layer-gaussian-splats'
  public readonly name = '3D 高斯泼溅 (3DGS)'
  public readonly entityPath = '/scene/gaussian_splats'
  public readonly description = '500K 级 WebGL2 3DGS + Worker 深度排序 + 1阶球谐着色器'
  public readonly defaultVisible = false

  private ctx: SceneLayerContext | null = null
  private visible = false
  private disposed = false

  private readonly geometry: THREE.InstancedBufferGeometry
  private readonly material: THREE.ShaderMaterial
  private readonly mesh: THREE.Mesh

  private capacity = INITIAL_CAPACITY
  private activeCount = 0

  // CPU unsorted source copy (Three.js Y-up, stride 14: cx,cy,cz, sx,sy,sz, qx,qy,qz,qw, r,g,b,a)
  private rawSplats: Float32Array
  // Compact XYZ copy for fast transfer to sort worker
  private positions3: Float32Array

  // GPU instanced buffers (depth-sorted back-to-front)
  private centers: Float32Array
  private scales: Float32Array
  private quats: Float32Array
  private colorOpacities: Float32Array

  private centerAttr: THREE.InstancedBufferAttribute
  private scaleAttr: THREE.InstancedBufferAttribute
  private quatAttr: THREE.InstancedBufferAttribute
  private colorOpacityAttr: THREE.InstancedBufferAttribute

  // Web Worker async depth-sorting state with in-flight coalescing
  private sortWorker: Worker | null = null
  private dataVersion = 0
  private positionsDirtyForWorker = false
  private sortInFlight = false
  private sortPending = false
  private jobSeq = 0
  private lastSortMs = 0
  private hasSortedOnce = false
  private readonly lastSortedForward = new THREE.Vector3(0, 0, -1)
  private readonly scratchForward = new THREE.Vector3()

  constructor() {
    this.geometry = new THREE.InstancedBufferGeometry()

    // Base quad in [-1, 1]^2
    const quadVerts = new Float32Array([
      -1, -1, 0,
       1, -1, 0,
       1,  1, 0,
      -1,  1, 0
    ])
    const quadIndices = new Uint16Array([0, 1, 2, 0, 2, 3])
    this.geometry.setAttribute('position', new THREE.BufferAttribute(quadVerts, 3))
    this.geometry.setIndex(new THREE.BufferAttribute(quadIndices, 1))

    this.rawSplats = new Float32Array(this.capacity * 14)
    this.positions3 = new Float32Array(this.capacity * 3)
    this.centers = new Float32Array(this.capacity * 3)
    this.scales = new Float32Array(this.capacity * 3)
    this.quats = new Float32Array(this.capacity * 4)
    this.colorOpacities = new Float32Array(this.capacity * 4)

    this.centerAttr = this.createDynamicAttr(this.centers, 3)
    this.scaleAttr = this.createDynamicAttr(this.scales, 3)
    this.quatAttr = this.createDynamicAttr(this.quats, 4)
    this.colorOpacityAttr = this.createDynamicAttr(this.colorOpacities, 4)

    this.bindAttributesToGeometry()
    this.geometry.instanceCount = 0

    this.material = new THREE.ShaderMaterial({
      vertexShader: SPLAT_VERTEX_SHADER,
      fragmentShader: SPLAT_FRAGMENT_SHADER,
      transparent: true,
      depthTest: true,
      depthWrite: false,
      blending: THREE.NormalBlending,
      side: THREE.DoubleSide,
      toneMapped: false,
      uniforms: {
        uZMin: { value: -100.0 },
        uZMax: { value: 100.0 },
        uSplatScale: { value: 1.0 },
        uShStrength: { value: 1.0 }
      }
    })

    this.mesh = new THREE.Mesh(this.geometry, this.material)
    this.mesh.name = 'layer-gaussian-splats'
    this.mesh.frustumCulled = false
    this.mesh.renderOrder = 2

    this.initSortWorker()
  }

  private createDynamicAttr(arr: Float32Array, itemSize: number): THREE.InstancedBufferAttribute {
    const attr = new THREE.InstancedBufferAttribute(arr, itemSize)
    attr.setUsage(THREE.DynamicDrawUsage)
    return attr
  }

  private bindAttributesToGeometry(): void {
    this.geometry.setAttribute('aCenter', this.centerAttr)
    this.geometry.setAttribute('aScale', this.scaleAttr)
    this.geometry.setAttribute('aQuat', this.quatAttr)
    this.geometry.setAttribute('aColorOpacity', this.colorOpacityAttr)
  }

  private initSortWorker(): void {
    if (typeof Worker === 'undefined') return
    try {
      const worker = new Worker(new URL('../workers/splatSortWorker.ts', import.meta.url), {
        type: 'module'
      })
      worker.onmessage = (evt: MessageEvent<WorkerSortedMessage>) => {
        this.handleWorkerSorted(evt.data)
      }
      worker.onerror = (err) => {
        console.warn('[GaussianSplatLayer] Sort worker error:', err)
        this.sortInFlight = false
      }
      this.sortWorker = worker
    } catch (err) {
      console.warn('[GaussianSplatLayer] Failed to initialize sort worker:', err)
      this.sortWorker = null
    }
  }

  private ensureCapacity(requiredCount: number): void {
    const target = Math.min(MAX_SPLATS, requiredCount)
    if (target <= this.capacity) return

    let nextCap = this.capacity
    while (nextCap < target && nextCap < MAX_SPLATS) {
      nextCap = Math.min(MAX_SPLATS, nextCap * 2)
    }

    const prevCount = this.activeCount

    const nextRaw = new Float32Array(nextCap * 14)
    if (prevCount > 0) nextRaw.set(this.rawSplats.subarray(0, prevCount * 14))
    this.rawSplats = nextRaw

    const nextPos3 = new Float32Array(nextCap * 3)
    if (prevCount > 0) nextPos3.set(this.positions3.subarray(0, prevCount * 3))
    this.positions3 = nextPos3

    const nextCenters = new Float32Array(nextCap * 3)
    const nextScales = new Float32Array(nextCap * 3)
    const nextQuats = new Float32Array(nextCap * 4)
    const nextColorOp = new Float32Array(nextCap * 4)
    if (prevCount > 0) {
      nextCenters.set(this.centers.subarray(0, prevCount * 3))
      nextScales.set(this.scales.subarray(0, prevCount * 3))
      nextQuats.set(this.quats.subarray(0, prevCount * 4))
      nextColorOp.set(this.colorOpacities.subarray(0, prevCount * 4))
    }

    this.centers = nextCenters
    this.scales = nextScales
    this.quats = nextQuats
    this.colorOpacities = nextColorOp
    this.capacity = nextCap

    this.centerAttr = this.createDynamicAttr(this.centers, 3)
    this.scaleAttr = this.createDynamicAttr(this.scales, 3)
    this.quatAttr = this.createDynamicAttr(this.quats, 4)
    this.colorOpacityAttr = this.createDynamicAttr(this.colorOpacities, 4)
    this.bindAttributesToGeometry()
  }

  public mount(ctx: SceneLayerContext): void {
    this.ctx = ctx
    this.mesh.visible = this.visible
    ctx.scene.add(this.mesh)
    if (this.visible && this.activeCount > 1) {
      this.scheduleSort(true)
    }
  }

  public setVisible(visible: boolean): void {
    this.visible = visible
    this.mesh.visible = visible
    if (visible && this.activeCount > 1) {
      this.scheduleSort(true)
    }
    this.ctx?.requestRender()
  }

  public isVisible(): boolean {
    return this.visible
  }

  public getSplatCount(): number {
    return this.activeCount
  }

  public getStats(): GaussianSplatStats {
    return {
      splatCount: this.activeCount,
      sortMs: this.lastSortMs,
      capacity: this.capacity
    }
  }

  public setShStrength(strength: number): void {
    this.material.uniforms.uShStrength.value = Math.max(0, Math.min(2, strength))
    this.ctx?.requestRender()
  }

  public update(_dtSec: number): void {
    if (this.disposed || !this.visible || this.activeCount <= 1 || !this.ctx || !this.sortWorker) {
      return
    }
    this.ctx.camera.getWorldDirection(this.scratchForward)
    if (!this.hasSortedOnce) {
      this.scheduleSort(true)
      return
    }
    const dot = this.scratchForward.dot(this.lastSortedForward)
    if (dot < CAMERA_ROT_DOT_THRESHOLD) {
      this.scheduleSort(false)
    }
  }

  public onGaussianSplats(batch: GaussianSplatBatch): void {
    if (batch.reset) {
      this.activeCount = 0
      this.hasSortedOnce = false
    }

    const raw = batch.data
    const available = Math.floor(raw.length / 14)
    const totalIncoming = Math.min(batch.splatCount, available)

    if (totalIncoming <= 0) {
      this.geometry.instanceCount = this.activeCount
      this.ctx?.requestRender()
      return
    }

    const remainingSpace = MAX_SPLATS - this.activeCount
    const countToWrite = Math.min(totalIncoming, remainingSpace)
    if (countToWrite <= 0) {
      return
    }

    const startSlot = this.activeCount
    const nextCount = startSlot + countToWrite
    const capBefore = this.capacity
    this.ensureCapacity(nextCount)
    const grew = this.capacity !== capBefore

    let srcIdx = 0
    let rawDst = startSlot * 14
    let dst3 = startSlot * 3
    let dst4 = startSlot * 4

    for (let i = 0; i < countToWrite; i += 1) {
      const cx = raw[srcIdx]
      const cy = raw[srcIdx + 1]
      const cz = raw[srcIdx + 2]
      const sx = raw[srcIdx + 3]
      const sy = raw[srcIdx + 4]
      const sz = raw[srcIdx + 5]
      const qx = raw[srcIdx + 6]
      const qy = raw[srcIdx + 7]
      const qz = raw[srcIdx + 8]
      const qw = raw[srcIdx + 9]
      const r = raw[srcIdx + 10]
      const g = raw[srcIdx + 11]
      const b = raw[srcIdx + 12]
      const opacity = raw[srcIdx + 13]
      srcIdx += 14

      // ROS Z-up -> Three.js Y-up: pos (x, z, -y), scale (sx, sz, sy), quat (qx, qz, -qy, qw)
      const tx = cx
      const ty = cz
      const tz = -cy

      const ssx = Math.max(0.01, Math.abs(sx))
      const ssy = Math.max(0.01, Math.abs(sz))
      const ssz = Math.max(0.01, Math.abs(sy))

      const qtx = qx
      const qty = qz
      const qtz = -qy
      const qtw = qw
      const invLen = 1.0 / Math.max(1e-6, Math.hypot(qtx, qty, qtz, qtw))
      const nqx = qtx * invLen
      const nqy = qty * invLen
      const nqz = qtz * invLen
      const nqw = qtw * invLen

      const cr = Math.max(0, Math.min(1, r))
      const cg = Math.max(0, Math.min(1, g))
      const cb = Math.max(0, Math.min(1, b))
      const ca = Math.max(0, Math.min(1, opacity))

      // Store unsorted canonical CPU copy for worker reordering
      this.rawSplats[rawDst] = tx
      this.rawSplats[rawDst + 1] = ty
      this.rawSplats[rawDst + 2] = tz
      this.rawSplats[rawDst + 3] = ssx
      this.rawSplats[rawDst + 4] = ssy
      this.rawSplats[rawDst + 5] = ssz
      this.rawSplats[rawDst + 6] = nqx
      this.rawSplats[rawDst + 7] = nqy
      this.rawSplats[rawDst + 8] = nqz
      this.rawSplats[rawDst + 9] = nqw
      this.rawSplats[rawDst + 10] = cr
      this.rawSplats[rawDst + 11] = cg
      this.rawSplats[rawDst + 12] = cb
      this.rawSplats[rawDst + 13] = ca
      rawDst += 14

      this.positions3[dst3] = tx
      this.positions3[dst3 + 1] = ty
      this.positions3[dst3 + 2] = tz

      // Immediate unsorted upload so streamed chunks appear immediately without waiting for sort
      this.centers[dst3] = tx
      this.centers[dst3 + 1] = ty
      this.centers[dst3 + 2] = tz

      this.scales[dst3] = ssx
      this.scales[dst3 + 1] = ssy
      this.scales[dst3 + 2] = ssz
      dst3 += 3

      this.quats[dst4] = nqx
      this.quats[dst4 + 1] = nqy
      this.quats[dst4 + 2] = nqz
      this.quats[dst4 + 3] = nqw

      this.colorOpacities[dst4] = cr
      this.colorOpacities[dst4 + 1] = cg
      this.colorOpacities[dst4 + 2] = cb
      this.colorOpacities[dst4 + 3] = ca
      dst4 += 4
    }

    this.activeCount = nextCount
    this.dataVersion += 1
    this.positionsDirtyForWorker = true

    this.centerAttr.clearUpdateRanges()
    this.scaleAttr.clearUpdateRanges()
    this.quatAttr.clearUpdateRanges()
    this.colorOpacityAttr.clearUpdateRanges()

    if (grew) {
      this.centerAttr.addUpdateRange(0, this.activeCount * 3)
      this.scaleAttr.addUpdateRange(0, this.activeCount * 3)
      this.quatAttr.addUpdateRange(0, this.activeCount * 4)
      this.colorOpacityAttr.addUpdateRange(0, this.activeCount * 4)
    } else {
      this.centerAttr.addUpdateRange(startSlot * 3, countToWrite * 3)
      this.scaleAttr.addUpdateRange(startSlot * 3, countToWrite * 3)
      this.quatAttr.addUpdateRange(startSlot * 4, countToWrite * 4)
      this.colorOpacityAttr.addUpdateRange(startSlot * 4, countToWrite * 4)
    }

    this.centerAttr.needsUpdate = true
    this.scaleAttr.needsUpdate = true
    this.quatAttr.needsUpdate = true
    this.colorOpacityAttr.needsUpdate = true
    this.geometry.instanceCount = this.activeCount

    if (this.visible) {
      this.scheduleSort(true)
    }
    this.ctx?.requestRender()
  }

  private scheduleSort(force: boolean): void {
    if (this.disposed || !this.sortWorker || this.activeCount <= 1 || !this.ctx) return

    if (this.sortInFlight) {
      this.sortPending = true
      return
    }

    this.ctx.camera.getWorldDirection(this.scratchForward)
    if (!force && this.hasSortedOnce) {
      const dot = this.scratchForward.dot(this.lastSortedForward)
      if (dot >= CAMERA_ROT_DOT_THRESHOLD && !this.positionsDirtyForWorker) {
        return
      }
    }

    if (this.positionsDirtyForWorker) {
      const posCopy = this.positions3.slice(0, this.activeCount * 3)
      this.sortWorker.postMessage(
        {
          type: 'set_positions',
          positions: posCopy,
          count: this.activeCount,
          version: this.dataVersion
        },
        [posCopy.buffer]
      )
      this.positionsDirtyForWorker = false
    }

    this.lastSortedForward.copy(this.scratchForward)
    this.hasSortedOnce = true
    this.sortInFlight = true
    this.sortPending = false
    this.jobSeq += 1

    this.sortWorker.postMessage({
      type: 'sort',
      vx: this.scratchForward.x,
      vy: this.scratchForward.y,
      vz: this.scratchForward.z,
      count: this.activeCount,
      version: this.dataVersion,
      jobId: this.jobSeq
    })
  }

  private handleWorkerSorted(msg: WorkerSortedMessage): void {
    this.sortInFlight = false
    if (this.disposed || !msg || msg.type !== 'sorted') return

    this.lastSortMs = Number.isFinite(msg.sortMs) ? msg.sortMs : 0

    // Only apply if buffer size and dataset version still match current state
    if (msg.version === this.dataVersion && msg.count === this.activeCount && msg.count > 0) {
      const n = msg.count
      const indices = msg.indices
      const src = this.rawSplats
      const centers = this.centers
      const scales = this.scales
      const quats = this.quats
      const colorOp = this.colorOpacities

      let dst3 = 0
      let dst4 = 0
      for (let i = 0; i < n; i += 1) {
        const s = indices[i] * 14
        centers[dst3] = src[s]
        centers[dst3 + 1] = src[s + 1]
        centers[dst3 + 2] = src[s + 2]

        scales[dst3] = src[s + 3]
        scales[dst3 + 1] = src[s + 4]
        scales[dst3 + 2] = src[s + 5]
        dst3 += 3

        quats[dst4] = src[s + 6]
        quats[dst4 + 1] = src[s + 7]
        quats[dst4 + 2] = src[s + 8]
        quats[dst4 + 3] = src[s + 9]

        colorOp[dst4] = src[s + 10]
        colorOp[dst4 + 1] = src[s + 11]
        colorOp[dst4 + 2] = src[s + 12]
        colorOp[dst4 + 3] = src[s + 13]
        dst4 += 4
      }

      this.centerAttr.clearUpdateRanges()
      this.scaleAttr.clearUpdateRanges()
      this.quatAttr.clearUpdateRanges()
      this.colorOpacityAttr.clearUpdateRanges()

      this.centerAttr.addUpdateRange(0, n * 3)
      this.scaleAttr.addUpdateRange(0, n * 3)
      this.quatAttr.addUpdateRange(0, n * 4)
      this.colorOpacityAttr.addUpdateRange(0, n * 4)

      this.centerAttr.needsUpdate = true
      this.scaleAttr.needsUpdate = true
      this.quatAttr.needsUpdate = true
      this.colorOpacityAttr.needsUpdate = true
      this.geometry.instanceCount = n
      this.ctx?.requestRender()
    }

    if (this.sortPending || msg.version !== this.dataVersion) {
      this.sortPending = false
      if (this.visible) {
        this.scheduleSort(true)
      }
    }
  }

  public setClipZ(zMin: number, zMax: number): void {
    this.material.uniforms.uZMin.value = zMin
    this.material.uniforms.uZMax.value = zMax
    this.ctx?.requestRender()
  }

  public dispose(): void {
    this.disposed = true
    if (this.sortWorker) {
      this.sortWorker.terminate()
      this.sortWorker = null
    }
    if (this.ctx) {
      this.ctx.scene.remove(this.mesh)
      this.ctx = null
    }
    this.geometry.dispose()
    this.material.dispose()
  }
}
