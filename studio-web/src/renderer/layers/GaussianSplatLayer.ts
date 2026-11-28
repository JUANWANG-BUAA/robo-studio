import * as THREE from 'three'
import type {
  GaussianSplatBatch,
  SceneLayerContext,
  SceneLayerPlugin
} from '@/sdk/types'

export const MAX_SPLATS = 16_384

const SPLAT_VERTEX_SHADER = /* glsl */ `
attribute vec3 aCenter;
attribute vec3 aScale;
attribute vec4 aQuat;
attribute vec4 aColorOpacity;

uniform float uZMin;
uniform float uZMax;
uniform float uSplatScale;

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
  vColorOpacity = aColorOpacity;

  // Build world-space 3D Gaussian covariance: Sigma_w = R * diag(s^2) * R^T
  mat3 rotW = quatToMat3(normalize(aQuat));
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
 * Unpacks stride-14 Float32Array [cx,cy,cz, sx,sy,sz, qx,qy,qz,qw, r,g,b, opacity]
 * from ROS Z-up into Three.js Y-up pre-allocated GPU instance buffers.
 */
export class GaussianSplatLayer implements SceneLayerPlugin {
  public readonly id = 'layer-gaussian-splats'
  public readonly name = '3D 高斯泼溅 (3DGS)'
  public readonly entityPath = '/scene/gaussian_splats'
  public readonly description = 'WebGL2 Instanced 3D 高斯泼溅椭球着色器，可与 EDL 点云对比或混合'
  public readonly defaultVisible = false

  private ctx: SceneLayerContext | null = null
  private visible = false

  private readonly geometry: THREE.InstancedBufferGeometry
  private readonly material: THREE.ShaderMaterial
  private readonly mesh: THREE.Mesh

  private readonly centers: Float32Array
  private readonly scales: Float32Array
  private readonly quats: Float32Array
  private readonly colorOpacities: Float32Array

  private readonly centerAttr: THREE.InstancedBufferAttribute
  private readonly scaleAttr: THREE.InstancedBufferAttribute
  private readonly quatAttr: THREE.InstancedBufferAttribute
  private readonly colorOpacityAttr: THREE.InstancedBufferAttribute

  private activeCount = 0
  private writeCursor = 0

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

    this.centers = new Float32Array(MAX_SPLATS * 3)
    this.scales = new Float32Array(MAX_SPLATS * 3)
    this.quats = new Float32Array(MAX_SPLATS * 4)
    this.colorOpacities = new Float32Array(MAX_SPLATS * 4)

    this.centerAttr = new THREE.InstancedBufferAttribute(this.centers, 3)
    this.centerAttr.setUsage(THREE.DynamicDrawUsage)

    this.scaleAttr = new THREE.InstancedBufferAttribute(this.scales, 3)
    this.scaleAttr.setUsage(THREE.DynamicDrawUsage)

    this.quatAttr = new THREE.InstancedBufferAttribute(this.quats, 4)
    this.quatAttr.setUsage(THREE.DynamicDrawUsage)

    this.colorOpacityAttr = new THREE.InstancedBufferAttribute(this.colorOpacities, 4)
    this.colorOpacityAttr.setUsage(THREE.DynamicDrawUsage)

    this.geometry.setAttribute('aCenter', this.centerAttr)
    this.geometry.setAttribute('aScale', this.scaleAttr)
    this.geometry.setAttribute('aQuat', this.quatAttr)
    this.geometry.setAttribute('aColorOpacity', this.colorOpacityAttr)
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
        uSplatScale: { value: 1.0 }
      }
    })

    this.mesh = new THREE.Mesh(this.geometry, this.material)
    this.mesh.name = 'layer-gaussian-splats'
    this.mesh.frustumCulled = false
    this.mesh.renderOrder = 2
  }

  public mount(ctx: SceneLayerContext): void {
    this.ctx = ctx
    this.mesh.visible = this.visible
    ctx.scene.add(this.mesh)
  }

  public setVisible(visible: boolean): void {
    this.visible = visible
    this.mesh.visible = visible
    this.ctx?.requestRender()
  }

  public isVisible(): boolean {
    return this.visible
  }

  public getSplatCount(): number {
    return this.activeCount
  }

  public onGaussianSplats(batch: GaussianSplatBatch): void {
    if (batch.reset) {
      this.activeCount = 0
      this.writeCursor = 0
    }

    const raw = batch.data
    const available = Math.floor(raw.length / 14)
    const totalIncoming = Math.min(batch.splatCount, available)
    if (totalIncoming <= 0) {
      this.geometry.instanceCount = this.activeCount
      this.ctx?.requestRender()
      return
    }

    const countToWrite = Math.min(totalIncoming, MAX_SPLATS)
    const srcStart = totalIncoming - countToWrite
    const startSlot = this.writeCursor
    const firstChunk = Math.min(countToWrite, MAX_SPLATS - startSlot)
    const secondChunk = countToWrite - firstChunk

    const writeRange = (srcSplatOffset: number, dstSlotStart: number, count: number): void => {
      let srcIdx = srcSplatOffset * 14
      let dst3 = dstSlotStart * 3
      let dst4 = dstSlotStart * 4

      for (let i = 0; i < count; i += 1) {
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
        this.centers[dst3] = cx
        this.centers[dst3 + 1] = cz
        this.centers[dst3 + 2] = -cy

        this.scales[dst3] = Math.max(0.01, Math.abs(sx))
        this.scales[dst3 + 1] = Math.max(0.01, Math.abs(sz))
        this.scales[dst3 + 2] = Math.max(0.01, Math.abs(sy))
        dst3 += 3

        const tx = qx
        const ty = qz
        const tz = -qy
        const tw = qw
        const invLen = 1.0 / Math.max(1e-6, Math.hypot(tx, ty, tz, tw))
        this.quats[dst4] = tx * invLen
        this.quats[dst4 + 1] = ty * invLen
        this.quats[dst4 + 2] = tz * invLen
        this.quats[dst4 + 3] = tw * invLen

        this.colorOpacities[dst4] = Math.max(0, Math.min(1, r))
        this.colorOpacities[dst4 + 1] = Math.max(0, Math.min(1, g))
        this.colorOpacities[dst4 + 2] = Math.max(0, Math.min(1, b))
        this.colorOpacities[dst4 + 3] = Math.max(0, Math.min(1, opacity))
        dst4 += 4
      }
    }

    writeRange(srcStart, startSlot, firstChunk)
    if (secondChunk > 0) {
      writeRange(srcStart + firstChunk, 0, secondChunk)
    }

    this.writeCursor = (startSlot + countToWrite) % MAX_SPLATS
    this.activeCount = Math.min(MAX_SPLATS, this.activeCount + countToWrite)

    this.centerAttr.clearUpdateRanges()
    this.scaleAttr.clearUpdateRanges()
    this.quatAttr.clearUpdateRanges()
    this.colorOpacityAttr.clearUpdateRanges()

    if (firstChunk > 0) {
      this.centerAttr.addUpdateRange(startSlot * 3, firstChunk * 3)
      this.scaleAttr.addUpdateRange(startSlot * 3, firstChunk * 3)
      this.quatAttr.addUpdateRange(startSlot * 4, firstChunk * 4)
      this.colorOpacityAttr.addUpdateRange(startSlot * 4, firstChunk * 4)
    }
    if (secondChunk > 0) {
      this.centerAttr.addUpdateRange(0, secondChunk * 3)
      this.scaleAttr.addUpdateRange(0, secondChunk * 3)
      this.quatAttr.addUpdateRange(0, secondChunk * 4)
      this.colorOpacityAttr.addUpdateRange(0, secondChunk * 4)
    }

    this.centerAttr.needsUpdate = true
    this.scaleAttr.needsUpdate = true
    this.quatAttr.needsUpdate = true
    this.colorOpacityAttr.needsUpdate = true
    this.geometry.instanceCount = this.activeCount
    this.ctx?.requestRender()
  }

  public setClipZ(zMin: number, zMax: number): void {
    this.material.uniforms.uZMin.value = zMin
    this.material.uniforms.uZMax.value = zMax
    this.ctx?.requestRender()
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.mesh)
      this.ctx = null
    }
    this.geometry.dispose()
    this.material.dispose()
  }
}
