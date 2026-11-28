import * as THREE from 'three'
import type { PoseGraphPayload, SceneLayerContext, SceneLayerPlugin } from '@/sdk/types'
import { rosToThreePos, rosYawToThreeYaw } from '../coords'

const MAX_ELLIPSOIDS = 4096

const COLOR_COV_TIGHT = new THREE.Color('#598b8d') // mineral teal
const COLOR_COV_MED = new THREE.Color('#c8a45d') // warm ochre
const COLOR_COV_WIDE = new THREE.Color('#c26e5a') // terracotta

export class CovarianceLayer implements SceneLayerPlugin {
  public readonly id = 'layer-covariance'
  public readonly name = '3σ 位姿协方差椭球'
  public readonly entityPath = '/slam/covariance'
  public readonly description = '围绕关键帧位姿渲染 3σ 不确定性椭球（[sx, sz, sy] 映射）'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private visible = true

  private readonly sphereGeo: THREE.SphereGeometry
  private readonly wireMat: THREE.MeshBasicMaterial
  private readonly fillMat: THREE.MeshBasicMaterial
  private readonly wireMesh: THREE.InstancedMesh
  private readonly fillMesh: THREE.InstancedMesh

  private readonly scratchPos = new THREE.Vector3()
  private readonly scratchQuat = new THREE.Quaternion()
  private readonly scratchScale = new THREE.Vector3()
  private readonly scratchMatrix = new THREE.Matrix4()
  private readonly scratchUp = new THREE.Vector3(0, 1, 0)
  private readonly scratchColor = new THREE.Color()

  constructor() {
    this.group.name = 'layer-covariance'

    this.sphereGeo = new THREE.SphereGeometry(1.0, 12, 8)
    this.wireMat = new THREE.MeshBasicMaterial({
      color: '#ffffff',
      wireframe: true,
      transparent: true,
      opacity: 0.42,
      depthWrite: false
    })
    this.fillMat = new THREE.MeshBasicMaterial({
      color: '#ffffff',
      transparent: true,
      opacity: 0.11,
      depthWrite: false,
      side: THREE.FrontSide
    })

    this.wireMesh = new THREE.InstancedMesh(this.sphereGeo, this.wireMat, MAX_ELLIPSOIDS)
    this.fillMesh = new THREE.InstancedMesh(this.sphereGeo, this.fillMat, MAX_ELLIPSOIDS)

    // Pre-initialize instanceColor buffers so USE_INSTANCING_COLOR compiles from frame 0
    this.wireMesh.setColorAt(0, COLOR_COV_TIGHT)
    this.fillMesh.setColorAt(0, COLOR_COV_TIGHT)
    this.wireMesh.count = 0
    this.fillMesh.count = 0
    this.wireMesh.frustumCulled = false
    this.fillMesh.frustumCulled = false
    this.wireMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage)
    this.fillMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage)

    this.group.add(this.fillMesh, this.wireMesh)
  }

  public mount(ctx: SceneLayerContext): void {
    this.ctx = ctx
    this.group.visible = this.visible
    ctx.scene.add(this.group)
  }

  public setVisible(visible: boolean): void {
    this.visible = visible
    this.group.visible = visible
    this.ctx?.requestRender()
  }

  public isVisible(): boolean {
    return this.visible
  }

  public onPoseGraph(pg: PoseGraphPayload): void {
    const nodes = pg.nodes
    const count = Math.min(nodes.length, MAX_ELLIPSOIDS)
    this.wireMesh.count = count
    this.fillMesh.count = count

    for (let i = 0; i < count; i++) {
      const n = nodes[i]
      rosToThreePos(n.x, n.y, n.z, this.scratchPos)
      this.scratchQuat.setFromAxisAngle(this.scratchUp, rosYawToThreeYaw(n.yaw))

      // ROS 1-sigma [sx, sy, sz] -> Three.js 3-sigma [3*sx, 3*sz, 3*sy]
      const sx = Math.max(0.025, n.cov[0]) * 3.0
      const sy = Math.max(0.025, n.cov[1]) * 3.0
      const sz = Math.max(0.025, n.cov[2]) * 3.0
      this.scratchScale.set(sx, sz, sy)

      this.scratchMatrix.compose(this.scratchPos, this.scratchQuat, this.scratchScale)
      this.wireMesh.setMatrixAt(i, this.scratchMatrix)
      this.fillMesh.setMatrixAt(i, this.scratchMatrix)

      // Color tint by isotropic 1-sigma magnitude
      const sigmaNorm = Math.sqrt(n.cov[0] * n.cov[0] + n.cov[1] * n.cov[1] + n.cov[2] * n.cov[2])
      if (sigmaNorm <= 0.12) {
        this.scratchColor
          .copy(COLOR_COV_TIGHT)
          .lerp(COLOR_COV_MED, Math.max(0, Math.min(1, sigmaNorm / 0.12)))
      } else {
        this.scratchColor
          .copy(COLOR_COV_MED)
          .lerp(COLOR_COV_WIDE, Math.max(0, Math.min(1, (sigmaNorm - 0.12) / 0.18)))
      }

      this.wireMesh.setColorAt(i, this.scratchColor)
      this.fillMesh.setColorAt(i, this.scratchColor)
    }

    this.wireMesh.instanceMatrix.needsUpdate = true
    this.fillMesh.instanceMatrix.needsUpdate = true
    if (this.wireMesh.instanceColor) this.wireMesh.instanceColor.needsUpdate = true
    if (this.fillMesh.instanceColor) this.fillMesh.instanceColor.needsUpdate = true

    this.ctx?.requestRender()
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    this.sphereGeo.dispose()
    this.wireMat.dispose()
    this.fillMat.dispose()
  }
}
