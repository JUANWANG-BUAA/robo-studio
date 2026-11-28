import * as THREE from 'three'
import type {
  SceneLayerContext,
  SceneLayerPlugin,
  VlaActionStep,
  VlaVlmOverlayPayload,
  VlmBbox3D
} from '@/sdk/types'
import { rosToThreePos, rosYawToThreeYaw } from '../coords'

const MAX_ACTION_STEPS = 64
const MAX_BBOXES = 64

// Ink-Editorial muted semantic colors (no neon)
const COLOR_VEHICLE = new THREE.Color('#c9a75f') // warm amber
const COLOR_ARCH = new THREE.Color('#7fb08e') // sage
const COLOR_TARGET = new THREE.Color('#8aa0d8') // slate-blue
const COLOR_GRIPPER_CLOSED = new THREE.Color('#d98a8a') // terracotta
const COLOR_GRIPPER_MID = new THREE.Color('#c9a75f') // warm amber
const COLOR_GRIPPER_OPEN = new THREE.Color('#8aa0d8') // slate-blue
const COLOR_HORIZON_END = new THREE.Color('#7fb08e') // sage

function classifySemanticColor(label: string): THREE.Color {
  const lower = label.toLowerCase()
  if (
    lower.includes('car') ||
    lower.includes('shuttle') ||
    lower.includes('vehicle') ||
    lower.includes('bus') ||
    lower.includes('truck') ||
    label.includes('车')
  ) {
    return COLOR_VEHICLE
  }
  if (
    lower.includes('pillar') ||
    lower.includes('column') ||
    lower.includes('bridge') ||
    lower.includes('building') ||
    lower.includes('wall') ||
    lower.includes('arch') ||
    lower.includes('corridor') ||
    lower.includes('colonnade') ||
    label.includes('柱') ||
    label.includes('桥') ||
    label.includes('建筑') ||
    label.includes('廊')
  ) {
    return COLOR_ARCH
  }
  return COLOR_TARGET
}

interface PooledBoxVisual {
  container: THREE.Group
  wire: THREE.LineSegments
  wireMat: THREE.LineBasicMaterial
  fill: THREE.Mesh
  fillMat: THREE.MeshBasicMaterial
  heading: THREE.Line
  headingMat: THREE.LineBasicMaterial
}

export class VlaOverlayLayer implements SceneLayerPlugin {
  public readonly id = 'layer-vla-overlay'
  public readonly name = 'VLA 动作规划与 VLM 3D 框'
  public readonly entityPath = '/vla/plan_and_semantics'
  public readonly description = 'VLM 语义 3D 定向包围盒与 16 步 VLA 动作块未来规划轨迹'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private readonly boxesGroup = new THREE.Group()
  private visible = true

  // Shared unit geometries for 3D semantic boxes
  private readonly unitBoxGeo: THREE.BoxGeometry
  private readonly unitEdgesGeo: THREE.EdgesGeometry
  private readonly headingGeo: THREE.BufferGeometry
  private readonly boxPool: PooledBoxVisual[] = []

  // VLA action-chunk trajectory line & instanced waypoint beads
  private readonly trajGeo = new THREE.BufferGeometry()
  private readonly trajMat = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.92
  })
  private readonly trajLine: THREE.Line

  private readonly beadGeo: THREE.SphereGeometry
  private readonly beadMat: THREE.MeshStandardMaterial
  private readonly beadMesh: THREE.InstancedMesh

  private readonly goalRingGeo: THREE.RingGeometry
  private readonly goalRingMat: THREE.MeshBasicMaterial
  private readonly goalRing: THREE.Mesh

  private readonly scratchPos = new THREE.Vector3()
  private readonly scratchQuat = new THREE.Quaternion()
  private readonly scratchScale = new THREE.Vector3()
  private readonly scratchMatrix = new THREE.Matrix4()
  private readonly scratchColor = new THREE.Color()

  constructor() {
    this.group.name = 'layer-vla-overlay'
    this.boxesGroup.name = 'vla-bboxes-3d'

    this.unitBoxGeo = new THREE.BoxGeometry(1, 1, 1)
    this.unitEdgesGeo = new THREE.EdgesGeometry(this.unitBoxGeo)
    this.headingGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0.65, 0, 0)
    ])

    this.trajLine = new THREE.Line(this.trajGeo, this.trajMat)
    this.trajLine.frustumCulled = false
    this.trajLine.renderOrder = 3

    this.beadGeo = new THREE.SphereGeometry(0.11, 10, 8)
    this.beadMat = new THREE.MeshStandardMaterial({
      color: '#e8e8e8',
      roughness: 0.4,
      metalness: 0.12
    })
    this.beadMesh = new THREE.InstancedMesh(this.beadGeo, this.beadMat, MAX_ACTION_STEPS)
    this.beadMesh.setColorAt(0, COLOR_GRIPPER_OPEN)
    this.beadMesh.count = 0
    this.beadMesh.frustumCulled = false
    this.beadMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage)

    this.goalRingGeo = new THREE.RingGeometry(0.22, 0.3, 24)
    this.goalRingGeo.rotateX(-Math.PI / 2)
    this.goalRingMat = new THREE.MeshBasicMaterial({
      color: COLOR_HORIZON_END,
      transparent: true,
      opacity: 0.85,
      side: THREE.DoubleSide,
      depthWrite: false
    })
    this.goalRing = new THREE.Mesh(this.goalRingGeo, this.goalRingMat)
    this.goalRing.visible = false

    this.group.add(this.boxesGroup, this.trajLine, this.beadMesh, this.goalRing)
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

  public onVlaOverlay(vla: VlaVlmOverlayPayload): void {
    this.updateBboxes(vla.bboxes_3d)
    this.updateActionChunk(vla.action_chunk)
    this.ctx?.requestRender()
  }

  private ensureBoxVisual(index: number): PooledBoxVisual {
    if (index < this.boxPool.length) {
      return this.boxPool[index]
    }
    const container = new THREE.Group()
    const wireMat = new THREE.LineBasicMaterial({
      color: COLOR_TARGET,
      transparent: true,
      opacity: 0.92
    })
    const wire = new THREE.LineSegments(this.unitEdgesGeo, wireMat)
    const fillMat = new THREE.MeshBasicMaterial({
      color: COLOR_TARGET,
      transparent: true,
      opacity: 0.13,
      depthWrite: false,
      side: THREE.DoubleSide
    })
    const fill = new THREE.Mesh(this.unitBoxGeo, fillMat)
    const headingMat = new THREE.LineBasicMaterial({
      color: COLOR_TARGET,
      transparent: true,
      opacity: 0.95
    })
    const heading = new THREE.Line(this.headingGeo, headingMat)

    container.add(fill, wire, heading)
    container.visible = false
    this.boxesGroup.add(container)

    const item: PooledBoxVisual = { container, wire, wireMat, fill, fillMat, heading, headingMat }
    this.boxPool.push(item)
    return item
  }

  private updateBboxes(bboxes: VlmBbox3D[]): void {
    const count = Math.min(bboxes.length, MAX_BBOXES)
    for (let i = 0; i < count; i += 1) {
      const b = bboxes[i]
      const vis = this.ensureBoxVisual(i)
      const col = classifySemanticColor(b.label)

      rosToThreePos(b.center[0], b.center[1], b.center[2], vis.container.position)
      vis.container.rotation.set(0, rosYawToThreeYaw(b.yaw_rad), 0)

      // ROS box size [dx, dy, dz] -> Three.js scale [dx, dz, dy]
      const sx = Math.max(0.15, b.size[0])
      const sy = Math.max(0.15, b.size[2])
      const sz = Math.max(0.15, b.size[1])
      vis.wire.scale.set(sx, sy, sz)
      vis.fill.scale.set(sx, sy, sz)
      vis.heading.scale.set(sx, 1, 1)

      vis.wireMat.color.copy(col)
      vis.fillMat.color.copy(col)
      vis.headingMat.color.copy(col)
      vis.container.visible = true
    }

    for (let i = count; i < this.boxPool.length; i += 1) {
      this.boxPool[i].container.visible = false
    }
  }

  private updateActionChunk(steps: VlaActionStep[]): void {
    const count = Math.min(steps.length, MAX_ACTION_STEPS)
    this.beadMesh.count = count

    if (count === 0) {
      this.trajGeo.setAttribute('position', new THREE.Float32BufferAttribute([], 3))
      this.trajGeo.setAttribute('color', new THREE.Float32BufferAttribute([], 3))
      this.goalRing.visible = false
      return
    }

    const linePositions = new Float32Array(count * 3)
    const lineColors = new Float32Array(count * 3)
    this.scratchQuat.identity()

    for (let i = 0; i < count; i += 1) {
      const s = steps[i]
      rosToThreePos(s.x, s.y, s.z, this.scratchPos)
      this.scratchPos.y += 0.08

      linePositions[i * 3] = this.scratchPos.x
      linePositions[i * 3 + 1] = this.scratchPos.y
      linePositions[i * 3 + 2] = this.scratchPos.z

      const t = count > 1 ? i / (count - 1) : 1
      if (s.gripper < 0.35) {
        this.scratchColor.copy(COLOR_GRIPPER_CLOSED)
      } else if (s.gripper < 0.7) {
        this.scratchColor.copy(COLOR_GRIPPER_MID)
      } else {
        this.scratchColor.copy(COLOR_GRIPPER_OPEN).lerp(COLOR_HORIZON_END, t * 0.85)
      }

      lineColors[i * 3] = this.scratchColor.r
      lineColors[i * 3 + 1] = this.scratchColor.g
      lineColors[i * 3 + 2] = this.scratchColor.b

      const radiusScale = i === count - 1 ? 1.45 : 0.85 + 0.35 * t
      this.scratchScale.set(radiusScale, radiusScale, radiusScale)
      this.scratchMatrix.compose(this.scratchPos, this.scratchQuat, this.scratchScale)
      this.beadMesh.setMatrixAt(i, this.scratchMatrix)
      this.beadMesh.setColorAt(i, this.scratchColor)
    }

    this.trajGeo.setAttribute('position', new THREE.BufferAttribute(linePositions, 3))
    this.trajGeo.setAttribute('color', new THREE.BufferAttribute(lineColors, 3))
    this.trajGeo.computeBoundingSphere()

    this.beadMesh.instanceMatrix.needsUpdate = true
    if (this.beadMesh.instanceColor) {
      this.beadMesh.instanceColor.needsUpdate = true
    }

    // Place terminal horizon marker ring at final step
    const last = steps[count - 1]
    rosToThreePos(last.x, last.y, last.z, this.goalRing.position)
    this.goalRing.position.y += 0.04
    this.goalRing.visible = true
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    for (const item of this.boxPool) {
      item.wireMat.dispose()
      item.fillMat.dispose()
      item.headingMat.dispose()
    }
    this.boxPool.length = 0
    this.unitBoxGeo.dispose()
    this.unitEdgesGeo.dispose()
    this.headingGeo.dispose()
    this.trajGeo.dispose()
    this.trajMat.dispose()
    this.beadGeo.dispose()
    this.beadMat.dispose()
    this.goalRingGeo.dispose()
    this.goalRingMat.dispose()
  }
}
