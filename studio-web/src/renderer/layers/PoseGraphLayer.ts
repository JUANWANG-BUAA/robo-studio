import * as THREE from 'three'
import type {
  PoseGraphNode,
  PoseGraphPayload,
  SceneLayerContext,
  SceneLayerPlugin
} from '@/sdk/types'
import { rosToThreePos } from '../coords'

const MAX_KEYFRAME_NODES = 4096
const LOOP_ARC_SEGMENTS = 16

const COLOR_NODE_DEFAULT = new THREE.Color('#8aa0d8')
const COLOR_NODE_SELECTED = new THREE.Color('#e6be6a')
const COLOR_ODOM_EDGE = new THREE.Color('#7fa6c9')
const COLOR_GPS_EDGE = new THREE.Color('#598b8d')
const COLOR_LOOP_GOOD = new THREE.Color('#7fb08e') // residual < 0.05m
const COLOR_LOOP_WARN = new THREE.Color('#c9a75f') // 0.05..0.15m
const COLOR_LOOP_BAD = new THREE.Color('#d98a8a') // > 0.15m

export class PoseGraphLayer implements SceneLayerPlugin {
  public readonly id = 'layer-pose-graph'
  public readonly name = 'SLAM 位姿图与回环'
  public readonly entityPath = '/slam/pose_graph'
  public readonly description = '关键帧节点、里程计边及按残差着色的3D抛物线回环约束弧'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private visible = true

  private readonly nodeGeometry: THREE.SphereGeometry
  private readonly nodeMaterial: THREE.MeshStandardMaterial
  private readonly nodeMesh: THREE.InstancedMesh

  private readonly odomGeometry = new THREE.BufferGeometry()
  private readonly odomMaterial = new THREE.LineBasicMaterial({
    color: COLOR_ODOM_EDGE,
    transparent: true,
    opacity: 0.78
  })
  private readonly odomLines: THREE.LineSegments

  private readonly loopGeometry = new THREE.BufferGeometry()
  private readonly loopMaterial = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.92
  })
  private readonly loopLines: THREE.LineSegments

  private readonly gpsGeometry = new THREE.BufferGeometry()
  private readonly gpsMaterial = new THREE.LineBasicMaterial({
    color: COLOR_GPS_EDGE,
    transparent: true,
    opacity: 0.65
  })
  private readonly gpsLines: THREE.LineSegments

  private latestPayload: PoseGraphPayload | null = null
  private selectedKeyframeId: number | null = null

  private readonly scratchMatrix = new THREE.Matrix4()
  private readonly scratchPos = new THREE.Vector3()
  private readonly scratchScale = new THREE.Vector3()
  private readonly scratchQuat = new THREE.Quaternion()

  constructor() {
    this.group.name = 'layer-pose-graph'

    this.nodeGeometry = new THREE.SphereGeometry(0.16, 12, 10)
    this.nodeMaterial = new THREE.MeshStandardMaterial({
      color: '#ffffff',
      roughness: 0.45,
      metalness: 0.15
    })
    this.nodeMesh = new THREE.InstancedMesh(
      this.nodeGeometry,
      this.nodeMaterial,
      MAX_KEYFRAME_NODES
    )
    // Pre-initialize instanceColor buffer so USE_INSTANCING_COLOR compiles from frame 0
    this.nodeMesh.setColorAt(0, COLOR_NODE_DEFAULT)
    this.nodeMesh.count = 0
    this.nodeMesh.frustumCulled = false
    this.nodeMesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage)

    this.odomLines = new THREE.LineSegments(this.odomGeometry, this.odomMaterial)
    this.odomLines.frustumCulled = false

    this.loopLines = new THREE.LineSegments(this.loopGeometry, this.loopMaterial)
    this.loopLines.frustumCulled = false

    this.gpsLines = new THREE.LineSegments(this.gpsGeometry, this.gpsMaterial)
    this.gpsLines.frustumCulled = false

    this.group.add(this.nodeMesh, this.odomLines, this.loopLines, this.gpsLines)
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

  public setSelectedKeyframe(id: number | null): void {
    if (this.selectedKeyframeId === id) return
    this.selectedKeyframeId = id
    if (this.latestPayload) {
      this.updateNodes(this.latestPayload.nodes)
      this.ctx?.requestRender()
    }
  }

  public onPoseGraph(pg: PoseGraphPayload): void {
    this.latestPayload = pg
    this.updateNodes(pg.nodes)
    this.updateEdges(pg)
    this.ctx?.requestRender()
  }

  private updateNodes(nodes: PoseGraphNode[]): void {
    const count = Math.min(nodes.length, MAX_KEYFRAME_NODES)
    this.nodeMesh.count = count

    for (let i = 0; i < count; i++) {
      const n = nodes[i]
      const isSelected = this.selectedKeyframeId !== null && n.id === this.selectedKeyframeId
      rosToThreePos(n.x, n.y, n.z, this.scratchPos)
      const s = isSelected ? 1.6 : 1.0
      this.scratchScale.set(s, s, s)
      this.scratchMatrix.compose(this.scratchPos, this.scratchQuat, this.scratchScale)
      this.nodeMesh.setMatrixAt(i, this.scratchMatrix)
      this.nodeMesh.setColorAt(i, isSelected ? COLOR_NODE_SELECTED : COLOR_NODE_DEFAULT)
    }

    this.nodeMesh.instanceMatrix.needsUpdate = true
    if (this.nodeMesh.instanceColor) {
      this.nodeMesh.instanceColor.needsUpdate = true
    }
  }

  private updateEdges(pg: PoseGraphPayload): void {
    const nodeById = new Map<number, PoseGraphNode>()
    for (const n of pg.nodes) {
      nodeById.set(n.id, n)
    }

    const odomPositions: number[] = []
    const loopPositions: number[] = []
    const loopColors: number[] = []
    const gpsPositions: number[] = []

    const pA = new THREE.Vector3()
    const pB = new THREE.Vector3()
    const ptPrev = new THREE.Vector3()
    const ptCurr = new THREE.Vector3()

    for (const edge of pg.edges) {
      const a = nodeById.get(edge.from)
      const b = nodeById.get(edge.to)
      if (!a || !b) continue

      rosToThreePos(a.x, a.y, a.z, pA)
      rosToThreePos(b.x, b.y, b.z, pB)

      if (edge.kind === 'odom') {
        odomPositions.push(pA.x, pA.y, pA.z, pB.x, pB.y, pB.z)
      } else if (edge.kind === 'loop') {
        const chord = pA.distanceTo(pB)
        const apexHeight = Math.max(0.85, Math.min(5.5, chord * 0.28 + 0.85))
        const color =
          edge.residual < 0.05
            ? COLOR_LOOP_GOOD
            : edge.residual <= 0.15
              ? COLOR_LOOP_WARN
              : COLOR_LOOP_BAD

        ptPrev.copy(pA)
        for (let s = 1; s <= LOOP_ARC_SEGMENTS; s++) {
          const t = s / LOOP_ARC_SEGMENTS
          ptCurr.lerpVectors(pA, pB, t)
          // Parabolic elevation in Three.js +Y: 4*t*(1-t) peaks at 1.0 when t=0.5
          ptCurr.y += 4.0 * t * (1.0 - t) * apexHeight

          loopPositions.push(ptPrev.x, ptPrev.y, ptPrev.z, ptCurr.x, ptCurr.y, ptCurr.z)
          loopColors.push(color.r, color.g, color.b, color.r, color.g, color.b)
          ptPrev.copy(ptCurr)
        }
      } else if (edge.kind === 'gps') {
        gpsPositions.push(pA.x, pA.y, pA.z, pB.x, pB.y, pB.z)
      }
    }

    this.odomGeometry.setAttribute(
      'position',
      new THREE.Float32BufferAttribute(odomPositions, 3)
    )
    this.odomGeometry.computeBoundingSphere()

    this.loopGeometry.setAttribute(
      'position',
      new THREE.Float32BufferAttribute(loopPositions, 3)
    )
    this.loopGeometry.setAttribute('color', new THREE.Float32BufferAttribute(loopColors, 3))
    this.loopGeometry.computeBoundingSphere()

    this.gpsGeometry.setAttribute('position', new THREE.Float32BufferAttribute(gpsPositions, 3))
    this.gpsGeometry.computeBoundingSphere()
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    this.nodeGeometry.dispose()
    this.nodeMaterial.dispose()
    this.odomGeometry.dispose()
    this.odomMaterial.dispose()
    this.loopGeometry.dispose()
    this.loopMaterial.dispose()
    this.gpsGeometry.dispose()
    this.gpsMaterial.dispose()
  }
}
