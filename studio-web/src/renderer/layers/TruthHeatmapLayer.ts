import * as THREE from 'three'
import type { PoseGraphPayload, SceneLayerContext, SceneLayerPlugin } from '@/sdk/types'
import { rosToThreePos, sampleAteErrorColor } from '../coords'

const RIBBON_HALF_WIDTH = 0.085

export class TruthHeatmapLayer implements SceneLayerPlugin {
  public readonly id = 'layer-truth-heatmap'
  public readonly name = '真值轨迹与 ATE 热图'
  public readonly entityPath = '/slam/truth_eval'
  public readonly description = '真值虚线轨迹、按 ATE 误差着色的估计轨迹带及对应误差垂线'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private visible = true

  private readonly gtGeometry = new THREE.BufferGeometry()
  private readonly gtMaterial = new THREE.LineDashedMaterial({
    color: '#c7d2dc',
    dashSize: 0.45,
    gapSize: 0.25,
    transparent: true,
    opacity: 0.85
  })
  private readonly gtLine: THREE.Line

  private readonly estLineGeometry = new THREE.BufferGeometry()
  private readonly estLineMaterial = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.96
  })
  private readonly estLine: THREE.Line

  // Flat ribbon strip gives crisp ATE color legibility despite WebGL 1px line limit
  private readonly ribbonGeometry = new THREE.BufferGeometry()
  private readonly ribbonMaterial = new THREE.MeshBasicMaterial({
    vertexColors: true,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.78,
    depthWrite: false
  })
  private readonly ribbonMesh: THREE.Mesh

  private readonly dropGeometry = new THREE.BufferGeometry()
  private readonly dropMaterial = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.62
  })
  private readonly dropLines: THREE.LineSegments

  constructor() {
    this.group.name = 'layer-truth-heatmap'

    this.gtLine = new THREE.Line(this.gtGeometry, this.gtMaterial)
    this.gtLine.frustumCulled = false

    this.estLine = new THREE.Line(this.estLineGeometry, this.estLineMaterial)
    this.estLine.frustumCulled = false

    this.ribbonMesh = new THREE.Mesh(this.ribbonGeometry, this.ribbonMaterial)
    this.ribbonMesh.frustumCulled = false

    this.dropLines = new THREE.LineSegments(this.dropGeometry, this.dropMaterial)
    this.dropLines.frustumCulled = false

    this.group.add(this.gtLine, this.ribbonMesh, this.estLine, this.dropLines)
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
    const gtPath = pg.gt_path
    const nodes = pg.nodes

    // 1. Ground-truth dashed line
    const gtThreePoints: THREE.Vector3[] = []
    const gtPositions = new Float32Array(gtPath.length * 3)
    for (let i = 0; i < gtPath.length; i++) {
      const p = rosToThreePos(gtPath[i][0], gtPath[i][1], gtPath[i][2])
      gtThreePoints.push(p)
      gtPositions[i * 3] = p.x
      gtPositions[i * 3 + 1] = p.y
      gtPositions[i * 3 + 2] = p.z
    }
    this.gtGeometry.setAttribute('position', new THREE.BufferAttribute(gtPositions, 3))
    if (gtPath.length >= 2) {
      this.gtLine.computeLineDistances()
    }
    this.gtGeometry.computeBoundingSphere()

    // 2. Estimated trajectory line + ATE heatmap ribbon
    const estThreePoints: THREE.Vector3[] = []
    const estColors: THREE.Color[] = []
    const estPosArr = new Float32Array(nodes.length * 3)
    const estColArr = new Float32Array(nodes.length * 3)

    for (let i = 0; i < nodes.length; i++) {
      const n = nodes[i]
      const p = rosToThreePos(n.x, n.y, n.z)
      const col = sampleAteErrorColor(n.ate_m)
      estThreePoints.push(p)
      estColors.push(col)

      estPosArr[i * 3] = p.x
      estPosArr[i * 3 + 1] = p.y + 0.02
      estPosArr[i * 3 + 2] = p.z

      estColArr[i * 3] = col.r
      estColArr[i * 3 + 1] = col.g
      estColArr[i * 3 + 2] = col.b
    }

    this.estLineGeometry.setAttribute('position', new THREE.BufferAttribute(estPosArr, 3))
    this.estLineGeometry.setAttribute('color', new THREE.BufferAttribute(estColArr, 3))
    this.estLineGeometry.computeBoundingSphere()

    // Build ribbon triangle strip along estimated path
    if (estThreePoints.length >= 2) {
      const segCount = estThreePoints.length - 1
      const ribPositions = new Float32Array(segCount * 6 * 3)
      const ribColors = new Float32Array(segCount * 6 * 3)
      const tangent = new THREE.Vector3()
      const side = new THREE.Vector3()
      const up = new THREE.Vector3(0, 1, 0)

      let vOff = 0
      const pushVert = (vx: number, vy: number, vz: number, c: THREE.Color) => {
        ribPositions[vOff] = vx
        ribPositions[vOff + 1] = vy
        ribPositions[vOff + 2] = vz
        ribColors[vOff] = c.r
        ribColors[vOff + 1] = c.g
        ribColors[vOff + 2] = c.b
        vOff += 3
      }

      for (let i = 0; i < segCount; i++) {
        const a = estThreePoints[i]
        const b = estThreePoints[i + 1]
        const ca = estColors[i]
        const cb = estColors[i + 1]

        tangent.subVectors(b, a)
        tangent.y = 0
        if (tangent.lengthSq() < 1e-8) {
          tangent.set(1, 0, 0)
        } else {
          tangent.normalize()
        }
        side.crossVectors(up, tangent).normalize().multiplyScalar(RIBBON_HALF_WIDTH)

        const axL = a.x - side.x
        const azL = a.z - side.z
        const axR = a.x + side.x
        const azR = a.z + side.z

        const bxL = b.x - side.x
        const bzL = b.z - side.z
        const bxR = b.x + side.x
        const bzR = b.z + side.z

        const ay = a.y + 0.015
        const by = b.y + 0.015

        // Two triangles per quad
        pushVert(axL, ay, azL, ca)
        pushVert(axR, ay, azR, ca)
        pushVert(bxR, by, bzR, cb)

        pushVert(axL, ay, azL, ca)
        pushVert(bxR, by, bzR, cb)
        pushVert(bxL, by, bzL, cb)
      }

      this.ribbonGeometry.setAttribute('position', new THREE.BufferAttribute(ribPositions, 3))
      this.ribbonGeometry.setAttribute('color', new THREE.BufferAttribute(ribColors, 3))
      this.ribbonGeometry.computeBoundingSphere()
    } else {
      this.ribbonGeometry.setAttribute('position', new THREE.Float32BufferAttribute([], 3))
      this.ribbonGeometry.setAttribute('color', new THREE.Float32BufferAttribute([], 3))
    }

    // 3. Subtle error drop-bars connecting estimated pose to corresponding ground-truth point
    const dropPos: number[] = []
    const dropCol: number[] = []

    if (estThreePoints.length > 0 && gtThreePoints.length > 0) {
      const maxEstIdx = Math.max(1, estThreePoints.length - 1)
      const maxGtIdx = gtThreePoints.length - 1

      for (let i = 0; i < estThreePoints.length; i++) {
        const gtIdx = Math.min(maxGtIdx, Math.round((i / maxEstIdx) * maxGtIdx))
        const estP = estThreePoints[i]
        const gtP = gtThreePoints[gtIdx]
        const col = estColors[i]

        dropPos.push(estP.x, estP.y, estP.z, gtP.x, gtP.y, gtP.z)
        dropCol.push(col.r, col.g, col.b, col.r * 0.7, col.g * 0.7, col.b * 0.7)
      }
    }

    this.dropGeometry.setAttribute('position', new THREE.Float32BufferAttribute(dropPos, 3))
    this.dropGeometry.setAttribute('color', new THREE.Float32BufferAttribute(dropCol, 3))
    this.dropGeometry.computeBoundingSphere()

    this.ctx?.requestRender()
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    this.gtGeometry.dispose()
    this.gtMaterial.dispose()
    this.estLineGeometry.dispose()
    this.estLineMaterial.dispose()
    this.ribbonGeometry.dispose()
    this.ribbonMaterial.dispose()
    this.dropGeometry.dispose()
    this.dropMaterial.dispose()
  }
}
