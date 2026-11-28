import * as THREE from 'three'
import type { SceneLayerContext, SceneLayerPlugin } from '@/sdk/types'
import { rosToThreePos } from '../coords'

export interface MeasurementResult {
  pointA: [number, number, number] | null
  pointB: [number, number, number] | null
  distanceM: number | null
  dx: number
  dy: number
  dz: number
}

export class MeasureLayer implements SceneLayerPlugin {
  public readonly id = 'layer-measure'
  public readonly name = '3D 两点测距工具'
  public readonly entityPath = '/tools/measure'
  public readonly description = '3D 空间两点标定、虚线标尺及正交 ΔX/ΔY/ΔZ 投影辅助线'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private visible = true

  private pointA: [number, number, number] | null = null
  private pointB: [number, number, number] | null = null

  private readonly pinGeo: THREE.OctahedronGeometry
  private readonly ringGeo: THREE.RingGeometry
  private readonly pinAMat: THREE.MeshBasicMaterial
  private readonly pinBMat: THREE.MeshBasicMaterial
  private readonly pinA: THREE.Group
  private readonly pinB: THREE.Group

  private readonly rulerGeo = new THREE.BufferGeometry()
  private readonly rulerMat = new THREE.LineDashedMaterial({
    color: '#e6c574',
    dashSize: 0.24,
    gapSize: 0.12,
    depthTest: false
  })
  private readonly rulerLine: THREE.Line

  private readonly deltaGeo = new THREE.BufferGeometry()
  private readonly deltaMat = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.85,
    depthTest: false
  })
  private readonly deltaLines: THREE.LineSegments

  constructor() {
    this.group.name = 'layer-measure'

    this.pinGeo = new THREE.OctahedronGeometry(0.14, 0)
    this.ringGeo = new THREE.RingGeometry(0.18, 0.24, 24)
    this.ringGeo.rotateX(-Math.PI / 2)

    this.pinAMat = new THREE.MeshBasicMaterial({
      color: '#598b8d',
      depthTest: false,
      side: THREE.DoubleSide
    })
    this.pinBMat = new THREE.MeshBasicMaterial({
      color: '#c8a45d',
      depthTest: false,
      side: THREE.DoubleSide
    })

    this.pinA = this.createPinGroup(this.pinAMat)
    this.pinB = this.createPinGroup(this.pinBMat)
    this.pinA.visible = false
    this.pinB.visible = false

    this.rulerLine = new THREE.Line(this.rulerGeo, this.rulerMat)
    this.rulerLine.visible = false
    this.rulerLine.renderOrder = 20

    this.deltaLines = new THREE.LineSegments(this.deltaGeo, this.deltaMat)
    this.deltaLines.visible = false
    this.deltaLines.renderOrder = 19

    this.group.add(this.pinA, this.pinB, this.rulerLine, this.deltaLines)
  }

  private createPinGroup(mat: THREE.MeshBasicMaterial): THREE.Group {
    const g = new THREE.Group()
    const octa = new THREE.Mesh(this.pinGeo, mat)
    octa.renderOrder = 22
    const ring = new THREE.Mesh(this.ringGeo, mat)
    ring.renderOrder = 21
    g.add(octa, ring)
    return g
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

  /**
   * Adds Point A, then Point B; a third click starts a fresh measurement at Point A.
   */
  public addPoint(rosPos: [number, number, number]): MeasurementResult {
    const copy: [number, number, number] = [rosPos[0], rosPos[1], rosPos[2]]
    if (this.pointA === null || this.pointB !== null) {
      this.pointA = copy
      this.pointB = null
    } else {
      this.pointB = copy
    }
    this.rebuildGeometry()
    this.ctx?.requestRender()
    return this.getMeasurement()
  }

  public clear(): void {
    this.pointA = null
    this.pointB = null
    this.rebuildGeometry()
    this.ctx?.requestRender()
  }

  public getMeasurement(): MeasurementResult {
    if (!this.pointA || !this.pointB) {
      return {
        pointA: this.pointA ? [...this.pointA] : null,
        pointB: this.pointB ? [...this.pointB] : null,
        distanceM: null,
        dx: 0,
        dy: 0,
        dz: 0
      }
    }
    const dx = this.pointB[0] - this.pointA[0]
    const dy = this.pointB[1] - this.pointA[1]
    const dz = this.pointB[2] - this.pointA[2]
    return {
      pointA: [...this.pointA],
      pointB: [...this.pointB],
      distanceM: Math.hypot(dx, dy, dz),
      dx,
      dy,
      dz
    }
  }

  private rebuildGeometry(): void {
    if (!this.pointA) {
      this.pinA.visible = false
      this.pinB.visible = false
      this.rulerLine.visible = false
      this.deltaLines.visible = false
      return
    }

    const posA = rosToThreePos(this.pointA[0], this.pointA[1], this.pointA[2])
    this.pinA.position.copy(posA)
    this.pinA.visible = true

    if (!this.pointB) {
      this.pinB.visible = false
      this.rulerLine.visible = false
      this.deltaLines.visible = false
      return
    }

    const posB = rosToThreePos(this.pointB[0], this.pointB[1], this.pointB[2])
    this.pinB.position.copy(posB)
    this.pinB.visible = true

    // Dashed direct ruler A -> B
    this.rulerGeo.setAttribute(
      'position',
      new THREE.Float32BufferAttribute([posA.x, posA.y, posA.z, posB.x, posB.y, posB.z], 3)
    )
    this.rulerLine.computeLineDistances()
    this.rulerLine.visible = true

    // Orthogonal ROS ΔX, ΔY, ΔZ helper segments:
    // A -> P1(Bx, Ay, Az) [ΔX terracotta]
    // P1 -> P2(Bx, By, Az) [ΔY sage]
    // P2 -> B(Bx, By, Bz) [ΔZ slate-blue]
    const p1 = rosToThreePos(this.pointB[0], this.pointA[1], this.pointA[2])
    const p2 = rosToThreePos(this.pointB[0], this.pointB[1], this.pointA[2])

    const cX = new THREE.Color('#c26e5a')
    const cY = new THREE.Color('#7ea882')
    const cZ = new THREE.Color('#5b84b1')

    this.deltaGeo.setAttribute(
      'position',
      new THREE.Float32BufferAttribute(
        [
          posA.x, posA.y, posA.z, p1.x, p1.y, p1.z,
          p1.x, p1.y, p1.z, p2.x, p2.y, p2.z,
          p2.x, p2.y, p2.z, posB.x, posB.y, posB.z
        ],
        3
      )
    )
    this.deltaGeo.setAttribute(
      'color',
      new THREE.Float32BufferAttribute(
        [
          cX.r, cX.g, cX.b, cX.r, cX.g, cX.b,
          cY.r, cY.g, cY.b, cY.r, cY.g, cY.b,
          cZ.r, cZ.g, cZ.b, cZ.r, cZ.g, cZ.b
        ],
        3
      )
    )
    this.deltaLines.visible = true
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    this.pinGeo.dispose()
    this.ringGeo.dispose()
    this.pinAMat.dispose()
    this.pinBMat.dispose()
    this.rulerGeo.dispose()
    this.rulerMat.dispose()
    this.deltaGeo.dispose()
    this.deltaMat.dispose()
  }
}
