import * as THREE from 'three'
import type { SceneLayerContext, SceneLayerPlugin } from '@/sdk/types'
import { rosToThreePos, rosYawToThreeYaw } from '../coords'

export type AnnotationClass = 'car' | 'pedestrian' | 'obstacle' | 'grasp_target'

export interface AnnotationClassMeta {
  id: AnnotationClass
  label: string
  kittiType: string
  colorHex: string
  /** Default ROS [length(X), width(Y), height(Z)] in meters */
  defaultSize: [number, number, number]
}

export const ANNOTATION_CLASSES: ReadonlyArray<AnnotationClassMeta> = [
  {
    id: 'car',
    label: '车辆 car',
    kittiType: 'Car',
    colorHex: '#c9a75f',
    defaultSize: [4.2, 1.85, 1.55]
  },
  {
    id: 'pedestrian',
    label: '行人 pedestrian',
    kittiType: 'Pedestrian',
    colorHex: '#7fb08e',
    defaultSize: [0.7, 0.7, 1.72]
  },
  {
    id: 'obstacle',
    label: '障碍物 obstacle',
    kittiType: 'Misc',
    colorHex: '#d98a8a',
    defaultSize: [1.2, 1.2, 1.1]
  },
  {
    id: 'grasp_target',
    label: '抓取目标 grasp',
    kittiType: 'GraspTarget',
    colorHex: '#8aa0d8',
    defaultSize: [0.22, 0.18, 0.16]
  }
]

const CLASS_META_MAP: Record<AnnotationClass, AnnotationClassMeta> = {
  car: ANNOTATION_CLASSES[0],
  pedestrian: ANNOTATION_CLASSES[1],
  obstacle: ANNOTATION_CLASSES[2],
  grasp_target: ANNOTATION_CLASSES[3]
}

export interface MeasureRulerResult {
  pointA: [number, number, number] | null
  pointB: [number, number, number] | null
  /** Euclidean 3D distance Δd (meters) */
  distanceM: number | null
  /** Horizontal distance Δxy (meters) */
  horizontalM: number
  /** Vertical delta Δz = Bz - Az (meters) */
  verticalM: number
  /** Bearing angle θ in ROS XY plane (degrees, -180..+180) */
  bearingDeg: number
  dx: number
  dy: number
  dz: number
}

export interface AnnotatedBox3D {
  id: string
  classLabel: AnnotationClass
  /** Center in ROS Z-up frame [x, y, z] (m) */
  center: [number, number, number]
  /** Dimensions in ROS frame [length_x, width_y, height_z] (m) */
  size: [number, number, number]
  yawRad: number
  createdAt: string
}

interface AnnotationVisual {
  data: AnnotatedBox3D
  container: THREE.Group
  wireMat: THREE.LineBasicMaterial
  fillMat: THREE.MeshBasicMaterial
  headingMat: THREE.LineBasicMaterial
  labelSprite: THREE.Sprite
  labelTex: THREE.CanvasTexture
  labelMat: THREE.SpriteMaterial
}

function createLabelPillSprite(
  text: string,
  accentHex: string
): { sprite: THREE.Sprite; texture: THREE.CanvasTexture; material: THREE.SpriteMaterial } {
  const canvas = document.createElement('canvas')
  canvas.width = 256
  canvas.height = 64
  const ctx = canvas.getContext('2d')
  if (ctx) {
    ctx.clearRect(0, 0, canvas.width, canvas.height)
    const padX = 12
    const padY = 10
    const w = canvas.width - padX * 2
    const h = canvas.height - padY * 2
    const r = 10

    ctx.fillStyle = 'rgba(15, 20, 25, 0.90)'
    ctx.beginPath()
    ctx.roundRect(padX, padY, w, h, r)
    ctx.fill()

    ctx.strokeStyle = accentHex
    ctx.lineWidth = 3
    ctx.beginPath()
    ctx.roundRect(padX, padY, w, h, r)
    ctx.stroke()

    ctx.fillStyle = '#e8e8e8'
    ctx.font = '600 22px "JetBrains Mono", ui-monospace, SFMono-Regular, Menlo, monospace'
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    ctx.fillText(text, canvas.width / 2, canvas.height / 2 + 1)
  }

  const texture = new THREE.CanvasTexture(canvas)
  texture.colorSpace = THREE.SRGBColorSpace
  texture.needsUpdate = true

  const material = new THREE.SpriteMaterial({
    map: texture,
    transparent: true,
    depthTest: false,
    depthWrite: false
  })
  const sprite = new THREE.Sprite(material)
  sprite.renderOrder = 25
  return { sprite, texture, material }
}

/**
 * Standalone 3D Space Measurement Ruler & Interactive 3D Box Annotation Layer.
 * - Mode 1 (`measure`): Two-point editorial 3D ruler with vertical drop line & Δd / Δxy / Δz / θ readout.
 * - Mode 2 (`annotate`): Interactive semantic 3D bounding boxes with pill labels & JSON / KITTI export.
 */
export class MeasureAnnotateLayer implements SceneLayerPlugin {
  public readonly id = 'layer-measure-annotate'
  public readonly name = '3D 测距尺与标注框'
  public readonly entityPath = '/tools/measure_annotate'
  public readonly description = '3D 空间两点测距标尺（Δd/Δxy/Δz/θ）与交互式 3D 语义标注框（JSON/KITTI 导出）'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private visible = true
  private readonly group = new THREE.Group()
  private readonly measureGroup = new THREE.Group()
  private readonly annotateGroup = new THREE.Group()

  // ---- Mode 1: 3D Ruler state & geometries ----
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
    dashSize: 0.22,
    gapSize: 0.11,
    depthTest: false
  })
  private readonly rulerLine: THREE.Line

  private readonly dropGeo = new THREE.BufferGeometry()
  private readonly dropMat = new THREE.LineBasicMaterial({
    vertexColors: true,
    transparent: true,
    opacity: 0.88,
    depthTest: false
  })
  private readonly dropLines: THREE.LineSegments

  private rulerLabelSprite: THREE.Sprite | null = null
  private rulerLabelTex: THREE.CanvasTexture | null = null
  private rulerLabelMat: THREE.SpriteMaterial | null = null

  // ---- Mode 2: 3D Box Annotation state & shared geometries ----
  private readonly unitBoxGeo: THREE.BoxGeometry
  private readonly unitEdgesGeo: THREE.EdgesGeometry
  private readonly headingGeo: THREE.BufferGeometry
  private readonly boxVisuals: AnnotationVisual[] = []
  private nextBoxSeq = 1

  constructor() {
    this.group.name = 'layer-measure-annotate'
    this.measureGroup.name = 'measure-ruler-group'
    this.annotateGroup.name = 'annotate-boxes-group'

    this.pinGeo = new THREE.OctahedronGeometry(0.13, 0)
    this.ringGeo = new THREE.RingGeometry(0.17, 0.23, 24)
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
    this.rulerLine.renderOrder = 22

    this.dropLines = new THREE.LineSegments(this.dropGeo, this.dropMat)
    this.dropLines.visible = false
    this.dropLines.renderOrder = 21

    this.measureGroup.add(this.pinA, this.pinB, this.rulerLine, this.dropLines)

    this.unitBoxGeo = new THREE.BoxGeometry(1, 1, 1)
    this.unitEdgesGeo = new THREE.EdgesGeometry(this.unitBoxGeo)
    this.headingGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0, 0),
      new THREE.Vector3(0.62, 0, 0)
    ])

    this.group.add(this.measureGroup, this.annotateGroup)
  }

  private createPinGroup(mat: THREE.MeshBasicMaterial): THREE.Group {
    const g = new THREE.Group()
    const octa = new THREE.Mesh(this.pinGeo, mat)
    octa.renderOrder = 24
    const ring = new THREE.Mesh(this.ringGeo, mat)
    ring.renderOrder = 23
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

  // ==================== Mode 1: 3D Measurement Ruler ====================

  public addMeasurePoint(rosPos: [number, number, number]): MeasureRulerResult {
    const copy: [number, number, number] = [rosPos[0], rosPos[1], rosPos[2]]
    if (this.pointA === null || this.pointB !== null) {
      this.pointA = copy
      this.pointB = null
    } else {
      this.pointB = copy
    }
    this.rebuildRulerGeometry()
    this.ctx?.requestRender()
    return this.getMeasurement()
  }

  public clearMeasure(): void {
    this.pointA = null
    this.pointB = null
    this.rebuildRulerGeometry()
    this.ctx?.requestRender()
  }

  public getMeasurement(): MeasureRulerResult {
    if (!this.pointA || !this.pointB) {
      return {
        pointA: this.pointA ? [...this.pointA] : null,
        pointB: this.pointB ? [...this.pointB] : null,
        distanceM: null,
        horizontalM: 0,
        verticalM: 0,
        bearingDeg: 0,
        dx: 0,
        dy: 0,
        dz: 0
      }
    }
    const dx = this.pointB[0] - this.pointA[0]
    const dy = this.pointB[1] - this.pointA[1]
    const dz = this.pointB[2] - this.pointA[2]
    const horizontalM = Math.hypot(dx, dy)
    const distanceM = Math.hypot(dx, dy, dz)
    const bearingDeg = (Math.atan2(dy, dx) * 180) / Math.PI
    return {
      pointA: [...this.pointA],
      pointB: [...this.pointB],
      distanceM,
      horizontalM,
      verticalM: dz,
      bearingDeg,
      dx,
      dy,
      dz
    }
  }

  private disposeRulerLabel(): void {
    if (this.rulerLabelSprite) {
      this.measureGroup.remove(this.rulerLabelSprite)
      this.rulerLabelSprite = null
    }
    if (this.rulerLabelTex) {
      this.rulerLabelTex.dispose()
      this.rulerLabelTex = null
    }
    if (this.rulerLabelMat) {
      this.rulerLabelMat.dispose()
      this.rulerLabelMat = null
    }
  }

  private rebuildRulerGeometry(): void {
    this.disposeRulerLabel()

    if (!this.pointA) {
      this.pinA.visible = false
      this.pinB.visible = false
      this.rulerLine.visible = false
      this.dropLines.visible = false
      return
    }

    const posA = rosToThreePos(this.pointA[0], this.pointA[1], this.pointA[2])
    this.pinA.position.copy(posA)
    this.pinA.visible = true

    if (!this.pointB) {
      this.pinB.visible = false
      this.rulerLine.visible = false
      this.dropLines.visible = false
      return
    }

    const posB = rosToThreePos(this.pointB[0], this.pointB[1], this.pointB[2])
    this.pinB.position.copy(posB)
    this.pinB.visible = true

    // Direct 3D editorial dashed ruler A -> B
    this.rulerGeo.setAttribute(
      'position',
      new THREE.Float32BufferAttribute([posA.x, posA.y, posA.z, posB.x, posB.y, posB.z], 3)
    )
    this.rulerLine.computeLineDistances()
    this.rulerLine.visible = true

    // Horizontal projection (A -> B_at_Az) + vertical drop line (B_at_Az -> B) + ground drops
    const projB = rosToThreePos(this.pointB[0], this.pointB[1], this.pointA[2])
    const groundA = rosToThreePos(this.pointA[0], this.pointA[1], 0)
    const groundB = rosToThreePos(this.pointB[0], this.pointB[1], 0)

    const cHoriz = new THREE.Color('#7fb08e') // sage horizontal Δxy
    const cVert = new THREE.Color('#8aa0d8') // slate-blue vertical Δz
    const cGround = new THREE.Color('#5a6b7a') // muted drop to ground plane

    const segPos: number[] = [
      posA.x, posA.y, posA.z, projB.x, projB.y, projB.z,
      projB.x, projB.y, projB.z, posB.x, posB.y, posB.z
    ]
    const segCol: number[] = [
      cHoriz.r, cHoriz.g, cHoriz.b, cHoriz.r, cHoriz.g, cHoriz.b,
      cVert.r, cVert.g, cVert.b, cVert.r, cVert.g, cVert.b
    ]

    if (Math.abs(this.pointA[2]) > 0.03) {
      segPos.push(posA.x, posA.y, posA.z, groundA.x, groundA.y, groundA.z)
      segCol.push(cGround.r, cGround.g, cGround.b, cGround.r, cGround.g, cGround.b)
    }
    if (Math.abs(this.pointB[2]) > 0.03) {
      segPos.push(posB.x, posB.y, posB.z, groundB.x, groundB.y, groundB.z)
      segCol.push(cGround.r, cGround.g, cGround.b, cGround.r, cGround.g, cGround.b)
    }

    this.dropGeo.setAttribute('position', new THREE.Float32BufferAttribute(segPos, 3))
    this.dropGeo.setAttribute('color', new THREE.Float32BufferAttribute(segCol, 3))
    this.dropLines.visible = true

    // Midpoint editorial distance pill
    const res = this.getMeasurement()
    if (res.distanceM !== null) {
      const pill = createLabelPillSprite(`${res.distanceM.toFixed(2)} m`, '#e6c574')
      const mid = new THREE.Vector3().addVectors(posA, posB).multiplyScalar(0.5)
      mid.y += 0.34
      pill.sprite.position.copy(mid)
      const scale = Math.max(0.95, Math.min(2.2, res.distanceM * 0.16 + 0.85))
      pill.sprite.scale.set(scale * 1.6, scale * 0.4, 1)
      this.rulerLabelSprite = pill.sprite
      this.rulerLabelTex = pill.texture
      this.rulerLabelMat = pill.material
      this.measureGroup.add(pill.sprite)
    }
  }

  // ==================== Mode 2: Interactive 3D Box Annotations ====================

  public addAnnotationBox(
    groundOrSurfaceRos: [number, number, number],
    classLabel: AnnotationClass,
    yawRad = 0
  ): AnnotatedBox3D {
    const meta = CLASS_META_MAP[classLabel]
    const size: [number, number, number] = [...meta.defaultSize]
    const center: [number, number, number] = [
      Number(groundOrSurfaceRos[0].toFixed(3)),
      Number(groundOrSurfaceRos[1].toFixed(3)),
      Number((groundOrSurfaceRos[2] + size[2] * 0.5).toFixed(3))
    ]
    const seq = this.nextBoxSeq
    this.nextBoxSeq += 1
    const data: AnnotatedBox3D = {
      id: `ann_${String(seq).padStart(3, '0')}`,
      classLabel,
      center,
      size,
      yawRad: Number(yawRad.toFixed(3)),
      createdAt: new Date().toISOString()
    }

    const color = new THREE.Color(meta.colorHex)
    const container = new THREE.Group()
    container.name = `annotate-box-${data.id}`
    rosToThreePos(center[0], center[1], center[2], container.position)
    container.rotation.set(0, rosYawToThreeYaw(data.yawRad), 0)

    // ROS [length(X), width(Y), height(Z)] -> Three.js scale [X, Z, Y]
    const sx = Math.max(0.1, size[0])
    const sy = Math.max(0.1, size[2])
    const sz = Math.max(0.1, size[1])

    const wireMat = new THREE.LineBasicMaterial({
      color,
      transparent: true,
      opacity: 0.95
    })
    const wire = new THREE.LineSegments(this.unitEdgesGeo, wireMat)
    wire.scale.set(sx, sy, sz)

    const fillMat = new THREE.MeshBasicMaterial({
      color,
      transparent: true,
      opacity: 0.16,
      depthWrite: false,
      side: THREE.DoubleSide
    })
    const fill = new THREE.Mesh(this.unitBoxGeo, fillMat)
    fill.scale.set(sx, sy, sz)

    const headingMat = new THREE.LineBasicMaterial({
      color,
      transparent: true,
      opacity: 0.95
    })
    const heading = new THREE.Line(this.headingGeo, headingMat)
    heading.scale.set(sx, 1, 1)

    const pillText = `${classLabel} #${seq}`
    const pill = createLabelPillSprite(pillText, meta.colorHex)
    pill.sprite.position.set(0, sy * 0.5 + Math.max(0.22, sy * 0.22), 0)
    const labelW = Math.max(0.85, Math.min(2.1, sx * 0.45 + 0.72))
    pill.sprite.scale.set(labelW, labelW * 0.25, 1)

    container.add(fill, wire, heading, pill.sprite)
    this.annotateGroup.add(container)

    this.boxVisuals.push({
      data,
      container,
      wireMat,
      fillMat,
      headingMat,
      labelSprite: pill.sprite,
      labelTex: pill.texture,
      labelMat: pill.material
    })
    this.ctx?.requestRender()
    return { ...data, center: [...data.center], size: [...data.size] }
  }

  public getAnnotations(): AnnotatedBox3D[] {
    return this.boxVisuals.map((v) => ({
      ...v.data,
      center: [...v.data.center],
      size: [...v.data.size]
    }))
  }

  public clearAnnotations(): void {
    for (const vis of this.boxVisuals) {
      this.annotateGroup.remove(vis.container)
      vis.wireMat.dispose()
      vis.fillMat.dispose()
      vis.headingMat.dispose()
      vis.labelTex.dispose()
      vis.labelMat.dispose()
    }
    this.boxVisuals.length = 0
    this.nextBoxSeq = 1
    this.ctx?.requestRender()
  }

  public exportAnnotationsJson(): string {
    const items = this.getAnnotations()
    return JSON.stringify(
      {
        schema: 'robostudio.annotations.3d.v1',
        frame_id: 'map',
        exported_at: new Date().toISOString(),
        count: items.length,
        annotations: items.map((a) => ({
          id: a.id,
          class: a.classLabel,
          kitti_type: CLASS_META_MAP[a.classLabel].kittiType,
          center_ros_m: { x: a.center[0], y: a.center[1], z: a.center[2] },
          dimensions_ros_m: { length: a.size[0], width: a.size[1], height: a.size[2] },
          yaw_rad: a.yawRad,
          created_at: a.createdAt
        }))
      },
      null,
      2
    )
  }

  public exportAnnotationsKitti(): string {
    return this.boxVisuals
      .map(({ data }) => {
        const kittiType = CLASS_META_MAP[data.classLabel].kittiType
        const [l, w, h] = data.size
        const [x, y, z] = data.center
        const bottomZ = z - h * 0.5
        return `${kittiType} 0.00 0 0.00 0.00 0.00 0.00 0.00 ${h.toFixed(3)} ${w.toFixed(3)} ${l.toFixed(3)} ${x.toFixed(3)} ${y.toFixed(3)} ${bottomZ.toFixed(3)} ${data.yawRad.toFixed(3)}`
      })
      .join('\n')
  }

  public dispose(): void {
    this.clearAnnotations()
    this.disposeRulerLabel()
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
    this.dropGeo.dispose()
    this.dropMat.dispose()
    this.unitBoxGeo.dispose()
    this.unitEdgesGeo.dispose()
    this.headingGeo.dispose()
  }
}
