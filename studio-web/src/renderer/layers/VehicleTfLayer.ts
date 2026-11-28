import * as THREE from 'three'
import type {
  CameraRgbFrame,
  SceneLayerContext,
  SceneLayerPlugin,
  StudioMetrics,
  TfBatch,
  TfTransform
} from '@/sdk/types'
import { rosToThreePos, rosToThreeQuat, rosYawToThreeYaw } from '../coords'

/**
 * Helper building a ROS-convention XYZ axis triad in Three.js coordinates:
 * ROS +X -> Three +X (terracotta #c26e5a)
 * ROS +Y -> Three -Z (sage #7ea882)
 * ROS +Z -> Three +Y (slate-blue #5b84b1)
 */
function createRosAxisTriad(length: number): THREE.LineSegments {
  const positions = new Float32Array([
    0, 0, 0, length, 0, 0,
    0, 0, 0, 0, 0, -length,
    0, 0, 0, 0, length, 0
  ])
  const cX = new THREE.Color('#c26e5a')
  const cY = new THREE.Color('#7ea882')
  const cZ = new THREE.Color('#5b84b1')
  const colors = new Float32Array([
    cX.r, cX.g, cX.b, cX.r, cX.g, cX.b,
    cY.r, cY.g, cY.b, cY.r, cY.g, cY.b,
    cZ.r, cZ.g, cZ.b, cZ.r, cZ.g, cZ.b
  ])
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(positions, 3))
  geo.setAttribute('color', new THREE.BufferAttribute(colors, 3))
  const mat = new THREE.LineBasicMaterial({ vertexColors: true })
  return new THREE.LineSegments(geo, mat)
}

export class VehicleTfLayer implements SceneLayerPlugin {
  public readonly id = 'layer-vehicle-tf'
  public readonly name = '车体机构与相机视锥'
  public readonly entityPath = '/tf'
  public readonly description = '铰接式车体/升降柱/三轴云台模型与实时RGB24相机3D视锥投影'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private visible = true

  private readonly baseGroup = new THREE.Group()
  private readonly liftGroup = new THREE.Group()
  private readonly gimbalGroup = new THREE.Group()
  private readonly cameraGroup = new THREE.Group()
  private readonly liftColumnMesh: THREE.Mesh

  // Live RGB24 -> RGBA DataTexture (zero canvas roundtrip, zero per-frame allocation)
  private rgbaBuffer: Uint8Array | null = null
  private cameraTexture: THREE.DataTexture | null = null
  private camWidth = 0
  private camHeight = 0
  private readonly cameraPlaneMaterial: THREE.MeshBasicMaterial
  private readonly cameraPlaneMesh: THREE.Mesh
  private readonly frustumLines: THREE.LineSegments

  private readonly vehicleWorldPos = new THREE.Vector3()
  private vehicleWorldHeading = 0
  private hasTfBase = false
  private hasTfLift = false
  private hasTfGimbal = false

  private readonly ownedGeometries: THREE.BufferGeometry[] = []
  private readonly ownedMaterials: THREE.Material[] = []

  constructor() {
    this.group.name = 'layer-vehicle-tf'

    // Materials (calm matte mineral-slate industrial engineering finish)
    const bodyMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#313d4a', roughness: 0.62, metalness: 0.25 })
    )
    const deckMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#455566', roughness: 0.5, metalness: 0.35 })
    )
    const accentMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#c8a45d', roughness: 0.45, metalness: 0.2 })
    )
    const wheelMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#1b222a', roughness: 0.85, metalness: 0.08 })
    )
    const hubMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#738598', roughness: 0.4, metalness: 0.55 })
    )
    const columnMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#6b7d8f', roughness: 0.38, metalness: 0.6 })
    )
    const lidarMat = this.trackMat(
      new THREE.MeshStandardMaterial({ color: '#4e6e94', roughness: 0.35, metalness: 0.45 })
    )

    // 1. Base chassis (ROS +X forward -> Three +X)
    const chassisGeo = this.trackGeo(new THREE.BoxGeometry(0.84, 0.2, 0.54))
    const chassisMesh = new THREE.Mesh(chassisGeo, bodyMat)
    chassisMesh.position.set(0, 0.22, 0)
    this.baseGroup.add(chassisMesh)

    const deckGeo = this.trackGeo(new THREE.BoxGeometry(0.76, 0.04, 0.48))
    const deckMesh = new THREE.Mesh(deckGeo, deckMat)
    deckMesh.position.set(-0.02, 0.34, 0)
    this.baseGroup.add(deckMesh)

    // Forward indicator bar on nose (+X)
    const noseGeo = this.trackGeo(new THREE.BoxGeometry(0.06, 0.05, 0.34))
    const noseMesh = new THREE.Mesh(noseGeo, accentMat)
    noseMesh.position.set(0.41, 0.28, 0)
    this.baseGroup.add(noseMesh)

    // 4 wheels
    const wheelGeo = this.trackGeo(new THREE.CylinderGeometry(0.13, 0.13, 0.09, 18))
    wheelGeo.rotateX(Math.PI / 2)
    const hubGeo = this.trackGeo(new THREE.CylinderGeometry(0.055, 0.055, 0.096, 12))
    hubGeo.rotateX(Math.PI / 2)

    const wheelCoords: Array<[number, number, number]> = [
      [0.27, 0.13, 0.31],
      [0.27, 0.13, -0.31],
      [-0.27, 0.13, 0.31],
      [-0.27, 0.13, -0.31]
    ]
    for (const [wx, wy, wz] of wheelCoords) {
      const wheel = new THREE.Mesh(wheelGeo, wheelMat)
      wheel.position.set(wx, wy, wz)
      const hub = new THREE.Mesh(hubGeo, hubMat)
      hub.position.set(wx, wy, wz)
      this.baseGroup.add(wheel, hub)
    }

    // Fixed mast pedestal
    const mastGeo = this.trackGeo(new THREE.CylinderGeometry(0.055, 0.065, 0.38, 14))
    const mastMesh = new THREE.Mesh(mastGeo, columnMat)
    mastMesh.position.set(0.0, 0.54, 0)
    this.baseGroup.add(mastMesh)

    // Telescopic column extending toward lift carriage
    const colGeo = this.trackGeo(new THREE.CylinderGeometry(0.038, 0.038, 1.0, 14))
    this.liftColumnMesh = new THREE.Mesh(colGeo, columnMat)
    this.liftColumnMesh.position.set(0, 0.72, 0)
    this.liftColumnMesh.scale.set(1, 0.35, 1)
    this.baseGroup.add(this.liftColumnMesh)

    const baseTriad = createRosAxisTriad(0.75)
    this.trackGeo(baseTriad.geometry)
    this.trackMat(baseTriad.material as THREE.Material)
    this.baseGroup.add(baseTriad)

    // 2. Lift carriage group
    this.liftGroup.position.set(0, 0.9, 0)
    const plateGeo = this.trackGeo(new THREE.BoxGeometry(0.26, 0.04, 0.26))
    const plateMesh = new THREE.Mesh(plateGeo, deckMat)
    this.liftGroup.add(plateMesh)
    this.baseGroup.add(this.liftGroup)

    // 3. 3-axis gimbal head + LiDAR puck
    this.gimbalGroup.position.set(0, 0.12, 0)
    const yokeGeo = this.trackGeo(new THREE.BoxGeometry(0.16, 0.14, 0.18))
    const yokeMesh = new THREE.Mesh(yokeGeo, bodyMat)
    this.gimbalGroup.add(yokeMesh)

    const lidarGeo = this.trackGeo(new THREE.CylinderGeometry(0.058, 0.062, 0.075, 18))
    const lidarMesh = new THREE.Mesh(lidarGeo, lidarMat)
    lidarMesh.position.set(0, 0.11, 0)
    this.gimbalGroup.add(lidarMesh)

    const gimbalTriad = createRosAxisTriad(0.45)
    this.trackGeo(gimbalTriad.geometry)
    this.trackMat(gimbalTriad.material as THREE.Material)
    this.gimbalGroup.add(gimbalTriad)
    this.liftGroup.add(this.gimbalGroup)

    // 4. 3D Camera Frustum + Live RGB24 Texture Projection mounted in front of gimbal
    this.cameraGroup.position.set(0.1, 0.02, 0)
    const depth = 1.3
    const halfW = 0.54
    const halfH = 0.38

    // Frustum projecting along ROS +X (= Three +X)
    const frustumVerts = new Float32Array([
      // 4 rays from camera optical center to far image corners
      0, 0, 0, depth, halfH, halfW,
      0, 0, 0, depth, halfH, -halfW,
      0, 0, 0, depth, -halfH, -halfW,
      0, 0, 0, depth, -halfH, halfW,
      // Far image rectangle perimeter
      depth, halfH, halfW, depth, halfH, -halfW,
      depth, halfH, -halfW, depth, -halfH, -halfW,
      depth, -halfH, -halfW, depth, -halfH, halfW,
      depth, -halfH, halfW, depth, halfH, halfW
    ])
    const frustumGeo = this.trackGeo(new THREE.BufferGeometry())
    frustumGeo.setAttribute('position', new THREE.BufferAttribute(frustumVerts, 3))
    const frustumMat = this.trackMat(
      new THREE.LineBasicMaterial({ color: '#7fa6c9', transparent: true, opacity: 0.72 })
    )
    this.frustumLines = new THREE.LineSegments(frustumGeo, frustumMat)
    this.cameraGroup.add(this.frustumLines)

    // Textured plane placed at far face of frustum, facing along +X (double-sided for readability)
    const planeGeo = this.trackGeo(new THREE.PlaneGeometry(halfW * 2, halfH * 2))
    // Rotate so plane normal aligns with +X and local +X (image right) maps to Three +Z (= ROS -Y, right of camera)
    planeGeo.rotateY(-Math.PI / 2)
    this.cameraPlaneMaterial = this.trackMat(
      new THREE.MeshBasicMaterial({
        color: '#202b36',
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.92,
        toneMapped: false
      })
    )
    this.cameraPlaneMesh = new THREE.Mesh(planeGeo, this.cameraPlaneMaterial)
    this.cameraPlaneMesh.position.set(depth, 0, 0)
    this.cameraPlaneMesh.visible = false
    this.cameraGroup.add(this.cameraPlaneMesh)

    this.gimbalGroup.add(this.cameraGroup)
    this.group.add(this.baseGroup)
  }

  private trackGeo<T extends THREE.BufferGeometry>(g: T): T {
    this.ownedGeometries.push(g)
    return g
  }

  private trackMat<T extends THREE.Material>(m: T): T {
    this.ownedMaterials.push(m)
    return m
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

  public onTfBatch(tf: TfBatch): void {
    const byChild = new Map<string, TfTransform>()
    for (const tr of tf.transforms) {
      byChild.set(tr.child, tr)
    }

    const resolveChainMatrix = (candidates: readonly string[]): THREE.Matrix4 | null => {
      let target: string | null = null
      for (const c of candidates) {
        if (byChild.has(c)) {
          target = c
          break
        }
      }
      if (!target) return null

      const chain: TfTransform[] = []
      const visited = new Set<string>()
      let cur: string | undefined = target
      while (cur && !visited.has(cur)) {
        visited.add(cur)
        const link = byChild.get(cur)
        if (!link) break
        chain.push(link)
        cur = link.parent
      }

      const acc = new THREE.Matrix4().identity()
      const step = new THREE.Matrix4()
      const p = new THREE.Vector3()
      const q = new THREE.Quaternion()
      const s = new THREE.Vector3(1, 1, 1)

      for (let i = chain.length - 1; i >= 0; i--) {
        const link = chain[i]
        rosToThreePos(link.t[0], link.t[1], link.t[2], p)
        rosToThreeQuat(link.q[0], link.q[1], link.q[2], link.q[3], q)
        step.compose(p, q, s)
        acc.multiply(step)
      }
      return acc
    }

    const baseMat = resolveChainMatrix(['base_link', 'base_footprint'])
    if (baseMat) {
      this.hasTfBase = true
      const scale = new THREE.Vector3()
      baseMat.decompose(this.baseGroup.position, this.baseGroup.quaternion, scale)
      this.vehicleWorldPos.copy(this.baseGroup.position)
      const euler = new THREE.Euler().setFromQuaternion(this.baseGroup.quaternion, 'YXZ')
      this.vehicleWorldHeading = euler.y
    }

    // Lift relative to base_link if direct link exists
    const liftDirect = byChild.get('lift_link') ?? byChild.get('lift')
    if (liftDirect) {
      this.hasTfLift = true
      rosToThreePos(liftDirect.t[0], liftDirect.t[1], liftDirect.t[2], this.liftGroup.position)
      this.liftGroup.position.y = Math.max(0.38, this.liftGroup.position.y)
      this.updateLiftColumnVisual(this.liftGroup.position.y)
    }

    // Gimbal orientation from TF if present
    const gimbalDirect =
      byChild.get('gimbal_link') ?? byChild.get('gimbal') ?? byChild.get('gimbal_head')
    if (gimbalDirect) {
      this.hasTfGimbal = true
      rosToThreeQuat(
        gimbalDirect.q[0],
        gimbalDirect.q[1],
        gimbalDirect.q[2],
        gimbalDirect.q[3],
        this.gimbalGroup.quaternion
      )
    }

    this.ctx?.requestRender()
  }

  public onMetrics(metrics: StudioMetrics): void {
    if (!this.hasTfBase) {
      rosToThreePos(metrics.odom_x, metrics.odom_y, metrics.odom_z, this.baseGroup.position)
      const yaw = rosYawToThreeYaw((metrics.yaw_deg * Math.PI) / 180)
      this.baseGroup.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw)
      this.vehicleWorldPos.copy(this.baseGroup.position)
      this.vehicleWorldHeading = yaw
    }

    if (!this.hasTfLift) {
      const liftMeters = Math.max(-0.2, Math.min(1.4, metrics.lift_mm / 1000))
      const carriageY = 0.72 + liftMeters
      this.liftGroup.position.set(0, carriageY, 0)
      this.updateLiftColumnVisual(carriageY)
    }

    if (!this.hasTfGimbal) {
      const deg2rad = Math.PI / 180
      // ROS yaw (+Z -> Three +Y), pitch (+Y -> Three -Z), roll (+X -> Three +X)
      const yawRad = metrics.gimbal_yaw * deg2rad
      const pitchRad = -metrics.gimbal_pitch * deg2rad
      const rollRad = metrics.gimbal_roll * deg2rad
      this.gimbalGroup.rotation.set(rollRad, yawRad, pitchRad, 'YZX')
    }

    this.ctx?.requestRender()
  }

  private updateLiftColumnVisual(carriageY: number): void {
    const baseDeckY = 0.36
    const colHeight = Math.max(0.15, carriageY - baseDeckY)
    this.liftColumnMesh.scale.set(1, colHeight, 1)
    this.liftColumnMesh.position.set(0, baseDeckY + colHeight * 0.5, 0)
  }

  public onCameraFrame(cam: CameraRgbFrame): void {
    const { width, height, rgb24 } = cam
    if (width <= 0 || height <= 0 || rgb24.length < width * height * 3) return

    const pixelCount = width * height
    if (
      !this.cameraTexture ||
      !this.rgbaBuffer ||
      this.camWidth !== width ||
      this.camHeight !== height
    ) {
      this.cameraTexture?.dispose()
      this.camWidth = width
      this.camHeight = height
      this.rgbaBuffer = new Uint8Array(pixelCount * 4)

      const tex = new THREE.DataTexture(
        this.rgbaBuffer,
        width,
        height,
        THREE.RGBAFormat,
        THREE.UnsignedByteType
      )
      tex.colorSpace = THREE.SRGBColorSpace
      tex.magFilter = THREE.LinearFilter
      tex.minFilter = THREE.LinearFilter
      tex.generateMipmaps = false
      tex.flipY = true
      this.cameraTexture = tex

      this.cameraPlaneMaterial.map = tex
      this.cameraPlaneMaterial.color.set('#ffffff')
      this.cameraPlaneMaterial.needsUpdate = true
      this.cameraPlaneMesh.visible = true
    }

    // In-place RGB24 -> RGBA32 copy (zero canvas roundtrip, zero GC)
    const dst = this.rgbaBuffer
    for (let i = 0, j = 0; i < pixelCount * 3; i += 3, j += 4) {
      dst[j] = rgb24[i]
      dst[j + 1] = rgb24[i + 1]
      dst[j + 2] = rgb24[i + 2]
      dst[j + 3] = 255
    }

    this.cameraTexture.needsUpdate = true
    this.ctx?.requestRender()
  }

  public getVehicleWorldPosition(out: THREE.Vector3 = new THREE.Vector3()): THREE.Vector3 {
    return out.copy(this.vehicleWorldPos)
  }

  public getVehicleWorldHeading(): number {
    return this.vehicleWorldHeading
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    this.cameraTexture?.dispose()
    this.cameraTexture = null
    this.rgbaBuffer = null

    for (const g of this.ownedGeometries) g.dispose()
    for (const m of this.ownedMaterials) m.dispose()
    this.ownedGeometries.length = 0
    this.ownedMaterials.length = 0
  }
}
