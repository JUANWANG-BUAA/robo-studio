import { watch, type WatchStopHandle } from 'vue'
import * as THREE from 'three'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { TransformControls } from 'three/examples/jsm/controls/TransformControls.js'
import type { IkSolution, NavGoal, SceneLayerContext, SceneLayerPlugin } from '@/sdk/types'
import { studioStream } from '@/sdk/binaryClient'
import { pluginRegistry } from '@/sdk/registry'
import { EdlPass } from './edlShader'
import {
  createBuiltinSceneLayers,
  rosToThreePos,
  threeToRosPos,
  type AnnotatedBox3D,
  type AnnotationClass,
  type BuiltinSceneLayerSet,
  type MeasureRulerResult
} from './layers'

export type CameraPreset = 'free' | 'top' | 'follow' | 'side' | 'reset'
export type PointColorMode = 'height' | 'intensity' | 'time'
export type GizmoMode = 'off' | 'extrinsics' | 'ee_target'

export interface ViewportStats {
  fps: number
  drawCalls: number
  mapPoints: number
  liveScanPoints: number
  edlEnabled: boolean
  edlStrength: number
  cameraPreset: CameraPreset
  splatCount: number
  splatSortMs: number
  splatCapacity: number
}

export interface StudioSceneEngineOptions {
  edlEnabled?: boolean
  edlStrength?: number
  onStats?: (stats: ViewportStats) => void
  onNavGoalCommitted?: (goal: NavGoal) => void
  onNavGoalUpdated?: (goal: NavGoal | null) => void
  onIkSolved?: (solution: IkSolution) => void
}

const CANVAS_BG_HEX = '#11171e'
const SENSOR_MOUNT_NOMINAL_Z_M = 0.92
const EE_TARGET_DISPATCH_MS = 50

/**
 * Creates a calm 80m x 80m metric ground grid (1m minor, 5m major) with soft radial edge fade.
 */
function createMetricGroundGrid(): {
  object: THREE.LineSegments
  dispose: () => void
} {
  const halfExtent = 40
  const step = 1
  const positions: number[] = []
  const colors: number[] = []

  const minorColor = new THREE.Color('#222f3c')
  const majorColor = new THREE.Color('#304152')

  const pushSegment = (
    x0: number,
    z0: number,
    x1: number,
    z1: number,
    c: THREE.Color
  ): void => {
    positions.push(x0, 0, z0, x1, 0, z1)
    colors.push(c.r, c.g, c.b, c.r, c.g, c.b)
  }

  for (let i = -halfExtent; i <= halfExtent; i += step) {
    const isMajor = i % 5 === 0
    const col = isMajor ? majorColor : minorColor
    // Subdivide lines slightly so radial fade interpolates smoothly across 80m span
    for (let s = -halfExtent; s < halfExtent; s += 8) {
      pushSegment(i, s, i, s + 8, col)
      pushSegment(s, i, s + 8, i, col)
    }
  }

  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3))
  geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3))

  const mat = new THREE.ShaderMaterial({
    transparent: true,
    depthWrite: false,
    uniforms: {
      uFadeRadius: { value: 40.0 }
    },
    vertexShader: /* glsl */ `
      attribute vec3 color;
      varying vec3 vColor;
      varying float vDist;
      void main() {
        vColor = color;
        vDist = length(position.xz);
        gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
      }
    `,
    fragmentShader: /* glsl */ `
      precision mediump float;
      uniform float uFadeRadius;
      varying vec3 vColor;
      varying float vDist;
      void main() {
        float alpha = (1.0 - smoothstep(uFadeRadius * 0.48, uFadeRadius, vDist)) * 0.72;
        if (alpha <= 0.01) discard;
        gl_FragColor = vec4(vColor, alpha);
      }
    `
  })

  const lines = new THREE.LineSegments(geo, mat)
  lines.position.y = -0.004
  lines.renderOrder = -2
  return {
    object: lines,
    dispose: () => {
      geo.dispose()
      mat.dispose()
    }
  }
}

/**
 * World origin triad in ROS Z-up convention mapped to Three.js Y-up:
 * +X forward (terracotta), +Y left -> -Z (sage), +Z up -> +Y (slate-blue).
 */
function createWorldOriginTriad(length = 1.8): {
  object: THREE.LineSegments
  dispose: () => void
} {
  const positions = new Float32Array([
    0, 0.01, 0, length, 0.01, 0,
    0, 0.01, 0, 0, 0.01, -length,
    0, 0.01, 0, 0, length + 0.01, 0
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
  const lines = new THREE.LineSegments(geo, mat)
  return {
    object: lines,
    dispose: () => {
      geo.dispose()
      mat.dispose()
    }
  }
}

export class StudioSceneEngine {
  private readonly container: HTMLElement
  private readonly renderer: THREE.WebGLRenderer
  private readonly scene: THREE.Scene
  private readonly camera: THREE.PerspectiveCamera
  private readonly controls: OrbitControls
  private readonly transformControls: TransformControls
  private readonly transformControlsHelper: ReturnType<TransformControls['getHelper']>
  private readonly gizmoAnchor: THREE.Object3D
  private readonly edlPass: EdlPass
  private readonly layers: BuiltinSceneLayerSet
  private readonly mountedLayers = new Map<string, SceneLayerPlugin>()
  private readonly layerContext: SceneLayerContext

  private readonly gridHandle: { object: THREE.LineSegments; dispose: () => void }
  private readonly originHandle: { object: THREE.LineSegments; dispose: () => void }

  private readonly resizeObserver: ResizeObserver
  private readonly unsubscribers: Array<() => void> = []
  private readonly watchStops: WatchStopHandle[] = []

  private edlEnabled: boolean
  private cameraPreset: CameraPreset = 'free'
  private readonly onStats?: (stats: ViewportStats) => void
  private readonly onNavGoalCommitted?: (goal: NavGoal) => void
  private readonly onNavGoalUpdated?: (goal: NavGoal | null) => void
  private readonly onIkSolved?: (solution: IkSolution) => void

  // Interactive 2D Nav Goal state
  private navGoalMode = false
  private navDragActive = false
  private navDragPointerId: number | null = null
  private navStartRosX = 0
  private navStartRosY = 0
  private navCurrentYaw = 0

  // Interactive 3D Transform Gizmo state
  private gizmoMode: GizmoMode = 'off'
  private isGizmoDragging = false
  private lastEeDispatchMs = 0
  private pendingEeTarget: [number, number, number] | null = null
  private ikRequestSeq = 0

  private rafId: number | null = null
  private lastFrameMs = 0
  private fpsAccumMs = 0
  private fpsFrameCount = 0
  private smoothedFps = 60
  private lastStatsPushMs = 0
  private disposed = false

  // Follow-camera tracking state
  private hasLastVehiclePos = false
  private readonly lastVehiclePos = new THREE.Vector3()
  private readonly curVehiclePos = new THREE.Vector3()
  private readonly followDelta = new THREE.Vector3()

  // Picking & Gizmo scratch objects
  private readonly raycaster = new THREE.Raycaster()
  private readonly ndc = new THREE.Vector2()
  private readonly groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0)
  private readonly groundHit = new THREE.Vector3()
  private readonly scratchMat = new THREE.Matrix4()
  private readonly scratchInvMat = new THREE.Matrix4()
  private readonly scratchVec = new THREE.Vector3()

  constructor(container: HTMLElement, options: StudioSceneEngineOptions = {}) {
    this.container = container
    this.edlEnabled = options.edlEnabled ?? true
    this.onStats = options.onStats
    this.onNavGoalCommitted = options.onNavGoalCommitted
    this.onNavGoalUpdated = options.onNavGoalUpdated
    this.onIkSolved = options.onIkSolved

    const initW = Math.max(1, container.clientWidth)
    const initH = Math.max(1, container.clientHeight)
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2)

    // WebGL2 high-performance renderer
    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: 'high-performance',
      alpha: false,
      preserveDrawingBuffer: true
    })
    this.renderer.setPixelRatio(pixelRatio)
    this.renderer.setSize(initW, initH, false)
    this.renderer.outputColorSpace = THREE.SRGBColorSpace
    this.renderer.setClearColor(new THREE.Color(CANVAS_BG_HEX), 1)
    this.renderer.domElement.style.display = 'block'
    this.renderer.domElement.style.width = '100%'
    this.renderer.domElement.style.height = '100%'
    container.appendChild(this.renderer.domElement)

    // Scene & subtle studio lighting
    this.scene = new THREE.Scene()
    this.scene.background = new THREE.Color(CANVAS_BG_HEX)

    const hemiLight = new THREE.HemisphereLight('#c8d6e4', '#222c36', 0.85)
    hemiLight.position.set(0, 40, 0)
    const dirLight = new THREE.DirectionalLight('#eef2f6', 0.9)
    dirLight.position.set(22, 34, 18)
    const fillLight = new THREE.DirectionalLight('#7ea1be', 0.35)
    fillLight.position.set(-20, 16, -24)
    this.scene.add(hemiLight, dirLight, fillLight)

    // Camera & OrbitControls
    this.camera = new THREE.PerspectiveCamera(50, initW / initH, 0.1, 600)
    this.camera.position.set(-14, 13, 15)

    this.controls = new OrbitControls(this.camera, this.renderer.domElement)
    this.controls.enableDamping = true
    this.controls.dampingFactor = 0.08
    this.controls.maxPolarAngle = Math.PI * 0.495
    this.controls.minDistance = 0.8
    this.controls.maxDistance = 260
    this.controls.target.set(0, 1.0, 0)
    this.controls.update()

    // Interactive 3D TransformControls Gizmo (Three.js r184 getHelper() API)
    this.gizmoAnchor = new THREE.Object3D()
    this.gizmoAnchor.name = 'studio-gizmo-anchor'
    this.scene.add(this.gizmoAnchor)

    this.transformControls = new TransformControls(this.camera, this.renderer.domElement)
    this.transformControls.setMode('translate')
    this.transformControls.setSize(0.78)
    this.transformControls.setColors('#c26e5a', '#5b84b1', '#7ea882', '#e6c574')
    this.transformControls.enabled = false
    this.transformControlsHelper = this.transformControls.getHelper()
    this.scene.add(this.transformControlsHelper)

    this.bindTransformControls()
    this.bindNavGoalPointerEvents()

    // Static reference guides
    this.gridHandle = createMetricGroundGrid()
    this.originHandle = createWorldOriginTriad(1.8)
    this.scene.add(this.gridHandle.object, this.originHandle.object)

    // Two-pass screen-space Eye-Dome Lighting
    this.edlPass = new EdlPass(initW * pixelRatio, initH * pixelRatio, {
      strength: options.edlStrength ?? 1.2,
      radius: 1.5
    })

    this.layerContext = {
      scene: this.scene,
      camera: this.camera,
      renderer: this.renderer,
      requestRender: () => {
        // Continuous RAF loop keeps OrbitControls damping + live telemetry smooth
      }
    }

    // Create & register built-in 3D scene layer plugins
    this.layers = createBuiltinSceneLayers()
    for (const layer of this.layers.all) {
      pluginRegistry.defineSceneLayerPlugin(layer)
    }
    this.mountAllRegisteredLayers()

    // Subscribe to binary stream + reactive registry state
    this.bindStreamsAndRegistry()
    this.replayBufferedState()
    if (studioStream.connected.value && this.layers.voxelMap.getMapPointCount() === 0) {
      void studioStream.requestRehydrate()
    }

    // ResizeObserver for seamless Dock pane resizes
    this.resizeObserver = new ResizeObserver(() => {
      this.handleResize()
    })
    this.resizeObserver.observe(this.container)

    this.lastFrameMs = performance.now()
    this.lastStatsPushMs = this.lastFrameMs
    this.loop(this.lastFrameMs)
  }

  private async dispatchEeIkTarget(target: [number, number, number]): Promise<void> {
    const seq = ++this.ikRequestSeq
    const prevJoints = studioStream.latestJointStates.value
    const seedJoints =
      prevJoints && prevJoints.positions.length > 0 ? prevJoints.positions : undefined

    const solution = await studioStream.solveRobotIk(target, seedJoints)
    if (this.disposed || seq !== this.ikRequestSeq) return

    if (solution.ok && solution.joints.length > 0) {
      const names =
        solution.names.length === solution.joints.length
          ? solution.names
          : prevJoints && prevJoints.names.length >= solution.joints.length
            ? prevJoints.names.slice(0, solution.joints.length)
            : ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper'].slice(
                0,
                solution.joints.length
              )
      const localPayload = {
        timestampNs: Date.now() * 1_000_000,
        robot_id: prevJoints?.robot_id ?? studioStream.activeUrdfPreset.value,
        names,
        positions: [...solution.joints],
        velocities: prevJoints?.velocities ?? solution.joints.map(() => 0),
        efforts: prevJoints?.efforts ?? solution.joints.map(() => 0),
        ee_target: solution.target_ee,
        nav_goal: prevJoints?.nav_goal ?? null
      }
      this.layers.urdfModel.onJointStates(localPayload)
      this.onIkSolved?.(solution)
    } else {
      void studioStream.setRobotJoints({ ee_target: target })
    }
  }

  private bindTransformControls(): void {
    this.transformControls.addEventListener('dragging-changed', (evt) => {
      this.isGizmoDragging = Boolean(evt.value)
      this.controls.enabled = !this.isGizmoDragging && !this.navDragActive
      if (!this.isGizmoDragging && this.gizmoMode === 'ee_target') {
        const finalTarget =
          this.pendingEeTarget ??
          (() => {
            const rosTarget = this.layers.urdfModel.worldPosToBaseRos(this.gizmoAnchor.position)
            return [
              Number(rosTarget[0].toFixed(3)),
              Number(rosTarget[1].toFixed(3)),
              Number(rosTarget[2].toFixed(3))
            ] as [number, number, number]
          })()
        this.pendingEeTarget = null
        this.layers.urdfModel.setLocalEeTarget(finalTarget)
        void this.dispatchEeIkTarget(finalTarget)
      }
    })

    this.transformControls.addEventListener('objectChange', () => {
      if (!this.isGizmoDragging || this.gizmoMode === 'off') return

      if (this.gizmoMode === 'extrinsics') {
        this.layers.urdfModel.getBaseWorldMatrix(this.scratchMat)
        this.scratchInvMat.copy(this.scratchMat).invert()
        const localThree = this.scratchVec
          .copy(this.gizmoAnchor.position)
          .applyMatrix4(this.scratchInvMat)
        const [rx, ry, rz] = threeToRosPos(localThree.x, localThree.y, localThree.z)
        const cur = studioStream.extrinsics.value
        studioStream.extrinsics.value = {
          ...cur,
          tx: Number(rx.toFixed(3)),
          ty: Number(ry.toFixed(3)),
          tz: Number((rz - SENSOR_MOUNT_NOMINAL_Z_M).toFixed(3))
        }
      } else if (this.gizmoMode === 'ee_target') {
        const rosTarget = this.layers.urdfModel.worldPosToBaseRos(this.gizmoAnchor.position)
        const rounded: [number, number, number] = [
          Number(rosTarget[0].toFixed(3)),
          Number(rosTarget[1].toFixed(3)),
          Number(rosTarget[2].toFixed(3))
        ]
        this.layers.urdfModel.setLocalEeTarget(rounded)
        this.pendingEeTarget = rounded

        const now = performance.now()
        if (now - this.lastEeDispatchMs >= EE_TARGET_DISPATCH_MS) {
          this.lastEeDispatchMs = now
          this.pendingEeTarget = null
          void this.dispatchEeIkTarget(rounded)
        }
      }
    })
  }

  private syncGizmoAnchorFromScene(): void {
    if (this.gizmoMode === 'off' || this.isGizmoDragging) return

    if (this.gizmoMode === 'extrinsics') {
      const ext = studioStream.extrinsics.value
      rosToThreePos(ext.tx, ext.ty, SENSOR_MOUNT_NOMINAL_Z_M + ext.tz, this.scratchVec)
      this.layers.urdfModel.getBaseWorldMatrix(this.scratchMat)
      this.scratchVec.applyMatrix4(this.scratchMat)
      this.gizmoAnchor.position.copy(this.scratchVec)
    } else if (this.gizmoMode === 'ee_target') {
      this.layers.urdfModel.getEeTargetWorldPosition(this.gizmoAnchor.position)
    }
  }

  private intersectGroundRos(clientX: number, clientY: number): [number, number] | null {
    const rect = this.renderer.domElement.getBoundingClientRect()
    if (rect.width <= 0 || rect.height <= 0) return null

    this.ndc.x = ((clientX - rect.left) / rect.width) * 2 - 1
    this.ndc.y = -((clientY - rect.top) / rect.height) * 2 + 1
    this.raycaster.setFromCamera(this.ndc, this.camera)

    const hit = this.raycaster.ray.intersectPlane(this.groundPlane, this.groundHit)
    if (!hit) return null
    const [rx, ry] = threeToRosPos(hit.x, 0, hit.z)
    return [rx, ry]
  }

  private readonly handleNavPointerDown = (evt: PointerEvent): void => {
    if (!this.navGoalMode || evt.button !== 0 || this.isGizmoDragging) return
    const pt = this.intersectGroundRos(evt.clientX, evt.clientY)
    if (!pt) return

    this.navDragActive = true
    this.navDragPointerId = evt.pointerId
    this.navStartRosX = pt[0]
    this.navStartRosY = pt[1]
    this.navCurrentYaw = 0
    this.controls.enabled = false

    try {
      this.renderer.domElement.setPointerCapture(evt.pointerId)
    } catch {
      // Ignore pointer capture errors on synthetic events
    }

    const previewGoal: NavGoal = {
      x: Number(this.navStartRosX.toFixed(2)),
      y: Number(this.navStartRosY.toFixed(2)),
      yaw: 0
    }
    this.layers.navGoal.setGoal(previewGoal, true)
    this.onNavGoalUpdated?.(previewGoal)
  }

  private readonly handleNavPointerMove = (evt: PointerEvent): void => {
    if (!this.navDragActive) return
    const pt = this.intersectGroundRos(evt.clientX, evt.clientY)
    if (!pt) return

    const dx = pt[0] - this.navStartRosX
    const dy = pt[1] - this.navStartRosY
    if (Math.hypot(dx, dy) > 0.08) {
      this.navCurrentYaw = Math.atan2(dy, dx)
    }

    const previewGoal: NavGoal = {
      x: Number(this.navStartRosX.toFixed(2)),
      y: Number(this.navStartRosY.toFixed(2)),
      yaw: Number(this.navCurrentYaw.toFixed(3))
    }
    this.layers.navGoal.setGoal(previewGoal, true)
    this.onNavGoalUpdated?.(previewGoal)
  }

  private readonly handleNavPointerUp = (evt: PointerEvent): void => {
    if (!this.navDragActive) return
    if (this.navDragPointerId !== null && evt.pointerId !== this.navDragPointerId) return

    const pt = this.intersectGroundRos(evt.clientX, evt.clientY)
    if (pt) {
      const dx = pt[0] - this.navStartRosX
      const dy = pt[1] - this.navStartRosY
      if (Math.hypot(dx, dy) > 0.08) {
        this.navCurrentYaw = Math.atan2(dy, dx)
      }
    }

    this.navDragActive = false
    if (this.navDragPointerId !== null) {
      try {
        this.renderer.domElement.releasePointerCapture(this.navDragPointerId)
      } catch {
        // Ignore if capture already released
      }
      this.navDragPointerId = null
    }
    this.controls.enabled = !this.isGizmoDragging

    const committed: NavGoal = {
      x: Number(this.navStartRosX.toFixed(2)),
      y: Number(this.navStartRosY.toFixed(2)),
      yaw: Number(this.navCurrentYaw.toFixed(3))
    }
    this.layers.navGoal.setGoal(committed, false)
    this.onNavGoalUpdated?.(committed)
    this.onNavGoalCommitted?.(committed)
    void studioStream.sendNavGoal(committed)
  }

  private bindNavGoalPointerEvents(): void {
    const dom = this.renderer.domElement
    dom.addEventListener('pointerdown', this.handleNavPointerDown)
    dom.addEventListener('pointermove', this.handleNavPointerMove)
    dom.addEventListener('pointerup', this.handleNavPointerUp)
    dom.addEventListener('pointercancel', this.handleNavPointerUp)
  }

  private unbindNavGoalPointerEvents(): void {
    const dom = this.renderer.domElement
    dom.removeEventListener('pointerdown', this.handleNavPointerDown)
    dom.removeEventListener('pointermove', this.handleNavPointerMove)
    dom.removeEventListener('pointerup', this.handleNavPointerUp)
    dom.removeEventListener('pointercancel', this.handleNavPointerUp)
  }

  private mountAllRegisteredLayers(): void {
    const activeById = new Map<string, SceneLayerPlugin>()
    for (const layer of pluginRegistry.sceneLayers.value) {
      activeById.set(layer.id, layer)
    }

    // Dispose layers that were removed or hot-replaced by a new instance
    for (const [id, mounted] of this.mountedLayers.entries()) {
      const latest = activeById.get(id)
      if (!latest || latest !== mounted) {
        try {
          mounted.dispose()
        } catch (err) {
          console.error(`[StudioSceneEngine] dispose failed for layer "${id}":`, err)
        }
        this.mountedLayers.delete(id)
      }
    }

    // Mount any newly registered or hot-replaced layers immediately
    for (const layer of pluginRegistry.sceneLayers.value) {
      if (this.mountedLayers.get(layer.id) === layer) continue
      layer.mount(this.layerContext)
      layer.setVisible(pluginRegistry.isLayerVisible(layer.id))
      this.mountedLayers.set(layer.id, layer)
      this.replayStateToLayer(layer)
    }
  }

  private replayStateToLayer(layer: SceneLayerPlugin): void {
    const tf = studioStream.latestTf.value
    if (tf) layer.onTfBatch?.(tf)
    const pg = studioStream.latestPoseGraph.value
    if (pg) layer.onPoseGraph?.(pg)
    const cam = studioStream.latestCamera.value
    if (cam) layer.onCameraFrame?.(cam)
    const scan = studioStream.latestScan.value
    if (scan) layer.onLiveScan?.(scan)
    const telemetry = studioStream.latestTelemetry.value
    if (telemetry) layer.onMetrics?.(telemetry.metrics)
    const vla = studioStream.latestVla.value
    if (vla) layer.onVlaOverlay?.(vla)
    const joints = studioStream.latestJointStates?.value
    if (joints) layer.onJointStates?.(joints)
    const splats = studioStream.latestGaussianSplats?.value
    if (splats) layer.onGaussianSplats?.(splats)
  }

  private getActiveLayers(): SceneLayerPlugin[] {
    return pluginRegistry.sceneLayers.value
  }

  private bindStreamsAndRegistry(): void {
    this.unsubscribers.push(
      studioStream.on('voxelDelta', (delta) => {
        for (const layer of this.getActiveLayers()) {
          layer.onVoxelDelta?.(delta)
        }
      }),
      studioStream.on('liveScan', (scan) => {
        for (const layer of this.getActiveLayers()) {
          layer.onLiveScan?.(scan)
        }
      }),
      studioStream.on('tfBatch', (tf) => {
        for (const layer of this.getActiveLayers()) {
          layer.onTfBatch?.(tf)
        }
      }),
      studioStream.on('poseGraph', (pg) => {
        for (const layer of this.getActiveLayers()) {
          layer.onPoseGraph?.(pg)
        }
      }),
      studioStream.on('cameraFrame', (cam) => {
        for (const layer of this.getActiveLayers()) {
          layer.onCameraFrame?.(cam)
        }
      }),
      studioStream.on('telemetry', (telemetry) => {
        for (const layer of this.getActiveLayers()) {
          layer.onMetrics?.(telemetry.metrics)
        }
      }),
      studioStream.on('vlaOverlay', (vla) => {
        for (const layer of this.getActiveLayers()) {
          layer.onVlaOverlay?.(vla)
        }
      }),
      studioStream.on('jointStates', (joints) => {
        for (const layer of this.getActiveLayers()) {
          layer.onJointStates?.(joints)
        }
        if (joints.nav_goal && !this.navDragActive) {
          this.onNavGoalUpdated?.(joints.nav_goal)
        }
      }),
      studioStream.on('gaussianSplats', (batch) => {
        for (const layer of this.getActiveLayers()) {
          layer.onGaussianSplats?.(batch)
        }
      })
    )

    // Keep layer visibility synchronized with PluginRegistry (e.g. EntityTreePanel toggles)
    this.watchStops.push(
      watch(
        () => pluginRegistry.layerVisibility.value,
        (visMap) => {
          for (const layer of this.getActiveLayers()) {
            const visible =
              layer.id in visMap ? Boolean(visMap[layer.id]) : layer.defaultVisible
            if (layer.isVisible() !== visible) {
              layer.setVisible(visible)
            }
          }
        },
        { deep: true }
      ),
      watch(
        () => pluginRegistry.sceneLayers.value,
        () => {
          this.mountAllRegisteredLayers()
        }
      ),
      watch(
        () => studioStream.selectedKeyframeId.value,
        (kfId) => {
          this.layers.poseGraph.setSelectedKeyframe(kfId)
        },
        { immediate: true }
      )
    )
  }

  private replayBufferedState(): void {
    for (const layer of this.getActiveLayers()) {
      this.replayStateToLayer(layer)
    }
    const existingGoal = this.layers.navGoal.getGoal()
    if (existingGoal) {
      this.onNavGoalUpdated?.(existingGoal)
    }
  }

  private handleResize(): void {
    if (this.disposed) return
    const width = Math.max(1, this.container.clientWidth)
    const height = Math.max(1, this.container.clientHeight)
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2)

    this.camera.aspect = width / height
    this.camera.updateProjectionMatrix()

    this.renderer.setPixelRatio(pixelRatio)
    this.renderer.setSize(width, height, false)
    this.edlPass.setSize(width, height, pixelRatio)
    this.layers.voxelMap.setPixelRatio(pixelRatio)
  }

  private loop = (nowMs: number): void => {
    if (this.disposed) return
    this.rafId = requestAnimationFrame(this.loop)

    const dtMs = Math.min(100, Math.max(0, nowMs - this.lastFrameMs))
    this.lastFrameMs = nowMs
    const dtSec = dtMs * 0.001

    this.updateFollowCamera()
    this.syncGizmoAnchorFromScene()
    this.controls.update()

    for (const layer of this.getActiveLayers()) {
      layer.update?.(dtSec)
    }

    this.edlPass.render(this.renderer, this.scene, this.camera, this.edlEnabled)

    // Smooth FPS sampler & throttled HUD callback (~4 Hz)
    this.fpsAccumMs += dtMs
    this.fpsFrameCount += 1
    if (this.fpsAccumMs >= 350) {
      const instantFps = (this.fpsFrameCount * 1000) / Math.max(1, this.fpsAccumMs)
      this.smoothedFps = this.smoothedFps * 0.6 + instantFps * 0.4
      this.fpsAccumMs = 0
      this.fpsFrameCount = 0
    }

    if (this.onStats && nowMs - this.lastStatsPushMs >= 250) {
      this.lastStatsPushMs = nowMs
      this.onStats(this.getStats())
    }
  }

  private updateFollowCamera(): void {
    if (this.cameraPreset !== 'follow') {
      this.hasLastVehiclePos = false
      return
    }

    this.layers.vehicleTf.getVehicleWorldPosition(this.curVehiclePos)
    if (!this.hasLastVehiclePos) {
      this.lastVehiclePos.copy(this.curVehiclePos)
      this.hasLastVehiclePos = true
      return
    }

    this.followDelta.subVectors(this.curVehiclePos, this.lastVehiclePos)
    if (this.followDelta.lengthSq() > 1e-10) {
      this.camera.position.add(this.followDelta)
      this.controls.target.add(this.followDelta)
      this.lastVehiclePos.copy(this.curVehiclePos)
    }
  }

  public setEdlEnabled(enabled: boolean): void {
    this.edlEnabled = enabled
  }

  public setEdlStrength(strength: number): void {
    this.edlPass.setStrength(strength)
  }

  public setClipZ(zMin: number, zMax: number): void {
    for (const layer of this.getActiveLayers()) {
      layer.setClipZ?.(zMin, zMax)
    }
  }

  public setColorMode(mode: PointColorMode): void {
    for (const layer of this.getActiveLayers()) {
      layer.setColorMode?.(mode)
    }
  }

  public setPointSize(px: number): void {
    for (const layer of this.getActiveLayers()) {
      layer.setPointSize?.(px)
    }
  }

  public setNavGoalMode(enabled: boolean): void {
    this.navGoalMode = enabled
    if (!enabled && this.navDragActive) {
      this.navDragActive = false
      this.navDragPointerId = null
      this.controls.enabled = !this.isGizmoDragging
    }
  }

  public setGizmoMode(mode: GizmoMode): void {
    this.gizmoMode = mode
    if (mode === 'off') {
      this.transformControls.detach()
      this.transformControls.enabled = false
      this.isGizmoDragging = false
      this.controls.enabled = !this.navDragActive
      return
    }

    this.syncGizmoAnchorFromScene()
    this.transformControls.attach(this.gizmoAnchor)
    this.transformControls.enabled = true
  }

  public setCameraPreset(preset: CameraPreset): void {
    const vehiclePos = this.layers.vehicleTf.getVehicleWorldPosition(new THREE.Vector3())

    if (preset === 'reset') {
      this.cameraPreset = 'free'
      this.hasLastVehiclePos = false
      this.controls.target.set(0, 1.0, 0)
      this.camera.position.set(-14, 13, 15)
      this.controls.update()
      return
    }

    this.cameraPreset = preset

    if (preset === 'free') {
      this.hasLastVehiclePos = false
      return
    }

    if (preset === 'top') {
      this.hasLastVehiclePos = false
      this.controls.target.set(vehiclePos.x, 0, vehiclePos.z)
      this.camera.position.set(vehiclePos.x, 34, vehiclePos.z + 0.01)
      this.controls.update()
      return
    }

    if (preset === 'side') {
      this.hasLastVehiclePos = false
      this.controls.target.set(vehiclePos.x, 2.0, vehiclePos.z)
      this.camera.position.set(vehiclePos.x, 4.5, vehiclePos.z + 24)
      this.controls.update()
      return
    }

    if (preset === 'follow') {
      const heading = this.layers.vehicleTf.getVehicleWorldHeading()
      const backX = -Math.cos(heading) * 9.5
      const backZ = Math.sin(heading) * 9.5
      this.controls.target.set(vehiclePos.x, vehiclePos.y + 1.0, vehiclePos.z)
      this.camera.position.set(vehiclePos.x + backX, vehiclePos.y + 6.5, vehiclePos.z + backZ)
      this.lastVehiclePos.copy(vehiclePos)
      this.hasLastVehiclePos = true
      this.controls.update()
    }
  }

  /**
   * Picks a 3D ROS coordinate [rx, ry, rz] under screen pointer:
   * prioritizes active LiDAR map/scan points, falls back to z=0 ground plane.
   */
  public pickWorldPoint(clientX: number, clientY: number): [number, number, number] | null {
    const rect = this.renderer.domElement.getBoundingClientRect()
    if (rect.width <= 0 || rect.height <= 0) return null

    this.ndc.x = ((clientX - rect.left) / rect.width) * 2 - 1
    this.ndc.y = -((clientY - rect.top) / rect.height) * 2 + 1
    this.raycaster.setFromCamera(this.ndc, this.camera)

    const pointHit = this.layers.voxelMap.pickNearestPoint(this.raycaster.ray, 0.7)
    if (pointHit) {
      return pointHit.rosPos
    }

    const hit = this.raycaster.ray.intersectPlane(this.groundPlane, this.groundHit)
    if (hit) {
      return threeToRosPos(hit.x, hit.y, hit.z)
    }

    return null
  }

  public addMeasurePoint(rosPos: [number, number, number]): MeasureRulerResult {
    return this.layers.measureAnnotate.addMeasurePoint(rosPos)
  }

  public clearMeasure(): void {
    this.layers.measureAnnotate.clearMeasure()
  }

  public getMeasurement(): MeasureRulerResult {
    return this.layers.measureAnnotate.getMeasurement()
  }

  public addAnnotationBox(
    rosPos: [number, number, number],
    classLabel: AnnotationClass,
    yawRad = 0
  ): AnnotatedBox3D {
    return this.layers.measureAnnotate.addAnnotationBox(rosPos, classLabel, yawRad)
  }

  public getAnnotations(): AnnotatedBox3D[] {
    return this.layers.measureAnnotate.getAnnotations()
  }

  public clearAnnotations(): void {
    this.layers.measureAnnotate.clearAnnotations()
  }

  public exportAnnotationsJson(): string {
    return this.layers.measureAnnotate.exportAnnotationsJson()
  }

  public exportAnnotationsKitti(): string {
    return this.layers.measureAnnotate.exportAnnotationsKitti()
  }

  public capturePngDataUrl(): string | null {
    if (this.disposed) return null
    try {
      this.edlPass.render(this.renderer, this.scene, this.camera, this.edlEnabled)
      return this.renderer.domElement.toDataURL('image/png')
    } catch (err) {
      console.error('[StudioSceneEngine] PNG capture failed:', err)
      return null
    }
  }

  public getStats(): ViewportStats {
    const splatStats = this.layers.gaussianSplats.getStats()
    return {
      fps: Math.round(this.smoothedFps),
      drawCalls: this.renderer.info.render.calls,
      mapPoints: this.layers.voxelMap.getMapPointCount(),
      liveScanPoints: this.layers.voxelMap.getLiveScanPointCount(),
      edlEnabled: this.edlEnabled,
      edlStrength: this.edlPass.getStrength(),
      cameraPreset: this.cameraPreset,
      splatCount: splatStats.splatCount,
      splatSortMs: splatStats.sortMs,
      splatCapacity: splatStats.capacity
    }
  }

  public dispose(): void {
    if (this.disposed) return
    this.disposed = true

    if (this.rafId !== null) {
      cancelAnimationFrame(this.rafId)
      this.rafId = null
    }

    this.unbindNavGoalPointerEvents()
    this.resizeObserver.disconnect()

    for (const unsub of this.unsubscribers) unsub()
    this.unsubscribers.length = 0

    for (const stop of this.watchStops) stop()
    this.watchStops.length = 0

    this.transformControls.detach()
    this.scene.remove(this.transformControlsHelper)
    this.scene.remove(this.gizmoAnchor)
    this.transformControls.dispose()
    this.transformControlsHelper.dispose()

    for (const layer of this.mountedLayers.values()) {
      layer.dispose()
    }
    this.mountedLayers.clear()

    this.gridHandle.dispose()
    this.originHandle.dispose()
    this.edlPass.dispose()
    this.controls.dispose()

    if (this.renderer.domElement.parentElement === this.container) {
      this.container.removeChild(this.renderer.domElement)
    }
    this.renderer.dispose()
  }
}
