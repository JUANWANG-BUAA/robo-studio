import * as THREE from 'three'
import type {
  JointStatesPayload,
  NavGoal,
  SceneLayerContext,
  SceneLayerPlugin
} from '@/sdk/types'
import { rosToThreePos, rosYawToThreeYaw } from '../coords'

const COLOR_COMMITTED = new THREE.Color('#7ea882') // calm sage
const COLOR_PREVIEW = new THREE.Color('#c8a45d') // warm amber
const COLOR_ACCENT = new THREE.Color('#d8b972') // soft ochre

/**
 * Interactive 2D Navigation Goal Beacon Layer (RViz-style ground target ring + directional arrow).
 * Ink-Editorial styling: crisp matte geometry, zero neon glow.
 */
export class NavGoalLayer implements SceneLayerPlugin {
  public readonly id = 'layer-nav-goal'
  public readonly name = '2D 导航目标 (Nav Goal)'
  public readonly entityPath = '/nav/goal'
  public readonly description = '3D 地面导航目标靶环与航向箭标，支持视口左键拖拽设定'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private visible = true

  private readonly group = new THREE.Group()
  private readonly beaconGroup = new THREE.Group()

  private readonly outerRingMat: THREE.MeshBasicMaterial
  private readonly innerRingMat: THREE.MeshBasicMaterial
  private readonly arrowMat: THREE.MeshStandardMaterial
  private readonly pinMat: THREE.MeshStandardMaterial

  private readonly ownedGeos: THREE.BufferGeometry[] = []
  private readonly ownedMats: THREE.Material[] = []

  private currentGoal: NavGoal | null = null
  private isPreviewing = false

  constructor() {
    this.group.name = 'layer-nav-goal'
    this.beaconGroup.name = 'nav-goal-beacon'
    this.beaconGroup.visible = false

    // Concentric ground rings lying cleanly at y = 0.025
    const outerRingGeo = this.trackGeo(new THREE.RingGeometry(0.46, 0.54, 44))
    outerRingGeo.rotateX(-Math.PI / 2)
    this.outerRingMat = this.trackMat(
      new THREE.MeshBasicMaterial({
        color: COLOR_COMMITTED,
        transparent: true,
        opacity: 0.88,
        side: THREE.DoubleSide,
        depthWrite: false
      })
    )
    const outerRing = new THREE.Mesh(outerRingGeo, this.outerRingMat)
    outerRing.position.y = 0.025

    const innerRingGeo = this.trackGeo(new THREE.RingGeometry(0.18, 0.23, 32))
    innerRingGeo.rotateX(-Math.PI / 2)
    this.innerRingMat = this.trackMat(
      new THREE.MeshBasicMaterial({
        color: COLOR_ACCENT,
        transparent: true,
        opacity: 0.85,
        side: THREE.DoubleSide,
        depthWrite: false
      })
    )
    const innerRing = new THREE.Mesh(innerRingGeo, this.innerRingMat)
    innerRing.position.y = 0.028

    // Crosshair ticks on ground ring
    const tickVerts = new Float32Array([
      -0.66, 0.03, 0, -0.54, 0.03, 0,
      0, 0.03, -0.66, 0, 0.03, -0.54,
      0, 0.03, 0.54, 0, 0.03, 0.66
    ])
    const tickGeo = this.trackGeo(new THREE.BufferGeometry())
    tickGeo.setAttribute('position', new THREE.BufferAttribute(tickVerts, 3))
    const tickMat = this.trackMat(
      new THREE.LineBasicMaterial({ color: '#9ab0c4', transparent: true, opacity: 0.72 })
    )
    const ticks = new THREE.LineSegments(tickGeo, tickMat)

    // 3D directional arrow along local +X (ROS forward)
    this.arrowMat = this.trackMat(
      new THREE.MeshStandardMaterial({
        color: COLOR_COMMITTED,
        roughness: 0.38,
        metalness: 0.22
      })
    )

    const shaftGeo = this.trackGeo(new THREE.CylinderGeometry(0.032, 0.032, 0.92, 16))
    shaftGeo.rotateZ(-Math.PI / 2)
    const shaft = new THREE.Mesh(shaftGeo, this.arrowMat)
    shaft.position.set(0.46, 0.14, 0)

    const headGeo = this.trackGeo(new THREE.ConeGeometry(0.105, 0.32, 18))
    headGeo.rotateZ(-Math.PI / 2)
    const head = new THREE.Mesh(headGeo, this.arrowMat)
    head.position.set(1.06, 0.14, 0)

    // Vertical beacon pin & finial for low-angle visibility
    this.pinMat = this.trackMat(
      new THREE.MeshStandardMaterial({
        color: COLOR_ACCENT,
        roughness: 0.35,
        metalness: 0.3
      })
    )
    const stemGeo = this.trackGeo(new THREE.CylinderGeometry(0.018, 0.024, 0.48, 12))
    const stem = new THREE.Mesh(stemGeo, this.pinMat)
    stem.position.set(0, 0.24, 0)

    const finialGeo = this.trackGeo(new THREE.OctahedronGeometry(0.075, 0))
    const finial = new THREE.Mesh(finialGeo, this.arrowMat)
    finial.position.set(0, 0.54, 0)

    this.beaconGroup.add(outerRing, innerRing, ticks, shaft, head, stem, finial)
    this.group.add(this.beaconGroup)
  }

  private trackGeo<T extends THREE.BufferGeometry>(g: T): T {
    this.ownedGeos.push(g)
    return g
  }

  private trackMat<T extends THREE.Material>(m: T): T {
    this.ownedMats.push(m)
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

  public setGoal(goal: NavGoal | null, isPreview = false): void {
    this.isPreviewing = isPreview
    if (!goal) {
      this.currentGoal = null
      this.beaconGroup.visible = false
      this.ctx?.requestRender()
      return
    }

    this.currentGoal = { x: goal.x, y: goal.y, yaw: goal.yaw }
    rosToThreePos(goal.x, goal.y, 0, this.beaconGroup.position)
    this.beaconGroup.rotation.set(0, rosYawToThreeYaw(goal.yaw), 0)

    const mainColor = isPreview ? COLOR_PREVIEW : COLOR_COMMITTED
    this.outerRingMat.color.copy(mainColor)
    this.arrowMat.color.copy(mainColor)
    this.beaconGroup.visible = true
    this.ctx?.requestRender()
  }

  public getGoal(): NavGoal | null {
    return this.currentGoal ? { ...this.currentGoal } : null
  }

  public onJointStates(joints: JointStatesPayload): void {
    if (this.isPreviewing) return
    if (joints.nav_goal) {
      this.setGoal(joints.nav_goal, false)
    }
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    for (const g of this.ownedGeos) g.dispose()
    for (const m of this.ownedMats) m.dispose()
    this.ownedGeos.length = 0
    this.ownedMats.length = 0
  }
}
