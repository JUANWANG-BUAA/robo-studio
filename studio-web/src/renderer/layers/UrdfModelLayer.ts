import { watch, type WatchStopHandle } from 'vue'
import * as THREE from 'three'
import type {
  JointStatesPayload,
  SceneLayerContext,
  SceneLayerPlugin,
  StudioMetrics,
  TfBatch,
  TfTransform
} from '@/sdk/types'
import { studioStream } from '@/sdk/binaryClient'
import { rosToThreePos, rosToThreeQuat, rosYawToThreeYaw } from '../coords'
import {
  BUILTIN_URDF_SIMPLECAR,
  BUILTIN_URDF_SIMPLECAR_MESH,
  BUILTIN_URDF_SO101,
  BUILTIN_URDF_SO101_MESH,
  buildUrdfThreeTree,
  parseUrdfXml,
  type BuiltUrdfThreeTree,
  type UrdfJointHandle
} from '../urdfParser'

const SO101_DECK_MOUNT_Z_M = 0.36

const JOINT_ALIASES: Record<string, string[]> = {
  shoulder_pan: ['joint_1', 'j1', 'waist', 'base_pan'],
  shoulder_lift: ['joint_2', 'j2', 'shoulder', 'shoulder_pitch'],
  elbow_flex: ['joint_3', 'j3', 'elbow', 'elbow_pitch'],
  wrist_flex: ['joint_4', 'j4', 'wrist_pitch', 'wrist_angle'],
  wrist_roll: ['joint_5', 'j5', 'wrist_rotate'],
  gripper: ['joint_6', 'j6', 'jaw', 'gripper_jaw', 'finger_joint'],
  lift_joint: ['lift', 'lift_prismatic', 'mast_lift'],
  gimbal_yaw: ['yaw', 'gimbal_pan'],
  gimbal_pitch: ['pitch', 'gimbal_tilt'],
  gimbal_roll: ['roll']
}

function createRosTriad(length: number): THREE.LineSegments {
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

function resolveTfBaseMatrix(tf: TfBatch): THREE.Matrix4 | null {
  const byChild = new Map<string, TfTransform>()
  for (const tr of tf.transforms) {
    byChild.set(tr.child, tr)
  }

  let target: string | null = null
  for (const cand of ['base_link', 'base_footprint']) {
    if (byChild.has(cand)) {
      target = cand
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

  for (let i = chain.length - 1; i >= 0; i -= 1) {
    const link = chain[i]
    rosToThreePos(link.t[0], link.t[1], link.t[2], p)
    rosToThreeQuat(link.q[0], link.q[1], link.q[2], link.q[3], q)
    step.compose(p, q, s)
    acc.multiply(step)
  }

  return acc
}

/**
 * Interactive 6-DoF URDF Kinematic Model Layer.
 * Dynamically switches between built-in SO-101 arm, SimpleCar mobile robot, or custom URDF XML.
 * Rides on live base_link TF, animates joints + effort heatmaps, and renders EE triad + target sphere.
 */
export class UrdfModelLayer implements SceneLayerPlugin {
  public readonly id = 'layer-urdf-model'
  public readonly name = 'URDF 关节模型 (6-DoF)'
  public readonly entityPath = '/robot/urdf_joints'
  public readonly description = '实时 URDF 运动学模型、关节力矩高亮与末端执行器靶标'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private visible = true

  private readonly group = new THREE.Group()
  private readonly basePoseGroup = new THREE.Group()
  private readonly urdfMountGroup = new THREE.Group()
  private readonly eeTargetGroup = new THREE.Group()

  private builtTree: BuiltUrdfThreeTree | null = null
  private eeTriad: THREE.LineSegments
  private readonly eeConnectorGeo: THREE.BufferGeometry
  private readonly eeConnectorPositions: Float32Array
  private readonly eeConnectorLine: THREE.Line

  private readonly ownedGeos: THREE.BufferGeometry[] = []
  private readonly ownedMats: THREE.Material[] = []
  private readonly watchStops: WatchStopHandle[] = []

  private hasTfBase = false
  private hasJointStates = false
  private eeTargetRos: [number, number, number] = [0.36, 0.0, 0.68]
  private latestJoints: JointStatesPayload | null = null

  private readonly scratchVecA = new THREE.Vector3()
  private readonly scratchVecB = new THREE.Vector3()
  private readonly scratchInvBase = new THREE.Matrix4()

  constructor() {
    this.group.name = 'layer-urdf-model'
    this.basePoseGroup.name = 'urdf-base-pose'
    this.urdfMountGroup.name = 'urdf-mount-anchor'
    this.eeTargetGroup.name = 'urdf-ee-target'

    // End-effector coordinate triad (attached to builtTree.endEffectorLink upon build)
    this.eeTriad = createRosTriad(0.22)
    this.ownedGeos.push(this.eeTriad.geometry)
    this.ownedMats.push(this.eeTriad.material as THREE.Material)

    // End-effector target sphere + equatorial reference ring (Ink-editorial warm amber)
    const sphereGeo = this.trackGeo(new THREE.SphereGeometry(0.036, 16, 12))
    const sphereMat = this.trackMat(
      new THREE.MeshStandardMaterial({
        color: '#c8a45d',
        roughness: 0.35,
        metalness: 0.25,
        transparent: true,
        opacity: 0.9
      })
    )
    const targetSphere = new THREE.Mesh(sphereGeo, sphereMat)

    const ringGeo = this.trackGeo(new THREE.RingGeometry(0.056, 0.068, 28))
    ringGeo.rotateX(-Math.PI / 2)
    const ringMat = this.trackMat(
      new THREE.MeshBasicMaterial({
        color: '#e0c27a',
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85,
        depthWrite: false
      })
    )
    const targetRing = new THREE.Mesh(ringGeo, ringMat)

    const targetTriad = createRosTriad(0.12)
    this.ownedGeos.push(targetTriad.geometry)
    this.ownedMats.push(targetTriad.material as THREE.Material)

    this.eeTargetGroup.add(targetSphere, targetRing, targetTriad)
    rosToThreePos(
      this.eeTargetRos[0],
      this.eeTargetRos[1],
      this.eeTargetRos[2],
      this.eeTargetGroup.position
    )

    // Connector line from current EE TCP to ee_target in basePoseGroup frame
    this.eeConnectorPositions = new Float32Array(6)
    this.eeConnectorGeo = this.trackGeo(new THREE.BufferGeometry())
    this.eeConnectorGeo.setAttribute(
      'position',
      new THREE.BufferAttribute(this.eeConnectorPositions, 3)
    )
    const connectorMat = this.trackMat(
      new THREE.LineBasicMaterial({
        color: '#c8a45d',
        transparent: true,
        opacity: 0.65
      })
    )
    this.eeConnectorLine = new THREE.Line(this.eeConnectorGeo, connectorMat)
    this.eeConnectorLine.frustumCulled = false

    this.basePoseGroup.add(this.urdfMountGroup, this.eeTargetGroup, this.eeConnectorLine)
    this.group.add(this.basePoseGroup)

    // Load initial preset (default so101_arm)
    this.rebuildActiveUrdf()

    // Watch dynamic preset / custom URDF XML changes on studioStream
    this.watchStops.push(
      watch(
        () => [studioStream.activeUrdfPreset?.value, studioStream.activeUrdfXml?.value] as const,
        () => {
          this.rebuildActiveUrdf()
        }
      )
    )
  }

  private trackGeo<T extends THREE.BufferGeometry>(g: T): T {
    this.ownedGeos.push(g)
    return g
  }

  private trackMat<T extends THREE.Material>(m: T): T {
    this.ownedMats.push(m)
    return m
  }

  private rebuildActiveUrdf(): void {
    const preset = studioStream.activeUrdfPreset?.value ?? 'so101_mesh'
    const customXml = studioStream.activeUrdfXml?.value

    let xmlToParse = BUILTIN_URDF_SO101_MESH
    let mountZ = SO101_DECK_MOUNT_Z_M

    if (preset === 'so101_mesh') {
      xmlToParse = BUILTIN_URDF_SO101_MESH
      mountZ = SO101_DECK_MOUNT_Z_M
    } else if (preset === 'simplecar_mesh') {
      xmlToParse = BUILTIN_URDF_SIMPLECAR_MESH
      mountZ = 0.0
    } else if (preset === 'so101_arm') {
      xmlToParse = BUILTIN_URDF_SO101
      mountZ = SO101_DECK_MOUNT_Z_M
    } else if (preset === 'simplecar_mobile') {
      xmlToParse = BUILTIN_URDF_SIMPLECAR
      mountZ = 0.0
    } else if (preset === 'custom' && customXml && customXml.trim().length > 0) {
      xmlToParse = customXml
      mountZ = SO101_DECK_MOUNT_Z_M
    }

    if (this.builtTree) {
      this.eeTriad.removeFromParent()
      this.urdfMountGroup.remove(this.builtTree.root)
      this.builtTree.dispose()
      this.builtTree = null
    }

    let parsed
    try {
      parsed = parseUrdfXml(xmlToParse)
    } catch (err) {
      console.warn('[UrdfModelLayer] Failed to parse custom URDF, falling back to SO-101:', err)
      parsed = parseUrdfXml(BUILTIN_URDF_SO101)
      mountZ = SO101_DECK_MOUNT_Z_M
    }

    const tree = buildUrdfThreeTree(parsed, {
      onAssetLoaded: () => {
        this.ctx?.requestRender()
      }
    })
    this.builtTree = tree
    this.urdfMountGroup.position.set(0, mountZ, 0)
    this.urdfMountGroup.add(tree.root)

    if (tree.endEffectorLink) {
      tree.endEffectorLink.add(this.eeTriad)
    } else {
      tree.root.add(this.eeTriad)
    }

    // Apply natural default ready pose for SO-101 before live joint stream arrives
    const isSimpleCar = preset === 'simplecar_mobile' || preset === 'simplecar_mesh'
    if (!isSimpleCar && !this.hasJointStates) {
      tree.joints.get('shoulder_pan')?.setPosition(0.12)
      tree.joints.get('shoulder_lift')?.setPosition(-0.28)
      tree.joints.get('elbow_flex')?.setPosition(0.55)
      tree.joints.get('wrist_flex')?.setPosition(-0.25)
      tree.joints.get('wrist_roll')?.setPosition(0.0)
      tree.joints.get('gripper')?.setPosition(0.35)
    }

    if (this.latestJoints) {
      this.applyJointStates(this.latestJoints)
    }

    this.syncEeConnector()
    this.ctx?.requestRender()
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
    const baseMat = resolveTfBaseMatrix(tf)
    if (!baseMat) return
    this.hasTfBase = true
    baseMat.decompose(
      this.basePoseGroup.position,
      this.basePoseGroup.quaternion,
      this.scratchVecA
    )
    this.ctx?.requestRender()
  }

  public onMetrics(metrics: StudioMetrics): void {
    if (!this.hasTfBase) {
      rosToThreePos(metrics.odom_x, metrics.odom_y, metrics.odom_z, this.basePoseGroup.position)
      const yaw = rosYawToThreeYaw((metrics.yaw_deg * Math.PI) / 180)
      this.basePoseGroup.quaternion.setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw)
    }

    // Drive SimpleCar preset joints from telemetry when no dedicated jointStates override them
    if (
      !this.hasJointStates &&
      (this.builtTree?.name === 'simplecar_mobile' || this.builtTree?.name === 'simplecar_mesh')
    ) {
      const deg2rad = Math.PI / 180
      this.builtTree.joints.get('lift_joint')?.setPosition(metrics.lift_mm * 0.001)
      this.builtTree.joints.get('gimbal_yaw')?.setPosition(metrics.gimbal_yaw * deg2rad)
      this.builtTree.joints.get('gimbal_pitch')?.setPosition(metrics.gimbal_pitch * deg2rad)
      this.builtTree.joints.get('gimbal_roll')?.setPosition(metrics.gimbal_roll * deg2rad)
      this.syncEeConnector()
    }

    this.ctx?.requestRender()
  }

  public onJointStates(joints: JointStatesPayload): void {
    this.hasJointStates = true
    this.latestJoints = joints
    this.applyJointStates(joints)
    this.ctx?.requestRender()
  }

  private resolveJointHandle(incomingName: string, index: number, movableHandles: UrdfJointHandle[]): UrdfJointHandle | null {
    if (!this.builtTree) return null
    const direct = this.builtTree.joints.get(incomingName)
    if (direct) return direct

    const lower = incomingName.toLowerCase()
    for (const [canonical, aliases] of Object.entries(JOINT_ALIASES)) {
      if (canonical === lower || aliases.includes(lower)) {
        const mapped = this.builtTree.joints.get(canonical)
        if (mapped) return mapped
      }
    }

    // Fallback by index for arbitrary custom URDF joint naming
    if (index >= 0 && index < movableHandles.length) {
      return movableHandles[index]
    }
    return null
  }

  private applyJointStates(joints: JointStatesPayload): void {
    if (!this.builtTree) return

    const movableHandles = Array.from(this.builtTree.joints.values()).filter(
      (h) => h.type !== 'fixed'
    )

    const count = Math.min(joints.names.length, joints.positions.length)
    for (let i = 0; i < count; i += 1) {
      const handle = this.resolveJointHandle(joints.names[i], i, movableHandles)
      if (!handle) continue
      handle.setPosition(joints.positions[i])

      const rawEffort = joints.efforts[i] ?? 0
      const absEffort = Math.abs(rawEffort)
      const effortNorm = absEffort > 1.0 ? Math.min(1.0, absEffort / 10.0) : absEffort
      handle.setEffortHighlight(effortNorm)
    }

    if (
      Array.isArray(joints.ee_target) &&
      joints.ee_target.length >= 3 &&
      joints.ee_target.every((n) => Number.isFinite(n))
    ) {
      this.eeTargetRos = [joints.ee_target[0], joints.ee_target[1], joints.ee_target[2]]
      rosToThreePos(
        this.eeTargetRos[0],
        this.eeTargetRos[1],
        this.eeTargetRos[2],
        this.eeTargetGroup.position
      )
    }

    this.syncEeConnector()
  }

  private syncEeConnector(): void {
    if (!this.builtTree?.endEffectorLink) {
      this.eeConnectorLine.visible = false
      return
    }

    this.basePoseGroup.updateMatrixWorld(true)
    this.builtTree.endEffectorLink.getWorldPosition(this.scratchVecA)
    this.scratchInvBase.copy(this.basePoseGroup.matrixWorld).invert()
    this.scratchVecA.applyMatrix4(this.scratchInvBase)

    this.scratchVecB.copy(this.eeTargetGroup.position)

    this.eeConnectorPositions[0] = this.scratchVecA.x
    this.eeConnectorPositions[1] = this.scratchVecA.y
    this.eeConnectorPositions[2] = this.scratchVecA.z
    this.eeConnectorPositions[3] = this.scratchVecB.x
    this.eeConnectorPositions[4] = this.scratchVecB.y
    this.eeConnectorPositions[5] = this.scratchVecB.z

    const posAttr = this.eeConnectorGeo.getAttribute('position') as THREE.BufferAttribute
    posAttr.needsUpdate = true
    this.eeConnectorLine.visible = true
  }

  /**
   * Returns the world-space position of the EE target marker (for 3D TransformControls gizmo).
   */
  public getEeTargetWorldPosition(out: THREE.Vector3 = new THREE.Vector3()): THREE.Vector3 {
    this.basePoseGroup.updateMatrixWorld(true)
    return this.eeTargetGroup.getWorldPosition(out)
  }

  /**
   * Converts a Three.js world-space coordinate into ROS Z-up coordinates in the robot's base_link frame.
   */
  public worldPosToBaseRos(worldPos: THREE.Vector3): [number, number, number] {
    this.basePoseGroup.updateMatrixWorld(true)
    this.scratchInvBase.copy(this.basePoseGroup.matrixWorld).invert()
    const localThree = this.scratchVecA.copy(worldPos).applyMatrix4(this.scratchInvBase)
    return [localThree.x, -localThree.z, localThree.y]
  }

  /**
   * Immediately moves the local EE target marker during interactive Gizmo drag.
   */
  public setLocalEeTarget(rosPos: [number, number, number]): void {
    this.eeTargetRos = [rosPos[0], rosPos[1], rosPos[2]]
    rosToThreePos(rosPos[0], rosPos[1], rosPos[2], this.eeTargetGroup.position)
    this.syncEeConnector()
    this.ctx?.requestRender()
  }

  public getBaseWorldMatrix(out: THREE.Matrix4 = new THREE.Matrix4()): THREE.Matrix4 {
    this.basePoseGroup.updateMatrixWorld(true)
    return out.copy(this.basePoseGroup.matrixWorld)
  }

  public dispose(): void {
    for (const stop of this.watchStops) stop()
    this.watchStops.length = 0

    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    if (this.builtTree) {
      this.eeTriad.removeFromParent()
      this.builtTree.dispose()
      this.builtTree = null
    }
    for (const g of this.ownedGeos) g.dispose()
    for (const m of this.ownedMats) m.dispose()
    this.ownedGeos.length = 0
    this.ownedMats.length = 0
  }
}
