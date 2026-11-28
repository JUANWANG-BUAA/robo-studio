import * as THREE from 'three'
import { rosToThreePos, rosToThreeQuat } from './coords'
import {
  attachUrdfMeshVisual,
  createUrdfVisualMaterial,
  resolveUrdfMeshUri
} from './urdf/meshLoader'

export {
  BUILTIN_URDF_SIMPLECAR,
  BUILTIN_URDF_SIMPLECAR_MESH,
  BUILTIN_URDF_SO101,
  BUILTIN_URDF_SO101_MESH
} from './urdf/builtinModels'
export { resolveUrdfMeshUri }

// ==================== Parsed URDF Data Structures ====================

export type UrdfGeometrySpec =
  | { kind: 'box'; size: [number, number, number] }
  | { kind: 'cylinder'; radius: number; length: number }
  | { kind: 'sphere'; radius: number }
  | { kind: 'mesh'; filename: string; scale: [number, number, number] }

export interface UrdfOriginSpec {
  xyz: [number, number, number]
  rpy: [number, number, number]
}

export interface UrdfVisualSpec {
  origin: UrdfOriginSpec
  geometry: UrdfGeometrySpec
  colorRgba: [number, number, number, number]
  materialName?: string
}

export interface UrdfLinkSpec {
  name: string
  visuals: UrdfVisualSpec[]
}

export type UrdfJointType = 'revolute' | 'continuous' | 'prismatic' | 'fixed'

export interface UrdfJointSpec {
  name: string
  type: UrdfJointType
  parent: string
  child: string
  origin: UrdfOriginSpec
  axis: [number, number, number]
  limit?: { lower: number; upper: number; effort?: number; velocity?: number }
}

export interface ParsedUrdfRobot {
  name: string
  links: Map<string, UrdfLinkSpec>
  joints: Map<string, UrdfJointSpec>
  rootLinkName: string | null
  endEffectorLinkName: string | null
}

export interface UrdfJointHandle {
  name: string
  type: UrdfJointType
  lower: number
  upper: number
  axisThree: THREE.Vector3
  pivot: THREE.Group
  setPosition(val: number): void
  getPosition(): number
  setEffortHighlight(effortNorm: number): void
}

export interface BuiltUrdfThreeTree {
  name: string
  root: THREE.Group
  links: Map<string, THREE.Group>
  joints: Map<string, UrdfJointHandle>
  endEffectorLink?: THREE.Object3D
  dispose(): void
}

export interface BuildUrdfTreeOptions {
  onAssetLoaded?: () => void
}

// ==================== XML Helpers ====================

function parseVec3Attr(raw: string | null, fallback: [number, number, number]): [number, number, number] {
  if (!raw) return [...fallback]
  const parts = raw.trim().split(/\s+/).map((v) => Number.parseFloat(v))
  if (parts.length < 3 || parts.slice(0, 3).some((n) => !Number.isFinite(n))) return [...fallback]
  return [parts[0], parts[1], parts[2]]
}

function parseRgbaAttr(
  raw: string | null,
  fallback: [number, number, number, number]
): [number, number, number, number] {
  if (!raw) return [...fallback]
  const parts = raw.trim().split(/\s+/).map((v) => Number.parseFloat(v))
  if (parts.length < 3 || parts.slice(0, 3).some((n) => !Number.isFinite(n))) return [...fallback]
  const a = parts.length >= 4 && Number.isFinite(parts[3]) ? parts[3] : 1.0
  return [
    Math.max(0, Math.min(1, parts[0])),
    Math.max(0, Math.min(1, parts[1])),
    Math.max(0, Math.min(1, parts[2])),
    Math.max(0.05, Math.min(1, a))
  ]
}

function parseNumAttr(raw: string | null, fallback: number): number {
  if (!raw) return fallback
  const n = Number.parseFloat(raw)
  return Number.isFinite(n) ? n : fallback
}

function findChildTag(parentEl: Element, tagName: string): Element | undefined {
  return Array.from(parentEl.children).find((c) => c.tagName.toLowerCase() === tagName)
}

function parseOriginElement(parentEl: Element): UrdfOriginSpec {
  const originEl = findChildTag(parentEl, 'origin')
  if (!originEl) return { xyz: [0, 0, 0], rpy: [0, 0, 0] }
  return {
    xyz: parseVec3Attr(originEl.getAttribute('xyz'), [0, 0, 0]),
    rpy: parseVec3Attr(originEl.getAttribute('rpy'), [0, 0, 0])
  }
}

function parseJointType(raw: string | null): UrdfJointType {
  const lower = (raw ?? 'fixed').trim().toLowerCase()
  if (lower === 'revolute' || lower === 'continuous' || lower === 'prismatic') return lower
  return 'fixed'
}

function parseVisualGeometry(geomEl: Element): UrdfGeometrySpec | null {
  for (const shapeEl of Array.from(geomEl.children)) {
    const sTag = shapeEl.tagName.toLowerCase()
    if (sTag === 'box') {
      return { kind: 'box', size: parseVec3Attr(shapeEl.getAttribute('size'), [0.06, 0.06, 0.06]) }
    }
    if (sTag === 'cylinder') {
      return {
        kind: 'cylinder',
        radius: Math.max(0.002, parseNumAttr(shapeEl.getAttribute('radius'), 0.03)),
        length: Math.max(0.002, parseNumAttr(shapeEl.getAttribute('length'), 0.1))
      }
    }
    if (sTag === 'sphere') {
      return { kind: 'sphere', radius: Math.max(0.002, parseNumAttr(shapeEl.getAttribute('radius'), 0.03)) }
    }
    if (sTag === 'mesh') {
      const filename = shapeEl.getAttribute('filename')?.trim() ?? ''
      if (filename.length > 0) {
        return { kind: 'mesh', filename, scale: parseVec3Attr(shapeEl.getAttribute('scale'), [1, 1, 1]) }
      }
    }
  }
  return null
}

/**
 * Pure-TS ROS URDF XML parser using native DOMParser.
 */
export function parseUrdfXml(xmlText: string): ParsedUrdfRobot {
  const doc = new DOMParser().parseFromString(xmlText, 'application/xml')
  const parseError = doc.querySelector('parsererror')
  if (parseError) {
    throw new Error(`URDF XML parse error: ${parseError.textContent?.trim() ?? 'invalid XML'}`)
  }

  const robotEl = doc.querySelector('robot')
  if (!robotEl) throw new Error('URDF XML missing <robot> root element')

  const robotName = robotEl.getAttribute('name')?.trim() || 'urdf_robot'
  const globalMaterials = new Map<string, [number, number, number, number]>()

  for (const child of Array.from(robotEl.children)) {
    if (child.tagName.toLowerCase() === 'material') {
      const matName = child.getAttribute('name')?.trim()
      const colorEl = child.querySelector('color')
      if (matName && colorEl) {
        globalMaterials.set(matName, parseRgbaAttr(colorEl.getAttribute('rgba'), [0.36, 0.44, 0.52, 1]))
      }
    }
  }

  const links = new Map<string, UrdfLinkSpec>()
  const joints = new Map<string, UrdfJointSpec>()
  const childLinkNames = new Set<string>()

  for (const el of Array.from(robotEl.children)) {
    const tag = el.tagName.toLowerCase()
    if (tag === 'link') {
      const linkName = el.getAttribute('name')?.trim()
      if (!linkName) continue

      const visuals: UrdfVisualSpec[] = []
      for (const vEl of Array.from(el.children)) {
        if (vEl.tagName.toLowerCase() !== 'visual') continue
        const geomEl = findChildTag(vEl, 'geometry')
        const geometry = geomEl ? parseVisualGeometry(geomEl) : null
        if (!geometry) continue

        const matEl = findChildTag(vEl, 'material')
        const matName = matEl?.getAttribute('name')?.trim() || undefined
        const colorEl = matEl?.querySelector('color')
        let colorRgba: [number, number, number, number] = [0.34, 0.42, 0.5, 1.0]
        if (colorEl) {
          colorRgba = parseRgbaAttr(colorEl.getAttribute('rgba'), colorRgba)
          if (matName && !globalMaterials.has(matName)) globalMaterials.set(matName, colorRgba)
        } else if (matName && globalMaterials.has(matName)) {
          colorRgba = [...(globalMaterials.get(matName) ?? colorRgba)]
        }

        visuals.push({ origin: parseOriginElement(vEl), geometry, colorRgba, materialName: matName })
      }
      links.set(linkName, { name: linkName, visuals })
    } else if (tag === 'joint') {
      const jointName = el.getAttribute('name')?.trim()
      if (!jointName) continue
      const parent = findChildTag(el, 'parent')?.getAttribute('link')?.trim()
      const child = findChildTag(el, 'child')?.getAttribute('link')?.trim()
      if (!parent || !child) continue

      const axisEl = findChildTag(el, 'axis')
      const limitEl = findChildTag(el, 'limit')
      const limit: UrdfJointSpec['limit'] = limitEl
        ? {
            lower: parseNumAttr(limitEl.getAttribute('lower'), -Math.PI),
            upper: parseNumAttr(limitEl.getAttribute('upper'), Math.PI),
            effort: parseNumAttr(limitEl.getAttribute('effort'), 10),
            velocity: parseNumAttr(limitEl.getAttribute('velocity'), 3.14)
          }
        : undefined

      childLinkNames.add(child)
      joints.set(jointName, {
        name: jointName,
        type: parseJointType(el.getAttribute('type')),
        parent,
        child,
        origin: parseOriginElement(el),
        axis: parseVec3Attr(axisEl?.getAttribute('xyz') ?? null, [0, 0, 1]),
        limit
      })
    }
  }

  let rootLinkName: string | null = null
  for (const linkName of links.keys()) {
    if (!childLinkNames.has(linkName)) {
      rootLinkName = linkName
      break
    }
  }
  if (!rootLinkName) rootLinkName = links.keys().next().value ?? null

  const preferredEe = ['ee_link', 'tcp_link', 'tool0', 'gripper_tip', 'end_effector', 'gimbal_head_link']
  let endEffectorLinkName: string | null = preferredEe.find((cand) => links.has(cand)) ?? null

  if (!endEffectorLinkName && rootLinkName) {
    const childrenByParent = new Map<string, string[]>()
    for (const j of joints.values()) {
      const arr = childrenByParent.get(j.parent) ?? []
      arr.push(j.child)
      childrenByParent.set(j.parent, arr)
    }
    let bestDepth = -1
    const dfs = (name: string, depth: number, seen: Set<string>): void => {
      if (seen.has(name)) return
      seen.add(name)
      const kids = childrenByParent.get(name) ?? []
      if (kids.length === 0 && depth > bestDepth) {
        bestDepth = depth
        endEffectorLinkName = name
      }
      for (const k of kids) dfs(k, depth + 1, seen)
    }
    dfs(rootLinkName, 0, new Set())
  }

  return { name: robotName, links, joints, rootLinkName, endEffectorLinkName }
}

// ==================== ROS Origin -> Three.js Kinematic Tree ====================

const EFFORT_COOL = new THREE.Color('#5a7288')
const EFFORT_WARM = new THREE.Color('#c8a45d')
const EFFORT_HIGH = new THREE.Color('#c96859')

function rosRpyToThreeQuat(rpy: [number, number, number], out = new THREE.Quaternion()): THREE.Quaternion {
  const qRos = new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX'))
  return rosToThreeQuat(qRos.x, qRos.y, qRos.z, qRos.w, out)
}

function applyRosOrigin(obj: THREE.Object3D, origin: UrdfOriginSpec): void {
  rosToThreePos(origin.xyz[0], origin.xyz[1], origin.xyz[2], obj.position)
  rosRpyToThreeQuat(origin.rpy, obj.quaternion)
}

function createCollarQuaternion(axisThree: THREE.Vector3): THREE.Quaternion {
  const up = new THREE.Vector3(0, 1, 0)
  const q = new THREE.Quaternion()
  return up.dot(axisThree) < -0.9999
    ? q.setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI)
    : q.setFromUnitVectors(up, axisThree)
}

/**
 * Builds a Three.js kinematic scene graph in Three.js Y-up space from a ParsedUrdfRobot.
 */
export function buildUrdfThreeTree(
  parsed: ParsedUrdfRobot,
  options?: BuildUrdfTreeOptions
): BuiltUrdfThreeTree {
  const root = new THREE.Group()
  root.name = `urdf-robot:${parsed.name}`

  let disposed = false
  const ownedGeos: THREE.BufferGeometry[] = []
  const ownedMats: THREE.Material[] = []
  const linkGroups = new Map<string, THREE.Group>()
  const linkEffortMats = new Map<string, THREE.MeshStandardMaterial[]>()
  const jointHandles = new Map<string, UrdfJointHandle>()

  const trackGeo = <T extends THREE.BufferGeometry>(g: T): T => {
    ownedGeos.push(g)
    return g
  }
  const trackMat = <T extends THREE.Material>(m: T): T => {
    ownedMats.push(m)
    return m
  }

  const placeholderGeo = trackGeo(new THREE.BoxGeometry(0.064, 0.064, 0.064))
  const fallbackMeshGeo = trackGeo(new THREE.BoxGeometry(0.072, 0.072, 0.072))

  // 1. Construct Three.js Group for every link and its visuals
  for (const [linkName, linkSpec] of parsed.links.entries()) {
    const linkGroup = new THREE.Group()
    linkGroup.name = `link:${linkName}`
    const matsForLink: THREE.MeshStandardMaterial[] = []

    for (const vis of linkSpec.visuals) {
      const mat = trackMat(createUrdfVisualMaterial(vis.colorRgba))
      matsForLink.push(mat)

      if (vis.geometry.kind === 'mesh') {
        const visualAnchor = new THREE.Group()
        visualAnchor.name = `visual-mesh:${vis.geometry.filename}`
        applyRosOrigin(visualAnchor, vis.origin)
        linkGroup.add(visualAnchor)
        attachUrdfMeshVisual({
          visualAnchor,
          filename: vis.geometry.filename,
          scale: vis.geometry.scale,
          colorRgba: vis.colorRgba,
          material: mat,
          placeholderGeo,
          fallbackMeshGeo,
          trackMat,
          isDisposed: () => disposed,
          onAssetLoaded: options?.onAssetLoaded
        })
        continue
      }

      const geo =
        vis.geometry.kind === 'box'
          ? trackGeo(new THREE.BoxGeometry(vis.geometry.size[0], vis.geometry.size[2], vis.geometry.size[1]))
          : vis.geometry.kind === 'cylinder'
            ? trackGeo(new THREE.CylinderGeometry(vis.geometry.radius, vis.geometry.radius, vis.geometry.length, 20))
            : trackGeo(new THREE.SphereGeometry(vis.geometry.radius, 16, 12))

      const mesh = new THREE.Mesh(geo, mat)
      applyRosOrigin(mesh, vis.origin)
      linkGroup.add(mesh)
    }

    linkGroups.set(linkName, linkGroup)
    linkEffortMats.set(linkName, matsForLink)
  }

  const collarGeo = trackGeo(new THREE.CylinderGeometry(0.036, 0.036, 0.042, 18))
  const prismaticRailGeo = trackGeo(new THREE.BoxGeometry(0.056, 0.036, 0.056))

  // 2. Wire parent -> jointOriginGroup -> jointPivotGroup -> childLinkGroup
  for (const [jointName, jSpec] of parsed.joints.entries()) {
    const parentGroup = linkGroups.get(jSpec.parent)
    const childGroup = linkGroups.get(jSpec.child)
    if (!parentGroup || !childGroup) continue

    const originGroup = new THREE.Group()
    originGroup.name = `joint-origin:${jointName}`
    applyRosOrigin(originGroup, jSpec.origin)

    const pivotGroup = new THREE.Group()
    pivotGroup.name = `joint-pivot:${jointName}`
    originGroup.add(pivotGroup)
    pivotGroup.add(childGroup)
    parentGroup.add(originGroup)

    const axisThree = rosToThreePos(jSpec.axis[0], jSpec.axis[1], jSpec.axis[2]).normalize()
    if (axisThree.lengthSq() < 1e-8) axisThree.set(0, 1, 0)

    let collarMat: THREE.MeshStandardMaterial | null = null
    if (jSpec.type !== 'fixed') {
      collarMat = trackMat(
        new THREE.MeshStandardMaterial({
          color: EFFORT_COOL.clone(),
          emissive: new THREE.Color('#141c24'),
          emissiveIntensity: 0.15,
          roughness: 0.36,
          metalness: 0.45
        })
      )
      const collarMesh = new THREE.Mesh(
        jSpec.type === 'prismatic' ? prismaticRailGeo : collarGeo,
        collarMat
      )
      collarMesh.quaternion.copy(createCollarQuaternion(axisThree))
      pivotGroup.add(collarMesh)
    }

    const childMats = linkEffortMats.get(jSpec.child) ?? []
    const lower = jSpec.limit?.lower ?? (jSpec.type === 'prismatic' ? -0.5 : -Math.PI)
    const upper = jSpec.limit?.upper ?? (jSpec.type === 'prismatic' ? 1.0 : Math.PI)
    let currentPos = 0
    const scratchColor = new THREE.Color()

    jointHandles.set(jointName, {
      name: jointName,
      type: jSpec.type,
      lower,
      upper,
      axisThree,
      pivot: pivotGroup,
      setPosition(val: number): void {
        if (!Number.isFinite(val) || jSpec.type === 'fixed') return
        if (jSpec.type === 'revolute') {
          currentPos = Math.max(lower, Math.min(upper, val))
          pivotGroup.quaternion.setFromAxisAngle(axisThree, currentPos)
        } else if (jSpec.type === 'continuous') {
          currentPos = val
          pivotGroup.quaternion.setFromAxisAngle(axisThree, currentPos)
        } else if (jSpec.type === 'prismatic') {
          currentPos = Math.max(lower, Math.min(upper, val))
          pivotGroup.position.copy(axisThree).multiplyScalar(currentPos)
        }
      },
      getPosition: () => currentPos,
      setEffortHighlight(effortNorm: number): void {
        if (!collarMat) return
        const t = Math.max(0, Math.min(1, Number.isFinite(effortNorm) ? effortNorm : 0))
        if (t <= 0.55) {
          scratchColor.copy(EFFORT_COOL).lerp(EFFORT_WARM, t / 0.55)
        } else {
          scratchColor.copy(EFFORT_WARM).lerp(EFFORT_HIGH, (t - 0.55) / 0.45)
        }
        collarMat.color.copy(scratchColor)
        collarMat.emissive.copy(scratchColor)
        collarMat.emissiveIntensity = 0.08 + t * 0.36
        for (const m of childMats) {
          m.emissive.copy(scratchColor)
          m.emissiveIntensity = t > 0.2 ? (t - 0.2) * 0.24 : 0
        }
      }
    })
  }

  if (parsed.rootLinkName) {
    const rootLink = linkGroups.get(parsed.rootLinkName)
    if (rootLink) root.add(rootLink)
  }

  return {
    name: parsed.name,
    root,
    links: linkGroups,
    joints: jointHandles,
    endEffectorLink: parsed.endEffectorLinkName ? linkGroups.get(parsed.endEffectorLinkName) : undefined,
    dispose(): void {
      disposed = true
      for (const g of ownedGeos) g.dispose()
      for (const m of ownedMats) m.dispose()
      ownedGeos.length = 0
      ownedMats.length = 0
    }
  }
}
