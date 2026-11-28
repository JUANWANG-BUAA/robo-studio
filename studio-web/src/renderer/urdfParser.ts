import * as THREE from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js'
import { ColladaLoader } from 'three/examples/jsm/loaders/ColladaLoader.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import { rosToThreePos, rosToThreeQuat } from './coords'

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
  limit?: {
    lower: number
    upper: number
    effort?: number
    velocity?: number
  }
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

// ==================== XML Helpers ====================

function parseVec3Attr(raw: string | null, fallback: [number, number, number]): [number, number, number] {
  if (!raw) return [...fallback]
  const parts = raw
    .trim()
    .split(/\s+/)
    .map((v) => Number.parseFloat(v))
  if (parts.length < 3 || parts.slice(0, 3).some((n) => !Number.isFinite(n))) {
    return [...fallback]
  }
  return [parts[0], parts[1], parts[2]]
}

function parseRgbaAttr(
  raw: string | null,
  fallback: [number, number, number, number]
): [number, number, number, number] {
  if (!raw) return [...fallback]
  const parts = raw
    .trim()
    .split(/\s+/)
    .map((v) => Number.parseFloat(v))
  if (parts.length < 3 || parts.slice(0, 3).some((n) => !Number.isFinite(n))) {
    return [...fallback]
  }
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

function parseOriginElement(parentEl: Element): UrdfOriginSpec {
  const originEl = Array.from(parentEl.children).find((c) => c.tagName.toLowerCase() === 'origin')
  if (!originEl) {
    return { xyz: [0, 0, 0], rpy: [0, 0, 0] }
  }
  return {
    xyz: parseVec3Attr(originEl.getAttribute('xyz'), [0, 0, 0]),
    rpy: parseVec3Attr(originEl.getAttribute('rpy'), [0, 0, 0])
  }
}

function parseJointType(raw: string | null): UrdfJointType {
  const lower = (raw ?? 'fixed').trim().toLowerCase()
  if (lower === 'revolute' || lower === 'continuous' || lower === 'prismatic') {
    return lower
  }
  return 'fixed'
}

/**
 * Pure-TS ROS URDF XML parser using native DOMParser.
 */
export function parseUrdfXml(xmlText: string): ParsedUrdfRobot {
  const parser = new DOMParser()
  const doc = parser.parseFromString(xmlText, 'application/xml')
  const parseError = doc.querySelector('parsererror')
  if (parseError) {
    throw new Error(`URDF XML parse error: ${parseError.textContent?.trim() ?? 'invalid XML'}`)
  }

  const robotEl = doc.querySelector('robot')
  if (!robotEl) {
    throw new Error('URDF XML missing <robot> root element')
  }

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
  const parentLinkNames = new Set<string>()

  for (const el of Array.from(robotEl.children)) {
    const tag = el.tagName.toLowerCase()

    if (tag === 'link') {
      const linkName = el.getAttribute('name')?.trim()
      if (!linkName) continue

      const visuals: UrdfVisualSpec[] = []
      for (const vEl of Array.from(el.children)) {
        if (vEl.tagName.toLowerCase() !== 'visual') continue
        const geomEl = Array.from(vEl.children).find((c) => c.tagName.toLowerCase() === 'geometry')
        if (!geomEl) continue

        let geometry: UrdfGeometrySpec | null = null
        for (const shapeEl of Array.from(geomEl.children)) {
          const sTag = shapeEl.tagName.toLowerCase()
          if (sTag === 'box') {
            geometry = {
              kind: 'box',
              size: parseVec3Attr(shapeEl.getAttribute('size'), [0.06, 0.06, 0.06])
            }
            break
          }
          if (sTag === 'cylinder') {
            geometry = {
              kind: 'cylinder',
              radius: Math.max(0.002, parseNumAttr(shapeEl.getAttribute('radius'), 0.03)),
              length: Math.max(0.002, parseNumAttr(shapeEl.getAttribute('length'), 0.1))
            }
            break
          }
          if (sTag === 'sphere') {
            geometry = {
              kind: 'sphere',
              radius: Math.max(0.002, parseNumAttr(shapeEl.getAttribute('radius'), 0.03))
            }
            break
          }
          if (sTag === 'mesh') {
            const filename = shapeEl.getAttribute('filename')?.trim() ?? ''
            if (filename.length > 0) {
              geometry = {
                kind: 'mesh',
                filename,
                scale: parseVec3Attr(shapeEl.getAttribute('scale'), [1, 1, 1])
              }
              break
            }
          }
        }
        if (!geometry) continue

        const matEl = Array.from(vEl.children).find((c) => c.tagName.toLowerCase() === 'material')
        const matName = matEl?.getAttribute('name')?.trim() || undefined
        const colorEl = matEl?.querySelector('color')
        let colorRgba: [number, number, number, number] = [0.34, 0.42, 0.5, 1.0]
        if (colorEl) {
          colorRgba = parseRgbaAttr(colorEl.getAttribute('rgba'), colorRgba)
          if (matName && !globalMaterials.has(matName)) {
            globalMaterials.set(matName, colorRgba)
          }
        } else if (matName && globalMaterials.has(matName)) {
          colorRgba = [...(globalMaterials.get(matName) ?? colorRgba)]
        }

        visuals.push({
          origin: parseOriginElement(vEl),
          geometry,
          colorRgba,
          materialName: matName
        })
      }

      links.set(linkName, { name: linkName, visuals })
    } else if (tag === 'joint') {
      const jointName = el.getAttribute('name')?.trim()
      if (!jointName) continue

      const parentEl = Array.from(el.children).find((c) => c.tagName.toLowerCase() === 'parent')
      const childEl = Array.from(el.children).find((c) => c.tagName.toLowerCase() === 'child')
      const parent = parentEl?.getAttribute('link')?.trim()
      const child = childEl?.getAttribute('link')?.trim()
      if (!parent || !child) continue

      const axisEl = Array.from(el.children).find((c) => c.tagName.toLowerCase() === 'axis')
      const limitEl = Array.from(el.children).find((c) => c.tagName.toLowerCase() === 'limit')

      const type = parseJointType(el.getAttribute('type'))
      const axis = parseVec3Attr(axisEl?.getAttribute('xyz') ?? null, [0, 0, 1])

      let limit: UrdfJointSpec['limit']
      if (limitEl) {
        limit = {
          lower: parseNumAttr(limitEl.getAttribute('lower'), -Math.PI),
          upper: parseNumAttr(limitEl.getAttribute('upper'), Math.PI),
          effort: parseNumAttr(limitEl.getAttribute('effort'), 10),
          velocity: parseNumAttr(limitEl.getAttribute('velocity'), 3.14)
        }
      }

      parentLinkNames.add(parent)
      childLinkNames.add(child)

      joints.set(jointName, {
        name: jointName,
        type,
        parent,
        child,
        origin: parseOriginElement(el),
        axis,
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
  if (!rootLinkName) {
    rootLinkName = links.keys().next().value ?? null
  }

  // Pick explicit end-effector link name or deepest leaf link in kinematic tree
  let endEffectorLinkName: string | null = null
  const preferredEe = ['ee_link', 'tcp_link', 'tool0', 'gripper_tip', 'end_effector', 'gimbal_head_link']
  for (const cand of preferredEe) {
    if (links.has(cand)) {
      endEffectorLinkName = cand
      break
    }
  }
  if (!endEffectorLinkName) {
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
    if (rootLinkName) {
      dfs(rootLinkName, 0, new Set())
    }
  }

  return {
    name: robotName,
    links,
    joints,
    rootLinkName,
    endEffectorLinkName
  }
}

// ==================== ROS Origin -> Three.js Transform ====================

const EFFORT_COOL = new THREE.Color('#5a7288') // cool slate
const EFFORT_WARM = new THREE.Color('#c8a45d') // warm amber
const EFFORT_HIGH = new THREE.Color('#c96859') // warm coral/terracotta

function rosRpyToThreeQuat(rpy: [number, number, number], out = new THREE.Quaternion()): THREE.Quaternion {
  // URDF RPY is extrinsic XYZ = intrinsic ZYX: Rz(yaw) * Ry(pitch) * Rx(roll)
  const eulerRos = new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX')
  const qRos = new THREE.Quaternion().setFromEuler(eulerRos)
  return rosToThreeQuat(qRos.x, qRos.y, qRos.z, qRos.w, out)
}

function applyRosOrigin(obj: THREE.Object3D, origin: UrdfOriginSpec): void {
  rosToThreePos(origin.xyz[0], origin.xyz[1], origin.xyz[2], obj.position)
  rosRpyToThreeQuat(origin.rpy, obj.quaternion)
}

function createCollarQuaternion(axisThree: THREE.Vector3): THREE.Quaternion {
  const up = new THREE.Vector3(0, 1, 0)
  const q = new THREE.Quaternion()
  const dot = up.dot(axisThree)
  if (dot < -0.9999) {
    q.setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI)
  } else {
    q.setFromUnitVectors(up, axisThree)
  }
  return q
}

// ==================== URDF Mesh URI Resolver & Cached Async Loader ====================

export interface BuildUrdfTreeOptions {
  onAssetLoaded?: () => void
}

interface CachedMeshTemplate {
  kind: 'stl' | 'obj' | 'dae' | 'gltf'
  geometry?: THREE.BufferGeometry
  object?: THREE.Object3D
}

const meshTemplateCache = new Map<string, Promise<CachedMeshTemplate>>()

const stlLoader = new STLLoader()
const objLoader = new OBJLoader()
const colladaLoader = new ColladaLoader()
const gltfLoader = new GLTFLoader()

/**
 * Resolves ROS URDF mesh URIs into fetchable HTTP paths:
 * - `package://<rest>` -> `/api/urdf/assets/<rest>`
 * - `http://` / `https://` / `/api/...` -> pass through
 * - relative `meshes/foo.stl` -> `/api/urdf/assets/robostudio_models/meshes/foo.stl`
 */
export function resolveUrdfMeshUri(uri: string): string {
  const trimmed = uri.trim()
  if (!trimmed) return ''
  if (trimmed.startsWith('package://')) {
    const rest = trimmed.slice('package://'.length).replace(/^\/+/, '')
    return `/api/urdf/assets/${rest}`
  }
  if (
    trimmed.startsWith('http://') ||
    trimmed.startsWith('https://') ||
    trimmed.startsWith('/api/') ||
    trimmed.startsWith('/')
  ) {
    return trimmed
  }
  const rel = trimmed.replace(/^\.\//, '').replace(/^\/+/, '')
  return `/api/urdf/assets/robostudio_models/${rel}`
}

function detectMeshExtension(url: string): 'stl' | 'obj' | 'dae' | 'gltf' {
  const clean = url.split('?')[0].split('#')[0].toLowerCase()
  if (clean.endsWith('.obj')) return 'obj'
  if (clean.endsWith('.dae')) return 'dae'
  if (clean.endsWith('.glb') || clean.endsWith('.gltf')) return 'gltf'
  return 'stl'
}

function ensureNormalsRecursive(root: THREE.Object3D): void {
  root.traverse((obj) => {
    if (obj instanceof THREE.Mesh && obj.geometry instanceof THREE.BufferGeometry) {
      if (!obj.geometry.getAttribute('normal')) {
        obj.geometry.computeVertexNormals()
      }
    }
  })
}

function loadCachedMeshTemplate(url: string): Promise<CachedMeshTemplate> {
  const existing = meshTemplateCache.get(url)
  if (existing) return existing

  const ext = detectMeshExtension(url)
  const pending = (async (): Promise<CachedMeshTemplate> => {
    if (ext === 'stl') {
      const geo = await stlLoader.loadAsync(url)
      if (!geo.getAttribute('normal')) {
        geo.computeVertexNormals()
      }
      geo.computeBoundingSphere()
      return { kind: 'stl', geometry: geo }
    }
    if (ext === 'obj') {
      const obj = await objLoader.loadAsync(url)
      ensureNormalsRecursive(obj)
      return { kind: 'obj', object: obj }
    }
    if (ext === 'dae') {
      const collada = await colladaLoader.loadAsync(url)
      if (!collada || !collada.scene) {
        throw new Error(`ColladaLoader returned empty scene for ${url}`)
      }
      ensureNormalsRecursive(collada.scene)
      return { kind: 'dae', object: collada.scene }
    }
    const gltf = await gltfLoader.loadAsync(url)
    ensureNormalsRecursive(gltf.scene)
    return { kind: 'gltf', object: gltf.scene }
  })().catch((err) => {
    // Evict failed entries so later retries (e.g. after upload or backend restart) can succeed
    meshTemplateCache.delete(url)
    throw err
  })

  meshTemplateCache.set(url, pending)
  return pending
}

function instantiateMeshFromTemplate(
  tpl: CachedMeshTemplate,
  mat: THREE.MeshStandardMaterial,
  rosScale: [number, number, number]
): THREE.Object3D {
  const holder = new THREE.Group()
  holder.name = `urdf-mesh:${tpl.kind}`

  if (tpl.kind === 'stl' && tpl.geometry) {
    const mesh = new THREE.Mesh(tpl.geometry, mat)
    // ROS Z-up STL -> Three.js Y-up: Rx(-PI/2) maps (x, y, z) -> (x, z, -y)
    mesh.rotation.x = -Math.PI / 2
    mesh.scale.set(rosScale[0], rosScale[1], rosScale[2])
    holder.add(mesh)
    return holder
  }

  if (tpl.object) {
    const cloned = tpl.object.clone(true)
    cloned.traverse((child) => {
      if (child instanceof THREE.Mesh) {
        const existingMat = child.material
        const hasTexture =
          existingMat instanceof THREE.MeshStandardMaterial && Boolean(existingMat.map)
        if (!hasTexture) {
          child.material = mat
        }
      }
    })
    if (tpl.kind === 'obj') {
      cloned.rotation.x = -Math.PI / 2
      cloned.scale.set(rosScale[0], rosScale[1], rosScale[2])
    } else {
      // ColladaLoader auto-handles Z_UP and glTF 2.0 is natively Y-up
      cloned.scale.set(rosScale[0], rosScale[2], rosScale[1])
    }
    holder.add(cloned)
    return holder
  }

  return holder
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
      const [r, g, b, a] = vis.colorRgba
      const mat = trackMat(
        new THREE.MeshStandardMaterial({
          color: new THREE.Color(r, g, b),
          roughness: 0.44,
          metalness: 0.30,
          transparent: a < 0.99,
          opacity: a
        })
      )
      matsForLink.push(mat)

      if (vis.geometry.kind === 'mesh') {
        const visualAnchor = new THREE.Group()
        visualAnchor.name = `visual-mesh:${vis.geometry.filename}`
        applyRosOrigin(visualAnchor, vis.origin)

        // Subtle translucent wireframe placeholder while STL/OBJ/DAE/GLB is fetching
        const phMat = trackMat(
          new THREE.MeshStandardMaterial({
            color: new THREE.Color(r, g, b),
            wireframe: true,
            transparent: true,
            opacity: 0.42,
            roughness: 0.6,
            metalness: 0.1
          })
        )
        const placeholderMesh = new THREE.Mesh(placeholderGeo, phMat)
        visualAnchor.add(placeholderMesh)
        linkGroup.add(visualAnchor)

        const resolvedUrl = resolveUrdfMeshUri(vis.geometry.filename)
        const meshScale = vis.geometry.scale
        const filenameForLog = vis.geometry.filename

        void loadCachedMeshTemplate(resolvedUrl)
          .then((tpl) => {
            if (disposed) return
            visualAnchor.remove(placeholderMesh)
            const realObj = instantiateMeshFromTemplate(tpl, mat, meshScale)
            visualAnchor.add(realObj)
            options?.onAssetLoaded?.()
          })
          .catch((err) => {
            if (disposed) return
            console.warn(
              `[UrdfParser] Mesh load failed for "${filenameForLog}" (${resolvedUrl}), using fallback primitive:`,
              err
            )
            visualAnchor.remove(placeholderMesh)
            const fallbackMesh = new THREE.Mesh(fallbackMeshGeo, mat)
            fallbackMesh.scale.set(
              Math.max(0.25, Math.abs(meshScale[0])),
              Math.max(0.25, Math.abs(meshScale[2])),
              Math.max(0.25, Math.abs(meshScale[1]))
            )
            visualAnchor.add(fallbackMesh)
            options?.onAssetLoaded?.()
          })
        continue
      }

      let geo: THREE.BufferGeometry
      if (vis.geometry.kind === 'box') {
        const [sx, sy, sz] = vis.geometry.size
        // ROS [X, Y, Z] -> Three [X, Z, Y]
        geo = trackGeo(new THREE.BoxGeometry(sx, sz, sy))
      } else if (vis.geometry.kind === 'cylinder') {
        // ROS cylinder axis (+Z) maps directly to Three.js CylinderGeometry axis (+Y)
        geo = trackGeo(new THREE.CylinderGeometry(vis.geometry.radius, vis.geometry.radius, vis.geometry.length, 20))
      } else {
        geo = trackGeo(new THREE.SphereGeometry(vis.geometry.radius, 16, 12))
      }

      const mesh = new THREE.Mesh(geo, mat)
      applyRosOrigin(mesh, vis.origin)
      linkGroup.add(mesh)
    }

    linkGroups.set(linkName, linkGroup)
    linkEffortMats.set(linkName, matsForLink)
  }

  // Shared collar geometry for articulated joint effort visualization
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
    if (axisThree.lengthSq() < 1e-8) {
      axisThree.set(0, 1, 0)
    }

    // Articulated joints get an effort-responsive joint collar indicator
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

    const handle: UrdfJointHandle = {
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
      getPosition(): number {
        return currentPos
      },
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

        // Subtle editorial torque tint on attached child link STL/mesh materials
        for (const m of childMats) {
          m.emissive.copy(scratchColor)
          m.emissiveIntensity = t > 0.2 ? (t - 0.2) * 0.24 : 0
        }
      }
    }

    jointHandles.set(jointName, handle)
  }

  // Attach root link to top-level robot group
  if (parsed.rootLinkName) {
    const rootLink = linkGroups.get(parsed.rootLinkName)
    if (rootLink) {
      root.add(rootLink)
    }
  }

  const endEffectorLink = parsed.endEffectorLinkName
    ? linkGroups.get(parsed.endEffectorLinkName)
    : undefined

  return {
    name: parsed.name,
    root,
    links: linkGroups,
    joints: jointHandles,
    endEffectorLink,
    dispose(): void {
      disposed = true
      for (const g of ownedGeos) g.dispose()
      for (const m of ownedMats) m.dispose()
      ownedGeos.length = 0
      ownedMats.length = 0
    }
  }
}

// ==================== Built-in URDF Presets ====================

/**
 * Built-in 6-DoF SO-101 Robotic Arm + Parallel Dual-Finger Gripper URDF (ROS Z-up).
 * Joints: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper.
 */
export const BUILTIN_URDF_SO101 = `<?xml version="1.0"?>
<robot name="so101_arm">
  <material name="slate_dark">
    <color rgba="0.18 0.23 0.28 1.0"/>
  </material>
  <material name="slate_body">
    <color rgba="0.28 0.35 0.42 1.0"/>
  </material>
  <material name="mineral_alloy">
    <color rgba="0.54 0.62 0.70 1.0"/>
  </material>
  <material name="amber_accent">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>
  <material name="sage_tip">
    <color rgba="0.49 0.66 0.51 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.025" rpy="0 0 0"/>
      <geometry><cylinder radius="0.095" length="0.05"/></geometry>
      <material name="slate_dark"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.068" rpy="0 0 0"/>
      <geometry><cylinder radius="0.072" length="0.042"/></geometry>
      <material name="slate_body"/>
    </visual>
  </link>

  <joint name="shoulder_pan" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0.095" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.4" upper="2.4" effort="12" velocity="3.0"/>
  </joint>

  <link name="shoulder_link">
    <visual>
      <origin xyz="0 0 0.042" rpy="0 0 0"/>
      <geometry><box size="0.088 0.082 0.084"/></geometry>
      <material name="slate_body"/>
    </visual>
    <visual>
      <origin xyz="0.032 0 0.072" rpy="0 0 0"/>
      <geometry><box size="0.048 0.096 0.052"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="shoulder_lift" type="revolute">
    <parent link="shoulder_link"/>
    <child link="upper_arm_link"/>
    <origin xyz="0.03 0 0.092" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.9" upper="1.9" effort="12" velocity="2.8"/>
  </joint>

  <link name="upper_arm_link">
    <visual>
      <origin xyz="0 0 0.14" rpy="0 0 0"/>
      <geometry><box size="0.054 0.062 0.28"/></geometry>
      <material name="mineral_alloy"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.14" rpy="0 0 0"/>
      <geometry><box size="0.062 0.026 0.22"/></geometry>
      <material name="slate_dark"/>
    </visual>
  </link>

  <joint name="elbow_flex" type="revolute">
    <parent link="upper_arm_link"/>
    <child link="lower_arm_link"/>
    <origin xyz="0 0 0.28" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="2.2" effort="10" velocity="3.0"/>
  </joint>

  <link name="lower_arm_link">
    <visual>
      <origin xyz="0.115 0 0" rpy="0 1.570796 0"/>
      <geometry><cylinder radius="0.028" length="0.23"/></geometry>
      <material name="slate_body"/>
    </visual>
    <visual>
      <origin xyz="0.115 0 0.024" rpy="0 0 0"/>
      <geometry><box size="0.18 0.036 0.016"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="wrist_flex" type="revolute">
    <parent link="lower_arm_link"/>
    <child link="wrist_link"/>
    <origin xyz="0.235 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.85" upper="1.85" effort="6" velocity="3.5"/>
  </joint>

  <link name="wrist_link">
    <visual>
      <origin xyz="0.045 0 0" rpy="0 0 0"/>
      <geometry><box size="0.088 0.056 0.052"/></geometry>
      <material name="mineral_alloy"/>
    </visual>
  </link>

  <joint name="wrist_roll" type="revolute">
    <parent link="wrist_link"/>
    <child link="gripper_base_link"/>
    <origin xyz="0.092 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-2.8" upper="2.8" effort="5" velocity="4.0"/>
  </joint>

  <link name="gripper_base_link">
    <visual>
      <origin xyz="0.028 0 0" rpy="0 1.570796 0"/>
      <geometry><cylinder radius="0.032" length="0.056"/></geometry>
      <material name="slate_dark"/>
    </visual>
    <visual>
      <origin xyz="0.062 0 0" rpy="0 0 0"/>
      <geometry><box size="0.024 0.092 0.044"/></geometry>
      <material name="slate_body"/>
    </visual>
    <!-- Fixed opposing jaw finger -->
    <visual>
      <origin xyz="0.115 0.034 0" rpy="0 0 0"/>
      <geometry><box size="0.092 0.014 0.028"/></geometry>
      <material name="sage_tip"/>
    </visual>
  </link>

  <joint name="gripper" type="revolute">
    <parent link="gripper_base_link"/>
    <child link="jaw_link"/>
    <origin xyz="0.072 -0.028 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.2" upper="1.25" effort="4" velocity="4.0"/>
  </joint>

  <link name="jaw_link">
    <visual>
      <origin xyz="0.045 -0.008 0" rpy="0 0 0"/>
      <geometry><box size="0.092 0.014 0.028"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gripper_base_link"/>
    <child link="ee_link"/>
    <origin xyz="0.155 0 0" rpy="0 0 0"/>
  </joint>

  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.014"/></geometry>
      <material name="sage_tip"/>
    </visual>
  </link>
</robot>`

/**
 * Built-in SimpleCar Articulated Mobile Data Collection Robot URDF (ROS Z-up).
 * Chassis + 4 continuous wheels + prismatic lift column + 3-axis gimbal head.
 */
export const BUILTIN_URDF_SIMPLECAR = `<?xml version="1.0"?>
<robot name="simplecar_mobile">
  <material name="chassis_slate">
    <color rgba="0.20 0.25 0.31 1.0"/>
  </material>
  <material name="deck_steel">
    <color rgba="0.30 0.37 0.44 1.0"/>
  </material>
  <material name="tire_charcoal">
    <color rgba="0.12 0.15 0.18 1.0"/>
  </material>
  <material name="column_alloy">
    <color rgba="0.48 0.56 0.64 1.0"/>
  </material>
  <material name="lidar_blue">
    <color rgba="0.31 0.43 0.58 1.0"/>
  </material>
  <material name="amber_trim">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.22" rpy="0 0 0"/>
      <geometry><box size="0.86 0.56 0.20"/></geometry>
      <material name="chassis_slate"/>
    </visual>
    <visual>
      <origin xyz="-0.02 0 0.34" rpy="0 0 0"/>
      <geometry><box size="0.78 0.50 0.04"/></geometry>
      <material name="deck_steel"/>
    </visual>
    <visual>
      <origin xyz="0.43 0 0.27" rpy="0 0 0"/>
      <geometry><box size="0.04 0.36 0.05"/></geometry>
      <material name="amber_trim"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.54" rpy="0 0 0"/>
      <geometry><cylinder radius="0.056" length="0.38"/></geometry>
      <material name="column_alloy"/>
    </visual>
  </link>

  <joint name="wheel_fl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fl_link"/>
    <origin xyz="0.28 0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fl_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_fr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fr_link"/>
    <origin xyz="0.28 -0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fr_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rl_link"/>
    <origin xyz="-0.28 0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rl_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rr_link"/>
    <origin xyz="-0.28 -0.32 0.13" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rr_link">
    <visual>
      <origin xyz="0 0 0" rpy="1.570796 0 0"/>
      <geometry><cylinder radius="0.13" length="0.09"/></geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="lift_joint" type="prismatic">
    <parent link="base_link"/>
    <child link="lift_carriage_link"/>
    <origin xyz="0 0 0.74" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.30" upper="1.00" effort="80" velocity="0.35"/>
  </joint>

  <link name="lift_carriage_link">
    <visual>
      <origin xyz="0 0 -0.18" rpy="0 0 0"/>
      <geometry><cylinder radius="0.038" length="0.42"/></geometry>
      <material name="column_alloy"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <geometry><box size="0.28 0.28 0.04"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_yaw" type="revolute">
    <parent link="lift_carriage_link"/>
    <child link="gimbal_yaw_link"/>
    <origin xyz="0 0 0.09" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_yaw_link">
    <visual>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry><cylinder radius="0.055" length="0.07"/></geometry>
      <material name="chassis_slate"/>
    </visual>
  </link>

  <joint name="gimbal_pitch" type="revolute">
    <parent link="gimbal_yaw_link"/>
    <child link="gimbal_pitch_link"/>
    <origin xyz="0 0 0.085" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_pitch_link">
    <visual>
      <origin xyz="0 0 0.02" rpy="0 0 0"/>
      <geometry><box size="0.14 0.16 0.08"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_roll" type="revolute">
    <parent link="gimbal_pitch_link"/>
    <child link="gimbal_head_link"/>
    <origin xyz="0.02 0 0.06" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="6" velocity="2.0"/>
  </joint>
  <link name="gimbal_head_link">
    <visual>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <geometry><cylinder radius="0.062" length="0.08"/></geometry>
      <material name="lidar_blue"/>
    </visual>
    <visual>
      <origin xyz="0.09 0 0.01" rpy="0 0 0"/>
      <geometry><box size="0.05 0.13 0.045"/></geometry>
      <material name="amber_trim"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gimbal_head_link"/>
    <child link="ee_link"/>
    <origin xyz="0.12 0 0.05" rpy="0 0 0"/>
  </joint>
  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.015"/></geometry>
      <material name="amber_trim"/>
    </visual>
  </link>
</robot>`

/**
 * Built-in 6-DoF SO-101 Pro CAD-Mesh URDF Preset (STL meshes via package://robostudio_models/...).
 * Uses real sculpted STL assets served from /api/urdf/assets/robostudio_models/meshes/*.stl.
 */
export const BUILTIN_URDF_SO101_MESH = `<?xml version="1.0"?>
<robot name="so101_mesh">
  <material name="slate_dark">
    <color rgba="0.20 0.25 0.31 1.0"/>
  </material>
  <material name="slate_body">
    <color rgba="0.31 0.39 0.47 1.0"/>
  </material>
  <material name="mineral_alloy">
    <color rgba="0.56 0.64 0.72 1.0"/>
  </material>
  <material name="amber_accent">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>
  <material name="sage_tip">
    <color rgba="0.49 0.66 0.51 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_base.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_dark"/>
    </visual>
  </link>

  <joint name="shoulder_pan" type="revolute">
    <parent link="base_link"/>
    <child link="shoulder_link"/>
    <origin xyz="0 0 0.084" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.4" upper="2.4" effort="12" velocity="3.0"/>
  </joint>

  <link name="shoulder_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_shoulder.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_body"/>
    </visual>
  </link>

  <joint name="shoulder_lift" type="revolute">
    <parent link="shoulder_link"/>
    <child link="upper_arm_link"/>
    <origin xyz="0 0 0.104" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.9" upper="1.9" effort="12" velocity="2.8"/>
  </joint>

  <link name="upper_arm_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_upper_arm.stl" scale="1 1 1"/>
      </geometry>
      <material name="mineral_alloy"/>
    </visual>
  </link>

  <joint name="elbow_flex" type="revolute">
    <parent link="upper_arm_link"/>
    <child link="lower_arm_link"/>
    <origin xyz="0 0 0.240" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-2.2" upper="2.2" effort="10" velocity="3.0"/>
  </joint>

  <link name="lower_arm_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_forearm.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_body"/>
    </visual>
  </link>

  <joint name="wrist_flex" type="revolute">
    <parent link="lower_arm_link"/>
    <child link="wrist_link"/>
    <origin xyz="0 0 0.220" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.85" upper="1.85" effort="6" velocity="3.5"/>
  </joint>

  <link name="wrist_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_wrist.stl" scale="1 1 1"/>
      </geometry>
      <material name="mineral_alloy"/>
    </visual>
  </link>

  <joint name="wrist_roll" type="revolute">
    <parent link="wrist_link"/>
    <child link="gripper_base_link"/>
    <origin xyz="0 0 0.092" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.8" upper="2.8" effort="5" velocity="4.0"/>
  </joint>

  <link name="gripper_base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/so101_gripper.stl" scale="1 1 1"/>
      </geometry>
      <material name="slate_dark"/>
    </visual>
  </link>

  <joint name="gripper" type="revolute">
    <parent link="gripper_base_link"/>
    <child link="jaw_link"/>
    <origin xyz="0 -0.024 0.056" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.2" upper="1.25" effort="4" velocity="4.0"/>
  </joint>

  <link name="jaw_link">
    <visual>
      <origin xyz="0 0 0.036" rpy="0 0 0"/>
      <geometry><box size="0.016 0.012 0.068"/></geometry>
      <material name="amber_accent"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gripper_base_link"/>
    <child link="ee_link"/>
    <origin xyz="0 0 0.128" rpy="0 0 0"/>
  </joint>

  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.014"/></geometry>
      <material name="sage_tip"/>
    </visual>
  </link>
</robot>`

/**
 * Built-in SimpleCar CAD-Mesh URDF Preset (STL meshes via package://robostudio_models/...).
 * Uses chassis_hull.stl, wheel_assembly.stl (x4), and lidar_turret.stl.
 */
export const BUILTIN_URDF_SIMPLECAR_MESH = `<?xml version="1.0"?>
<robot name="simplecar_mesh">
  <material name="chassis_slate">
    <color rgba="0.22 0.28 0.35 1.0"/>
  </material>
  <material name="deck_steel">
    <color rgba="0.34 0.41 0.49 1.0"/>
  </material>
  <material name="tire_charcoal">
    <color rgba="0.14 0.17 0.21 1.0"/>
  </material>
  <material name="column_alloy">
    <color rgba="0.50 0.58 0.66 1.0"/>
  </material>
  <material name="lidar_blue">
    <color rgba="0.33 0.46 0.62 1.0"/>
  </material>
  <material name="amber_trim">
    <color rgba="0.78 0.64 0.36 1.0"/>
  </material>

  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/chassis_hull.stl" scale="1 1 1"/>
      </geometry>
      <material name="chassis_slate"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.54" rpy="0 0 0"/>
      <geometry><cylinder radius="0.052" length="0.36"/></geometry>
      <material name="column_alloy"/>
    </visual>
  </link>

  <joint name="wheel_fl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fl_link"/>
    <origin xyz="0.30 0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fl_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_fr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_fr_link"/>
    <origin xyz="0.30 -0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_fr_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rl" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rl_link"/>
    <origin xyz="-0.30 0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rl_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="wheel_rr" type="continuous">
    <parent link="base_link"/>
    <child link="wheel_rr_link"/>
    <origin xyz="-0.30 -0.32 0.155" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
  <link name="wheel_rr_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/wheel_assembly.stl" scale="1 1 1"/>
      </geometry>
      <material name="tire_charcoal"/>
    </visual>
  </link>

  <joint name="lift_joint" type="prismatic">
    <parent link="base_link"/>
    <child link="lift_carriage_link"/>
    <origin xyz="0 0 0.74" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.30" upper="1.00" effort="80" velocity="0.35"/>
  </joint>

  <link name="lift_carriage_link">
    <visual>
      <origin xyz="0 0 -0.18" rpy="0 0 0"/>
      <geometry><cylinder radius="0.038" length="0.42"/></geometry>
      <material name="column_alloy"/>
    </visual>
    <visual>
      <origin xyz="0 0 0.03" rpy="0 0 0"/>
      <geometry><box size="0.28 0.28 0.04"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_yaw" type="revolute">
    <parent link="lift_carriage_link"/>
    <child link="gimbal_yaw_link"/>
    <origin xyz="0 0 0.09" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_yaw_link">
    <visual>
      <origin xyz="0 0 0.035" rpy="0 0 0"/>
      <geometry><cylinder radius="0.055" length="0.07"/></geometry>
      <material name="chassis_slate"/>
    </visual>
  </link>

  <joint name="gimbal_pitch" type="revolute">
    <parent link="gimbal_yaw_link"/>
    <child link="gimbal_pitch_link"/>
    <origin xyz="0 0 0.085" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="8" velocity="2.0"/>
  </joint>
  <link name="gimbal_pitch_link">
    <visual>
      <origin xyz="0 0 0.02" rpy="0 0 0"/>
      <geometry><box size="0.14 0.16 0.08"/></geometry>
      <material name="deck_steel"/>
    </visual>
  </link>

  <joint name="gimbal_roll" type="revolute">
    <parent link="gimbal_pitch_link"/>
    <child link="gimbal_head_link"/>
    <origin xyz="0.02 0 0.06" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.5236" upper="0.5236" effort="6" velocity="2.0"/>
  </joint>
  <link name="gimbal_head_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://robostudio_models/meshes/lidar_turret.stl" scale="1 1 1"/>
      </geometry>
      <material name="lidar_blue"/>
    </visual>
  </link>

  <joint name="ee_fixed" type="fixed">
    <parent link="gimbal_head_link"/>
    <child link="ee_link"/>
    <origin xyz="0.12 0 0.05" rpy="0 0 0"/>
  </joint>
  <link name="ee_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry><sphere radius="0.015"/></geometry>
      <material name="amber_trim"/>
    </visual>
  </link>
</robot>`
