import * as THREE from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js'
import { ColladaLoader } from 'three/examples/jsm/loaders/ColladaLoader.js'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'

export interface CachedMeshTemplate {
  kind: 'stl' | 'obj' | 'dae' | 'gltf'
  geometry?: THREE.BufferGeometry
  object?: THREE.Object3D
}

export interface AttachMeshVisualParams {
  visualAnchor: THREE.Group
  filename: string
  scale: [number, number, number]
  colorRgba: [number, number, number, number]
  material: THREE.MeshStandardMaterial
  placeholderGeo: THREE.BufferGeometry
  fallbackMeshGeo: THREE.BufferGeometry
  trackMat: <T extends THREE.Material>(m: T) => T
  isDisposed: () => boolean
  onAssetLoaded?: () => void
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

export function loadCachedMeshTemplate(url: string): Promise<CachedMeshTemplate> {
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

export function instantiateMeshFromTemplate(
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

export function createUrdfVisualMaterial(
  colorRgba: [number, number, number, number]
): THREE.MeshStandardMaterial {
  const [r, g, b, a] = colorRgba
  return new THREE.MeshStandardMaterial({
    color: new THREE.Color(r, g, b),
    roughness: 0.44,
    metalness: 0.30,
    transparent: a < 0.99,
    opacity: a
  })
}

export function attachUrdfMeshVisual(params: AttachMeshVisualParams): void {
  const {
    visualAnchor,
    filename,
    scale,
    colorRgba,
    material,
    placeholderGeo,
    fallbackMeshGeo,
    trackMat,
    isDisposed,
    onAssetLoaded
  } = params
  const [r, g, b] = colorRgba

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

  const resolvedUrl = resolveUrdfMeshUri(filename)

  void loadCachedMeshTemplate(resolvedUrl)
    .then((tpl) => {
      if (isDisposed()) return
      visualAnchor.remove(placeholderMesh)
      visualAnchor.add(instantiateMeshFromTemplate(tpl, material, scale))
      onAssetLoaded?.()
    })
    .catch((err) => {
      if (isDisposed()) return
      console.warn(
        `[UrdfParser] Mesh load failed for "${filename}" (${resolvedUrl}), using fallback primitive:`,
        err
      )
      visualAnchor.remove(placeholderMesh)
      const fallbackMesh = new THREE.Mesh(fallbackMeshGeo, material)
      fallbackMesh.scale.set(
        Math.max(0.25, Math.abs(scale[0])),
        Math.max(0.25, Math.abs(scale[2])),
        Math.max(0.25, Math.abs(scale[1]))
      )
      visualAnchor.add(fallbackMesh)
      onAssetLoaded?.()
    })
}
