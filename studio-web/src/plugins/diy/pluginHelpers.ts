import * as THREE from 'three'
import { rosToThreePos } from '../../renderer/coords'
import { studioStream } from '../../sdk/binaryClient'
import { pluginRegistry } from '../../sdk/registry'
import type {
  LiveScanFrame,
  PersistedDiyPlugin,
  PoseGraphPayload,
  SceneLayerContext,
  SceneLayerPlugin,
  TelemetryTimelinePayload
} from '../../sdk/types'
import { TS_PLUGIN_EXPORT_TEMPLATE, type TemplateId } from './templates'

export interface FenceConfig {
  minX: number
  maxX: number
  minY: number
  maxY: number
  height: number
  color?: string
  label?: string
}

export interface DiyEvalResult {
  level?: 'info' | 'warn' | 'error'
  msg: string
}

export type DiyEvaluatorFn = (
  ctx: Record<string, number>
) => DiyEvalResult | string | null | undefined

export function templateIdToKind(id: TemplateId): PersistedDiyPlugin['kind'] {
  if (id === 'fence') return 'layer_3d'
  if (id === 'pointcloud-audit') return 'auditor'
  return 'watchdog'
}

export function kindToTemplateId(kind: PersistedDiyPlugin['kind']): TemplateId {
  if (kind === 'layer_3d') return 'fence'
  if (kind === 'auditor') return 'pointcloud-audit'
  return 'slam-watchdog'
}

export function kindBadgeLabel(kind: PersistedDiyPlugin['kind']): string {
  if (kind === 'layer_3d') return '3D LAYER'
  if (kind === 'auditor') return 'AUDITOR'
  return 'WATCHDOG'
}

export function slugifyPluginId(name: string, kind: PersistedDiyPlugin['kind']): string {
  const cleaned = name
    .trim()
    .toLowerCase()
    .replace(/[^a-z0-9_-]+/g, '-')
    .replace(/^-+|-+$/g, '')
  let hash = 0
  for (let i = 0; i < name.length; i += 1) {
    hash = ((hash << 5) - hash + name.charCodeAt(i)) | 0
  }
  const suffix = Math.abs(hash).toString(36).slice(0, 6) || '1'
  const base = cleaned.length >= 2 ? cleaned : `custom-${suffix}`
  return `${kind}-${base}`.slice(0, 48)
}

export function validateDiyPluginManifest(
  raw: Partial<PersistedDiyPlugin>,
  fallbackName: string
): PersistedDiyPlugin | null {
  if (!raw || typeof raw.code !== 'string') return null
  const kind: PersistedDiyPlugin['kind'] =
    raw.kind === 'layer_3d' || raw.kind === 'auditor' || raw.kind === 'watchdog'
      ? raw.kind
      : 'layer_3d'
  const name =
    typeof raw.name === 'string' && raw.name.trim()
      ? raw.name.trim()
      : fallbackName.replace(/\.robo-plugin\.json$/i, '') || 'custom-plugin'
  const id =
    typeof raw.id === 'string' && raw.id.trim()
      ? raw.id.trim()
      : slugifyPluginId(name, kind)

  return {
    id,
    name,
    kind,
    code: raw.code,
    enabled: raw.enabled !== false,
    updated_at_ms: Date.now()
  }
}

export function parseImportedPluginsJson(rawText: string, filename: string): PersistedDiyPlugin[] {
  const parsed = JSON.parse(rawText) as
    | Partial<PersistedDiyPlugin>
    | Array<Partial<PersistedDiyPlugin>>
  const items = Array.isArray(parsed) ? parsed : [parsed]
  const out: PersistedDiyPlugin[] = []
  for (const item of items) {
    const valid = validateDiyPluginManifest(item, filename)
    if (valid) out.push(valid)
  }
  return out
}

export function downloadPluginJson(plugin: PersistedDiyPlugin): void {
  const json = JSON.stringify(plugin, null, 2)
  const blob = new Blob([json], { type: 'application/json;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = `${plugin.id}.robo-plugin.json`
  a.click()
  URL.revokeObjectURL(url)
}

export function downloadTsPluginTemplate(): void {
  const blob = new Blob([TS_PLUGIN_EXPORT_TEMPLATE], { type: 'text/typescript;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = 'robostudio-custom-plugin.ts'
  a.click()
  URL.revokeObjectURL(url)
  void navigator.clipboard?.writeText(TS_PLUGIN_EXPORT_TEMPLATE).catch(() => {})
}

export function parseFenceConfigSource(src: string): FenceConfig {
  const parsed = new Function(`"use strict"; return (${src.trim()});`)() as FenceConfig
  if (!parsed || typeof parsed !== 'object') {
    throw new Error('配置必须为 JSON 对象')
  }
  return parsed
}

export function createSafetyFenceLayer(
  cfg: FenceConfig,
  layerId = 'diy-safety-fence'
): SceneLayerPlugin {
  const minX = Number.isFinite(cfg.minX) ? cfg.minX : -6
  const maxX = Number.isFinite(cfg.maxX) ? cfg.maxX : 14
  const minY = Number.isFinite(cfg.minY) ? cfg.minY : -5
  const maxY = Number.isFinite(cfg.maxY) ? cfg.maxY : 5
  const height = Math.max(0.2, Number.isFinite(cfg.height) ? cfg.height : 2.4)
  const hexColor =
    typeof cfg.color === 'string' && /^#[0-9a-fA-F]{6}$/.test(cfg.color) ? cfg.color : '#c9a75f'
  const label =
    typeof cfg.label === 'string' && cfg.label.trim() ? cfg.label.trim() : 'DIY 3D 安全围栏'

  const x0 = Math.min(minX, maxX)
  const x1 = Math.max(minX, maxX)
  const y0 = Math.min(minY, maxY)
  const y1 = Math.max(minY, maxY)

  const group = new THREE.Group()
  group.name = layerId

  const c00b = rosToThreePos(x0, y0, 0.02)
  const c10b = rosToThreePos(x1, y0, 0.02)
  const c11b = rosToThreePos(x1, y1, 0.02)
  const c01b = rosToThreePos(x0, y1, 0.02)
  const c00t = rosToThreePos(x0, y0, height)
  const c10t = rosToThreePos(x1, y0, height)
  const c11t = rosToThreePos(x1, y1, height)
  const c01t = rosToThreePos(x0, y1, height)

  const midH = height * 0.5
  const c00m = rosToThreePos(x0, y0, midH)
  const c10m = rosToThreePos(x1, y0, midH)
  const c11m = rosToThreePos(x1, y1, midH)
  const c01m = rosToThreePos(x0, y1, midH)

  const segPoints: THREE.Vector3[] = [
    c00b, c10b, c10b, c11b, c11b, c01b, c01b, c00b,
    c00m, c10m, c10m, c11m, c11m, c01m, c01m, c00m,
    c00t, c10t, c10t, c11t, c11t, c01t, c01t, c00t,
    c00b, c00t, c10b, c10t, c11b, c11t, c01b, c01t
  ]

  const lineGeo = new THREE.BufferGeometry().setFromPoints(segPoints)
  const lineMat = new THREE.LineBasicMaterial({
    color: new THREE.Color(hexColor),
    transparent: true,
    opacity: 0.94
  })
  group.add(new THREE.LineSegments(lineGeo, lineMat))

  const postGeo = new THREE.CylinderGeometry(0.06, 0.06, height, 8)
  const postMat = new THREE.MeshStandardMaterial({
    color: new THREE.Color(hexColor),
    roughness: 0.5,
    metalness: 0.15
  })
  for (const [cx, cy] of [
    [x0, y0],
    [x1, y0],
    [x1, y1],
    [x0, y1]
  ]) {
    const post = new THREE.Mesh(postGeo, postMat)
    rosToThreePos(cx, cy, height * 0.5, post.position)
    group.add(post)
  }

  const skirtGeo = new THREE.BoxGeometry(Math.max(0.2, x1 - x0), height, Math.max(0.2, y1 - y0))
  const skirtMat = new THREE.MeshBasicMaterial({
    color: new THREE.Color(hexColor),
    transparent: true,
    opacity: 0.07,
    depthWrite: false,
    side: THREE.DoubleSide
  })
  const skirtMesh = new THREE.Mesh(skirtGeo, skirtMat)
  rosToThreePos((x0 + x1) * 0.5, (y0 + y1) * 0.5, height * 0.5, skirtMesh.position)
  group.add(skirtMesh)

  let mountedCtx: SceneLayerContext | null = null
  let visible = true

  return {
    id: layerId,
    name: label,
    entityPath: layerId === 'diy-safety-fence' ? '/diy/safety_fence' : `/diy/${layerId}`,
    description: `DIY 热加载围栏 X:[${x0.toFixed(1)},${x1.toFixed(1)}] Y:[${y0.toFixed(1)},${y1.toFixed(1)}] H:${height.toFixed(1)}m`,
    defaultVisible: true,
    mount(ctx: SceneLayerContext) {
      mountedCtx = ctx
      group.visible = visible
      ctx.scene.add(group)
      ctx.requestRender()
    },
    setVisible(v: boolean) {
      visible = v
      group.visible = v
      mountedCtx?.requestRender()
    },
    isVisible: () => visible,
    dispose() {
      if (mountedCtx) {
        mountedCtx.scene.remove(group)
        mountedCtx = null
      }
      lineGeo.dispose()
      lineMat.dispose()
      postGeo.dispose()
      postMat.dispose()
      skirtGeo.dispose()
      skirtMat.dispose()
    }
  }
}

export function compileUserEvaluator<T = Record<string, number>>(
  source: string
): (ctx: T) => DiyEvalResult | string | null | undefined {
  const fn = new Function(`"use strict"; return (${source.trim()});`)()
  if (typeof fn !== 'function') {
    throw new Error('脚本必须返回一个函数，例如 (ctx) => ({ level: "info", msg: "..." })')
  }
  return fn as (ctx: T) => DiyEvalResult | string | null | undefined
}

export function evaluateScanFrame(
  scan: LiveScanFrame,
  evaluator: DiyEvaluatorFn,
  onError?: () => void
): void {
  const xyzi = scan.xyzi
  const total = Math.min(scan.pointCount, Math.floor(xyzi.length / 4))
  let valid = 0
  let nanCount = 0
  let minZ = Infinity
  let maxZ = -Infinity
  let sumZ = 0
  let nearCount = 0

  for (let i = 0; i < total; i += 1) {
    const base = i * 4
    const x = xyzi[base]
    const y = xyzi[base + 1]
    const z = xyzi[base + 2]
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      nanCount += 1
      continue
    }
    valid += 1
    if (z < minZ) minZ = z
    if (z > maxZ) maxZ = z
    sumZ += z
    if (x * x + y * y + z * z < 9.0) nearCount += 1
  }

  const ctx = {
    pointCount: total,
    validCount: valid,
    validRatio: total > 0 ? valid / total : 0,
    nanCount,
    minZ: valid > 0 ? minZ : 0,
    maxZ: valid > 0 ? maxZ : 0,
    meanZ: valid > 0 ? sumZ / valid : 0,
    nearCount
  }

  try {
    const res = evaluator(ctx)
    if (!res) return
    if (typeof res === 'string') {
      studioStream.pushDiyAlert('info', 'ScanAudit', res)
    } else if (typeof res.msg === 'string') {
      studioStream.pushDiyAlert(res.level ?? 'info', 'ScanAudit', res.msg)
    }
  } catch (err) {
    studioStream.pushDiyAlert(
      'error',
      'ScanAudit',
      `执行异常: ${err instanceof Error ? err.message : String(err)}`
    )
    onError?.()
  }
}

export function evaluateWatchdog(
  evaluator: DiyEvaluatorFn,
  telemetry: TelemetryTimelinePayload | null,
  pg: PoseGraphPayload | null,
  onError?: () => void
): void {
  const m = telemetry?.metrics
  const s = pg?.stats
  const ctx = {
    ate_rmse_m: s?.ate_rmse_m ?? m?.ate_rmse_m ?? 0,
    ate_max_m: s?.ate_max_m ?? 0,
    rpe_rmse_m: s?.rpe_rmse_m ?? m?.rpe_rmse_m ?? 0,
    degeneracy: s?.degeneracy ?? m?.degeneracy ?? 0,
    loop_closures: s?.loop_closures ?? 0,
    map_voxels: m?.map_voxels ?? s?.map_points ?? 0,
    scan_hz: m?.scan_hz ?? 0
  }

  try {
    const res = evaluator(ctx)
    if (!res) return
    if (typeof res === 'string') {
      studioStream.pushDiyAlert('info', 'SlamGuard', res)
    } else if (typeof res.msg === 'string') {
      studioStream.pushDiyAlert(res.level ?? 'info', 'SlamGuard', res.msg)
    }
  } catch (err) {
    studioStream.pushDiyAlert(
      'error',
      'SlamGuard',
      `执行异常: ${err instanceof Error ? err.message : String(err)}`
    )
    onError?.()
  }
}

/**
 * Hot-mounts a persisted DIY plugin (`layer_3d`, `auditor`, or `watchdog`).
 * Returns a cleanup callback on success, or `null` if compilation/parsing failed.
 */
export function mountPersistedDiyPlugin(plugin: PersistedDiyPlugin): (() => void) | null {
  if (plugin.kind === 'layer_3d') {
    try {
      const parsed = parseFenceConfigSource(plugin.code)
      const layerId = `diy-persisted-${plugin.id}`
      const layer = createSafetyFenceLayer({ ...parsed, label: parsed.label || plugin.name }, layerId)
      pluginRegistry.defineSceneLayerPlugin(layer)
      pluginRegistry.setLayerVisible(layer.id, true)
      studioStream.pushDiyAlert(
        'info',
        `Plugin:${plugin.name}`,
        `已挂载持久化 3D 图层 (${layer.description})`
      )
      return () => pluginRegistry.removeSceneLayerPlugin(layerId)
    } catch (err) {
      studioStream.pushDiyAlert(
        'error',
        `Plugin:${plugin.name}`,
        `启动失败: ${err instanceof Error ? err.message : String(err)}`
      )
      return null
    }
  }

  if (plugin.kind === 'auditor') {
    try {
      const evaluator = compileUserEvaluator(plugin.code)
      let lastMs = 0
      const unsub = studioStream.on('liveScan', (scan) => {
        const now = performance.now()
        if (now - lastMs < 650) return
        lastMs = now
        evaluateScanFrame(scan, evaluator)
      })
      studioStream.pushDiyAlert('info', `Plugin:${plugin.name}`, '持久化点云审计器已自动启动')
      if (studioStream.latestScan.value) {
        evaluateScanFrame(studioStream.latestScan.value, evaluator)
      }
      return unsub
    } catch (err) {
      studioStream.pushDiyAlert(
        'error',
        `Plugin:${plugin.name}`,
        `审计编译失败: ${err instanceof Error ? err.message : String(err)}`
      )
      return null
    }
  }

  try {
    const evaluator = compileUserEvaluator(plugin.code)
    let lastMs = 0
    const trigger = () => {
      const now = performance.now()
      if (now - lastMs < 800) return
      lastMs = now
      evaluateWatchdog(
        evaluator,
        studioStream.latestTelemetry.value,
        studioStream.latestPoseGraph.value
      )
    }
    const u1 = studioStream.on('telemetry', trigger)
    const u2 = studioStream.on('poseGraph', trigger)
    studioStream.pushDiyAlert('info', `Plugin:${plugin.name}`, '持久化 SLAM 哨兵已自动启动')
    evaluateWatchdog(
      evaluator,
      studioStream.latestTelemetry.value,
      studioStream.latestPoseGraph.value
    )
    return () => {
      u1()
      u2()
    }
  } catch (err) {
    studioStream.pushDiyAlert(
      'error',
      `Plugin:${plugin.name}`,
      `哨兵编译失败: ${err instanceof Error ? err.message : String(err)}`
    )
    return null
  }
}
