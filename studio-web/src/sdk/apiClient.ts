import type {
  DataSourceManifest,
  DatasetStreamStats,
  DebugStatsPayload,
  EpisodeSliceResult,
  ExtrinsicsConfig,
  IkSolution,
  IngestScalarsResult,
  McapFileSummary,
  NavGoal,
  OctreeStats,
  OpenDatasetSummary,
  PersistedDiyPlugin,
  Ros1DemoBagResult,
  Ros1Status,
  Ros1SubscribeResult,
  Ros1TopicInfo,
  Ros2CdrDecodeRequest,
  Ros2CdrDecodeResponse,
  Ros2CdrNumericPoint,
  Ros2DdsParticipant,
  Ros2DdsStatus,
  Ros2DdsTopic,
  SignalSamplePoint,
  SignalsResponse,
  UrdfAssetUploadResult
} from './types'

export interface TimelineControlRequest {
  action: 'play' | 'pause' | 'toggle' | 'seek' | 'step' | 'speed' | 'live' | 'mark'
  cursor_ns?: number
  delta_ns?: number
  speed?: number
  label?: string
}

export interface SourceSelectRequest {
  source_id: string
  url?: string
  mcap_path?: string
  dataset_id?: string
  path?: string
}

export interface SimpleCarProxyOptions {
  method?: 'GET' | 'POST' | 'PUT' | 'DELETE'
  keepalive?: boolean
}

export interface DatasetListResponse {
  ok: boolean
  dir: string
  datasets: OpenDatasetSummary[]
}

export interface DatasetUploadResponse {
  ok: boolean
  dataset?: OpenDatasetSummary
  error?: string
}

export const DEFAULT_EXTRINSICS: ExtrinsicsConfig = {
  tx: 0.12,
  ty: 0,
  tz: -0.08,
  roll_deg: 0,
  pitch_deg: 0,
  yaw_deg: 0,
  fx: 240,
  fy: 240,
  cx: 160,
  cy: 120
}

function toTimestampNs(rawTs: unknown): number {
  const n = Number(rawTs)
  if (!Number.isFinite(n) || n <= 0) return Date.now() * 1_000_000
  if (n < 1e12) return Math.round(n * 1e9)
  if (n < 1e15) return Math.round(n * 1e6)
  return n
}

function normalizePointList(rawList: unknown): SignalSamplePoint[] {
  if (!Array.isArray(rawList)) return []
  const pts: SignalSamplePoint[] = []
  for (const entry of rawList) {
    if (Array.isArray(entry) && entry.length >= 2) {
      const val = Number(entry[1])
      if (Number.isFinite(val)) {
        pts.push({ ts_ns: toTimestampNs(entry[0]), value: val })
      }
    } else if (entry && typeof entry === 'object') {
      const rec = entry as Record<string, unknown>
      const val = Number(rec.value ?? rec.v ?? rec.y)
      if (Number.isFinite(val)) {
        pts.push({
          ts_ns: toTimestampNs(rec.ts_ns ?? rec.timestamp_ns ?? rec.ts_ms ?? rec.ts ?? rec.t),
          value: val
        })
      }
    }
  }
  return pts
}

function normalizeRos2DdsStatus(raw: Record<string, unknown> | null): Ros2DdsStatus | null {
  if (!raw) return null
  const rawParticipants = Array.isArray(raw.participants) ? raw.participants : []
  const participants: Ros2DdsParticipant[] = rawParticipants.map((item, idx) => {
    if (typeof item === 'string') {
      return { guid: item, name: item, vendor: 'DDS' }
    }
    const rec = (item ?? {}) as Record<string, unknown>
    const guid = String(rec.guid_prefix ?? rec.guid ?? rec.id ?? `p-${idx}`)
    const vendor = String(rec.vendor ?? rec.vendor_name ?? rec.vendor_id ?? 'DDS')
    const name = String(rec.name ?? rec.node_name ?? rec.participant_name ?? guid)
    const locators = Array.isArray(rec.unicast_locators)
      ? rec.unicast_locators.map(String)
      : undefined
    const lastSeenMs = typeof rec.last_seen_ms === 'number' ? rec.last_seen_ms : undefined
    return { guid, name, vendor, unicastLocators: locators, lastSeenMs }
  })

  const rawTopics = Array.isArray(raw.topics) ? raw.topics : []
  const topics: Ros2DdsTopic[] = rawTopics.map((item) => {
    if (typeof item === 'string') {
      return { name: item, typeName: 'dds_cdr', count: 0 }
    }
    const rec = (item ?? {}) as Record<string, unknown>
    return {
      name: String(rec.name ?? rec.topic ?? '/unknown'),
      typeName: String(rec.type_name ?? rec.msg_type ?? rec.type ?? 'unknown'),
      count: Number(rec.count ?? rec.decoded_count ?? rec.samples ?? 0) || 0
    }
  })

  const fragsReassembled = Number(raw.frags_reassembled ?? raw.fragments_reassembled ?? 0) || 0
  const heartbeatsReceived =
    Number(raw.heartbeats_received ?? raw.heartbeats_rx ?? raw.heartbeats ?? 0) || 0

  return {
    ok: raw.ok !== false,
    domain_id: Number(raw.domain_id ?? 0) || 0,
    multicast_active: Boolean(raw.multicast_active ?? raw.active ?? false),
    bind_addr: String(raw.bind_addr ?? raw.listen_addr ?? '239.255.0.1:7400'),
    multicast_group: typeof raw.multicast_group === 'string' ? raw.multicast_group : undefined,
    participants,
    topics,
    decoded_count:
      Number(raw.decoded_count ?? raw.samples_decoded ?? raw.submessages_parsed ?? 0) || 0,
    packets_received:
      Number(raw.packets_received ?? raw.rtps_packets_rx ?? raw.packets_rx ?? 0) || 0,
    frags_reassembled: fragsReassembled,
    heartbeats_received: heartbeatsReceived,
    error: typeof raw.error === 'string' ? raw.error : undefined
  }
}

function normalizeRos1Topics(rawTopics: unknown): Ros1TopicInfo[] {
  if (!Array.isArray(rawTopics)) return []
  const out: Ros1TopicInfo[] = []
  for (const item of rawTopics) {
    if (typeof item === 'string') {
      out.push({ name: item, msgType: 'ros1/msg' })
    } else if (Array.isArray(item) && item.length >= 1) {
      out.push({
        name: String(item[0]),
        msgType: item.length >= 2 ? String(item[1]) : 'ros1/msg'
      })
    } else if (item && typeof item === 'object') {
      const rec = item as Record<string, unknown>
      const name = String(rec.name ?? rec.topic ?? '')
      if (!name) continue
      const msgType = String(rec.msg_type ?? rec.type_name ?? rec.type ?? 'ros1/msg')
      const rawCount = rec.count ?? rec.messages ?? rec.message_count
      const count = typeof rawCount === 'number' && Number.isFinite(rawCount) ? rawCount : undefined
      out.push({ name, msgType, count })
    }
  }
  return out
}

function normalizeRos1Status(
  raw: Record<string, unknown> | null,
  fallbackUri = 'http://127.0.0.1:11311'
): Ros1Status | null {
  if (!raw) return null
  const rawNodes = Array.isArray(raw.nodes) ? raw.nodes : []
  const nodes = rawNodes
    .map((n) => {
      if (typeof n === 'string') return n
      if (n && typeof n === 'object') {
        const rec = n as Record<string, unknown>
        return String(rec.name ?? rec.id ?? '')
      }
      return ''
    })
    .filter(Boolean)

  const topics = normalizeRos1Topics(raw.topics)
  const connected = Boolean(raw.connected ?? raw.online ?? raw.master_connected ?? false)
  const bagRecords =
    typeof raw.bag_records === 'number'
      ? raw.bag_records
      : typeof raw.records === 'number'
        ? raw.records
        : undefined
  const bagTopics =
    typeof raw.bag_topics === 'number'
      ? raw.bag_topics
      : topics.length > 0
        ? topics.length
        : undefined
  const bagPoints =
    typeof raw.bag_points === 'number'
      ? raw.bag_points
      : typeof raw.points_emitted === 'number'
        ? raw.points_emitted
        : undefined

  return {
    ok: raw.ok !== false,
    connected,
    master_uri: String(raw.master_uri ?? raw.uri ?? fallbackUri),
    nodes,
    topics,
    bag_loaded:
      typeof raw.bag_loaded === 'string'
        ? raw.bag_loaded
        : typeof raw.filename === 'string'
          ? raw.filename
          : undefined,
    bag_records: bagRecords,
    bag_topics: bagTopics,
    bag_points: bagPoints,
    error: typeof raw.error === 'string' ? raw.error : undefined,
    message: typeof raw.message === 'string' ? raw.message : undefined
  }
}

function normalizeStreamStats(raw: Record<string, unknown> | null): DatasetStreamStats | null {
  if (!raw) return null
  const inner =
    raw.stats && typeof raw.stats === 'object'
      ? (raw.stats as Record<string, unknown>)
      : raw.stream && typeof raw.stream === 'object'
        ? (raw.stream as Record<string, unknown>)
        : raw

  const hasFlag = typeof raw.active === 'boolean' || typeof inner.active === 'boolean'
  const fileBytes = Number(inner.file_bytes ?? inner.file_size_bytes ?? inner.size_bytes ?? 0) || 0
  const totalChunks = Number(inner.total_chunks ?? inner.chunks_total ?? 0) || 0
  const cachedChunks = Number(inner.cached_chunks ?? inner.lru_len ?? 0) || 0
  const maxCachedChunks =
    Number(inner.max_cached_chunks ?? inner.lru_capacity ?? inner.max_chunks ?? 0) || 0
  const cacheHits = Number(inner.cache_hits ?? inner.hits ?? 0) || 0
  const cacheMisses = Number(inner.cache_misses ?? inner.misses ?? 0) || 0
  const active = hasFlag
    ? Boolean(inner.active ?? raw.active)
    : raw.stats !== null && (fileBytes > 0 || totalChunks > 0 || maxCachedChunks > 0)

  if (!active && fileBytes === 0 && totalChunks === 0 && maxCachedChunks === 0) {
    return null
  }

  const ramBudgetBytes =
    typeof inner.ram_budget_bytes === 'number'
      ? inner.ram_budget_bytes
      : typeof inner.estimated_cache_bytes === 'number'
        ? inner.estimated_cache_bytes
        : typeof inner.memory_budget_bytes === 'number'
          ? inner.memory_budget_bytes
          : undefined
  const ramBudgetMb =
    typeof inner.ram_budget_mb === 'number'
      ? inner.ram_budget_mb
      : typeof inner.memory_budget_mb === 'number'
        ? inner.memory_budget_mb
        : undefined

  return {
    active,
    path:
      typeof inner.file_path === 'string'
        ? inner.file_path
        : typeof inner.path === 'string'
          ? inner.path
          : typeof raw.path === 'string'
            ? raw.path
            : undefined,
    file_bytes: fileBytes,
    total_chunks: totalChunks,
    cached_chunks: cachedChunks,
    max_cached_chunks: maxCachedChunks,
    cache_hits: cacheHits,
    cache_misses: cacheMisses,
    ram_budget_bytes: ramBudgetBytes,
    ram_budget_mb: ramBudgetMb
  }
}

export class StudioApiClient {
  private async requestJson<T>(url: string, init?: RequestInit): Promise<T | null> {
    try {
      const resp = await fetch(url, init)
      if (!resp.ok) return null
      const text = await resp.text()
      if (!text) return null
      return JSON.parse(text) as T
    } catch {
      return null
    }
  }

  async fetchHealth(): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/health')
  }

  async controlTimeline(req: TimelineControlRequest): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/timeline/control', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(req)
    })
  }

  async selectSource(req: SourceSelectRequest): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/sources/select', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(req)
    })
  }

  async saveExtrinsics(cfg: ExtrinsicsConfig): Promise<ExtrinsicsConfig | null> {
    return this.requestJson<ExtrinsicsConfig>('/api/calibration/extrinsics', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(cfg)
    })
  }

  async fetchExtrinsics(): Promise<ExtrinsicsConfig | null> {
    return this.requestJson<ExtrinsicsConfig>('/api/calibration/extrinsics')
  }

  async fetchSources(): Promise<DataSourceManifest[]> {
    const res = await this.requestJson<DataSourceManifest[] | { sources?: DataSourceManifest[] }>(
      '/api/sources'
    )
    if (Array.isArray(res)) return res
    if (res && Array.isArray(res.sources)) return res.sources
    return []
  }

  async fetchMcapList(): Promise<McapFileSummary[]> {
    const res = await this.requestJson<McapFileSummary[] | { files?: McapFileSummary[] }>(
      '/api/mcap/list'
    )
    if (Array.isArray(res)) return res
    if (res && Array.isArray(res.files)) return res.files
    return []
  }

  async fetchDatasets(): Promise<DatasetListResponse> {
    const res = await this.requestJson<Partial<DatasetListResponse>>('/api/datasets/list')
    if (res && Array.isArray(res.datasets)) {
      return {
        ok: Boolean(res.ok ?? true),
        dir: typeof res.dir === 'string' ? res.dir : '',
        datasets: res.datasets
      }
    }
    return { ok: false, dir: '', datasets: [] }
  }

  async fetchStreamStats(): Promise<DatasetStreamStats | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/datasets/stream_stats')
    return normalizeStreamStats(raw)
  }

  async uploadDataset(file: File): Promise<DatasetUploadResponse> {
    try {
      const body = await file.arrayBuffer()
      const url = `/api/datasets/upload?filename=${encodeURIComponent(file.name)}`
      const resp = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/octet-stream' },
        body
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok ? { ok: true } : { ok: false, error: `上传失败 (HTTP ${resp.status})` }
      }
      const parsed = JSON.parse(text) as Partial<DatasetUploadResponse>
      return {
        ok: Boolean(parsed.ok && resp.ok),
        dataset: parsed.dataset,
        error: parsed.error ?? (!resp.ok ? `上传失败 (HTTP ${resp.status})` : undefined)
      }
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async openDatasetPath(
    path: string
  ): Promise<{ ok: boolean; error?: string; dataset?: OpenDatasetSummary }> {
    try {
      const resp = await fetch('/api/datasets/open_path', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ path })
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok
          ? { ok: true }
          : { ok: false, error: `打开本地路径失败 (HTTP ${resp.status})` }
      }
      const parsed = JSON.parse(text) as {
        ok?: boolean
        error?: string
        dataset?: OpenDatasetSummary
      }
      return {
        ok: Boolean(parsed.ok && resp.ok),
        dataset: parsed.dataset,
        error: parsed.error ?? (!resp.ok ? `打开本地路径失败 (HTTP ${resp.status})` : undefined)
      }
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async openLocalPath(
    path: string
  ): Promise<{ ok: boolean; error?: string; dataset?: OpenDatasetSummary }> {
    return this.openDatasetPath(path)
  }

  async setVlaPrompt(prompt: string): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/vla/prompt', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ prompt })
    })
  }

  async fetchDebugStats(): Promise<DebugStatsPayload | null> {
    return this.requestJson<DebugStatsPayload>('/api/debug/stats')
  }

  async requestRehydrate(): Promise<void> {
    await this.requestJson<Record<string, unknown>>('/api/ws/rehydrate', { method: 'POST' })
  }

  async proxySimpleCar(
    endpoint: string,
    body?: unknown,
    opts?: SimpleCarProxyOptions
  ): Promise<Record<string, unknown> | null> {
    const method = opts?.method ?? (body !== undefined ? 'POST' : 'GET')
    return this.requestJson<Record<string, unknown>>('/api/simplecar/proxy', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      keepalive: opts?.keepalive ?? false,
      body: JSON.stringify({
        endpoint,
        method,
        body: body ?? null
      })
    })
  }

  async fetchSimpleCarState(): Promise<Record<string, unknown> | null> {
    const direct = await this.requestJson<Record<string, unknown>>('/api/simplecar/state')
    if (direct) return direct
    return this.proxySimpleCar('/api/state', undefined, { method: 'GET' })
  }

  async sendNavGoal(goal: NavGoal): Promise<boolean> {
    const res = await this.requestJson<{ ok?: boolean }>('/api/nav/goal', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(goal)
    })
    return Boolean(res && res.ok !== false)
  }

  async setRobotJoints(req: {
    robot_id?: string
    positions?: Record<string, number>
    ee_target?: [number, number, number]
  }): Promise<boolean> {
    const res = await this.requestJson<{ ok?: boolean }>('/api/robot/joints', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(req)
    })
    return Boolean(res && res.ok !== false)
  }

  async solveRobotIk(
    target: [number, number, number],
    seedJoints?: number[]
  ): Promise<IkSolution> {
    const fallback: IkSolution = {
      ok: false,
      joints: [],
      names: [],
      achieved_ee: [0, 0, 0],
      target_ee: [target[0], target[1], target[2]],
      pos_error_mm: 0,
      iterations: 0,
      converged: false,
      manipulability: 0
    }
    try {
      const payload =
        seedJoints && seedJoints.length > 0
          ? { target, seed_joints: seedJoints }
          : { target }
      const resp = await fetch('/api/robot/ik', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      })
      const text = await resp.text()
      if (!text) {
        return {
          ...fallback,
          ok: resp.ok,
          error: resp.ok ? undefined : `IK 求解失败 (HTTP ${resp.status})`
        }
      }
      const raw = JSON.parse(text) as Record<string, unknown>
      const ok = Boolean((raw.ok ?? resp.ok) && resp.ok)
      const joints = Array.isArray(raw.joints)
        ? raw.joints.map((n) => Number(n)).filter((n) => Number.isFinite(n))
        : []
      const names = Array.isArray(raw.names) ? raw.names.map(String) : []
      const toVec3 = (v: unknown, def: [number, number, number]): [number, number, number] => {
        if (Array.isArray(v) && v.length >= 3) {
          const x = Number(v[0])
          const y = Number(v[1])
          const z = Number(v[2])
          if (Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(z)) {
            return [x, y, z]
          }
        }
        return def
      }
      const achieved = toVec3(raw.achieved_ee, [0, 0, 0])
      const targetEe = toVec3(raw.target_ee, [target[0], target[1], target[2]])
      const posErrMm = Number(raw.pos_error_mm ?? 0)
      const iterations = Number(raw.iterations ?? 0)
      const manipulability = Number(raw.manipulability ?? 0)
      return {
        ok,
        joints,
        names,
        achieved_ee: achieved,
        target_ee: targetEe,
        pos_error_mm: Number.isFinite(posErrMm) ? posErrMm : 0,
        iterations: Number.isFinite(iterations) ? iterations : 0,
        converged: Boolean(raw.converged),
        manipulability: Number.isFinite(manipulability) ? manipulability : 0,
        error:
          typeof raw.error === 'string'
            ? raw.error
            : !resp.ok
              ? `IK 求解失败 (HTTP ${resp.status})`
              : undefined
      }
    } catch (err) {
      return {
        ...fallback,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async fetchOctreeStats(): Promise<OctreeStats | null> {
    return this.requestJson<OctreeStats>('/api/octree/stats')
  }

  async setOctreeLod(level: 0 | 1 | 2): Promise<boolean> {
    const res = await this.requestJson<{ ok?: boolean }>('/api/octree/lod', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ level })
    })
    return Boolean(res && res.ok !== false)
  }

  async sliceEpisode(req: {
    start_ns: number
    end_ns: number
    tag: string
    format: 'mcap' | 'lerobot_jsonl'
    name?: string
  }): Promise<EpisodeSliceResult | null> {
    try {
      const resp = await fetch('/api/episodes/slice', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(req)
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok ? { ok: true } : { ok: false, error: `切片导出失败 (HTTP ${resp.status})` }
      }
      const parsed = JSON.parse(text) as EpisodeSliceResult
      return {
        ...parsed,
        ok: Boolean(parsed.ok && resp.ok),
        error: parsed.error ?? (!resp.ok ? `切片导出失败 (HTTP ${resp.status})` : undefined)
      }
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async fetchDiyPlugins(): Promise<PersistedDiyPlugin[]> {
    const res = await this.requestJson<
      PersistedDiyPlugin[] | { plugins?: PersistedDiyPlugin[] }
    >('/api/plugins/diy')
    if (Array.isArray(res)) return res
    if (res && Array.isArray(res.plugins)) return res.plugins
    return []
  }

  async saveDiyPlugin(plugin: PersistedDiyPlugin): Promise<boolean> {
    const res = await this.requestJson<{ ok?: boolean }>('/api/plugins/diy', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(plugin)
    })
    return Boolean(res && res.ok !== false)
  }

  async deleteDiyPlugin(id: string): Promise<boolean> {
    const res = await this.requestJson<{ ok?: boolean }>(
      `/api/plugins/diy/${encodeURIComponent(id)}`,
      { method: 'DELETE' }
    )
    return Boolean(res && res.ok !== false)
  }

  async uploadUrdfAsset(file: File, relPath?: string): Promise<UrdfAssetUploadResult> {
    const safeName = file.name.replace(/[^a-zA-Z0-9._-]/g, '_')
    const assetPath = relPath ?? `custom/meshes/${safeName}`
    try {
      const body = await file.arrayBuffer()
      const url = `/api/urdf/assets/upload?path=${encodeURIComponent(assetPath)}`
      const resp = await fetch(url, {
        method: 'POST',
        headers: { 'Content-Type': 'application/octet-stream' },
        body
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok
          ? {
              ok: true,
              path: assetPath,
              packageUri: `package://${assetPath}`,
              url: `/api/urdf/assets/${assetPath}`,
              sizeBytes: file.size
            }
          : { ok: false, error: `网格上传失败 (HTTP ${resp.status})` }
      }
      const parsed = JSON.parse(text) as Record<string, unknown>
      const ok = Boolean((parsed.ok ?? resp.ok) && resp.ok)
      const resolvedPath = typeof parsed.path === 'string' ? parsed.path : assetPath
      const pkgUri =
        typeof parsed.package_uri === 'string'
          ? parsed.package_uri
          : typeof parsed.uri === 'string' && parsed.uri.startsWith('package://')
            ? parsed.uri
            : `package://${resolvedPath}`
      const resolvedUrl =
        typeof parsed.url === 'string' ? parsed.url : `/api/urdf/assets/${resolvedPath}`
      return {
        ok,
        path: resolvedPath,
        packageUri: pkgUri,
        url: resolvedUrl,
        sizeBytes: typeof parsed.size_bytes === 'number' ? parsed.size_bytes : file.size,
        error:
          typeof parsed.error === 'string'
            ? parsed.error
            : !resp.ok
              ? `网格上传失败 (HTTP ${resp.status})`
              : undefined
      }
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async setSplatDensity(count: number): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/3dgs/density', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ count })
    })
  }

  async setGaussianSplatDensity(count: number): Promise<Record<string, unknown> | null> {
    return this.setSplatDensity(count)
  }

  async setVideoCodec(codec: 'jpeg' | 'h264'): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/video/codec', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ codec })
    })
  }

  async fetchRos2DdsStatus(): Promise<Ros2DdsStatus | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/ros2/dds/status')
    return normalizeRos2DdsStatus(raw)
  }

  async configureRos2Dds(domainId: number): Promise<Ros2DdsStatus | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/ros2/dds/configure', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ domain_id: domainId })
    })
    if (raw && ('participants' in raw || 'bind_addr' in raw || 'multicast_active' in raw)) {
      return normalizeRos2DdsStatus(raw)
    }
    return this.fetchRos2DdsStatus()
  }

  async injectRos2DdsDemo(): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/ros2/dds/inject_demo', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({})
    })
  }

  async injectRos2DdsFragDemo(): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/ros2/dds/inject_frag_demo', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({})
    })
  }

  async decodeRos2Cdr(req: Ros2CdrDecodeRequest): Promise<Ros2CdrDecodeResponse> {
    try {
      const resp = await fetch('/api/ros2/cdr/decode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          root_type: req.msg_type,
          schema: req.schema,
          sample_json: req.payload
        })
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok ? { ok: true } : { ok: false, error: `CDR 解码失败 (HTTP ${resp.status})` }
      }
      const raw = JSON.parse(text) as Record<string, unknown>
      const ok = Boolean((raw.ok ?? resp.ok) && resp.ok)
      const rawSeries = raw.numeric_series ?? raw.series ?? raw.numerics
      let numericSeries: Ros2CdrNumericPoint[] = []
      if (Array.isArray(rawSeries)) {
        numericSeries = rawSeries
          .map((item) => {
            if (Array.isArray(item) && item.length >= 2) {
              const path = String(item[0] ?? '')
              const val = Number(item[1])
              return path && Number.isFinite(val) ? { path, value: val } : null
            }
            const rec = (item ?? {}) as Record<string, unknown>
            const path = String(rec.path ?? rec.field ?? rec.name ?? '')
            const val = Number(rec.value)
            return path && Number.isFinite(val) ? { path, value: val } : null
          })
          .filter((x): x is Ros2CdrNumericPoint => x !== null)
      } else if (rawSeries && typeof rawSeries === 'object') {
        numericSeries = Object.entries(rawSeries as Record<string, unknown>)
          .map(([path, v]) => {
            const val = Number(v)
            return Number.isFinite(val) ? { path, value: val } : null
          })
          .filter((x): x is Ros2CdrNumericPoint => x !== null)
      }

      return {
        ok,
        msg_type: typeof raw.msg_type === 'string' ? raw.msg_type : req.msg_type,
        cdr_bytes:
          typeof raw.cdr_bytes === 'number'
            ? raw.cdr_bytes
            : typeof raw.cdr_byte_len === 'number'
              ? raw.cdr_byte_len
              : typeof raw.byte_len === 'number'
                ? raw.byte_len
                : typeof raw.encoded_bytes === 'number'
                  ? raw.encoded_bytes
                  : undefined,
        cdr_hex:
          typeof raw.cdr_hex === 'string'
            ? raw.cdr_hex
            : typeof raw.hex_preview === 'string'
              ? raw.hex_preview
              : typeof raw.hex === 'string'
                ? raw.hex
                : undefined,
        decoded: raw.decoded ?? raw.value ?? raw.result,
        numeric_series: numericSeries,
        error:
          typeof raw.error === 'string'
            ? raw.error
            : !resp.ok
              ? `CDR 解码失败 (HTTP ${resp.status})`
              : undefined
      }
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async fetchRos1Status(): Promise<Ros1Status | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/ros1/status')
    return normalizeRos1Status(raw)
  }

  async connectRos1Master(masterUri: string): Promise<Ros1Status> {
    const uri = masterUri.trim() || 'http://127.0.0.1:11311'
    try {
      const resp = await fetch('/api/ros1/connect', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ master_uri: uri })
      })
      const text = await resp.text()
      if (!text) {
        return {
          ok: resp.ok,
          connected: resp.ok,
          master_uri: uri,
          nodes: [],
          topics: [],
          error: resp.ok ? undefined : `连接 ROS 1 Master 失败 (HTTP ${resp.status})`
        }
      }
      const parsed = JSON.parse(text) as Record<string, unknown>
      const normalized = normalizeRos1Status(parsed, uri)
      if (!normalized) {
        return {
          ok: false,
          connected: false,
          master_uri: uri,
          nodes: [],
          topics: [],
          error: `连接 ROS 1 Master 失败 (HTTP ${resp.status})`
        }
      }
      return {
        ...normalized,
        ok: Boolean(normalized.ok && resp.ok),
        error:
          normalized.error ??
          (!resp.ok ? `连接 ROS 1 Master 失败 (HTTP ${resp.status})` : undefined)
      }
    } catch (err) {
      return {
        ok: false,
        connected: false,
        master_uri: uri,
        nodes: [],
        topics: [],
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async loadRos1DemoBag(): Promise<Ros1DemoBagResult> {
    try {
      const resp = await fetch('/api/ros1/demo_bag', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({})
      })
      const text = await resp.text()
      if (!text) {
        return {
          ok: resp.ok,
          records: 0,
          topics: [],
          error: resp.ok ? undefined : `加载 ROS 1 样例包失败 (HTTP ${resp.status})`
        }
      }
      const raw = JSON.parse(text) as Record<string, unknown>
      const topics = normalizeRos1Topics(raw.topics)
      const records =
        Number(raw.records ?? raw.record_count ?? raw.message_count ?? raw.messages ?? 0) || 0
      const pointsEmitted =
        typeof raw.points_emitted === 'number'
          ? raw.points_emitted
          : typeof raw.point_count === 'number'
            ? raw.point_count
            : typeof raw.points === 'number'
              ? raw.points
              : undefined
      const scalarsEmitted =
        typeof raw.scalars_emitted === 'number'
          ? raw.scalars_emitted
          : typeof raw.signals_emitted === 'number'
            ? raw.signals_emitted
            : undefined
      const bytes =
        typeof raw.bytes === 'number'
          ? raw.bytes
          : typeof raw.size_bytes === 'number'
            ? raw.size_bytes
            : undefined

      return {
        ok: Boolean((raw.ok ?? resp.ok) && resp.ok),
        filename:
          typeof raw.filename === 'string'
            ? raw.filename
            : typeof raw.bag_name === 'string'
              ? raw.bag_name
              : undefined,
        path: typeof raw.path === 'string' ? raw.path : undefined,
        records,
        topics,
        points_emitted: pointsEmitted,
        scalars_emitted: scalarsEmitted,
        bytes,
        message: typeof raw.message === 'string' ? raw.message : undefined,
        error:
          typeof raw.error === 'string'
            ? raw.error
            : !resp.ok
              ? `加载 ROS 1 样例包失败 (HTTP ${resp.status})`
              : undefined
      }
    } catch (err) {
      return {
        ok: false,
        records: 0,
        topics: [],
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async subscribeRos1Topic(topic: string, msgType?: string): Promise<Ros1SubscribeResult> {
    const cleanTopic = topic.trim()
    try {
      const resp = await fetch('/api/ros1/subscribe', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(
          msgType ? { topic: cleanTopic, msg_type: msgType } : { topic: cleanTopic }
        )
      })
      const text = await resp.text()
      if (!text) {
        return {
          ok: resp.ok,
          topic: cleanTopic,
          msg_type: msgType,
          subscribed: resp.ok,
          error: resp.ok ? undefined : `订阅 ROS 1 话题失败 (HTTP ${resp.status})`
        }
      }
      const raw = JSON.parse(text) as Record<string, unknown>
      const ok = Boolean((raw.ok ?? resp.ok) && resp.ok)
      return {
        ok,
        topic: typeof raw.topic === 'string' ? raw.topic : cleanTopic,
        msg_type:
          typeof raw.msg_type === 'string'
            ? raw.msg_type
            : typeof raw.type === 'string'
              ? raw.type
              : msgType,
        subscribed: Boolean(raw.subscribed ?? ok),
        message: typeof raw.message === 'string' ? raw.message : undefined,
        error:
          typeof raw.error === 'string'
            ? raw.error
            : !resp.ok
              ? `订阅 ROS 1 话题失败 (HTTP ${resp.status})`
              : undefined
      }
    } catch (err) {
      return {
        ok: false,
        topic: cleanTopic,
        msg_type: msgType,
        subscribed: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }

  async fetchSignals(limit = 400): Promise<SignalsResponse | null> {
    const safeLimit = Math.max(10, Math.min(2000, Math.trunc(limit)))
    const raw = await this.requestJson<Record<string, unknown>>(`/api/signals?limit=${safeLimit}`)
    if (!raw) return null

    const series: Record<string, SignalSamplePoint[]> = {}
    const container = raw.signals ?? raw.series ?? raw.channels

    if (Array.isArray(container)) {
      for (const item of container) {
        if (!item || typeof item !== 'object') continue
        const rec = item as Record<string, unknown>
        const name = String(rec.name ?? rec.signal ?? rec.key ?? '')
        if (!name) continue
        const pts = normalizePointList(rec.points ?? rec.samples ?? rec.data ?? rec.values)
        if (pts.length > 0) {
          series[name] = pts
        }
      }
    } else if (container && typeof container === 'object') {
      for (const [name, list] of Object.entries(container as Record<string, unknown>)) {
        const pts = normalizePointList(list)
        if (pts.length > 0) {
          series[name] = pts
        }
      }
    } else if (Array.isArray(raw.samples)) {
      for (const item of raw.samples) {
        if (!item || typeof item !== 'object') continue
        const rec = item as Record<string, unknown>
        const name = String(rec.name ?? rec.signal ?? '')
        const val = Number(rec.value ?? rec.v)
        if (!name || !Number.isFinite(val)) continue
        const pt: SignalSamplePoint = {
          ts_ns: toTimestampNs(rec.ts_ns ?? rec.timestamp_ns ?? rec.ts_ms ?? rec.ts ?? rec.t),
          value: val
        }
        if (!series[name]) series[name] = []
        series[name].push(pt)
      }
    }

    return {
      ok: raw.ok !== false,
      series
    }
  }

  async ingestScalars(
    scalars: Record<string, number>,
    tsNs?: number
  ): Promise<IngestScalarsResult> {
    const clean: Record<string, number> = {}
    for (const [k, v] of Object.entries(scalars)) {
      if (Number.isFinite(v)) clean[k] = v
    }
    const payloadTs = tsNs ?? Date.now() * 1_000_000
    try {
      const resp = await fetch('/api/ingest/scalars', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ ts_ns: payloadTs, scalars: clean })
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok
          ? { ok: true, accepted: Object.keys(clean).length, ts_ns: payloadTs }
          : { ok: false, error: `推送标量失败 (HTTP ${resp.status})` }
      }
      const raw = JSON.parse(text) as Record<string, unknown>
      const ok = Boolean((raw.ok ?? resp.ok) && resp.ok)
      return {
        ok,
        accepted:
          typeof raw.accepted === 'number'
            ? raw.accepted
            : typeof raw.count === 'number'
              ? raw.count
              : Object.keys(clean).length,
        ts_ns: typeof raw.ts_ns === 'number' ? raw.ts_ns : payloadTs,
        error:
          typeof raw.error === 'string'
            ? raw.error
            : !resp.ok
              ? `推送标量失败 (HTTP ${resp.status})`
              : undefined
      }
    } catch (err) {
      return {
        ok: false,
        error: err instanceof Error ? err.message : '网络请求失败'
      }
    }
  }
}

export const studioApi = new StudioApiClient()
