import { ref, shallowRef, type Ref, type ShallowRef } from 'vue'
import type {
  CameraRgbFrame,
  CompressedVideoFrame,
  DataSourceManifest,
  DebugStatsPayload,
  DiyAlertEntry,
  EpisodeSliceResult,
  ExtrinsicsConfig,
  GaussianSplatBatch,
  IngestScalarsResult,
  JointStatesPayload,
  LiveScanFrame,
  McapFileSummary,
  NavGoal,
  OctreeStats,
  OpenDatasetSummary,
  PersistedDiyPlugin,
  PoseGraphPayload,
  Ros1DemoBagResult,
  Ros1Status,
  Ros1TopicInfo,
  Ros2CdrDecodeRequest,
  Ros2CdrDecodeResponse,
  Ros2CdrNumericPoint,
  Ros2DdsParticipant,
  Ros2DdsStatus,
  Ros2DdsTopic,
  SignalSamplePoint,
  SignalsResponse,
  StudioStreamEvents,
  TelemetryTimelinePayload,
  TfBatch,
  UrdfAssetUploadResult,
  UrdfPresetId,
  VlaVlmOverlayPayload,
  VoxelChunkDelta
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

type EventHandler<K extends keyof StudioStreamEvents> = (payload: StudioStreamEvents[K]) => void

const MAGIC_R = 0x52
const MAGIC_S = 0x53
const MAGIC_B = 0x42
const MAGIC_1 = 0x31

export const MSG_VOXEL_CHUNK_DELTA = 0x01
export const MSG_LIVE_SCAN_POINTS = 0x02
export const MSG_TF_BATCH = 0x03
export const MSG_POSE_GRAPH = 0x04
export const MSG_CAMERA_RGB24 = 0x05
export const MSG_TELEMETRY_TIMELINE = 0x06
export const MSG_VLA_VLM_OVERLAY = 0x07
export const MSG_COMPRESSED_VIDEO = 0x08
export const MSG_JOINT_STATES = 0x09
export const MSG_GAUSSIAN_SPLATS = 0x0a

function createEmptyRsbStats(): Record<number, { count: number; bytes: number }> {
  return {
    [MSG_VOXEL_CHUNK_DELTA]: { count: 0, bytes: 0 },
    [MSG_LIVE_SCAN_POINTS]: { count: 0, bytes: 0 },
    [MSG_TF_BATCH]: { count: 0, bytes: 0 },
    [MSG_POSE_GRAPH]: { count: 0, bytes: 0 },
    [MSG_CAMERA_RGB24]: { count: 0, bytes: 0 },
    [MSG_TELEMETRY_TIMELINE]: { count: 0, bytes: 0 },
    [MSG_VLA_VLM_OVERLAY]: { count: 0, bytes: 0 },
    [MSG_COMPRESSED_VIDEO]: { count: 0, bytes: 0 },
    [MSG_JOINT_STATES]: { count: 0, bytes: 0 },
    [MSG_GAUSSIAN_SPLATS]: { count: 0, bytes: 0 }
  }
}

function formatNowTs(): string {
  const d = new Date()
  const hh = String(d.getHours()).padStart(2, '0')
  const mm = String(d.getMinutes()).padStart(2, '0')
  const ss = String(d.getSeconds()).padStart(2, '0')
  const ms = String(d.getMilliseconds()).padStart(3, '0')
  return `${hh}:${mm}:${ss}.${ms}`
}

class StudioBinaryClient {
  readonly connected: Ref<boolean> = ref(false)
  readonly wsRxFrames: Ref<number> = ref(0)
  readonly wsRxBytesPerSec: Ref<number> = ref(0)
  readonly latestTelemetry: Ref<TelemetryTimelinePayload | null> = ref(null)
  readonly latestPoseGraph: Ref<PoseGraphPayload | null> = ref(null)
  readonly latestCamera: ShallowRef<CameraRgbFrame | null> = shallowRef(null)
  readonly latestScan: ShallowRef<LiveScanFrame | null> = shallowRef(null)
  readonly latestTf: Ref<TfBatch | null> = ref(null)
  readonly latestVla: Ref<VlaVlmOverlayPayload | null> = ref(null)
  readonly latestCompressedCams: ShallowRef<Record<number, CompressedVideoFrame>> = shallowRef({})
  readonly latestJointStates: Ref<JointStatesPayload | null> = ref(null)
  readonly latestGaussianSplats: ShallowRef<GaussianSplatBatch | null> = shallowRef(null)
  readonly activeUrdfPreset: Ref<UrdfPresetId> = ref('so101_mesh')
  readonly activeUrdfXml: Ref<string | null> = ref(null)
  readonly extrinsics: Ref<ExtrinsicsConfig> = ref({ ...DEFAULT_EXTRINSICS })
  readonly selectedKeyframeId: Ref<number | null> = ref(null)
  readonly rsbStats: Ref<Record<number, { count: number; bytes: number }>> = ref(
    createEmptyRsbStats()
  )
  readonly diyAlerts: Ref<DiyAlertEntry[]> = ref([])

  /** Set by Viewport3DPanel on mount so DevInspectorPanel can trigger 1-click PNG capture */
  viewportSnapshotCallback: (() => string | null) | null = null

  private ws: WebSocket | null = null
  private shouldReconnect = false
  private reconnectDelayMs = 500
  private reconnectTimer: number | null = null
  private bwTimer: number | null = null
  private bytesInWindow = 0
  private readonly rsbStatsAcc: Record<number, { count: number; bytes: number }> =
    createEmptyRsbStats()
  private lastStatsFlushMs = 0
  private readonly decoder = new TextDecoder('utf-8')
  private readonly listeners: {
    [K in keyof StudioStreamEvents]: Set<EventHandler<K>>
  } = {
    voxelDelta: new Set(),
    liveScan: new Set(),
    tfBatch: new Set(),
    poseGraph: new Set(),
    cameraFrame: new Set(),
    telemetry: new Set(),
    vlaOverlay: new Set(),
    compressedVideo: new Set(),
    jointStates: new Set(),
    gaussianSplats: new Set(),
    connected: new Set()
  }

  on<K extends keyof StudioStreamEvents>(event: K, fn: EventHandler<K>): () => void {
    this.listeners[event].add(fn)
    return () => {
      this.listeners[event].delete(fn)
    }
  }

  pushDiyAlert(level: 'info' | 'warn' | 'error', source: string, msg: string): void {
    const entry: DiyAlertEntry = {
      ts: formatNowTs(),
      level,
      source,
      msg
    }
    const next = [...this.diyAlerts.value, entry]
    this.diyAlerts.value = next.length > 120 ? next.slice(next.length - 120) : next
  }

  clearDiyAlerts(): void {
    this.diyAlerts.value = []
  }

  resetRsbStats(): void {
    const empty = createEmptyRsbStats()
    for (const key of Object.keys(this.rsbStatsAcc)) {
      delete this.rsbStatsAcc[Number(key)]
    }
    Object.assign(this.rsbStatsAcc, empty)
    this.rsbStats.value = createEmptyRsbStats()
  }

  private emit<K extends keyof StudioStreamEvents>(event: K, payload: StudioStreamEvents[K]): void {
    const set = this.listeners[event]
    if (set.size === 0) return
    for (const handler of set) {
      try {
        handler(payload)
      } catch (err) {
        console.error(`[StudioStream] listener error on "${event}":`, err)
      }
    }
  }

  private recordRsbStat(msgType: number, byteLength: number): void {
    const cur = this.rsbStatsAcc[msgType]
    const isFirstForType = !cur || cur.count === 0
    if (cur) {
      cur.count += 1
      cur.bytes += byteLength
    } else {
      this.rsbStatsAcc[msgType] = { count: 1, bytes: byteLength }
    }

    const now = performance.now()
    if (isFirstForType || now - this.lastStatsFlushMs >= 300) {
      this.lastStatsFlushMs = now
      const snapshot: Record<number, { count: number; bytes: number }> = {}
      for (const [k, v] of Object.entries(this.rsbStatsAcc)) {
        snapshot[Number(k)] = { count: v.count, bytes: v.bytes }
      }
      this.rsbStats.value = snapshot
    }
  }

  connect(customUrl?: string): void {
    if (this.ws && (this.ws.readyState === WebSocket.OPEN || this.ws.readyState === WebSocket.CONNECTING)) {
      return
    }
    this.shouldReconnect = true
    this.clearReconnectTimer()
    this.startBandwidthSampler()

    const url = customUrl ?? this.buildWsUrl()
    try {
      const ws = new WebSocket(url)
      ws.binaryType = 'arraybuffer'
      this.ws = ws

      ws.onopen = () => {
        this.reconnectDelayMs = 500
        this.connected.value = true
        this.emit('connected', true)
        void this.fetchExtrinsics()
      }

      ws.onmessage = (evt: MessageEvent) => {
        if (evt.data instanceof ArrayBuffer) {
          this.handleBinaryFrame(evt.data)
        } else if (evt.data instanceof Blob) {
          void evt.data.arrayBuffer().then((buf) => this.handleBinaryFrame(buf))
        }
      }

      ws.onerror = () => {
        // Close event handles reconnect cleanly
      }

      ws.onclose = () => {
        if (this.ws === ws) {
          this.ws = null
        }
        if (this.connected.value) {
          this.connected.value = false
          this.emit('connected', false)
        }
        this.wsRxBytesPerSec.value = 0
        if (this.shouldReconnect) {
          this.scheduleReconnect(customUrl)
        }
      }
    } catch (err) {
      console.error('[StudioStream] WebSocket open failed:', err)
      if (this.shouldReconnect) {
        this.scheduleReconnect(customUrl)
      }
    }
  }

  disconnect(): void {
    this.shouldReconnect = false
    this.clearReconnectTimer()
    this.stopBandwidthSampler()
    if (this.ws) {
      const socket = this.ws
      this.ws = null
      socket.onclose = null
      socket.onmessage = null
      socket.onerror = null
      socket.close()
    }
    if (this.connected.value) {
      this.connected.value = false
      this.emit('connected', false)
    }
    this.wsRxBytesPerSec.value = 0
  }

  private buildWsUrl(): string {
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
    return `${protocol}//${window.location.host}/ws/bin`
  }

  private scheduleReconnect(customUrl?: string): void {
    this.clearReconnectTimer()
    const delay = this.reconnectDelayMs
    this.reconnectDelayMs = Math.min(5000, Math.round(this.reconnectDelayMs * 1.7))
    this.reconnectTimer = window.setTimeout(() => {
      this.reconnectTimer = null
      if (this.shouldReconnect) {
        this.connect(customUrl)
      }
    }, delay)
  }

  private clearReconnectTimer(): void {
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer)
      this.reconnectTimer = null
    }
  }

  private startBandwidthSampler(): void {
    if (this.bwTimer !== null) return
    this.bytesInWindow = 0
    this.bwTimer = window.setInterval(() => {
      this.wsRxBytesPerSec.value = this.bytesInWindow
      this.bytesInWindow = 0
    }, 1000)
  }

  private stopBandwidthSampler(): void {
    if (this.bwTimer !== null) {
      window.clearInterval(this.bwTimer)
      this.bwTimer = null
    }
    this.bytesInWindow = 0
  }

  private handleBinaryFrame(buf: ArrayBuffer): void {
    if (buf.byteLength < 20) return
    const bytes = new Uint8Array(buf)
    if (
      bytes[0] !== MAGIC_R ||
      bytes[1] !== MAGIC_S ||
      bytes[2] !== MAGIC_B ||
      bytes[3] !== MAGIC_1
    ) {
      return
    }

    this.bytesInWindow += buf.byteLength
    this.wsRxFrames.value += 1

    const view = new DataView(buf)
    const msgType = view.getUint8(4)
    const timestampNs = Number(view.getBigUint64(8, true))
    const seq = view.getUint32(16, true)

    this.recordRsbStat(msgType, buf.byteLength)

    switch (msgType) {
      case MSG_VOXEL_CHUNK_DELTA: {
        if (buf.byteLength < 32) return
        const flags = view.getUint8(20)
        const resetMap = (flags & 1) !== 0
        const pointCount = view.getUint32(24, true)
        const voxelSizeMm = view.getUint16(28, true)
        const availableFloats = Math.floor((buf.byteLength - 32) / 4)
        const floatLen = Math.min(pointCount * 4, availableFloats)
        const xyzi = new Float32Array(buf, 32, floatLen)
        const delta: VoxelChunkDelta = {
          timestampNs,
          seq,
          resetMap,
          voxelSizeMm,
          pointCount: Math.floor(floatLen / 4),
          xyzi
        }
        this.emit('voxelDelta', delta)
        break
      }

      case MSG_LIVE_SCAN_POINTS: {
        if (buf.byteLength < 32) return
        const pointCount = view.getUint32(20, true)
        const frameMode = (view.getUint8(24) === 1 ? 1 : 0) as 0 | 1
        const availableFloats = Math.floor((buf.byteLength - 32) / 4)
        const floatLen = Math.min(pointCount * 4, availableFloats)
        const xyzi = new Float32Array(buf, 32, floatLen)
        const scan: LiveScanFrame = {
          timestampNs,
          seq,
          frameMode,
          pointCount: Math.floor(floatLen / 4),
          xyzi
        }
        this.latestScan.value = scan
        this.emit('liveScan', scan)
        break
      }

      case MSG_TF_BATCH: {
        const parsed = this.decodeJsonPayload<Partial<TfBatch>>(bytes, 20)
        if (!parsed) return
        const batch: TfBatch = {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          transforms: Array.isArray(parsed.transforms) ? parsed.transforms : []
        }
        this.latestTf.value = batch
        this.emit('tfBatch', batch)
        break
      }

      case MSG_POSE_GRAPH: {
        const parsed = this.decodeJsonPayload<Partial<PoseGraphPayload>>(bytes, 20)
        if (!parsed) return
        const pg: PoseGraphPayload = {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          nodes: Array.isArray(parsed.nodes) ? parsed.nodes : [],
          edges: Array.isArray(parsed.edges) ? parsed.edges : [],
          gt_path: Array.isArray(parsed.gt_path) ? parsed.gt_path : [],
          stats: parsed.stats ?? {
            ate_rmse_m: 0,
            ate_max_m: 0,
            rpe_rmse_m: 0,
            loop_closures: 0,
            degeneracy: 0,
            map_points: 0
          }
        }
        this.latestPoseGraph.value = pg
        this.emit('poseGraph', pg)
        break
      }

      case MSG_CAMERA_RGB24: {
        if (buf.byteLength < 32) return
        const width = view.getUint32(20, true)
        const height = view.getUint32(24, true)
        const camSeq = view.getUint32(28, true)
        const expected = width * height * 3
        const available = Math.max(0, buf.byteLength - 32)
        const rgb24 = new Uint8Array(buf, 32, Math.min(expected, available))
        const frame: CameraRgbFrame = {
          timestampNs,
          seq: camSeq,
          width,
          height,
          rgb24
        }
        this.latestCamera.value = frame
        this.emit('cameraFrame', frame)
        break
      }

      case MSG_TELEMETRY_TIMELINE: {
        const parsed = this.decodeJsonPayload<Partial<TelemetryTimelinePayload>>(bytes, 20)
        if (!parsed || !parsed.metrics) return
        const payload: TelemetryTimelinePayload = {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          source_id: parsed.source_id ?? 'slam_demo',
          mode: parsed.mode === 'replay' ? 'replay' : 'live',
          playing: parsed.playing ?? true,
          speed: typeof parsed.speed === 'number' ? parsed.speed : 1,
          cursor_ns: typeof parsed.cursor_ns === 'number' ? parsed.cursor_ns : 0,
          start_ns: typeof parsed.start_ns === 'number' ? parsed.start_ns : 0,
          end_ns: typeof parsed.end_ns === 'number' ? parsed.end_ns : 0,
          marks: Array.isArray(parsed.marks) ? parsed.marks : [],
          metrics: parsed.metrics,
          entities: Array.isArray(parsed.entities) ? parsed.entities : []
        }
        this.latestTelemetry.value = payload
        this.emit('telemetry', payload)
        break
      }

      case MSG_VLA_VLM_OVERLAY: {
        const parsed = this.decodeJsonPayload<Partial<VlaVlmOverlayPayload>>(bytes, 20)
        if (!parsed) return
        const payload: VlaVlmOverlayPayload = {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          prompt: typeof parsed.prompt === 'string' ? parsed.prompt : '',
          policy_name: typeof parsed.policy_name === 'string' ? parsed.policy_name : 'VLA-Policy',
          vlm_latency_ms: typeof parsed.vlm_latency_ms === 'number' ? parsed.vlm_latency_ms : 0,
          vla_latency_ms: typeof parsed.vla_latency_ms === 'number' ? parsed.vla_latency_ms : 0,
          detections_2d: Array.isArray(parsed.detections_2d) ? parsed.detections_2d : [],
          bboxes_3d: Array.isArray(parsed.bboxes_3d) ? parsed.bboxes_3d : [],
          action_chunk: Array.isArray(parsed.action_chunk) ? parsed.action_chunk : []
        }
        this.latestVla.value = payload
        this.emit('vlaOverlay', payload)
        break
      }

      case MSG_COMPRESSED_VIDEO: {
        if (buf.byteLength < 36) return
        const camId = view.getUint8(20)
        const rawCodec = view.getUint8(21)
        const codec = (rawCodec === 1 ? 1 : rawCodec === 2 ? 2 : 0) as 0 | 1 | 2
        const rawKb = view.getUint16(22, true)
        const width = view.getUint32(24, true)
        const height = view.getUint32(28, true)
        const frameSeq = view.getUint32(32, true)
        const data = new Uint8Array(buf, 36)
        const frame: CompressedVideoFrame = {
          timestampNs,
          seq,
          camId,
          codec,
          rawKb,
          width,
          height,
          frameSeq,
          data
        }
        this.latestCompressedCams.value = {
          ...this.latestCompressedCams.value,
          [camId]: frame
        }
        this.emit('compressedVideo', frame)
        break
      }

      case MSG_JOINT_STATES: {
        const parsed = this.decodeJsonPayload<Partial<JointStatesPayload>>(bytes, 20)
        if (!parsed) return
        const rawEe = parsed.ee_target
        const eeTarget: [number, number, number] =
          Array.isArray(rawEe) && rawEe.length >= 3
            ? [Number(rawEe[0]) || 0, Number(rawEe[1]) || 0, Number(rawEe[2]) || 0]
            : [0, 0, 0]
        const payload: JointStatesPayload = {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          robot_id: typeof parsed.robot_id === 'string' ? parsed.robot_id : 'so101_arm',
          names: Array.isArray(parsed.names) ? parsed.names : [],
          positions: Array.isArray(parsed.positions) ? parsed.positions : [],
          velocities: Array.isArray(parsed.velocities) ? parsed.velocities : [],
          efforts: Array.isArray(parsed.efforts) ? parsed.efforts : [],
          ee_target: eeTarget,
          nav_goal: parsed.nav_goal ?? null
        }
        this.latestJointStates.value = payload
        this.emit('jointStates', payload)
        break
      }

      case MSG_GAUSSIAN_SPLATS: {
        if (buf.byteLength < 28) return
        const splatCount = view.getUint32(20, true)
        const flags = view.getUint8(24)
        const reset = (flags & 1) !== 0
        const availableFloats = Math.floor((buf.byteLength - 28) / 4)
        const actualCount = Math.min(splatCount, Math.floor(availableFloats / 14))
        const data = new Float32Array(buf, 28, actualCount * 14)
        const batch: GaussianSplatBatch = {
          timestampNs,
          seq,
          reset,
          splatCount: actualCount,
          data
        }
        this.latestGaussianSplats.value = batch
        this.emit('gaussianSplats', batch)
        break
      }

      default:
        break
    }
  }

  private decodeJsonPayload<T>(bytes: Uint8Array, offset: number): T | null {
    try {
      const jsonText = this.decoder.decode(bytes.subarray(offset))
      return JSON.parse(jsonText) as T
    } catch (err) {
      console.error('[StudioStream] Failed to parse JSON frame:', err)
      return null
    }
  }

  // ==================== REST Helpers ====================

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
    this.extrinsics.value = { ...cfg }
    const res = await this.requestJson<ExtrinsicsConfig>('/api/calibration/extrinsics', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(cfg)
    })
    if (res && typeof res.tx === 'number') {
      this.extrinsics.value = { ...this.extrinsics.value, ...res }
    }
    return res
  }

  async fetchExtrinsics(): Promise<ExtrinsicsConfig | null> {
    const res = await this.requestJson<ExtrinsicsConfig>('/api/calibration/extrinsics')
    if (res && typeof res.tx === 'number') {
      this.extrinsics.value = { ...DEFAULT_EXTRINSICS, ...res }
    }
    return res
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
        return resp.ok
          ? { ok: true }
          : { ok: false, error: `上传失败 (HTTP ${resp.status})` }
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
    await this.requestJson<Record<string, unknown>>('/api/ws/rehydrate', {
      method: 'POST'
    })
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
      {
        method: 'DELETE'
      }
    )
    return Boolean(res && res.ok !== false)
  }

  async openLocalPath(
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

  async setGaussianSplatDensity(count: number): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/3dgs/density', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ count })
    })
  }

  async setVideoCodec(codec: 'jpeg' | 'h264'): Promise<Record<string, unknown> | null> {
    return this.requestJson<Record<string, unknown>>('/api/video/codec', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ codec })
    })
  }

  private normalizeRos2DdsStatus(raw: Record<string, unknown> | null): Ros2DdsStatus | null {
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
      const lastSeenMs =
        typeof rec.last_seen_ms === 'number' ? rec.last_seen_ms : undefined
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

    return {
      ok: raw.ok !== false,
      domain_id: Number(raw.domain_id ?? 0) || 0,
      multicast_active: Boolean(raw.multicast_active ?? raw.active ?? false),
      bind_addr: String(raw.bind_addr ?? raw.listen_addr ?? '239.255.0.1:7400'),
      multicast_group:
        typeof raw.multicast_group === 'string' ? raw.multicast_group : undefined,
      participants,
      topics,
      decoded_count:
        Number(raw.decoded_count ?? raw.samples_decoded ?? raw.submessages_parsed ?? 0) || 0,
      packets_received:
        Number(raw.packets_received ?? raw.rtps_packets_rx ?? raw.packets_rx ?? 0) || 0,
      error: typeof raw.error === 'string' ? raw.error : undefined
    }
  }

  async fetchRos2DdsStatus(): Promise<Ros2DdsStatus | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/ros2/dds/status')
    return this.normalizeRos2DdsStatus(raw)
  }

  async configureRos2Dds(domainId: number): Promise<Ros2DdsStatus | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/ros2/dds/configure', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ domain_id: domainId })
    })
    if (raw && ('participants' in raw || 'bind_addr' in raw || 'multicast_active' in raw)) {
      return this.normalizeRos2DdsStatus(raw)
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

  async decodeRos2Cdr(req: Ros2CdrDecodeRequest): Promise<Ros2CdrDecodeResponse> {
    try {
      const resp = await fetch('/api/ros2/cdr/decode', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          root_type: req.msg_type,
          msg_type: req.msg_type,
          schema: req.schema,
          sample_json: req.payload
        })
      })
      const text = await resp.text()
      if (!text) {
        return resp.ok
          ? { ok: true }
          : { ok: false, error: `CDR 解码失败 (HTTP ${resp.status})` }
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

  private normalizeRos1Topics(rawTopics: unknown): Ros1TopicInfo[] {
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

  private normalizeRos1Status(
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

    const topics = this.normalizeRos1Topics(raw.topics)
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

  async fetchRos1Status(): Promise<Ros1Status | null> {
    const raw = await this.requestJson<Record<string, unknown>>('/api/ros1/status')
    return this.normalizeRos1Status(raw)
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
      const normalized = this.normalizeRos1Status(parsed, uri)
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
          normalized.error ?? (!resp.ok ? `连接 ROS 1 Master 失败 (HTTP ${resp.status})` : undefined)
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
      const topics = this.normalizeRos1Topics(raw.topics)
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

  private toTimestampNs(rawTs: unknown): number {
    const n = Number(rawTs)
    if (!Number.isFinite(n) || n <= 0) return Date.now() * 1_000_000
    if (n < 1e12) return Math.round(n * 1e9)
    if (n < 1e15) return Math.round(n * 1e6)
    return n
  }

  private normalizePointList(rawList: unknown): SignalSamplePoint[] {
    if (!Array.isArray(rawList)) return []
    const pts: SignalSamplePoint[] = []
    for (const entry of rawList) {
      if (Array.isArray(entry) && entry.length >= 2) {
        const val = Number(entry[1])
        if (Number.isFinite(val)) {
          pts.push({ ts_ns: this.toTimestampNs(entry[0]), value: val })
        }
      } else if (entry && typeof entry === 'object') {
        const rec = entry as Record<string, unknown>
        const val = Number(rec.value ?? rec.v ?? rec.y)
        if (Number.isFinite(val)) {
          pts.push({
            ts_ns: this.toTimestampNs(rec.ts_ns ?? rec.timestamp_ns ?? rec.ts_ms ?? rec.ts ?? rec.t),
            value: val
          })
        }
      }
    }
    return pts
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
        const pts = this.normalizePointList(rec.points ?? rec.samples ?? rec.data ?? rec.values)
        if (pts.length > 0) {
          series[name] = pts
        }
      }
    } else if (container && typeof container === 'object') {
      for (const [name, list] of Object.entries(container as Record<string, unknown>)) {
        const pts = this.normalizePointList(list)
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
          ts_ns: this.toTimestampNs(rec.ts_ns ?? rec.timestamp_ns ?? rec.ts_ms ?? rec.ts ?? rec.t),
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
}

export const studioStream = new StudioBinaryClient()
