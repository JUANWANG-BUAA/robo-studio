import { ref, shallowRef, type Ref, type ShallowRef } from 'vue'
import type {
  CameraRgbFrame,
  CompressedVideoFrame,
  DiyAlertEntry,
  ExtrinsicsConfig,
  GaussianSplatBatch,
  IkSolution,
  JointStatesPayload,
  LiveScanFrame,
  PoseGraphPayload,
  StudioStreamEvents,
  TelemetryTimelinePayload,
  TfBatch,
  UrdfPresetId,
  VlaVlmOverlayPayload
} from './types'
import { DEFAULT_EXTRINSICS, studioApi } from './apiClient'
import { createEmptyRsbStats, decodeRsbFrame, type RsbFrameStat } from './wireDecoder'

export {
  DEFAULT_EXTRINSICS,
  studioApi,
  type DatasetListResponse,
  type DatasetUploadResponse,
  type SimpleCarProxyOptions,
  type SourceSelectRequest,
  type TimelineControlRequest
} from './apiClient'

export {
  MSG_CAMERA_RGB24,
  MSG_COMPRESSED_VIDEO,
  MSG_GAUSSIAN_SPLATS,
  MSG_JOINT_STATES,
  MSG_LIVE_SCAN_POINTS,
  MSG_POSE_GRAPH,
  MSG_TELEMETRY_TIMELINE,
  MSG_TF_BATCH,
  MSG_VLA_VLM_OVERLAY,
  MSG_VOXEL_CHUNK_DELTA
} from './wireDecoder'

type EventHandler<K extends keyof StudioStreamEvents> = (payload: StudioStreamEvents[K]) => void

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
  readonly latestIkSolution: Ref<IkSolution | null> = ref(null)
  readonly latestGaussianSplats: ShallowRef<GaussianSplatBatch | null> = shallowRef(null)
  readonly activeUrdfPreset: Ref<UrdfPresetId> = ref('so101_mesh')
  readonly activeUrdfXml: Ref<string | null> = ref(null)
  readonly extrinsics: Ref<ExtrinsicsConfig> = ref({ ...DEFAULT_EXTRINSICS })
  readonly selectedKeyframeId: Ref<number | null> = ref(null)
  readonly rsbStats: Ref<Record<number, RsbFrameStat>> = ref(createEmptyRsbStats())
  readonly diyAlerts: Ref<DiyAlertEntry[]> = ref([])

  /** Set by Viewport3DPanel on mount so DevInspectorPanel can trigger 1-click PNG capture */
  viewportSnapshotCallback: (() => string | null) | null = null

  private ws: WebSocket | null = null
  private shouldReconnect = false
  private reconnectDelayMs = 500
  private reconnectTimer: number | null = null
  private bwTimer: number | null = null
  private bytesInWindow = 0
  private readonly rsbStatsAcc: Record<number, RsbFrameStat> = createEmptyRsbStats()
  private lastStatsFlushMs = 0
  private readonly listeners: { [K in keyof StudioStreamEvents]: Set<EventHandler<K>> } = {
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

  // ==================== REST Delegates (studioApi) ====================
  readonly fetchHealth = studioApi.fetchHealth.bind(studioApi)
  readonly controlTimeline = studioApi.controlTimeline.bind(studioApi)
  readonly selectSource = studioApi.selectSource.bind(studioApi)
  readonly fetchSources = studioApi.fetchSources.bind(studioApi)
  readonly fetchMcapList = studioApi.fetchMcapList.bind(studioApi)
  readonly fetchDatasets = studioApi.fetchDatasets.bind(studioApi)
  readonly fetchStreamStats = studioApi.fetchStreamStats.bind(studioApi)
  readonly uploadDataset = studioApi.uploadDataset.bind(studioApi)
  readonly openDatasetPath = studioApi.openDatasetPath.bind(studioApi)
  readonly openLocalPath = studioApi.openLocalPath.bind(studioApi)
  readonly setVlaPrompt = studioApi.setVlaPrompt.bind(studioApi)
  readonly fetchDebugStats = studioApi.fetchDebugStats.bind(studioApi)
  readonly requestRehydrate = studioApi.requestRehydrate.bind(studioApi)
  readonly proxySimpleCar = studioApi.proxySimpleCar.bind(studioApi)
  readonly fetchSimpleCarState = studioApi.fetchSimpleCarState.bind(studioApi)
  readonly sendNavGoal = studioApi.sendNavGoal.bind(studioApi)
  readonly setRobotJoints = studioApi.setRobotJoints.bind(studioApi)
  readonly fetchOctreeStats = studioApi.fetchOctreeStats.bind(studioApi)
  readonly setOctreeLod = studioApi.setOctreeLod.bind(studioApi)
  readonly sliceEpisode = studioApi.sliceEpisode.bind(studioApi)
  readonly fetchDiyPlugins = studioApi.fetchDiyPlugins.bind(studioApi)
  readonly saveDiyPlugin = studioApi.saveDiyPlugin.bind(studioApi)
  readonly deleteDiyPlugin = studioApi.deleteDiyPlugin.bind(studioApi)
  readonly uploadUrdfAsset = studioApi.uploadUrdfAsset.bind(studioApi)
  readonly setSplatDensity = studioApi.setSplatDensity.bind(studioApi)
  readonly setGaussianSplatDensity = studioApi.setGaussianSplatDensity.bind(studioApi)
  readonly setVideoCodec = studioApi.setVideoCodec.bind(studioApi)
  readonly fetchRos2DdsStatus = studioApi.fetchRos2DdsStatus.bind(studioApi)
  readonly configureRos2Dds = studioApi.configureRos2Dds.bind(studioApi)
  readonly injectRos2DdsDemo = studioApi.injectRos2DdsDemo.bind(studioApi)
  readonly injectRos2DdsFragDemo = studioApi.injectRos2DdsFragDemo.bind(studioApi)
  readonly decodeRos2Cdr = studioApi.decodeRos2Cdr.bind(studioApi)
  readonly fetchRos1Status = studioApi.fetchRos1Status.bind(studioApi)
  readonly connectRos1Master = studioApi.connectRos1Master.bind(studioApi)
  readonly loadRos1DemoBag = studioApi.loadRos1DemoBag.bind(studioApi)
  readonly subscribeRos1Topic = studioApi.subscribeRos1Topic.bind(studioApi)
  readonly fetchSignals = studioApi.fetchSignals.bind(studioApi)
  readonly ingestScalars = studioApi.ingestScalars.bind(studioApi)

  async solveRobotIk(
    target: [number, number, number],
    seedJoints?: number[]
  ): Promise<IkSolution> {
    const res = await studioApi.solveRobotIk(target, seedJoints)
    if (res.ok) {
      this.latestIkSolution.value = res
    }
    return res
  }

  on<K extends keyof StudioStreamEvents>(event: K, fn: EventHandler<K>): () => void {
    this.listeners[event].add(fn)
    return () => {
      this.listeners[event].delete(fn)
    }
  }

  pushDiyAlert(level: 'info' | 'warn' | 'error', source: string, msg: string): void {
    const entry: DiyAlertEntry = { ts: formatNowTs(), level, source, msg }
    const next = [...this.diyAlerts.value, entry]
    this.diyAlerts.value = next.length > 120 ? next.slice(next.length - 120) : next
  }

  clearDiyAlerts(): void {
    this.diyAlerts.value = []
  }

  resetRsbStats(): void {
    for (const key of Object.keys(this.rsbStatsAcc)) {
      delete this.rsbStatsAcc[Number(key)]
    }
    Object.assign(this.rsbStatsAcc, createEmptyRsbStats())
    this.rsbStats.value = createEmptyRsbStats()
  }

  async saveExtrinsics(cfg: ExtrinsicsConfig): Promise<ExtrinsicsConfig | null> {
    this.extrinsics.value = { ...cfg }
    const res = await studioApi.saveExtrinsics(cfg)
    if (res && typeof res.tx === 'number') {
      this.extrinsics.value = { ...this.extrinsics.value, ...res }
    }
    return res
  }

  async fetchExtrinsics(): Promise<ExtrinsicsConfig | null> {
    const res = await studioApi.fetchExtrinsics()
    if (res && typeof res.tx === 'number') {
      this.extrinsics.value = { ...DEFAULT_EXTRINSICS, ...res }
    }
    return res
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
      const snapshot: Record<number, RsbFrameStat> = {}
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
        if (this.ws === ws) this.ws = null
        if (this.connected.value) {
          this.connected.value = false
          this.emit('connected', false)
        }
        this.wsRxBytesPerSec.value = 0
        if (this.shouldReconnect) this.scheduleReconnect(customUrl)
      }
    } catch (err) {
      console.error('[StudioStream] WebSocket open failed:', err)
      if (this.shouldReconnect) this.scheduleReconnect(customUrl)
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
      if (this.shouldReconnect) this.connect(customUrl)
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
    const decoded = decodeRsbFrame(buf)
    if (!decoded) return

    this.bytesInWindow += decoded.byteLength
    this.wsRxFrames.value += 1
    this.recordRsbStat(decoded.msgType, decoded.byteLength)

    switch (decoded.kind) {
      case 'voxelDelta':
        this.emit('voxelDelta', decoded.payload)
        break
      case 'liveScan':
        this.latestScan.value = decoded.payload
        this.emit('liveScan', decoded.payload)
        break
      case 'tfBatch':
        this.latestTf.value = decoded.payload
        this.emit('tfBatch', decoded.payload)
        break
      case 'poseGraph':
        this.latestPoseGraph.value = decoded.payload
        this.emit('poseGraph', decoded.payload)
        break
      case 'cameraFrame':
        this.latestCamera.value = decoded.payload
        this.emit('cameraFrame', decoded.payload)
        break
      case 'telemetry':
        this.latestTelemetry.value = decoded.payload
        this.emit('telemetry', decoded.payload)
        break
      case 'vlaOverlay':
        this.latestVla.value = decoded.payload
        this.emit('vlaOverlay', decoded.payload)
        break
      case 'compressedVideo':
        this.latestCompressedCams.value = {
          ...this.latestCompressedCams.value,
          [decoded.payload.camId]: decoded.payload
        }
        this.emit('compressedVideo', decoded.payload)
        break
      case 'jointStates':
        this.latestJointStates.value = decoded.payload
        this.emit('jointStates', decoded.payload)
        break
      case 'gaussianSplats':
        this.latestGaussianSplats.value = decoded.payload
        this.emit('gaussianSplats', decoded.payload)
        break
      default:
        break
    }
  }
}

export const studioStream = new StudioBinaryClient()
