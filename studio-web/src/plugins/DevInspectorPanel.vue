<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  MSG_CAMERA_RGB24,
  MSG_COMPRESSED_VIDEO,
  MSG_GAUSSIAN_SPLATS,
  MSG_JOINT_STATES,
  MSG_LIVE_SCAN_POINTS,
  MSG_POSE_GRAPH,
  MSG_TELEMETRY_TIMELINE,
  MSG_TF_BATCH,
  MSG_VLA_VLM_OVERLAY,
  MSG_VOXEL_CHUNK_DELTA,
  studioStream
} from '../sdk/binaryClient'
import type { DebugStatsPayload, Ros2CdrDecodeResponse } from '../sdk/types'

interface RsbRowDef {
  code: number
  hex: string
  name: string
}

const RSB_TYPES: ReadonlyArray<RsbRowDef> = [
  { code: MSG_VOXEL_CHUNK_DELTA, hex: '0x01', name: 'VoxelChunkDelta' },
  { code: MSG_LIVE_SCAN_POINTS, hex: '0x02', name: 'LiveScanPoints' },
  { code: MSG_TF_BATCH, hex: '0x03', name: 'TfBatch' },
  { code: MSG_POSE_GRAPH, hex: '0x04', name: 'PoseGraph' },
  { code: MSG_CAMERA_RGB24, hex: '0x05', name: 'CameraRgb24' },
  { code: MSG_TELEMETRY_TIMELINE, hex: '0x06', name: 'TelemetryTimeline' },
  { code: MSG_VLA_VLM_OVERLAY, hex: '0x07', name: 'VlaVlmOverlay' },
  { code: MSG_COMPRESSED_VIDEO, hex: '0x08', name: 'CompressedVideo' },
  { code: MSG_JOINT_STATES, hex: '0x09', name: 'JointStates' },
  { code: MSG_GAUSSIAN_SPLATS, hex: '0x0A', name: 'GaussianSplats' }
]

const DEFAULT_ROS2_TOPIC_MAP: Record<string, string> = {
  '/map/voxels': '/slam/global_map',
  '/lidar/scan': '/livox/lidar',
  '/camera/rgb': '/camera/color/image_raw',
  '/slam/pose_graph': '/slam/pose_graph',
  '/tf': '/tf',
  '/vla/plan_and_semantics': '/vla/action_chunk'
}

const debugStats = ref<DebugStatsPayload | null>(null)
const refreshing = ref(false)
const actionFeedback = ref('')

// ROS 2 Dynamic .msg CDR Reflection Workbench state
const cdrMsgType = ref('robostudio_msgs/ImuDiag')
const cdrSchemaText = ref(`std_msgs/Header header
float64[3] accel
float64[3] gyro
string status
float32[] temps
bool calibrated`)
const cdrPayloadText = ref(
  JSON.stringify(
    {
      header: {
        stamp: { sec: 1732772400, nanosec: 125000000 },
        frame_id: 'imu_link'
      },
      accel: [0.042, -0.018, 9.807],
      gyro: [0.0012, -0.0034, 0.0158],
      status: 'NOMINAL_LOCK',
      temps: [36.4, 38.1, 41.2],
      calibrated: true
    },
    null,
    2
  )
)
const cdrRunning = ref(false)
const cdrResult = ref<Ros2CdrDecodeResponse | null>(null)
const cdrErrorMsg = ref('')

async function runDynamicCdrDecode(): Promise<void> {
  if (cdrRunning.value) return
  cdrErrorMsg.value = ''
  let parsedPayload: Record<string, unknown>
  try {
    const raw = JSON.parse(cdrPayloadText.value) as unknown
    if (!raw || typeof raw !== 'object' || Array.isArray(raw)) {
      cdrErrorMsg.value = '示例 JSON 必须是对象结构'
      return
    }
    parsedPayload = raw as Record<string, unknown>
  } catch (err) {
    cdrErrorMsg.value = `JSON 语法错误: ${err instanceof Error ? err.message : String(err)}`
    return
  }

  cdrRunning.value = true
  try {
    const res = await studioStream.decodeRos2Cdr({
      msg_type: cdrMsgType.value.trim() || 'robostudio_msgs/ImuDiag',
      schema: cdrSchemaText.value,
      payload: parsedPayload
    })
    cdrResult.value = res
    if (!res.ok) {
      cdrErrorMsg.value = res.error ?? 'CDR 编码/反射解码失败'
    } else {
      showFeedback(`动态 CDR 反射完成 (${res.cdr_bytes ?? 0} B)`)
    }
  } finally {
    cdrRunning.value = false
  }
}

const cdrDecodedJsonPretty = computed(() => {
  if (!cdrResult.value?.decoded) return ''
  try {
    return JSON.stringify(cdrResult.value.decoded, null, 2)
  } catch {
    return String(cdrResult.value.decoded)
  }
})

let feedbackTimer: number | null = null
let pollTimer: number | null = null

function showFeedback(msg: string): void {
  actionFeedback.value = msg
  if (feedbackTimer !== null) window.clearTimeout(feedbackTimer)
  feedbackTimer = window.setTimeout(() => {
    actionFeedback.value = ''
    feedbackTimer = null
  }, 2600)
}

async function refreshDebugStats(): Promise<void> {
  refreshing.value = true
  try {
    const res = await studioStream.fetchDebugStats()
    if (res) {
      debugStats.value = res
    }
  } finally {
    refreshing.value = false
  }
}

const rsbRows = computed(() => {
  const stats = studioStream.rsbStats.value
  let totalBytes = 0
  for (const t of RSB_TYPES) {
    totalBytes += stats[t.code]?.bytes ?? 0
  }
  return RSB_TYPES.map((t) => {
    const entry = stats[t.code] ?? { count: 0, bytes: 0 }
    const sharePct = totalBytes > 0 ? (entry.bytes / totalBytes) * 100 : 0
    return {
      ...t,
      count: entry.count,
      kb: entry.bytes / 1024,
      sharePct
    }
  })
})

const throughputText = computed(() => {
  const bps = studioStream.wsRxBytesPerSec.value
  if (bps >= 1024 * 1024) return `${(bps / (1024 * 1024)).toFixed(2)} MB/s`
  return `${(bps / 1024).toFixed(1)} KB/s`
})

const ros2TopicRows = computed(() => {
  const merged = {
    ...DEFAULT_ROS2_TOPIC_MAP,
    ...(debugStats.value?.ros2_topic_map ?? {})
  }
  return Object.entries(merged).map(([entityPath, rosTopic]) => ({
    entityPath,
    rosTopic
  }))
})

const worldToBaseTf = computed(() => {
  const batch = studioStream.latestTf.value
  if (batch && batch.transforms.length > 0) {
    const exact =
      batch.transforms.find(
        (tr) => (tr.parent === 'world' || tr.parent === 'map') && tr.child === 'base_link'
      ) ??
      batch.transforms.find((tr) => tr.child === 'base_link') ??
      batch.transforms[0]

    if (exact) {
      return {
        parent: exact.parent,
        child: exact.child,
        t: exact.t,
        q: exact.q
      }
    }
  }

  const m = studioStream.latestTelemetry.value?.metrics
  const yaw = ((m?.yaw_deg ?? 0) * Math.PI) / 180
  return {
    parent: 'world',
    child: 'base_link',
    t: [m?.odom_x ?? 0, m?.odom_y ?? 0, m?.odom_z ?? 0] as [number, number, number],
    q: [0, 0, Math.sin(yaw * 0.5), Math.cos(yaw * 0.5)] as [number, number, number, number]
  }
})

const se3MatrixRows = computed<number[][]>(() => {
  const [tx, ty, tz] = worldToBaseTf.value.t
  const [rx, ry, rz, rw] = worldToBaseTf.value.q
  const norm = Math.hypot(rx, ry, rz, rw) || 1
  const x = rx / norm
  const y = ry / norm
  const z = rz / norm
  const w = rw / norm

  const r00 = 1 - 2 * (y * y + z * z)
  const r01 = 2 * (x * y - z * w)
  const r02 = 2 * (x * z + y * w)

  const r10 = 2 * (x * y + z * w)
  const r11 = 1 - 2 * (x * x + z * z)
  const r12 = 2 * (y * z - x * w)

  const r20 = 2 * (x * z - y * w)
  const r21 = 2 * (y * z + x * w)
  const r22 = 1 - 2 * (x * x + y * y)

  return [
    [r00, r01, r02, tx],
    [r10, r11, r12, ty],
    [r20, r21, r22, tz],
    [0, 0, 0, 1]
  ]
})

function exportDiagnosticReport(): void {
  const snapshot = {
    generated_at: new Date().toISOString(),
    active_source:
      debugStats.value?.active_source ??
      studioStream.latestTelemetry.value?.source_id ??
      'unknown',
    debug_stats: debugStats.value,
    metrics: studioStream.latestTelemetry.value?.metrics ?? null,
    pose_graph_stats: studioStream.latestPoseGraph.value?.stats ?? null,
    extrinsics: studioStream.extrinsics.value,
    rsb1_stats: studioStream.rsbStats.value,
    tf_world_base: {
      ...worldToBaseTf.value,
      matrix_4x4: se3MatrixRows.value
    },
    vla_summary: studioStream.latestVla.value
      ? {
          prompt: studioStream.latestVla.value.prompt,
          policy_name: studioStream.latestVla.value.policy_name,
          vlm_latency_ms: studioStream.latestVla.value.vlm_latency_ms,
          vla_latency_ms: studioStream.latestVla.value.vla_latency_ms,
          detections_2d: studioStream.latestVla.value.detections_2d.length,
          bboxes_3d: studioStream.latestVla.value.bboxes_3d.length,
          action_steps: studioStream.latestVla.value.action_chunk.length
        }
      : null,
    diy_alerts: studioStream.diyAlerts.value
  }

  const json = JSON.stringify(snapshot, null, 2)
  const blob = new Blob([json], { type: 'application/json;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = `robostudio-diagnostics-${Date.now()}.json`
  a.click()
  URL.revokeObjectURL(url)
  void navigator.clipboard?.writeText(json).catch(() => {})
  showFeedback('诊断报告 .json 已导出')
}

function capturePaperPng(): void {
  const fn = studioStream.viewportSnapshotCallback
  if (!fn) {
    showFeedback('请先打开 3D 视口面板再截图')
    return
  }
  const dataUrl = fn()
  if (!dataUrl) {
    showFeedback('3D 视口截图失败')
    return
  }
  const a = document.createElement('a')
  a.href = dataUrl
  a.download = `robostudio-3d-figure-${Date.now()}.png`
  a.click()
  showFeedback('已导出 3D 论文高清图 .png')
}

onMounted(() => {
  void refreshDebugStats()
  pollTimer = window.setInterval(() => {
    void refreshDebugStats()
  }, 5000)
})

onBeforeUnmount(() => {
  if (pollTimer !== null) window.clearInterval(pollTimer)
  if (feedbackTimer !== null) window.clearTimeout(feedbackTimer)
})
</script>

<template>
  <div class="inspector-panel">
    <!-- Top Dev Assist Action Strip -->
    <div class="inspector-actions">
      <div class="action-buttons">
        <button type="button" class="rs-btn rs-btn--primary" @click="exportDiagnosticReport">
          导出诊断报告 (.json)
        </button>
        <button type="button" class="rs-btn" @click="capturePaperPng">
          截取 3D 论文图 (.png)
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--ghost"
          :disabled="refreshing"
          @click="refreshDebugStats"
        >
          {{ refreshing ? '刷新中...' : '刷新剖析' }}
        </button>
      </div>
      <span v-if="actionFeedback" class="action-feedback">{{ actionFeedback }}</span>
    </div>

    <!-- Section 1: Binary Stream Profiler (RSB1 0x01..0x0A) -->
    <section class="insp-section">
      <div class="section-head">
        <span class="rs-section-label">RSB1 二进制帧剖析 (0x01..0x0A)</span>
        <div class="head-badges">
          <span class="rs-badge rs-badge--blue">{{ throughputText }}</span>
          <span v-if="debugStats" class="rs-badge rs-badge--ok">
            WS {{ debugStats.ws_clients }} · {{ debugStats.uptime_s.toFixed(0) }}s
          </span>
        </div>
      </div>

      <div v-if="debugStats" class="backend-summary rs-mono">
        <span>源: {{ debugStats.active_source }}</span>
        <span>模式: {{ debugStats.mode }}</span>
        <span>广播帧: {{ debugStats.frames_broadcast }}</span>
        <span>体素: {{ debugStats.map_voxels.toLocaleString('en-US') }}</span>
      </div>
      <div v-if="debugStats?.last_parse_info" class="parse-info rs-mono">
        解析信息: {{ debugStats.last_parse_info }}
      </div>

      <table class="prof-table rs-mono">
        <thead>
          <tr>
            <th>类型</th>
            <th>协议帧名</th>
            <th class="num">帧数</th>
            <th class="num">累计 KB</th>
            <th>占比</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="row in rsbRows" :key="row.code">
            <td class="td-hex">{{ row.hex }}</td>
            <td class="td-name">{{ row.name }}</td>
            <td class="num">{{ row.count }}</td>
            <td class="num">{{ row.kb.toFixed(1) }}</td>
            <td class="td-bar">
              <div class="share-track">
                <div class="share-fill" :style="{ width: `${Math.min(100, row.sharePct)}%` }" />
              </div>
            </td>
          </tr>
        </tbody>
      </table>
    </section>

    <!-- Section 2: Live SE(3) TF Matrix Inspector -->
    <section class="insp-section">
      <div class="section-head">
        <span class="rs-section-label">实时 SE(3) 位姿变换矩阵</span>
        <span class="rs-badge rs-mono">{{ worldToBaseTf.parent }} → {{ worldToBaseTf.child }}</span>
      </div>

      <div class="tf-vectors rs-mono">
        <span>
          t = [{{ worldToBaseTf.t[0].toFixed(3) }}, {{ worldToBaseTf.t[1].toFixed(3) }},
          {{ worldToBaseTf.t[2].toFixed(3) }}] m
        </span>
        <span>
          q = [{{ worldToBaseTf.q[0].toFixed(3) }}, {{ worldToBaseTf.q[1].toFixed(3) }},
          {{ worldToBaseTf.q[2].toFixed(3) }}, {{ worldToBaseTf.q[3].toFixed(3) }}]
        </span>
      </div>

      <div class="se3-grid rs-mono">
        <template v-for="(row, rIdx) in se3MatrixRows" :key="rIdx">
          <span
            v-for="(val, cIdx) in row"
            :key="`${rIdx}-${cIdx}`"
            class="se3-cell"
            :class="{
              'is-trans': cIdx === 3 && rIdx < 3,
              'is-bottom': rIdx === 3
            }"
          >
            {{ val >= 0 ? ' ' : '' }}{{ val.toFixed(3) }}
          </span>
        </template>
      </div>
    </section>

    <!-- Section 3: ROS 2 / Zenoh Topic Mapping -->
    <section class="insp-section">
      <div class="section-head">
        <span class="rs-section-label">ROS 2 / Zenoh 标准 Topic 映射表</span>
        <span class="rs-badge">{{ ros2TopicRows.length }} 通道</span>
      </div>

      <div class="topic-list rs-mono">
        <div v-for="item in ros2TopicRows" :key="item.entityPath" class="topic-row">
          <span class="topic-ent">{{ item.entityPath }}</span>
          <span class="topic-arrow">↔</span>
          <span class="topic-ros">{{ item.rosTopic }}</span>
        </div>
      </div>
    </section>

    <!-- Section 4: ROS 2 Dynamic .msg CDR Reflection Workbench -->
    <section class="insp-section">
      <div class="section-head">
        <span class="rs-section-label">ROS 2 动态 .msg CDR 反射</span>
        <div class="head-badges">
          <span v-if="cdrResult?.ok && cdrResult.cdr_bytes !== undefined" class="rs-badge rs-badge--ok">
            {{ cdrResult.cdr_bytes }} B CDR
          </span>
          <span v-if="cdrResult?.numeric_series?.length" class="rs-badge rs-badge--blue">
            {{ cdrResult.numeric_series.length }} 数值序列
          </span>
        </div>
      </div>

      <div class="cdr-type-row">
        <input
          v-model="cdrMsgType"
          type="text"
          class="rs-input rs-mono cdr-type-input"
          placeholder="pkg/MsgName"
        />
        <button
          type="button"
          class="rs-btn rs-btn--primary cdr-run-btn"
          :disabled="cdrRunning"
          @click="runDynamicCdrDecode"
        >
          {{ cdrRunning ? '编解码中...' : '编码 CDR & 动态反射解码' }}
        </button>
      </div>

      <div class="cdr-editors">
        <label class="cdr-field">
          <span class="cdr-field-label">.msg Schema 定义</span>
          <textarea
            v-model="cdrSchemaText"
            class="cdr-textarea rs-mono"
            rows="6"
            spellcheck="false"
          />
        </label>
        <label class="cdr-field">
          <span class="cdr-field-label">示例 JSON 载荷</span>
          <textarea
            v-model="cdrPayloadText"
            class="cdr-textarea rs-mono"
            rows="6"
            spellcheck="false"
          />
        </label>
      </div>

      <div v-if="cdrErrorMsg" class="cdr-error">{{ cdrErrorMsg }}</div>

      <div v-if="cdrResult?.ok" class="cdr-output-stack">
        <div v-if="cdrResult.cdr_hex" class="cdr-out-block">
          <span class="cdr-field-label">CDR 字节流 Hex 预览 ({{ cdrResult.cdr_bytes ?? 0 }} bytes)</span>
          <pre class="cdr-pre cdr-hex rs-mono">{{ cdrResult.cdr_hex }}</pre>
        </div>

        <div v-if="cdrDecodedJsonPretty" class="cdr-out-block">
          <span class="cdr-field-label">动态反射解码 JSON 树</span>
          <pre class="cdr-pre rs-mono">{{ cdrDecodedJsonPretty }}</pre>
        </div>

        <div v-if="cdrResult.numeric_series && cdrResult.numeric_series.length > 0" class="cdr-out-block">
          <span class="cdr-field-label">提取的数值遥测序列</span>
          <div class="cdr-series-grid rs-mono">
            <div
              v-for="pt in cdrResult.numeric_series"
              :key="pt.path"
              class="cdr-series-row"
            >
              <span class="cdr-series-path">{{ pt.path }}</span>
              <span class="cdr-series-val">{{ pt.value.toFixed(4) }}</span>
            </div>
          </div>
        </div>
      </div>
    </section>
  </div>
</template>

<style scoped lang="scss">
.inspector-panel {
  width: 100%;
  height: 100%;
  min-height: 0;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  background: var(--panel);
  overflow-y: auto;
}

.inspector-actions {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.action-buttons {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
}

.action-feedback {
  font-size: 11px;
  color: var(--signal-ok);
}

.insp-section {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  flex-wrap: wrap;
}

.head-badges {
  display: flex;
  align-items: center;
  gap: 4px;
}

.backend-summary {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  font-size: 10px;
  color: var(--text-soft);
}

.parse-info {
  padding: 4px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
  color: var(--text-soft);
  word-break: break-word;
}

.prof-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 10px;

  th,
  td {
    padding: 3px 5px;
    border-bottom: 1px solid var(--line);
    text-align: left;
    white-space: nowrap;
  }

  th {
    color: var(--text-faint);
    font-weight: 500;
  }

  .num {
    text-align: right;
  }
}

.td-hex {
  color: var(--signal-blue);
  font-weight: 600;
}

.td-name {
  color: var(--text);
}

.td-bar {
  width: 56px;
}

.share-track {
  width: 52px;
  height: 5px;
  border-radius: 2px;
  background: var(--panel-soft);
  overflow: hidden;
}

.share-fill {
  height: 100%;
  background: var(--signal-blue);
}

.tf-vectors {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 10px;
  color: var(--text-soft);
}

.se3-grid {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 3px;
  padding: 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
}

.se3-cell {
  text-align: right;
  padding: 2px 4px;
  border-radius: 2px;
  color: var(--text);
  background: var(--bg);

  &.is-trans {
    color: var(--signal-warn);
  }

  &.is-bottom {
    color: var(--text-faint);
  }
}

.topic-list {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 10px;
}

.topic-row {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 16px minmax(0, 1fr);
  align-items: center;
  gap: 4px;
  padding: 4px 6px;
  border-radius: var(--radius-xs);
  background: var(--panel);
}

.topic-ent {
  color: var(--text);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.topic-arrow {
  text-align: center;
  color: var(--text-faint);
}

.topic-ros {
  color: var(--signal-ok);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.cdr-type-row {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}

.cdr-type-input {
  flex: 1;
  min-width: 120px;
  height: 24px;
  font-size: 10.5px;
}

.cdr-run-btn {
  height: 24px;
  padding: 0 8px;
  font-size: 10.5px;
}

.cdr-editors {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(160px, 1fr));
  gap: 6px;
}

.cdr-field {
  display: flex;
  flex-direction: column;
  gap: 3px;
  min-width: 0;
}

.cdr-field-label {
  font-size: 10px;
  color: var(--text-faint);
}

.cdr-textarea {
  width: 100%;
  min-height: 86px;
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  color: var(--text);
  font-size: 10px;
  line-height: 1.4;
  resize: vertical;
}

.cdr-error {
  font-size: 10.5px;
  color: var(--signal-danger);
}

.cdr-output-stack {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.cdr-out-block {
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.cdr-pre {
  margin: 0;
  padding: 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  color: var(--text-soft);
  font-size: 10px;
  line-height: 1.38;
  max-height: 140px;
  overflow: auto;
  white-space: pre-wrap;
  word-break: break-all;

  &.cdr-hex {
    color: var(--signal-blue);
    max-height: 76px;
  }
}

.cdr-series-grid {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
}

.cdr-series-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.cdr-series-path {
  color: var(--text-soft);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.cdr-series-val {
  color: var(--signal-ok);
  font-weight: 600;
  flex-shrink: 0;
}
</style>
