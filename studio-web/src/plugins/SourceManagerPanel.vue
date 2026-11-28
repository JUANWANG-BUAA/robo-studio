<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import { pluginRegistry } from '../sdk/registry'
import type { McapFileSummary, OpenDatasetSummary } from '../sdk/types'

const simpleCarWsUrl = ref('ws://127.0.0.1:8765')
const zenohRestUrl = ref('http://127.0.0.1:8000')
const mcapFiles = ref<McapFileSummary[]>([])
const datasets = ref<OpenDatasetSummary[]>([])
const datasetDir = ref('')
const loadingMcap = ref(false)
const loadingDatasets = ref(false)
const switchingId = ref<string | null>(null)
const activeDatasetId = ref<string | null>(null)
const feedback = ref('')
const feedbackError = ref(false)

// Local upload state
const fileInputRef = ref<HTMLInputElement | null>(null)
const isDragging = ref(false)
const uploading = ref(false)
const uploadFeedback = ref('')
const uploadError = ref(false)

// Local zero-copy path open state
const localPathInput = ref('')
const openingLocalPath = ref(false)
const localPathFeedback = ref('')
const localPathError = ref(false)

const activeSourceId = computed(() => studioStream.latestTelemetry.value?.source_id ?? 'slam_demo')
const isZenohActive = computed(
  () => activeSourceId.value === 'zenoh_ros2' || activeSourceId.value === 'zenoh_ros2_dds'
)

function formatBytes(bytes: number): string {
  if (bytes >= 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(2)} MB`
  if (bytes >= 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${bytes} B`
}

function formatPointsOrFrames(ds: OpenDatasetSummary): string {
  const n = ds.points_or_frames
  if (!n || n <= 0) return ''
  const unit = ds.category === 'pointcloud' ? 'pts' : ds.category === 'trajectory' ? 'poses' : 'msgs'
  if (n >= 1000) return `${(n / 1000).toFixed(1)}k ${unit}`
  return `${n} ${unit}`
}

function formatBadgeClass(ds: OpenDatasetSummary): string {
  if (ds.category === 'pointcloud') return 'rs-badge--blue'
  if (ds.category === 'trajectory') return 'rs-badge--ok'
  return 'rs-badge--warn'
}

function formatDisplayBadge(ds: OpenDatasetSummary): string {
  const lowerName = ds.name.toLowerCase()
  const lowerFmt = ds.format.toLowerCase()
  if (
    lowerName.includes('ros2_humble_zstd_cdr') ||
    (lowerFmt.includes('mcap') && (lowerFmt.includes('zstd') || lowerFmt.includes('cdr')))
  ) {
    return ds.format.includes('zstd+CDR') ? ds.format : 'mcap_v0 (zstd+CDR)'
  }
  return ds.format
}

async function handleOpenLocalPath(): Promise<void> {
  const targetPath = localPathInput.value.trim()
  if (!targetPath || openingLocalPath.value) return
  openingLocalPath.value = true
  localPathFeedback.value = '正在零拷贝打开本地文件...'
  localPathError.value = false
  try {
    const res = await studioStream.openLocalPath(targetPath)
    if (!res.ok) {
      localPathError.value = true
      localPathFeedback.value = res.error ?? '打开失败，请确认绝对路径存在且格式受支持'
      return
    }
    localPathFeedback.value = `零拷贝已直开：${res.dataset?.name ?? targetPath}`
    await refreshDatasets()
    if (res.dataset) {
      activeDatasetId.value = res.dataset.id
      feedback.value = `已零拷贝加载 ${res.dataset.name}`
      feedbackError.value = false
    }
  } finally {
    openingLocalPath.value = false
  }
}

async function refreshDatasets(): Promise<void> {
  loadingDatasets.value = true
  try {
    const res = await studioStream.fetchDatasets()
    datasets.value = res.datasets
    datasetDir.value = res.dir
  } finally {
    loadingDatasets.value = false
  }
}

async function refreshMcap(): Promise<void> {
  loadingMcap.value = true
  try {
    mcapFiles.value = await studioStream.fetchMcapList()
  } finally {
    loadingMcap.value = false
  }
}

async function activateSource(
  sourceId: string,
  extra?: { url?: string; mcap_path?: string; dataset_id?: string; path?: string }
): Promise<void> {
  switchingId.value = extra?.dataset_id ? `ds:${extra.dataset_id}` : sourceId
  feedback.value = ''
  feedbackError.value = false
  try {
    const res = await studioStream.selectSource({
      source_id: sourceId,
      ...extra
    })
    if (sourceId === 'open_dataset' && extra?.dataset_id) {
      activeDatasetId.value = extra.dataset_id
      feedback.value = res ? `已加载数据集 ${extra.dataset_id}` : `已请求加载 ${extra.dataset_id}`
    } else {
      activeDatasetId.value = null
      feedback.value = res ? `已切换至 ${sourceId}` : `已发送切换请求：${sourceId}`
    }
  } finally {
    switchingId.value = null
  }
}

function triggerFilePicker(): void {
  fileInputRef.value?.click()
}

async function handleUploadFile(file: File | undefined): Promise<void> {
  if (!file) return
  uploading.value = true
  uploadFeedback.value = `正在上传 ${file.name} (${formatBytes(file.size)})...`
  uploadError.value = false
  try {
    const res = await studioStream.uploadDataset(file)
    if (!res.ok) {
      uploadError.value = true
      uploadFeedback.value = res.error ?? '上传失败，请检查文件格式'
      return
    }
    uploadFeedback.value = `上传成功：${res.dataset?.name ?? file.name}`
    await refreshDatasets()
    if (res.dataset) {
      await activateSource('open_dataset', {
        dataset_id: res.dataset.id,
        path: res.dataset.path
      })
    }
  } finally {
    uploading.value = false
  }
}

function onFileInputChange(evt: Event): void {
  const input = evt.target as HTMLInputElement
  const file = input.files?.[0]
  void handleUploadFile(file)
  input.value = ''
}

function onDragOver(): void {
  isDragging.value = true
}

function onDragLeave(): void {
  isDragging.value = false
}

function onDrop(evt: DragEvent): void {
  isDragging.value = false
  const file = evt.dataTransfer?.files?.[0]
  void handleUploadFile(file)
}

onMounted(() => {
  void Promise.all([refreshDatasets(), refreshMcap()])
})
</script>

<template>
  <div class="source-panel">
    <div class="source-head">
      <span class="rs-section-label">数据源与开源数据集</span>
      <span v-if="feedback" class="source-feedback" :class="{ 'is-error': feedbackError }">
        {{ feedback }}
      </span>
    </div>

    <!-- 1. Open Datasets Benchmark Section (Prominent) -->
    <article
      class="source-card"
      :class="{ 'is-active': activeSourceId === 'open_dataset' }"
    >
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">开源数据集实测区</span>
          <div class="title-tools">
            <span v-if="activeSourceId === 'open_dataset'" class="rs-badge rs-badge--ok">
              实测中
            </span>
            <button
              type="button"
              class="rs-btn rs-btn--ghost btn-compact"
              :disabled="loadingDatasets"
              @click="refreshDatasets"
            >
              {{ loadingDatasets ? '扫描中...' : '刷新' }}
            </button>
          </div>
        </div>
        <p class="card-desc">
          一键加载标准开源点云与轨迹数据（PCD-LZF / KITTI-SE3 / TUM-6DoF / MCAP），即时接入 3D 视口与精度审计。
        </p>
      </div>

      <div v-if="datasets.length === 0" class="mcap-empty">
        {{ loadingDatasets ? '正在扫描后端数据集目录...' : '暂无已发现数据集（点击刷新请求 /api/datasets/list）。' }}
      </div>

      <div v-else class="dataset-list">
        <div
          v-for="ds in datasets"
          :key="ds.id"
          class="dataset-item"
          :class="{ 'is-selected': activeSourceId === 'open_dataset' && activeDatasetId === ds.id }"
        >
          <div class="dataset-top">
            <span class="dataset-name rs-mono" :title="ds.path">{{ ds.name }}</span>
            <span class="rs-badge dataset-fmt-badge" :class="formatBadgeClass(ds)">
              {{ formatDisplayBadge(ds) }}
            </span>
          </div>
          <div class="dataset-meta rs-mono">
            <span>{{ formatBytes(ds.size_bytes) }}</span>
            <span v-if="formatPointsOrFrames(ds)">{{ formatPointsOrFrames(ds) }}</span>
            <span v-if="ds.gt_path" class="gt-tag">含 GT</span>
          </div>
          <div v-if="ds.summary_text" class="dataset-summary">{{ ds.summary_text }}</div>
          <div class="dataset-foot">
            <span class="dataset-cat rs-mono">{{ ds.category }}</span>
            <button
              type="button"
              class="rs-btn rs-btn--primary btn-compact"
              :disabled="switchingId === `ds:${ds.id}`"
              @click="activateSource('open_dataset', { dataset_id: ds.id, path: ds.path })"
            >
              {{ switchingId === `ds:${ds.id}` ? '加载中...' : '加载' }}
            </button>
          </div>
        </div>
      </div>

      <!-- Drag & Drop / Local File Upload Zone -->
      <div
        class="upload-dropzone"
        :class="{ 'is-dragging': isDragging, 'is-uploading': uploading }"
        role="button"
        tabindex="0"
        @click="triggerFilePicker"
        @keydown.enter.prevent="triggerFilePicker"
        @dragover.prevent="onDragOver"
        @dragleave.prevent="onDragLeave"
        @drop.prevent="onDrop"
      >
        <input
          ref="fileInputRef"
          type="file"
          class="hidden-file-input"
          accept=".pcd,.ply,.bin,.txt,.mcap"
          @change="onFileInputChange"
        />
        <span class="drop-title">
          {{ uploading ? '正在上传并解析本地数据...' : '拖拽或点击上传本地数据集' }}
        </span>
        <span class="drop-formats rs-mono">.pcd / .ply / .bin / .txt / .mcap</span>
        <span
          v-if="uploadFeedback"
          class="drop-status"
          :class="{ 'is-error': uploadError }"
        >
          {{ uploadFeedback }}
        </span>
      </div>

      <!-- Zero-Copy Local Absolute Path Open (Tauri / Multi-GB files) -->
      <div class="local-path-box">
        <span class="rs-section-label">本地大文件零拷贝直开 (open_path)</span>
        <form class="url-row" @submit.prevent="handleOpenLocalPath">
          <input
            v-model="localPathInput"
            type="text"
            class="rs-input rs-mono url-input"
            placeholder="输入本地绝对路径 .mcap / .pcd / .ply / .txt"
          />
          <button
            type="submit"
            class="rs-btn rs-btn--primary btn-compact"
            :disabled="openingLocalPath || !localPathInput.trim()"
          >
            {{ openingLocalPath ? '打开中...' : '零拷贝直开' }}
          </button>
        </form>
        <span
          v-if="localPathFeedback"
          class="drop-status"
          :class="{ 'is-error': localPathError }"
        >
          {{ localPathFeedback }}
        </span>
      </div>
    </article>

    <!-- 2. SLAM Benchmark Demo -->
    <article
      class="source-card"
      :class="{ 'is-active': activeSourceId === 'slam_demo' }"
    >
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">SLAM 基准演示</span>
          <span
            class="rs-badge"
            :class="activeSourceId === 'slam_demo' ? 'rs-badge--ok' : ''"
          >
            {{ activeSourceId === 'slam_demo' ? '运行中' : 'DEMO' }}
          </span>
        </div>
        <p class="card-desc">高密度 3D 园区体素建图 + 回环闭合 + VLA 规划轨迹 + 雷视融合外参流。</p>
      </div>
      <div class="card-actions">
        <span class="rs-mono card-proto">RSB1 / Internal</span>
        <button
          type="button"
          class="rs-btn rs-btn--primary"
          :disabled="switchingId === 'slam_demo'"
          @click="activateSource('slam_demo')"
        >
          {{ activeSourceId === 'slam_demo' ? '重新启动演示' : '切换为演示源' }}
        </button>
      </div>
    </article>

    <!-- 3. SimpleCar-RS Live Foxglove -->
    <article
      class="source-card"
      :class="{ 'is-active': activeSourceId === 'foxglove_simplecar' }"
    >
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">SimpleCar-RS 实车直连</span>
          <span
            class="rs-badge"
            :class="activeSourceId === 'foxglove_simplecar' ? 'rs-badge--ok' : 'rs-badge--blue'"
          >
            {{ activeSourceId === 'foxglove_simplecar' ? '已连接' : 'WS :8765' }}
          </span>
        </div>
        <p class="card-desc">通过 Foxglove WebSocket 接入实车遥测、里程计与云台/升降状态。</p>
      </div>
      <div class="url-row">
        <input
          v-model="simpleCarWsUrl"
          type="text"
          class="rs-input rs-mono url-input"
          placeholder="ws://127.0.0.1:8765"
        />
        <button
          type="button"
          class="rs-btn rs-btn--primary"
          :disabled="switchingId === 'foxglove_simplecar'"
          @click="activateSource('foxglove_simplecar', { url: simpleCarWsUrl })"
        >
          连接实车
        </button>
      </div>
    </article>

    <!-- 4. MCAP Offline Replay -->
    <article
      class="source-card"
      :class="{ 'is-active': activeSourceId === 'mcap_replay' }"
    >
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">MCAP 离线时间旅行回放</span>
          <button
            type="button"
            class="rs-btn rs-btn--ghost btn-compact"
            :disabled="loadingMcap"
            @click="refreshMcap"
          >
            {{ loadingMcap ? '扫描中...' : '刷新列表' }}
          </button>
        </div>
        <p class="card-desc">加载本地录制 `.mcap` 数据包，配合底部时间轴倍速回放与标记跳转。</p>
      </div>

      <div v-if="mcapFiles.length === 0" class="mcap-empty">
        暂无可用 .mcap 文件（点击刷新向后端请求 /api/mcap/list）。
      </div>

      <div v-else class="mcap-list">
        <div v-for="file in mcapFiles" :key="file.path" class="mcap-item">
          <div class="mcap-info">
            <div class="mcap-name rs-mono">{{ file.name }}</div>
            <div class="mcap-meta rs-mono">
              <span>{{ formatBytes(file.size_bytes) }}</span>
              <span>{{ file.duration_s.toFixed(1) }}s</span>
              <span>{{ file.message_count }} msgs</span>
            </div>
            <div v-if="file.topics.length > 0" class="mcap-topics">
              <span v-for="topic in file.topics.slice(0, 4)" :key="topic" class="rs-badge">
                {{ topic }}
              </span>
              <span v-if="file.topics.length > 4" class="rs-badge">
                +{{ file.topics.length - 4 }}
              </span>
            </div>
          </div>
          <button
            type="button"
            class="rs-btn rs-btn--primary"
            :disabled="switchingId === 'mcap_replay'"
            @click="activateSource('mcap_replay', { mcap_path: file.path })"
          >
            加载并回放
          </button>
        </div>
      </div>
    </article>

    <!-- 5. ROS 2 / Zenoh Native Bridge -->
    <article
      class="source-card"
      :class="{ 'is-active': isZenohActive }"
    >
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">ROS 2 / Zenoh 原生桥接</span>
          <span
            class="rs-badge"
            :class="isZenohActive ? 'rs-badge--ok' : 'rs-badge--blue'"
          >
            {{ isZenohActive ? '已桥接' : 'ZENOH / CDR' }}
          </span>
        </div>
        <p class="card-desc">
          通过 Zenoh REST 桥接直连 ROS 2 Humble / Iron 话题流（PointCloud2 / TF / JointStates / 多路压缩视频），免中间转换。
        </p>
      </div>
      <div class="url-row">
        <input
          v-model="zenohRestUrl"
          type="text"
          class="rs-input rs-mono url-input"
          placeholder="http://127.0.0.1:8000"
        />
        <button
          type="button"
          class="rs-btn rs-btn--primary"
          :disabled="switchingId === 'zenoh_ros2'"
          @click="activateSource('zenoh_ros2', { url: zenohRestUrl })"
        >
          {{ switchingId === 'zenoh_ros2' ? '连接中...' : '连接 Zenoh / ROS2' }}
        </button>
      </div>
    </article>

    <!-- 6. Protocol SDK Overview -->
    <article class="source-card source-card--sdk">
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">ProtocolPlugin 协议适配总览</span>
          <span class="rs-badge rs-badge--warn">SDK READY</span>
        </div>
        <p class="card-desc">
          ProtocolPlugin 扩展接口就绪：已注册 {{ pluginRegistry.protocols.value.length }} 个协议适配器，统一汇聚至 RSB1 帧总线。
        </p>
      </div>
      <div class="sdk-chips">
        <span
          v-for="proto in pluginRegistry.protocols.value"
          :key="proto.id"
          class="rs-badge"
        >
          {{ proto.id }}
        </span>
      </div>
    </article>
  </div>
</template>

<style scoped lang="scss">
.source-panel {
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

.source-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.source-feedback {
  font-size: 11px;
  color: var(--signal-ok);

  &.is-error {
    color: var(--signal-danger);
  }
}

.source-card {
  padding: 9px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  display: flex;
  flex-direction: column;
  gap: 8px;

  &.is-active {
    border-color: var(--signal-blue);
  }

  &--sdk {
    border-style: dashed;
  }
}

.card-top {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.card-title-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.title-tools {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}

.btn-compact {
  height: 22px;
  padding: 0 7px;
  font-size: 10px;
}

.card-title {
  font-size: 12px;
  font-weight: 600;
  color: var(--text);
}

.card-desc {
  margin: 0;
  font-size: 11px;
  color: var(--text-soft);
}

.dataset-list {
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.dataset-item {
  padding: 6px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  gap: 4px;

  &.is-selected {
    border-color: var(--signal-blue);
    background: var(--surface-active);
  }
}

.dataset-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.dataset-name {
  font-size: 11px;
  font-weight: 600;
  color: var(--text);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.dataset-fmt-badge {
  flex-shrink: 0;
}

.local-path-box {
  padding: 7px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.dataset-meta {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 8px;
  font-size: 10px;
  color: var(--text-faint);
}

.gt-tag {
  color: var(--signal-ok);
}

.dataset-summary {
  font-size: 10px;
  color: var(--text-soft);
  line-height: 1.35;
}

.dataset-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.dataset-cat {
  font-size: 10px;
  color: var(--text-faint);
}

.upload-dropzone {
  padding: 10px 8px;
  border-radius: var(--radius-xs);
  border: 1px dashed var(--line-strong);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 3px;
  text-align: center;
  cursor: pointer;
  transition: border-color 0.14s ease, background-color 0.14s ease;

  &:hover,
  &.is-dragging {
    border-color: var(--signal-blue);
    background: var(--surface-active);
  }

  &.is-uploading {
    opacity: 0.75;
    cursor: wait;
  }
}

.hidden-file-input {
  display: none;
}

.drop-title {
  font-size: 11px;
  font-weight: 500;
  color: var(--text);
}

.drop-formats {
  font-size: 10px;
  color: var(--text-faint);
}

.drop-status {
  margin-top: 2px;
  font-size: 10px;
  color: var(--signal-ok);

  &.is-error {
    color: var(--signal-danger);
  }
}

.card-actions {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.card-proto {
  font-size: 10px;
  color: var(--text-faint);
}

.url-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

.url-input {
  flex: 1;
  min-width: 0;
}

.mcap-empty {
  padding: 8px;
  border-radius: var(--radius-xs);
  background: var(--panel);
  color: var(--text-faint);
  font-size: 11px;
}

.mcap-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.mcap-item {
  padding: 7px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  align-items: stretch;
  gap: 6px;

  > .rs-btn {
    align-self: flex-end;
  }
}

.mcap-info {
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.mcap-name {
  font-size: 11px;
  font-weight: 600;
  color: var(--text);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.mcap-meta {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 10px;
  color: var(--text-faint);
}

.mcap-topics,
.sdk-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
</style>
