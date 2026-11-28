<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import { pluginRegistry } from '../sdk/registry'
import type { OpenDatasetSummary } from '../sdk/types'
import McapStreamCard from './sources/McapStreamCard.vue'
import Ros1BridgeCard from './sources/Ros1BridgeCard.vue'
import Ros2DdsCard from './sources/Ros2DdsCard.vue'
import {
  formatBadgeClass,
  formatBytes,
  formatDisplayBadge,
  formatPointsOrFrames
} from './sources/formatters'

const simpleCarWsUrl = ref('ws://127.0.0.1:8765')
const datasets = ref<OpenDatasetSummary[]>([])
const datasetDir = ref('')
const loadingDatasets = ref(false)
const switchingId = ref<string | null>(null)
const activeDatasetId = ref<string | null>(null)
const feedback = ref('')
const feedbackError = ref(false)

// Local upload & zero-copy path state
const fileInputRef = ref<HTMLInputElement | null>(null)
const isDragging = ref(false)
const uploading = ref(false)
const uploadFeedback = ref('')
const uploadError = ref(false)
const localPathInput = ref('')
const openingLocalPath = ref(false)
const localPathFeedback = ref('')
const localPathError = ref(false)

const mcapCardRef = ref<InstanceType<typeof McapStreamCard> | null>(null)
const activeSourceId = computed(() => studioStream.latestTelemetry.value?.source_id ?? 'slam_demo')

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
    await Promise.all([refreshDatasets(), mcapCardRef.value?.refreshStreamStats()])
    if (res.dataset) {
      activeDatasetId.value = res.dataset.id
      feedback.value = `已零拷贝加载 ${res.dataset.name}`
      feedbackError.value = false
    }
  } finally {
    openingLocalPath.value = false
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
      void mcapCardRef.value?.refreshStreamStats()
    } else {
      activeDatasetId.value = null
      feedback.value = res ? `已切换至 ${sourceId}` : `已发送切换请求：${sourceId}`
      if (sourceId === 'mcap_replay') {
        void mcapCardRef.value?.refreshStreamStats()
      }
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

function onDrop(evt: DragEvent): void {
  isDragging.value = false
  const file = evt.dataTransfer?.files?.[0]
  void handleUploadFile(file)
}

onMounted(() => {
  void refreshDatasets()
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

    <!-- 1. Open Datasets Benchmark Section -->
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
          一键加载标准开源点云与轨迹数据（PCD-LZF / KITTI-SE3 / TUM-6DoF / MCAP / ROS 1 .bag），即时接入 3D 视口与精度审计。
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
        @dragover.prevent="isDragging = true"
        @dragleave.prevent="isDragging = false"
        @drop.prevent="onDrop"
      >
        <input
          ref="fileInputRef"
          type="file"
          class="hidden-file-input"
          accept=".pcd,.ply,.bin,.txt,.mcap,.bag"
          @change="onFileInputChange"
        />
        <span class="drop-title">
          {{ uploading ? '正在上传并解析本地数据...' : '拖拽或点击上传本地数据集' }}
        </span>
        <span class="drop-formats rs-mono">.pcd / .ply / .bin / .txt / .mcap / .bag (ROS 1 v2.0)</span>
        <span v-if="uploadFeedback" class="drop-status" :class="{ 'is-error': uploadError }">
          {{ uploadFeedback }}
        </span>
      </div>

      <!-- Zero-Copy Local Absolute Path Open -->
      <div class="local-path-box">
        <span class="rs-section-label">本地大文件零拷贝直开 (open_path)</span>
        <form class="url-row" @submit.prevent="handleOpenLocalPath">
          <input
            v-model="localPathInput"
            type="text"
            class="rs-input rs-mono url-input"
            placeholder="输入本地绝对路径 .mcap / .bag / .pcd / .ply / .txt"
          />
          <button
            type="submit"
            class="rs-btn rs-btn--primary btn-compact"
            :disabled="openingLocalPath || !localPathInput.trim()"
          >
            {{ openingLocalPath ? '打开中...' : '零拷贝直开' }}
          </button>
        </form>
        <span v-if="localPathFeedback" class="drop-status" :class="{ 'is-error': localPathError }">
          {{ localPathFeedback }}
        </span>
      </div>
    </article>

    <!-- 2. SLAM Benchmark Demo -->
    <article class="source-card" :class="{ 'is-active': activeSourceId === 'slam_demo' }">
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">SLAM 基准演示</span>
          <span class="rs-badge" :class="activeSourceId === 'slam_demo' ? 'rs-badge--ok' : ''">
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
    <article class="source-card" :class="{ 'is-active': activeSourceId === 'foxglove_simplecar' }">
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

    <!-- 4. MCAP Offline Replay & Out-of-Core LRU Stream Card -->
    <McapStreamCard
      ref="mcapCardRef"
      :active-source-id="activeSourceId"
      :switching-id="switchingId"
      @play-mcap="(path) => activateSource('mcap_replay', { mcap_path: path })"
    />

    <!-- 5. Native ROS 2 DDS / RTPS + Zenoh Bridge Cards -->
    <Ros2DdsCard
      :active-source-id="activeSourceId"
      :switching-id="switchingId"
      @activate-zenoh="(url) => activateSource('zenoh_ros2', { url })"
    />

    <!-- 6. Native ROS 1 Master / TCPROS & .bag v2.0 Card -->
    <Ros1BridgeCard @bag-loaded="refreshDatasets" />

    <!-- 7. Protocol SDK Overview -->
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

.card-top,
.dataset-list {
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.card-title-row,
.dataset-top,
.dataset-foot,
.card-actions {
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

.dataset-item,
.local-path-box {
  padding: 6px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.dataset-item.is-selected {
  border-color: var(--signal-blue);
  background: var(--surface-active);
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

.dataset-cat,
.card-proto,
.drop-formats {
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

.drop-status {
  margin-top: 2px;
  font-size: 10px;
  color: var(--signal-ok);

  &.is-error {
    color: var(--signal-danger);
  }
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

.sdk-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
</style>
