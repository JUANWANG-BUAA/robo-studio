<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import { pluginRegistry } from '../sdk/registry'
import type { McapFileSummary } from '../sdk/types'

const simpleCarWsUrl = ref('ws://127.0.0.1:8765')
const mcapFiles = ref<McapFileSummary[]>([])
const loadingMcap = ref(false)
const switchingId = ref<string | null>(null)
const feedback = ref('')

const activeSourceId = computed(() => studioStream.latestTelemetry.value?.source_id ?? 'slam_demo')

function formatBytes(bytes: number): string {
  if (bytes >= 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(2)} MB`
  if (bytes >= 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${bytes} B`
}

async function refreshMcap(): Promise<void> {
  loadingMcap.value = true
  try {
    mcapFiles.value = await studioStream.fetchMcapList()
  } finally {
    loadingMcap.value = false
  }
}

async function activateSource(sourceId: string, extra?: { url?: string; mcap_path?: string }): Promise<void> {
  switchingId.value = sourceId
  feedback.value = ''
  try {
    const res = await studioStream.selectSource({
      source_id: sourceId,
      ...extra
    })
    feedback.value = res ? `已切换至 ${sourceId}` : `已发送切换请求：${sourceId}`
  } finally {
    switchingId.value = null
  }
}

onMounted(() => {
  void refreshMcap()
})
</script>

<template>
  <div class="source-panel">
    <div class="source-head">
      <span class="rs-section-label">数据源与协议适配</span>
      <span v-if="feedback" class="source-feedback">{{ feedback }}</span>
    </div>

    <!-- 1. SLAM Benchmark Demo -->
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
        <p class="card-desc">高密度 3D 园区体素建图 + 回环闭合检测 + 雷视融合外参对齐流。</p>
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

    <!-- 2. SimpleCar-RS Live Foxglove -->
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

    <!-- 3. MCAP Offline Replay -->
    <article
      class="source-card"
      :class="{ 'is-active': activeSourceId === 'mcap_replay' }"
    >
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">MCAP 离线时间旅行回放</span>
          <button
            type="button"
            class="rs-btn rs-btn--ghost"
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

    <!-- 4. Protocol SDK Preview -->
    <article class="source-card source-card--sdk">
      <div class="card-top">
        <div class="card-title-row">
          <span class="card-title">Zenoh / ROS2 DDS / SocketCAN 扩展协议</span>
          <span class="rs-badge rs-badge--warn">SDK READY</span>
        </div>
        <p class="card-desc">
          ProtocolPlugin 扩展接口就绪：已注册 {{ pluginRegistry.protocols.value.length }} 个协议适配器，可按统一 RSB1 帧总线接入外部机器人栈。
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
  gap: 8px;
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
