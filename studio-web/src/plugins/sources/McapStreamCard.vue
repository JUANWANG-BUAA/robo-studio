<script setup lang="ts">
import { onMounted, ref } from 'vue'
import { studioStream } from '../../sdk/binaryClient'
import type { DatasetStreamStats, McapFileSummary } from '../../sdk/types'
import { formatBytes } from './formatters'

defineProps<{
  activeSourceId: string
  switchingId: string | null
}>()

const emit = defineEmits<{
  (e: 'play-mcap', mcapPath: string): void
}>()

const mcapFiles = ref<McapFileSummary[]>([])
const loadingMcap = ref(false)
const streamStats = ref<DatasetStreamStats | null>(null)
const loadingStreamStats = ref(false)

function formatRamBudget(stats: DatasetStreamStats): string {
  if (typeof stats.ram_budget_mb === 'number' && Number.isFinite(stats.ram_budget_mb)) {
    return `${stats.ram_budget_mb.toFixed(1)} MB`
  }
  if (typeof stats.ram_budget_bytes === 'number' && Number.isFinite(stats.ram_budget_bytes)) {
    return formatBytes(stats.ram_budget_bytes)
  }
  return '—'
}

async function refreshStreamStats(): Promise<void> {
  loadingStreamStats.value = true
  try {
    streamStats.value = await studioStream.fetchStreamStats()
  } finally {
    loadingStreamStats.value = false
  }
}

async function refreshMcap(): Promise<void> {
  loadingMcap.value = true
  try {
    const [files] = await Promise.all([studioStream.fetchMcapList(), refreshStreamStats()])
    mcapFiles.value = files
  } finally {
    loadingMcap.value = false
  }
}

onMounted(() => {
  void refreshMcap()
})

defineExpose({ refreshMcap, refreshStreamStats })
</script>

<template>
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

    <!-- Out-of-Core MCAP Disk Streaming Index (LRU Cache) Status Strip -->
    <div class="stream-lru-strip">
      <div class="stream-lru-head">
        <span class="rs-section-label">超大包磁盘流式索引 (LRU Cache)</span>
        <div class="title-tools">
          <span class="rs-badge" :class="streamStats?.active ? 'rs-badge--ok' : ''">
            {{ streamStats?.active ? 'STREAMING' : 'STANDBY' }}
          </span>
          <button
            type="button"
            class="rs-btn rs-btn--ghost btn-compact"
            :disabled="loadingStreamStats"
            @click="refreshStreamStats"
          >
            {{ loadingStreamStats ? '查询中' : '状态' }}
          </button>
        </div>
      </div>
      <div v-if="streamStats && streamStats.active" class="dds-metrics rs-mono">
        <span>File: {{ formatBytes(streamStats.file_bytes) }}</span>
        <span>Chunks: {{ streamStats.total_chunks }}</span>
        <span class="rs-badge rs-badge--blue">
          LRU {{ streamStats.cached_chunks }}/{{ streamStats.max_cached_chunks }}
        </span>
        <span class="rs-badge rs-badge--ok">
          Hit/Miss {{ streamStats.cache_hits }}/{{ streamStats.cache_misses }}
        </span>
        <span class="rs-badge">
          RAM {{ formatRamBudget(streamStats) }}
        </span>
      </div>
      <div v-else class="stream-lru-idle">
        未处于大体积 MCAP 磁盘流式回放模式（加载 .mcap 后自动展示 LRU 分块缓存命中率与内存预算）。
      </div>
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
          @click="emit('play-mcap', file.path)"
        >
          加载并回放
        </button>
      </div>
    </div>
  </article>
</template>

<style scoped lang="scss">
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

.stream-lru-strip {
  padding: 6px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.stream-lru-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.stream-lru-idle {
  font-size: 10px;
  color: var(--text-faint);
  line-height: 1.35;
}

.dds-metrics {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px 8px;
  padding: 4px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
  color: var(--text-soft);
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

.mcap-topics {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
</style>
