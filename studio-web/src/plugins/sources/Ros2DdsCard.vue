<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { studioStream } from '../../sdk/binaryClient'
import type { Ros2DdsStatus } from '../../sdk/types'
import { formatBytes } from './formatters'

const props = defineProps<{
  activeSourceId: string
  switchingId: string | null
}>()

const emit = defineEmits<{
  (e: 'activate-zenoh', url: string): void
}>()

const zenohRestUrl = ref('http://127.0.0.1:8000')
const ddsStatus = ref<Ros2DdsStatus | null>(null)
const ddsDomainInput = ref<number>(0)
const loadingDds = ref(false)
const configuringDds = ref(false)
const injectingDds = ref(false)
const injectingDdsFrag = ref(false)
const ddsFeedback = ref('')
const ddsError = ref(false)

const isZenohActive = computed(
  () => props.activeSourceId === 'zenoh_ros2' || props.activeSourceId === 'zenoh_ros2_dds'
)

function vendorBadgeClass(vendor: string): string {
  const lower = vendor.toLowerCase()
  if (lower.includes('fast')) return 'rs-badge--blue'
  if (lower.includes('cyclone')) return 'rs-badge--ok'
  if (lower.includes('robostudio')) return 'rs-badge--warn'
  return ''
}

async function refreshDdsStatus(): Promise<void> {
  loadingDds.value = true
  try {
    const res = await studioStream.fetchRos2DdsStatus()
    if (res) {
      ddsStatus.value = res
      ddsDomainInput.value = res.domain_id
    }
  } finally {
    loadingDds.value = false
  }
}

async function applyDdsDomain(): Promise<void> {
  if (configuringDds.value) return
  const domain = Math.max(0, Math.min(232, Math.trunc(Number(ddsDomainInput.value) || 0)))
  ddsDomainInput.value = domain
  configuringDds.value = true
  ddsFeedback.value = ''
  ddsError.value = false
  try {
    const res = await studioStream.configureRos2Dds(domain)
    if (res) {
      ddsStatus.value = res
      ddsFeedback.value = `DDS Domain ID 已切换至 ${res.domain_id} (${res.bind_addr})`
    } else {
      ddsError.value = true
      ddsFeedback.value = '配置 DDS Domain 失败（请确认后端已开启 RTPS 监听）'
    }
  } finally {
    configuringDds.value = false
  }
}

async function injectRtpsDemoPacket(): Promise<void> {
  if (injectingDds.value) return
  injectingDds.value = true
  ddsFeedback.value = ''
  ddsError.value = false
  try {
    const res = await studioStream.injectRos2DdsDemo()
    if (res && res.ok !== false) {
      await refreshDdsStatus()
      ddsFeedback.value = '已注入真实 RTPS SPDP/SEDP/DATA 测试包并完成解包'
    } else {
      ddsError.value = true
      ddsFeedback.value = 'RTPS 测试包注入失败'
    }
  } finally {
    injectingDds.value = false
  }
}

async function injectRtpsFragDemoPacket(): Promise<void> {
  if (injectingDdsFrag.value) return
  injectingDdsFrag.value = true
  ddsFeedback.value = ''
  ddsError.value = false
  try {
    const res = await studioStream.injectRos2DdsFragDemo()
    if (res && res.ok !== false) {
      await refreshDdsStatus()
      const totalBytes =
        typeof res.payload_bytes === 'number'
          ? ` (${formatBytes(res.payload_bytes)})`
          : typeof res.reassembled_bytes === 'number'
            ? ` (${formatBytes(res.reassembled_bytes)})`
            : ''
      ddsFeedback.value = `已完成 RTPS DATA_FRAG (>80KB) 大包分片重组测试${totalBytes}`
    } else {
      ddsError.value = true
      ddsFeedback.value =
        typeof res?.error === 'string'
          ? res.error
          : 'RTPS DATA_FRAG 大包分片注入失败（请确认后端已启用 v0.5 接口）'
    }
  } finally {
    injectingDdsFrag.value = false
  }
}

onMounted(() => {
  void refreshDdsStatus()
})

defineExpose({ refreshDdsStatus })
</script>

<template>
  <!-- Native ROS 2 DDS / RTPS (Zero-Bridge) -->
  <article
    class="source-card"
    :class="{ 'is-active': Boolean(ddsStatus?.multicast_active) }"
  >
    <div class="card-top">
      <div class="card-title-row">
        <span class="card-title">原生 ROS 2 DDS / RTPS (免 Bridge)</span>
        <div class="title-tools">
          <span
            class="rs-badge"
            :class="ddsStatus?.multicast_active ? 'rs-badge--ok' : 'rs-badge--warn'"
          >
            {{ ddsStatus?.multicast_active ? 'MULTICAST ON' : 'STANDBY' }}
          </span>
          <button
            type="button"
            class="rs-btn rs-btn--ghost btn-compact"
            :disabled="loadingDds"
            @click="refreshDdsStatus"
          >
            {{ loadingDds ? '刷新中' : '刷新' }}
          </button>
        </div>
      </div>
      <p class="card-desc">
        纯 Rust 原生 RTPS UDP 组播发现（SPDP / SEDP / DATA CDR），免 rosbridge 与 zenoh-bridge 直连局域网 ROS 2 节点。
      </p>
    </div>

    <div class="dds-config-row">
      <label class="dds-domain-field">
        <span class="dds-field-lbl">Domain ID</span>
        <input
          v-model.number="ddsDomainInput"
          type="number"
          min="0"
          max="232"
          class="rs-input rs-mono dds-domain-input"
        />
      </label>
      <button
        type="button"
        class="rs-btn rs-btn--primary btn-compact"
        :disabled="configuringDds"
        @click="applyDdsDomain"
      >
        {{ configuringDds ? '应用中...' : 'Apply' }}
      </button>
      <button
        type="button"
        class="rs-btn btn-compact"
        :disabled="injectingDds"
        @click="injectRtpsDemoPacket"
      >
        {{ injectingDds ? '注入中...' : '注入真实 RTPS 测试包' }}
      </button>
      <button
        type="button"
        class="rs-btn btn-compact"
        :disabled="injectingDdsFrag"
        @click="injectRtpsFragDemoPacket"
      >
        {{ injectingDdsFrag ? '重组测试中...' : '测试大包分片 (DATA_FRAG >80KB)' }}
      </button>
    </div>

    <div class="dds-metrics rs-mono">
      <span>Bind: {{ ddsStatus?.bind_addr ?? '239.255.0.1:7400' }}</span>
      <span>RTPS 包: {{ ddsStatus?.packets_received ?? 0 }}</span>
      <span>已解包: {{ ddsStatus?.decoded_count ?? 0 }}</span>
      <span class="rs-badge rs-badge--blue" title="RTPS DATA_FRAG 大包分片重组计数">
        分片重组: {{ ddsStatus?.frags_reassembled ?? 0 }}
      </span>
      <span class="rs-badge" title="RTPS HEARTBEAT 子消息计数">
        HB: {{ ddsStatus?.heartbeats_received ?? 0 }}
      </span>
    </div>

    <div v-if="ddsStatus && ddsStatus.participants.length > 0" class="dds-list-block">
      <span class="rs-section-label">发现的 DDS Participants ({{ ddsStatus.participants.length }})</span>
      <div class="dds-item-list">
        <div
          v-for="p in ddsStatus.participants"
          :key="p.guid"
          class="dds-item-row rs-mono"
        >
          <span class="dds-item-name" :title="p.guid">{{ p.name }}</span>
          <span class="rs-badge" :class="vendorBadgeClass(p.vendor)">{{ p.vendor }}</span>
        </div>
      </div>
    </div>

    <div v-if="ddsStatus && ddsStatus.topics.length > 0" class="dds-list-block">
      <span class="rs-section-label">发现的话题 ({{ ddsStatus.topics.length }})</span>
      <div class="dds-item-list">
        <div
          v-for="t in ddsStatus.topics"
          :key="t.name"
          class="dds-item-row rs-mono"
        >
          <span class="dds-item-name" :title="t.typeName">{{ t.name }}</span>
          <span class="dds-topic-type">{{ t.typeName }}</span>
          <span class="rs-badge rs-badge--ok">{{ t.count }}</span>
        </div>
      </div>
    </div>

    <span v-if="ddsFeedback" class="drop-status" :class="{ 'is-error': ddsError }">
      {{ ddsFeedback }}
    </span>
  </article>

  <!-- ROS 2 / Zenoh Native Bridge -->
  <article class="source-card" :class="{ 'is-active': isZenohActive }">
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
        @click="emit('activate-zenoh', zenohRestUrl)"
      >
        {{ switchingId === 'zenoh_ros2' ? '连接中...' : '连接 Zenoh / ROS2' }}
      </button>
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

.dds-config-row {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}

.dds-domain-field {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}

.dds-field-lbl {
  font-size: 10px;
  color: var(--text-soft);
  white-space: nowrap;
}

.dds-domain-input {
  width: 58px;
  height: 22px;
  padding: 0 6px;
  font-size: 10.5px;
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

.dds-list-block {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.dds-item-list {
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.dds-item-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 3px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
  min-width: 0;
}

.dds-item-name {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--text);
}

.dds-topic-type {
  color: var(--text-faint);
  font-size: 9.5px;
  max-width: 110px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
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
</style>
