<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { studioStream } from '../../sdk/binaryClient'
import type { Ros1DemoBagResult, Ros1Status, Ros1TopicInfo } from '../../sdk/types'

const emit = defineEmits<{
  (e: 'bag-loaded'): void
}>()

const ros1MasterUri = ref('http://127.0.0.1:11311')
const ros1Status = ref<Ros1Status | null>(null)
const ros1DemoResult = ref<Ros1DemoBagResult | null>(null)
const loadingRos1 = ref(false)
const connectingRos1 = ref(false)
const loadingRos1Bag = ref(false)
const subscribingTopic = ref<string | null>(null)
const subscribedTopics = ref<Record<string, boolean>>({})
const ros1Feedback = ref('')
const ros1Error = ref(false)

const visibleTopics = computed<Ros1TopicInfo[]>(() => {
  if (ros1Status.value?.topics.length) return ros1Status.value.topics
  return ros1DemoResult.value?.topics ?? []
})

async function refreshRos1Status(): Promise<void> {
  loadingRos1.value = true
  try {
    const res = await studioStream.fetchRos1Status()
    if (res) {
      ros1Status.value = res
      if (res.master_uri) {
        ros1MasterUri.value = res.master_uri
      }
    }
  } finally {
    loadingRos1.value = false
  }
}

async function connectRos1(): Promise<void> {
  if (connectingRos1.value) return
  const uri = ros1MasterUri.value.trim() || 'http://127.0.0.1:11311'
  ros1MasterUri.value = uri
  connectingRos1.value = true
  ros1Feedback.value = ''
  ros1Error.value = false
  try {
    const res = await studioStream.connectRos1Master(uri)
    ros1Status.value = res
    if (res.ok && res.connected) {
      ros1Feedback.value = `已连接 ROS 1 Master (${res.nodes.length} 节点 / ${res.topics.length} 话题)`
    } else {
      ros1Error.value = true
      ros1Feedback.value =
        res.error ||
        res.message ||
        `未检测到运行中的 roscore (${uri})，可点击下方按钮加载 .bag v2.0 实测样例`
    }
  } finally {
    connectingRos1.value = false
  }
}

async function subscribeTopic(topic: Ros1TopicInfo): Promise<void> {
  if (subscribingTopic.value === topic.name) return
  subscribingTopic.value = topic.name
  ros1Feedback.value = `正在通过 TCPROS 订阅 ${topic.name}...`
  ros1Error.value = false
  try {
    const res = await studioStream.subscribeRos1Topic(topic.name, topic.msgType)
    if (res.ok) {
      subscribedTopics.value = {
        ...subscribedTopics.value,
        [topic.name]: true
      }
      ros1Feedback.value =
        res.message ?? `已订阅 TCPROS 话题 ${topic.name} (${res.msg_type ?? topic.msgType})`
    } else {
      ros1Error.value = true
      ros1Feedback.value = res.error ?? `订阅 TCPROS 话题 ${topic.name} 失败`
    }
  } finally {
    subscribingTopic.value = null
  }
}

async function triggerRos1DemoBag(): Promise<void> {
  if (loadingRos1Bag.value) return
  loadingRos1Bag.value = true
  ros1Feedback.value = '正在生成并原生解析 #ROSBAG V2.0 实测样例...'
  ros1Error.value = false
  try {
    const res = await studioStream.loadRos1DemoBag()
    ros1DemoResult.value = res
    if (res.ok) {
      const pts = res.points_emitted !== undefined ? ` · ${res.points_emitted} 点` : ''
      const sigs = res.scalars_emitted !== undefined ? ` · ${res.scalars_emitted} 标量` : ''
      ros1Feedback.value = `已解析 #ROSBAG V2.0：${res.records} 条记录 / ${res.topics.length} 个话题${pts}${sigs}（已推流至 3D 视口与信号示波器）`
      await refreshRos1Status()
      emit('bag-loaded')
    } else {
      ros1Error.value = true
      ros1Feedback.value = res.error ?? '加载 ROS 1 .bag v2.0 样例失败（请确认后端已启用 Wave 2 接口）'
    }
  } finally {
    loadingRos1Bag.value = false
  }
}

onMounted(() => {
  void refreshRos1Status()
})

defineExpose({ refreshRos1Status })
</script>

<template>
  <article
    class="source-card"
    :class="{ 'is-active': Boolean(ros1Status?.connected || ros1DemoResult?.ok) }"
  >
    <div class="card-top">
      <div class="card-title-row">
        <span class="card-title">原生 ROS 1 Master / .bag v2.0 (双栖兼容)</span>
        <div class="title-tools">
          <span
            class="rs-badge"
            :class="
              ros1Status?.connected
                ? 'rs-badge--ok'
                : ros1DemoResult?.ok
                  ? 'rs-badge--blue'
                  : ''
            "
          >
            {{
              ros1Status?.connected
                ? 'MASTER ON'
                : ros1DemoResult?.ok
                  ? 'BAG V2.0'
                  : 'OFFLINE'
            }}
          </span>
          <button
            type="button"
            class="rs-btn rs-btn--ghost btn-compact"
            :disabled="loadingRos1"
            @click="refreshRos1Status"
          >
            {{ loadingRos1 ? '刷新中' : '刷新' }}
          </button>
        </div>
      </div>
      <p class="card-desc">
        零 rospy/roscpp 依赖直连 ROS 1 Melodic/Noetic XML-RPC Master &amp; TCPROS，并支持离线原生解析 #ROSBAG V2.0 数据包。
      </p>
    </div>

    <form class="url-row" @submit.prevent="connectRos1">
      <input
        v-model="ros1MasterUri"
        type="text"
        class="rs-input rs-mono url-input"
        placeholder="http://127.0.0.1:11311"
        aria-label="ROS_MASTER_URI"
      />
      <button
        type="submit"
        class="rs-btn rs-btn--primary btn-compact"
        :disabled="connectingRos1"
      >
        {{ connectingRos1 ? '连接中...' : '连接 ROS 1 Master' }}
      </button>
    </form>

    <div class="ros1-actions-row">
      <button
        type="button"
        class="rs-btn btn-compact"
        :disabled="loadingRos1Bag"
        @click="triggerRos1DemoBag"
      >
        {{ loadingRos1Bag ? '生成并解析中...' : '加载 ROS 1 .bag v2.0 实测样例' }}
      </button>
      <span v-if="ros1DemoResult?.ok" class="rs-mono ros1-bag-summary">
        {{ ros1DemoResult.records }} records · {{ ros1DemoResult.topics.length }} topics
        <template v-if="ros1DemoResult.points_emitted !== undefined">
          · {{ ros1DemoResult.points_emitted }} pts
        </template>
      </span>
    </div>

    <div v-if="ros1Status && !ros1Status.connected && !ros1DemoResult?.ok" class="ros1-offline-hint">
      当前未检测到运行中的 roscore（{{ ros1Status.master_uri }}）；可直接点击上方按钮生成并解析真实 #ROSBAG V2.0 样例包。
    </div>

    <div v-if="ros1Status && ros1Status.nodes.length > 0" class="dds-list-block">
      <span class="rs-section-label">发现的 ROS 1 节点 ({{ ros1Status.nodes.length }})</span>
      <div class="sdk-chips">
        <span
          v-for="nodeName in ros1Status.nodes.slice(0, 10)"
          :key="nodeName"
          class="rs-badge rs-badge--ok"
        >
          {{ nodeName }}
        </span>
        <span v-if="ros1Status.nodes.length > 10" class="rs-badge">
          +{{ ros1Status.nodes.length - 10 }}
        </span>
      </div>
    </div>

    <div v-if="visibleTopics.length > 0" class="dds-list-block">
      <span class="rs-section-label">ROS 1 话题 ({{ visibleTopics.length }})</span>
      <div class="dds-item-list">
        <div
          v-for="t in visibleTopics"
          :key="t.name"
          class="dds-item-row rs-mono"
        >
          <span class="dds-item-name" :title="t.msgType">{{ t.name }}</span>
          <span class="dds-topic-type">{{ t.msgType }}</span>
          <span v-if="t.count !== undefined" class="rs-badge rs-badge--ok">{{ t.count }}</span>
          <button
            type="button"
            class="rs-btn btn-topic-sub"
            :class="subscribedTopics[t.name] ? 'rs-btn--ok' : 'rs-btn--primary'"
            :disabled="subscribingTopic === t.name"
            :title="`通过 TCPROS 订阅 ${t.name}`"
            @click="subscribeTopic(t)"
          >
            {{
              subscribingTopic === t.name
                ? '订阅中...'
                : subscribedTopics[t.name]
                  ? '已订阅 TCPROS'
                  : '订阅 TCPROS'
            }}
          </button>
        </div>
      </div>
    </div>

    <span v-if="ros1Feedback" class="drop-status" :class="{ 'is-error': ros1Error }">
      {{ ros1Feedback }}
    </span>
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

.btn-topic-sub {
  height: 20px;
  padding: 0 6px;
  font-size: 9.5px;
  flex-shrink: 0;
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

.url-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

.url-input {
  flex: 1;
  min-width: 0;
}

.ros1-actions-row {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
}

.ros1-bag-summary {
  font-size: 10px;
  color: var(--signal-blue);
}

.ros1-offline-hint {
  font-size: 10px;
  color: var(--text-faint);
  padding: 5px 7px;
  border-radius: var(--radius-xs);
  border: 1px dashed var(--line-strong);
  background: var(--panel);
  line-height: 1.4;
}

.dds-list-block {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.sdk-chips {
  display: flex;
  flex-wrap: wrap;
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
  max-width: 104px;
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
</style>
