<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { PoseGraphEdge, PoseGraphNode } from '../sdk/types'

interface DiagSample {
  ateM: number
  degeneracy: number
  scanHz: number
}

const MAX_SAMPLES = 100
const SVG_W = 320
const SVG_H = 68

const samples = ref<DiagSample[]>([])

const telemetry = computed(() => studioStream.latestTelemetry.value)
const poseGraph = computed(() => studioStream.latestPoseGraph.value)
const selectedKfId = computed(() => studioStream.selectedKeyframeId.value)

const ateRmseCm = computed(() => {
  const m = poseGraph.value?.stats.ate_rmse_m ?? telemetry.value?.metrics.ate_rmse_m ?? 0
  return (m * 100).toFixed(2)
})

const rpeRmseCm = computed(() => {
  const m = poseGraph.value?.stats.rpe_rmse_m ?? telemetry.value?.metrics.rpe_rmse_m ?? 0
  return (m * 100).toFixed(2)
})

const loopCount = computed(() => poseGraph.value?.stats.loop_closures ?? 0)

const degeneracy = computed(
  () => poseGraph.value?.stats.degeneracy ?? telemetry.value?.metrics.degeneracy ?? 0
)

const mapPoints = computed(
  () => poseGraph.value?.stats.map_points ?? telemetry.value?.metrics.map_voxels ?? 0
)

const degeneracyClass = computed(() => {
  if (degeneracy.value >= 0.7) return 'is-danger'
  if (degeneracy.value >= 0.4) return 'is-warn'
  return 'is-ok'
})

// Chart 1: ATE (m)
const ateMaxY = computed(() => {
  const peak = samples.value.reduce((m, s) => Math.max(m, s.ateM), 0.15)
  return Math.max(0.15, Math.ceil(peak * 10) / 10)
})

const atePolyline = computed(() => buildPolyline(samples.value.map((s) => s.ateM), ateMaxY.value))

const ateAreaPath = computed(() => {
  if (!atePolyline.value) return ''
  return `M 0 ${SVG_H} L ${atePolyline.value.replace(/ /g, ' L ')} L ${SVG_W} ${SVG_H} Z`
})

// Chart 2: Degeneracy (0..1) + Scan Hz (normalized to 0..25 Hz)
const degenPolyline = computed(() =>
  buildPolyline(samples.value.map((s) => Math.min(1, Math.max(0, s.degeneracy))), 1)
)

const scanHzPolyline = computed(() =>
  buildPolyline(samples.value.map((s) => Math.min(25, Math.max(0, s.scanHz))), 25)
)

function buildPolyline(values: number[], yMax: number): string {
  if (values.length < 2) return ''
  const stepX = SVG_W / (MAX_SAMPLES - 1)
  const startOffset = MAX_SAMPLES - values.length
  const padTop = 6
  const padBottom = 6
  const usableH = SVG_H - padTop - padBottom
  const safeMax = yMax > 0 ? yMax : 1

  return values
    .map((v, i) => {
      const x = ((startOffset + i) * stepX).toFixed(1)
      const norm = Math.max(0, Math.min(1, v / safeMax))
      const y = (padTop + (1 - norm) * usableH).toFixed(1)
      return `${x},${y}`
    })
    .join(' ')
}

const nodeMap = computed(() => {
  const map = new Map<number, PoseGraphNode>()
  for (const node of poseGraph.value?.nodes ?? []) {
    map.set(node.id, node)
  }
  return map
})

const loopEdges = computed<PoseGraphEdge[]>(() => {
  const edges = poseGraph.value?.edges ?? []
  return edges.filter((e) => e.kind === 'loop').slice(-24).reverse()
})

const recentKeyframes = computed<PoseGraphNode[]>(() => {
  return (poseGraph.value?.nodes ?? []).slice(-12).reverse()
})

function residualBadgeClass(residual: number): string {
  if (residual < 0.05) return 'rs-badge--ok'
  if (residual < 0.15) return 'rs-badge--warn'
  return 'rs-badge--danger'
}

function formatCompactInt(n: number): string {
  if (n >= 1_000_000) return `${(n / 1_000_000).toFixed(2)}M`
  if (n >= 1_000) return `${(n / 1_000).toFixed(1)}k`
  return String(Math.round(n))
}

function selectKeyframe(nodeId: number): void {
  studioStream.selectedKeyframeId.value = nodeId
  const node = nodeMap.value.get(nodeId)
  if (node && telemetry.value?.mode === 'replay') {
    void studioStream.controlTimeline({
      action: 'seek',
      cursor_ns: node.ts_ns
    })
  }
}

function pushSample(ateM: number, degen: number, hz: number): void {
  const next = [...samples.value, { ateM, degeneracy: degen, scanHz: hz }]
  if (next.length > MAX_SAMPLES) {
    next.splice(0, next.length - MAX_SAMPLES)
  }
  samples.value = next
}

let unsubTel: (() => void) | null = null

onMounted(() => {
  unsubTel = studioStream.on('telemetry', (payload) => {
    const pgStats = studioStream.latestPoseGraph.value?.stats
    pushSample(
      pgStats?.ate_rmse_m ?? payload.metrics.ate_rmse_m ?? 0,
      pgStats?.degeneracy ?? payload.metrics.degeneracy ?? 0,
      payload.metrics.scan_hz ?? 0
    )
  })
})

onBeforeUnmount(() => {
  unsubTel?.()
})
</script>

<template>
  <div class="diag-panel">
    <!-- KPI Strip -->
    <div class="kpi-strip">
      <div class="kpi-card">
        <span class="kpi-label">ATE RMSE</span>
        <span class="kpi-value rs-mono">{{ ateRmseCm }} <small>cm</small></span>
      </div>
      <div class="kpi-card">
        <span class="kpi-label">RPE RMSE</span>
        <span class="kpi-value rs-mono">{{ rpeRmseCm }} <small>cm</small></span>
      </div>
      <div class="kpi-card">
        <span class="kpi-label">闭环数</span>
        <span class="kpi-value rs-mono is-ok">{{ loopCount }}</span>
      </div>
      <div class="kpi-card">
        <span class="kpi-label">退化度</span>
        <span class="kpi-value rs-mono" :class="degeneracyClass">
          {{ degeneracy.toFixed(2) }}
        </span>
      </div>
      <div class="kpi-card">
        <span class="kpi-label">体素点数</span>
        <span class="kpi-value rs-mono">{{ formatCompactInt(mapPoints) }}</span>
      </div>
    </div>

    <!-- Real-time Multi-Channel SVG Oscilloscopes -->
    <div class="scope-stack">
      <div class="scope-card">
        <div class="scope-head">
          <span class="rs-section-label">ATE 轨迹误差 (m)</span>
          <span class="rs-mono scope-legend">
            <i class="swatch swatch--blue" />
            max {{ ateMaxY.toFixed(2) }}m
          </span>
        </div>
        <svg class="scope-svg" :viewBox="`0 0 ${SVG_W} ${SVG_H}`" preserveAspectRatio="none">
          <line x1="0" y1="17" :x2="SVG_W" y2="17" class="grid-line" />
          <line x1="0" y1="34" :x2="SVG_W" y2="34" class="grid-line" />
          <line x1="0" y1="51" :x2="SVG_W" y2="51" class="grid-line" />
          <path v-if="ateAreaPath" :d="ateAreaPath" class="ate-area" />
          <polyline v-if="atePolyline" :points="atePolyline" class="trace trace--blue" />
        </svg>
      </div>

      <div class="scope-card">
        <div class="scope-head">
          <span class="rs-section-label">扫描退化度 / Scan Hz</span>
          <span class="rs-mono scope-legend">
            <i class="swatch swatch--warn" />Deg {{ degeneracy.toFixed(2) }}
            <i class="swatch swatch--ok" />{{ (telemetry?.metrics.scan_hz ?? 0).toFixed(1) }}Hz
          </span>
        </div>
        <svg class="scope-svg" :viewBox="`0 0 ${SVG_W} ${SVG_H}`" preserveAspectRatio="none">
          <line x1="0" y1="22" :x2="SVG_W" y2="22" class="grid-line grid-line--warn" />
          <line x1="0" y1="45" :x2="SVG_W" y2="45" class="grid-line" />
          <polyline v-if="scanHzPolyline" :points="scanHzPolyline" class="trace trace--ok" />
          <polyline v-if="degenPolyline" :points="degenPolyline" class="trace trace--warn" />
        </svg>
      </div>
    </div>

    <!-- Interactive Loop Closure & Keyframe List -->
    <div class="loop-section">
      <div class="loop-head">
        <span class="rs-section-label">
          {{ loopEdges.length > 0 ? `回环闭合边 (${loopEdges.length})` : `最近关键帧 (${recentKeyframes.length})` }}
        </span>
        <span v-if="selectedKfId !== null" class="rs-badge rs-badge--blue">
          选中 KF #{{ selectedKfId }}
        </span>
      </div>

      <div class="loop-list">
        <template v-if="loopEdges.length > 0">
          <button
            v-for="(edge, idx) in loopEdges"
            :key="`${edge.from}-${edge.to}-${idx}`"
            type="button"
            class="loop-row"
            :class="{ 'is-selected': selectedKfId === edge.to || selectedKfId === edge.from }"
            @click="selectKeyframe(edge.to)"
          >
            <span class="rs-mono loop-pair">KF #{{ edge.from }} ↔ KF #{{ edge.to }}</span>
            <span class="rs-badge" :class="residualBadgeClass(edge.residual)">
              残差 {{ edge.residual.toFixed(3) }}m
            </span>
          </button>
        </template>

        <template v-else-if="recentKeyframes.length > 0">
          <button
            v-for="node in recentKeyframes"
            :key="node.id"
            type="button"
            class="loop-row"
            :class="{ 'is-selected': selectedKfId === node.id }"
            @click="selectKeyframe(node.id)"
          >
            <span class="rs-mono loop-pair">
              KF #{{ node.id }} · ({{ node.x.toFixed(1) }}, {{ node.y.toFixed(1) }})
            </span>
            <span class="rs-badge" :class="residualBadgeClass(node.ate_m)">
              ATE {{ (node.ate_m * 100).toFixed(1) }}cm
            </span>
          </button>
        </template>

        <div v-else class="loop-empty">等待 /slam/pose_graph 位姿图与回环数据...</div>
      </div>
    </div>
  </div>
</template>

<style scoped lang="scss">
.diag-panel {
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

.kpi-strip {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(82px, 1fr));
  gap: 5px;
}

.kpi-card {
  padding: 6px 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}

.kpi-label {
  font-size: 9px;
  color: var(--text-faint);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.kpi-value {
  font-size: 12px;
  font-weight: 600;
  color: var(--text);

  small {
    font-size: 9px;
    font-weight: 400;
    color: var(--text-faint);
  }

  &.is-ok {
    color: var(--signal-ok);
  }

  &.is-warn {
    color: var(--signal-warn);
  }

  &.is-danger {
    color: var(--signal-danger);
  }
}

.scope-stack {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.scope-card {
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.scope-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.scope-legend {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 10px;
  color: var(--text-soft);
}

.swatch {
  display: inline-block;
  width: 8px;
  height: 2px;
  vertical-align: middle;

  &--blue {
    background: var(--signal-blue);
  }

  &--warn {
    background: var(--signal-warn);
  }

  &--ok {
    background: var(--signal-ok);
  }
}

.scope-svg {
  width: 100%;
  height: 58px;
  display: block;
  border-radius: var(--radius-xs);
  background: var(--panel);
  border: 1px solid var(--line);
}

.grid-line {
  stroke: var(--line);
  stroke-width: 0.75;
  stroke-dasharray: 2 3;

  &--warn {
    stroke: var(--signal-warn);
    opacity: 0.45;
  }
}

.ate-area {
  fill: var(--signal-blue);
  opacity: 0.14;
}

.trace {
  fill: none;
  stroke-width: 1.5;
  stroke-linejoin: round;
  stroke-linecap: round;

  &--blue {
    stroke: var(--signal-blue);
  }

  &--warn {
    stroke: var(--signal-warn);
  }

  &--ok {
    stroke: var(--signal-ok);
  }
}

.loop-section {
  flex: 1;
  min-height: 90px;
  display: flex;
  flex-direction: column;
  gap: 6px;
  border: 1px solid var(--line);
  border-radius: var(--radius-sm);
  background: var(--bg);
  padding: 7px 8px;
  overflow: hidden;
}

.loop-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.loop-list {
  flex: 1;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.loop-row {
  width: 100%;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 5px 7px;
  border: 1px solid transparent;
  border-radius: var(--radius-xs);
  background: var(--panel);
  color: var(--text);
  font-size: 11px;
  text-align: left;

  &:hover {
    border-color: var(--line-strong);
    background: var(--panel-soft);
  }

  &.is-selected {
    border-color: var(--signal-blue);
    background: var(--surface-active);
  }
}

.loop-pair {
  font-size: 11px;
  color: var(--text);
}

.loop-empty {
  padding: 16px 8px;
  text-align: center;
  color: var(--text-faint);
  font-size: 11px;
}
</style>
