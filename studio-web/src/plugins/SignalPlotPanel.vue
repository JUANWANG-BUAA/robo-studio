<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { JointStatesPayload, TelemetryTimelinePayload } from '../sdk/types'
import {
  FORMULA_PRESETS,
  evaluateFormulaSeries,
  parseMathExpression,
  type MathAstNode,
  type PlotSample
} from './plot/mathExpr'
import {
  CURVE_PALETTE,
  DERIVED_COLOR,
  exportSeriesToCsv,
  formatNum,
  renderOscilloscopeCanvas,
  type PlotCurve
} from './plot/canvasRenderer'
import {
  buildSdkBurstPayload,
  computeDefaultSignalSelection,
  computeWindowTimeBounds,
  getLatestBufferTimestamp,
  ingestJointsIntoBuffers,
  ingestTelemetryIntoBuffers,
  mergeServerSeriesIntoBuffers,
  type WindowChoice,
  type YawTracker
} from './plot/signalBuffer'

interface SignalChipItem {
  name: string
  lastValue: number
  selectedIndex: number
  color: string | null
  count: number
}

const canvasWrapRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)

const searchQuery = ref('')
const windowChoice = ref<WindowChoice>('30')
const paused = ref(false)
const frozenNowSec = ref(0)
const formulaText = ref('')
const formulaError = ref('')
const pushingBurst = ref(false)
const actionFeedback = ref('')
const actionError = ref(false)
const httpBusOnline = ref(false)

const seriesBuffers = new Map<string, PlotSample[]>()
const lastServerTsMap = new Map<string, number>()
const signalListVersion = ref(0)
const selectedSignals = ref<string[]>([])
const userTouchedSelection = ref(false)
const hoverPointer = ref<{ x: number; y: number } | null>(null)

let unsubTelemetry: (() => void) | null = null
let unsubJoints: (() => void) | null = null
let pollTimer: number | null = null
let burstTimer: number | null = null
let feedbackTimer: number | null = null
let resizeObserver: ResizeObserver | null = null
let rafHandle: number | null = null
let dirtyDraw = true
let prevYawSample: YawTracker | null = null

function setFeedback(msg: string, isError = false): void {
  actionFeedback.value = msg
  actionError.value = isError
  if (feedbackTimer !== null) window.clearTimeout(feedbackTimer)
  feedbackTimer = window.setTimeout(() => {
    actionFeedback.value = ''
    actionError.value = false
    feedbackTimer = null
  }, 3000)
}

function ensureDefaultSelection(): void {
  if (userTouchedSelection.value) return
  const next = computeDefaultSignalSelection(seriesBuffers, selectedSignals.value)
  if (next.length !== selectedSignals.value.length) selectedSignals.value = next
}

function ingestTelemetryFrame(payload: TelemetryTimelinePayload): void {
  const fallbackYaw = studioStream.latestVla.value?.action_chunk?.[0]?.yaw_rate ?? 0
  prevYawSample = ingestTelemetryIntoBuffers(
    seriesBuffers,
    payload,
    studioStream.latestPoseGraph.value?.stats,
    fallbackYaw,
    prevYawSample
  )
  ensureDefaultSelection()
  signalListVersion.value += 1
  scheduleDraw()
}

function ingestJointFrame(payload: JointStatesPayload): void {
  ingestJointsIntoBuffers(seriesBuffers, payload)
  ensureDefaultSelection()
  signalListVersion.value += 1
  scheduleDraw()
}

async function pollServerSignals(): Promise<void> {
  const res = await studioStream.fetchSignals(400)
  if (!res) {
    httpBusOnline.value = false
    return
  }
  httpBusOnline.value = true
  if (mergeServerSeriesIntoBuffers(seriesBuffers, lastServerTsMap, res.series)) {
    ensureDefaultSelection()
    signalListVersion.value += 1
    scheduleDraw()
  }
}

const allSignals = computed<SignalChipItem[]>(() => {
  void signalListVersion.value
  return Array.from(seriesBuffers.keys())
    .sort((a, b) => a.localeCompare(b))
    .map((name) => {
      const arr = seriesBuffers.get(name) ?? []
      const selectedIndex = selectedSignals.value.indexOf(name)
      return {
        name,
        lastValue: arr.length > 0 ? arr[arr.length - 1].v : 0,
        selectedIndex,
        color: selectedIndex >= 0 ? CURVE_PALETTE[selectedIndex % CURVE_PALETTE.length] : null,
        count: arr.length
      }
    })
})

const filteredSignals = computed<SignalChipItem[]>(() => {
  const q = searchQuery.value.trim().toLowerCase()
  return q ? allSignals.value.filter((s) => s.name.toLowerCase().includes(q)) : allSignals.value
})

const compiledFormula = computed<MathAstNode | null>(() => {
  const expr = formulaText.value.trim()
  if (!expr) {
    formulaError.value = ''
    return null
  }
  try {
    const ast = parseMathExpression(expr)
    formulaError.value = ''
    return ast
  } catch (err) {
    formulaError.value = err instanceof Error ? err.message : '公式语法错误'
    return null
  }
})

function toggleSignal(name: string): void {
  userTouchedSelection.value = true
  selectedSignals.value = selectedSignals.value.includes(name)
    ? selectedSignals.value.filter((s) => s !== name)
    : [...selectedSignals.value, name]
  scheduleDraw()
}

function clearSelection(): void {
  userTouchedSelection.value = true
  selectedSignals.value = []
  scheduleDraw()
}

function togglePause(): void {
  if (!paused.value) {
    frozenNowSec.value = getLatestBufferTimestamp(seriesBuffers, selectedSignals.value)
    paused.value = true
  } else {
    paused.value = false
  }
  scheduleDraw()
}

function applyFormulaPreset(expr: string): void {
  formulaText.value = expr
  scheduleDraw()
}

function getTimeBounds(): { tMin: number; tMax: number } {
  return computeWindowTimeBounds(
    seriesBuffers,
    selectedSignals.value,
    windowChoice.value,
    paused.value,
    frozenNowSec.value
  )
}

function computeDerived(tMin: number, tMax: number): PlotSample[] {
  const sigA = selectedSignals.value[0] ? (seriesBuffers.get(selectedSignals.value[0]) ?? []) : []
  const sigB = selectedSignals.value[1] ? (seriesBuffers.get(selectedSignals.value[1]) ?? []) : []
  const sigC = selectedSignals.value[2] ? (seriesBuffers.get(selectedSignals.value[2]) ?? []) : []
  const res = evaluateFormulaSeries(compiledFormula.value, sigA, sigB, sigC, tMin, tMax)
  if (compiledFormula.value) formulaError.value = res.error
  return res.points
}

function scheduleDraw(): void {
  dirtyDraw = true
  if (rafHandle !== null) return
  rafHandle = window.requestAnimationFrame(() => {
    rafHandle = null
    if (dirtyDraw) {
      dirtyDraw = false
      drawCanvas()
    }
  })
}

function drawCanvas(): void {
  const canvas = canvasRef.value
  const wrap = canvasWrapRef.value
  if (!canvas || !wrap) return

  const { tMin, tMax } = getTimeBounds()
  const activeCurves: PlotCurve[] = selectedSignals.value.map((name, idx) => ({
    name,
    color: CURVE_PALETTE[idx % CURVE_PALETTE.length],
    points: (seriesBuffers.get(name) ?? []).filter((p) => p.t >= tMin - 0.25 && p.t <= tMax + 0.05),
    dashed: false
  }))

  const derivedPts = computeDerived(tMin, tMax)
  if (derivedPts.length > 0) {
    activeCurves.push({
      name: `f(a,b): ${formulaText.value.trim()}`,
      color: DERIVED_COLOR,
      points: derivedPts,
      dashed: true
    })
  }

  renderOscilloscopeCanvas(canvas, wrap, {
    tMin,
    tMax,
    activeCurves,
    hasSelectedSignals: selectedSignals.value.length > 0,
    hoverPointer: hoverPointer.value
  })
}

function onCanvasPointerMove(e: PointerEvent): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const rect = canvas.getBoundingClientRect()
  hoverPointer.value = { x: e.clientX - rect.left, y: e.clientY - rect.top }
  scheduleDraw()
}

function onCanvasPointerLeave(): void {
  hoverPointer.value = null
  scheduleDraw()
}

async function pushSdkTestBurst(): Promise<void> {
  if (pushingBurst.value) return
  pushingBurst.value = true
  actionFeedback.value = ''
  actionError.value = false

  const totalSteps = 12
  let step = 0
  const phaseOffset = (Date.now() % 10_000) / 1000
  const sendOne = async () => (await studioStream.ingestScalars(buildSdkBurstPayload(step, phaseOffset))).ok

  try {
    if (!(await sendOne())) {
      setFeedback('POST /api/ingest/scalars 未就绪（等待后端支持 Wave 2 接口）', true)
      return
    }
    step += 1

    const merged = [...selectedSignals.value]
    for (const n of ['sdk/policy_loss', 'sdk/reward', 'sdk/ctrl_latency_ms']) {
      if (!merged.includes(n)) merged.push(n)
    }
    selectedSignals.value = merged.slice(-6)
    userTouchedSelection.value = true
    void pollServerSignals()

    await new Promise<void>((resolve) => {
      burstTimer = window.setInterval(() => {
        if (step >= totalSteps) {
          if (burstTimer !== null) {
            window.clearInterval(burstTimer)
            burstTimer = null
          }
          resolve()
          return
        }
        step += 1
        void sendOne()
      }, 75)
    })

    await pollServerSignals()
    setFeedback(`已推送 ${totalSteps} 帧 SDK 测试波形 (policy_loss / reward / latency)`)
  } finally {
    pushingBurst.value = false
  }
}

function exportCsv(): void {
  const { tMin, tMax } = getTimeBounds()
  const res = exportSeriesToCsv({
    selectedSignals: selectedSignals.value,
    seriesBuffers,
    derivedPoints: computeDerived(tMin, tMax),
    formulaText: formulaText.value,
    tMin,
    tMax
  })
  setFeedback(res.message, res.isError)
}

watch([windowChoice, formulaText], () => scheduleDraw())

onMounted(() => {
  if (studioStream.latestTelemetry.value) ingestTelemetryFrame(studioStream.latestTelemetry.value)
  if (studioStream.latestJointStates.value) ingestJointFrame(studioStream.latestJointStates.value)

  unsubTelemetry = studioStream.on('telemetry', ingestTelemetryFrame)
  unsubJoints = studioStream.on('jointStates', ingestJointFrame)

  void pollServerSignals()
  pollTimer = window.setInterval(() => void pollServerSignals(), 300)

  if (canvasWrapRef.value && typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(() => scheduleDraw())
    resizeObserver.observe(canvasWrapRef.value)
  }
  scheduleDraw()
})

onBeforeUnmount(() => {
  unsubTelemetry?.()
  unsubJoints?.()
  if (pollTimer !== null) window.clearInterval(pollTimer)
  if (burstTimer !== null) window.clearInterval(burstTimer)
  if (feedbackTimer !== null) window.clearTimeout(feedbackTimer)
  if (rafHandle !== null) window.cancelAnimationFrame(rafHandle)
  resizeObserver?.disconnect()
})
</script>

<template>
  <div class="plotter-panel">
    <header class="plotter-toolbar">
      <div class="toolbar-left">
        <span class="rs-section-label">多信号示波器</span>
        <span
          class="rs-badge"
          :class="httpBusOnline ? 'rs-badge--ok' : ''"
          title="轮询后端 /api/signals?limit=400 标量总线 (300ms)"
        >
          {{ httpBusOnline ? 'SDK/ROS 总线在线' : 'WS 直采' }}
        </span>
        <div class="win-group" role="group" aria-label="时间窗口">
          <button
            v-for="w in (['10', '30', '60', 'all'] as const)"
            :key="w"
            type="button"
            class="win-btn rs-mono"
            :class="{ 'is-active': windowChoice === w }"
            @click="windowChoice = w"
          >
            {{ w === 'all' ? '全部' : `${w}s` }}
          </button>
        </div>
      </div>

      <div class="toolbar-right">
        <button
          type="button"
          class="rs-btn btn-compact"
          :class="paused ? 'rs-btn--primary' : ''"
          @click="togglePause"
        >
          {{ paused ? '继续' : '冻结' }}
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--primary btn-compact"
          :disabled="pushingBurst"
          @click="pushSdkTestBurst"
        >
          {{ pushingBurst ? '推送中...' : '推送 SDK 测试波形' }}
        </button>
        <button
          type="button"
          class="rs-btn btn-compact"
          :disabled="selectedSignals.length === 0"
          @click="exportCsv"
        >
          导出 CSV
        </button>
      </div>
    </header>

    <section class="signal-browser">
      <div class="browser-head">
        <input
          v-model="searchQuery"
          type="text"
          class="rs-input rs-mono browser-search"
          placeholder="筛选信号 (slam/*, arm/*, sdk/*, dds/*, ros1/*, cdr/*)..."
        />
        <span class="rs-mono browser-count">
          已选 {{ selectedSignals.length }} / {{ allSignals.length }}
        </span>
        <button
          v-if="selectedSignals.length > 0"
          type="button"
          class="rs-btn rs-btn--ghost btn-compact"
          @click="clearSelection"
        >
          清空
        </button>
      </div>

      <div v-if="filteredSignals.length === 0" class="browser-empty">
        暂无匹配信号（等待实时流或点击「推送 SDK 测试波形」注入数据）。
      </div>
      <div v-else class="signal-chips">
        <button
          v-for="sig in filteredSignals"
          :key="sig.name"
          type="button"
          class="sig-chip rs-mono"
          :class="{ 'is-selected': sig.selectedIndex >= 0 }"
          :title="`${sig.name} (${sig.count} 采样)`"
          @click="toggleSignal(sig.name)"
        >
          <span
            class="sig-swatch"
            :style="{ backgroundColor: sig.color ?? 'var(--line-strong)' }"
          />
          <span v-if="sig.selectedIndex >= 0 && sig.selectedIndex < 3" class="sig-var">
            {{ ['a', 'b', 'c'][sig.selectedIndex] }}
          </span>
          <span class="sig-name">{{ sig.name }}</span>
          <span class="sig-val">{{ formatNum(sig.lastValue) }}</span>
        </button>
      </div>
    </section>

    <div ref="canvasWrapRef" class="canvas-wrap">
      <canvas
        ref="canvasRef"
        class="plot-canvas"
        @pointermove="onCanvasPointerMove"
        @pointerleave="onCanvasPointerLeave"
      />
    </div>

    <footer class="formula-bar">
      <div class="formula-row">
        <span class="rs-badge formula-tag">f(a,b)</span>
        <input
          v-model="formulaText"
          type="text"
          class="rs-input rs-mono formula-input"
          placeholder="实时衍生公式 (如 a - b, abs(a), a * 57.2958, sqrt(a*a + b*b), diff(a))"
        />
        <button
          v-if="formulaText"
          type="button"
          class="rs-btn rs-btn--ghost btn-compact"
          @click="formulaText = ''"
        >
          清除
        </button>
      </div>

      <div class="formula-presets">
        <button
          v-for="preset in FORMULA_PRESETS"
          :key="preset"
          type="button"
          class="formula-chip rs-mono"
          :class="{ 'is-active': formulaText.trim() === preset }"
          @click="applyFormulaPreset(preset)"
        >
          {{ preset }}
        </button>
        <span v-if="formulaError" class="formula-err">{{ formulaError }}</span>
        <span
          v-else-if="actionFeedback"
          class="formula-feedback"
          :class="{ 'is-error': actionError }"
        >
          {{ actionFeedback }}
        </span>
      </div>
    </footer>
  </div>
</template>

<style scoped lang="scss">
.plotter-panel {
  width: 100%; height: 100%; min-height: 0; padding: 7px 8px;
  display: flex; flex-direction: column; gap: 6px;
  background: var(--panel); overflow: hidden;
}

.plotter-toolbar {
  display: flex; align-items: center; justify-content: space-between;
  flex-wrap: wrap; gap: 5px; flex-shrink: 0;
}

.toolbar-left, .toolbar-right {
  display: inline-flex; align-items: center; flex-wrap: wrap; gap: 5px;
}

.win-group {
  display: inline-flex; align-items: center; border: 1px solid var(--line-strong);
  border-radius: var(--radius-xs); background: var(--bg); overflow: hidden;
}

.win-btn {
  height: 20px; padding: 0 6px; border: none; border-right: 1px solid var(--line);
  background: transparent; color: var(--text-soft); font-size: 10px;
  &:last-child { border-right: none; }
  &:hover { color: var(--text); background: var(--surface-hover); }
  &.is-active { background: var(--surface-active); color: var(--text); }
}

.btn-compact { height: 22px; padding: 0 7px; font-size: 10px; }

.signal-browser {
  display: flex; flex-direction: column; gap: 5px; padding: 6px 7px;
  border-radius: var(--radius-sm); border: 1px solid var(--line);
  background: var(--bg); flex-shrink: 0;
}

.browser-head { display: flex; align-items: center; gap: 6px; }
.browser-search { flex: 1; min-width: 100px; height: 22px; font-size: 10.5px; }
.browser-count { font-size: 10px; color: var(--text-faint); white-space: nowrap; }
.browser-empty { font-size: 10.5px; color: var(--text-faint); padding: 2px 0; }

.signal-chips {
  display: flex; flex-wrap: wrap; gap: 4px; max-height: 76px; overflow-y: auto;
}

.sig-chip {
  display: inline-flex; align-items: center; gap: 5px; height: 22px; padding: 0 6px;
  border-radius: var(--radius-xs); border: 1px solid var(--line);
  background: var(--panel); color: var(--text-soft); font-size: 10px; max-width: 100%;
  &:hover { border-color: var(--line-strong); color: var(--text); }
  &.is-selected { border-color: var(--line-strong); background: var(--panel-soft); color: var(--text); }
}

.sig-swatch { width: 7px; height: 7px; border-radius: 2px; flex-shrink: 0; }

.sig-var {
  padding: 0 3px; border-radius: 2px; background: var(--bg);
  border: 1px solid var(--line); color: var(--signal-blue); font-size: 9px; line-height: 1.3;
}

.sig-name { max-width: 150px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.sig-val { color: var(--text-faint); font-size: 9.5px; }

.canvas-wrap {
  flex: 1; min-height: 130px; border-radius: var(--radius-sm);
  border: 1px solid var(--line); background: var(--bg); overflow: hidden; position: relative;
}

.plot-canvas { width: 100%; height: 100%; display: block; cursor: crosshair; }

.formula-bar {
  display: flex; flex-direction: column; gap: 4px; padding: 6px 7px;
  border-radius: var(--radius-sm); border: 1px solid var(--line);
  background: var(--bg); flex-shrink: 0;
}

.formula-row { display: flex; align-items: center; gap: 5px; }
.formula-tag { border-style: dashed; border-color: #c2593f; color: #c2593f; }
.formula-input { flex: 1; min-width: 0; height: 22px; font-size: 10.5px; }
.formula-presets { display: flex; align-items: center; flex-wrap: wrap; gap: 4px; }

.formula-chip {
  height: 18px; padding: 0 6px; border-radius: var(--radius-xs);
  border: 1px solid var(--line); background: var(--panel); color: var(--text-soft); font-size: 9.5px;
  &:hover { border-color: var(--line-strong); color: var(--text); }
  &.is-active { border-color: #c2593f; color: var(--text); }
}

.formula-err { font-size: 10px; color: var(--signal-danger); margin-left: auto; }
.formula-feedback {
  font-size: 10px; color: var(--signal-ok); margin-left: auto;
  &.is-error { color: var(--signal-danger); }
}
</style>
