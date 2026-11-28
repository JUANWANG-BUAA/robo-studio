<script setup lang="ts">
import { computed, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { EpisodeSliceResult, TimelineMark } from '../sdk/types'

const SPEEDS = [0.25, 0.5, 1, 2, 4]

const SLICE_TAGS: ReadonlyArray<{ value: 'success' | 'failure' | 'edge_case'; label: string }> = [
  { value: 'success', label: '成功 success' },
  { value: 'failure', label: '失败 failure' },
  { value: 'edge_case', label: '边缘 edge_case' }
]

const SLICE_FORMATS: ReadonlyArray<{ value: 'mcap' | 'lerobot_jsonl'; label: string }> = [
  { value: 'mcap', label: 'MCAP v0' },
  { value: 'lerobot_jsonl', label: 'LeRobot JSONL' }
]

const trackRef = ref<HTMLElement | null>(null)
const isScrubbing = ref(false)
const scrubRatio = ref<number | null>(null)
const hoveredMark = ref<TimelineMark | null>(null)

// Episode Range Slicing state
const sliceMode = ref(false)
const sliceInRatio = ref(0.15)
const sliceOutRatio = ref(0.75)
const draggingHandle = ref<'in' | 'out' | null>(null)
const sliceTag = ref<'success' | 'failure' | 'edge_case'>('success')
const sliceFormat = ref<'mcap' | 'lerobot_jsonl'>('mcap')
const slicing = ref(false)
const sliceResult = ref<EpisodeSliceResult | null>(null)

const telemetry = computed(() => studioStream.latestTelemetry.value)
const mode = computed(() => telemetry.value?.mode ?? 'live')
const playing = computed(() => telemetry.value?.playing ?? true)
const speed = computed(() => telemetry.value?.speed ?? 1)
const startNs = computed(() => telemetry.value?.start_ns ?? 0)
const endNs = computed(() => telemetry.value?.end_ns ?? 60_000_000_000)
const cursorNs = computed(() => telemetry.value?.cursor_ns ?? 0)
const marks = computed<TimelineMark[]>(() => telemetry.value?.marks ?? [])

const durationNs = computed(() => Math.max(1, endNs.value - startNs.value))

const progressRatio = computed(() => {
  if (isScrubbing.value && scrubRatio.value !== null) {
    return scrubRatio.value
  }
  const raw = (cursorNs.value - startNs.value) / durationNs.value
  return Math.max(0, Math.min(1, Number.isFinite(raw) ? raw : 0))
})

const displayElapsedSec = computed(() => {
  const ns = progressRatio.value * durationNs.value
  return Math.max(0, ns / 1e9)
})

const displayTotalSec = computed(() => Math.max(0, durationNs.value / 1e9))

const sliceStartNs = computed(() =>
  Math.round(startNs.value + sliceInRatio.value * durationNs.value)
)
const sliceEndNs = computed(() =>
  Math.round(startNs.value + sliceOutRatio.value * durationNs.value)
)
const sliceInSec = computed(() => Math.max(0, (sliceStartNs.value - startNs.value) / 1e9))
const sliceOutSec = computed(() => Math.max(0, (sliceEndNs.value - startNs.value) / 1e9))
const sliceDurationSec = computed(() => Math.max(0, sliceOutSec.value - sliceInSec.value))

function formatTime(sec: number): string {
  const clamped = Math.max(0, Number.isFinite(sec) ? sec : 0)
  const mins = Math.floor(clamped / 60)
  const rem = clamped - mins * 60
  return `${String(mins).padStart(2, '0')}:${rem.toFixed(1).padStart(4, '0')}`
}

function formatBytes(bytes?: number): string {
  if (!bytes || bytes <= 0) return ''
  if (bytes >= 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(2)} MB`
  if (bytes >= 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${bytes} B`
}

function markPercent(mark: TimelineMark): number {
  const ratio = (mark.ts_ns - startNs.value) / durationNs.value
  return Math.max(0.5, Math.min(99.5, ratio * 100))
}

function togglePlay(): void {
  void studioStream.controlTimeline({
    action: playing.value ? 'pause' : 'play'
  })
}

function stepBy(deltaMs: number): void {
  void studioStream.controlTimeline({
    action: 'step',
    delta_ns: deltaMs * 1_000_000
  })
}

function setSpeed(nextSpeed: number): void {
  void studioStream.controlTimeline({
    action: 'speed',
    speed: nextSpeed
  })
}

function jumpToLive(): void {
  void studioStream.controlTimeline({
    action: 'live'
  })
}

function seekToMark(mark: TimelineMark): void {
  void studioStream.controlTimeline({
    action: 'seek',
    cursor_ns: mark.ts_ns
  })
}

function toggleSliceMode(): void {
  sliceMode.value = !sliceMode.value
  if (sliceMode.value) {
    sliceResult.value = null
    const cur = progressRatio.value
    if (sliceInRatio.value >= sliceOutRatio.value - 0.02) {
      const startR = Math.max(0, Math.min(0.8, cur - 0.15))
      const endR = Math.min(1, Math.max(startR + 0.15, cur + 0.25))
      sliceInRatio.value = startR
      sliceOutRatio.value = endR
    }
  }
}

function setInToCursor(): void {
  const cur = progressRatio.value
  if (cur >= sliceOutRatio.value - 0.01) {
    sliceOutRatio.value = Math.min(1, cur + 0.05)
  }
  sliceInRatio.value = Math.min(cur, Math.max(0, sliceOutRatio.value - 0.01))
  sliceResult.value = null
}

function setOutToCursor(): void {
  const cur = progressRatio.value
  if (cur <= sliceInRatio.value + 0.01) {
    sliceInRatio.value = Math.max(0, cur - 0.05)
  }
  sliceOutRatio.value = Math.max(cur, Math.min(1, sliceInRatio.value + 0.01))
  sliceResult.value = null
}

async function exportEpisodeSlice(): Promise<void> {
  if (slicing.value) return
  slicing.value = true
  sliceResult.value = null
  try {
    const res = await studioStream.sliceEpisode({
      start_ns: sliceStartNs.value,
      end_ns: sliceEndNs.value,
      tag: sliceTag.value,
      format: sliceFormat.value
    })
    sliceResult.value = res ?? { ok: false, error: '切片接口无响应' }
  } finally {
    slicing.value = false
  }
}

function ratioFromPointer(clientX: number): number {
  const el = trackRef.value
  if (!el) return 0
  const rect = el.getBoundingClientRect()
  if (rect.width <= 0) return 0
  return Math.max(0, Math.min(1, (clientX - rect.left) / rect.width))
}

function commitSeek(ratio: number): void {
  const targetNs = Math.round(startNs.value + ratio * durationNs.value)
  void studioStream.controlTimeline({
    action: 'seek',
    cursor_ns: targetNs
  })
}

function onTrackPointerDown(e: PointerEvent): void {
  const el = trackRef.value
  if (!el) return
  e.preventDefault()
  el.setPointerCapture(e.pointerId)
  isScrubbing.value = true
  const ratio = ratioFromPointer(e.clientX)
  scrubRatio.value = ratio
  commitSeek(ratio)
}

function onTrackPointerMove(e: PointerEvent): void {
  if (!isScrubbing.value) return
  const ratio = ratioFromPointer(e.clientX)
  scrubRatio.value = ratio
}

function onTrackPointerUp(e: PointerEvent): void {
  if (!isScrubbing.value) return
  const ratio = ratioFromPointer(e.clientX)
  scrubRatio.value = ratio
  commitSeek(ratio)
  isScrubbing.value = false
  scrubRatio.value = null
}

function onHandlePointerDown(which: 'in' | 'out', e: PointerEvent): void {
  const target = e.currentTarget as HTMLElement | null
  if (!target) return
  e.preventDefault()
  e.stopPropagation()
  target.setPointerCapture(e.pointerId)
  draggingHandle.value = which
  sliceResult.value = null
}

function onHandlePointerMove(e: PointerEvent): void {
  if (!draggingHandle.value) return
  e.stopPropagation()
  const ratio = ratioFromPointer(e.clientX)
  if (draggingHandle.value === 'in') {
    sliceInRatio.value = Math.max(0, Math.min(sliceOutRatio.value - 0.01, ratio))
  } else {
    sliceOutRatio.value = Math.min(1, Math.max(sliceInRatio.value + 0.01, ratio))
  }
}

function onHandlePointerUp(e: PointerEvent): void {
  if (!draggingHandle.value) return
  e.stopPropagation()
  draggingHandle.value = null
}
</script>

<template>
  <footer class="timeline-bar">
    <!-- Inline Episode Slice Export Bar (shown when slice mode active) -->
    <div v-if="sliceMode" class="slice-popover" role="region" aria-label="片段切片与数据集导出">
      <div class="slice-group">
        <span class="rs-section-label">Episode 切片</span>
        <span class="rs-badge rs-badge--blue rs-mono">
          [{{ formatTime(sliceInSec) }} .. {{ formatTime(sliceOutSec) }}] ({{ sliceDurationSec.toFixed(1) }}s)
        </span>
        <button
          type="button"
          class="rs-btn btn-xs"
          title="将当前播放头设为切片起点 [In]"
          @click="setInToCursor"
        >
          设为起点 [In]
        </button>
        <button
          type="button"
          class="rs-btn btn-xs"
          title="将当前播放头设为切片终点 Out]"
          @click="setOutToCursor"
        >
          设为终点 Out]
        </button>
      </div>

      <div class="slice-group">
        <select v-model="sliceTag" class="rs-input slice-select" aria-label="片段标签">
          <option v-for="t in SLICE_TAGS" :key="t.value" :value="t.value">
            {{ t.label }}
          </option>
        </select>

        <select v-model="sliceFormat" class="rs-input slice-select" aria-label="导出格式">
          <option v-for="f in SLICE_FORMATS" :key="f.value" :value="f.value">
            {{ f.label }}
          </option>
        </select>

        <button
          type="button"
          class="rs-btn rs-btn--primary btn-xs"
          :disabled="slicing"
          @click="exportEpisodeSlice"
        >
          {{ slicing ? '导出中...' : '导出切片' }}
        </button>
      </div>

      <div v-if="sliceResult" class="slice-result">
        <template v-if="sliceResult.ok">
          <span class="rs-badge rs-badge--ok rs-mono">
            {{ sliceResult.frames_kept ?? 0 }} 帧
          </span>
          <span v-if="sliceResult.crc_verified" class="rs-badge rs-badge--ok rs-mono">
            CRC ✓
          </span>
          <span v-if="sliceResult.bytes_written" class="rs-mono result-bytes">
            {{ formatBytes(sliceResult.bytes_written) }}
          </span>
          <a
            v-if="sliceResult.download_url"
            :href="sliceResult.download_url"
            :download="sliceResult.filename || 'episode_slice'"
            class="rs-btn rs-btn--ok btn-xs slice-download"
          >
            下载 {{ sliceResult.filename || '切片文件' }}
          </a>
        </template>
        <span v-else class="slice-error">
          {{ sliceResult.error || '切片导出失败' }}
        </span>
      </div>
    </div>

    <div class="timeline-left">
      <span
        class="rs-badge"
        :class="mode === 'live' ? 'rs-badge--ok' : 'rs-badge--blue'"
      >
        <span class="rs-status-dot" :class="mode === 'live' ? 'is-live' : 'is-warn'" />
        {{ mode === 'live' ? 'LIVE 实时' : 'MCAP 回放' }}
      </span>

      <div class="transport-group">
        <button
          type="button"
          class="rs-btn transport-btn"
          title="后退一帧 (-100ms)"
          @click="stepBy(-100)"
        >
          ⏮
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--primary transport-btn transport-btn--play"
          :title="playing ? '暂停' : '播放'"
          @click="togglePlay"
        >
          {{ playing ? '⏸' : '▶' }}
        </button>
        <button
          type="button"
          class="rs-btn transport-btn"
          title="前进一帧 (+100ms)"
          @click="stepBy(100)"
        >
          ⏭
        </button>
      </div>

      <div class="speed-group" aria-label="播放倍速">
        <button
          v-for="s in SPEEDS"
          :key="s"
          type="button"
          class="speed-pill"
          :class="{ 'is-active': Math.abs(speed - s) < 0.01 }"
          @click="setSpeed(s)"
        >
          {{ s }}×
        </button>
      </div>
    </div>

    <div class="timeline-center">
      <div
        ref="trackRef"
        class="scrubber-track"
        role="slider"
        aria-label="时间轴进度"
        :aria-valuemin="0"
        :aria-valuemax="100"
        :aria-valuenow="Math.round(progressRatio * 100)"
        tabindex="0"
        @pointerdown="onTrackPointerDown"
        @pointermove="onTrackPointerMove"
        @pointerup="onTrackPointerUp"
        @pointercancel="onTrackPointerUp"
      >
        <div class="scrubber-rail">
          <div class="scrubber-fill" :style="{ width: `${progressRatio * 100}%` }" />
        </div>

        <!-- Slice [In .. Out] Highlight Bracket & Handles -->
        <template v-if="sliceMode">
          <div
            class="slice-range-band"
            :style="{
              left: `${sliceInRatio * 100}%`,
              width: `${Math.max(0.5, (sliceOutRatio - sliceInRatio) * 100)}%`
            }"
          />
          <button
            type="button"
            class="slice-handle slice-handle--in rs-mono"
            :style="{ left: `${sliceInRatio * 100}%` }"
            title="拖动调整切片起点 [In]"
            @pointerdown="onHandlePointerDown('in', $event)"
            @pointermove="onHandlePointerMove"
            @pointerup="onHandlePointerUp"
            @pointercancel="onHandlePointerUp"
            @click.stop
          >
            [
          </button>
          <button
            type="button"
            class="slice-handle slice-handle--out rs-mono"
            :style="{ left: `${sliceOutRatio * 100}%` }"
            title="拖动调整切片终点 Out]"
            @pointerdown="onHandlePointerDown('out', $event)"
            @pointermove="onHandlePointerMove"
            @pointerup="onHandlePointerUp"
            @pointercancel="onHandlePointerUp"
            @click.stop
          >
            ]
          </button>
        </template>

        <!-- Event Mark Pins -->
        <button
          v-for="(mark, idx) in marks"
          :key="`${mark.ts_ns}-${idx}`"
          type="button"
          class="scrubber-mark"
          :class="`scrubber-mark--${mark.kind}`"
          :style="{ left: `${markPercent(mark)}%` }"
          :title="`${mark.label} (${formatTime((mark.ts_ns - startNs) / 1e9)})`"
          @pointerdown.stop
          @click.stop="seekToMark(mark)"
          @mouseenter="hoveredMark = mark"
          @mouseleave="hoveredMark = null"
        />

        <!-- Playhead -->
        <div class="scrubber-thumb" :style="{ left: `${progressRatio * 100}%` }" />

        <div
          v-if="hoveredMark"
          class="scrubber-tooltip"
          :style="{ left: `${markPercent(hoveredMark)}%` }"
        >
          <span class="rs-mono">{{ formatTime((hoveredMark.ts_ns - startNs) / 1e9) }}</span>
          <span>{{ hoveredMark.label }}</span>
        </div>
      </div>

      <div class="time-readout rs-mono">
        <span class="time-curr">{{ formatTime(displayElapsedSec) }}</span>
        <span class="time-sep">/</span>
        <span class="time-total">{{ formatTime(displayTotalSec) }}</span>
      </div>
    </div>

    <div class="timeline-right">
      <span v-if="marks.length > 0" class="marks-count rs-mono">
        {{ marks.length }} 标记
      </span>
      <button
        type="button"
        class="rs-btn"
        :class="{ 'rs-btn--primary': sliceMode }"
        title="开启/关闭片段区间切片与 MCAP / LeRobot 导出"
        @click="toggleSliceMode"
      >
        切片
      </button>
      <button
        type="button"
        class="rs-btn"
        :class="{ 'rs-btn--ok': mode === 'live' }"
        title="跳转至实时流末端"
        @click="jumpToLive"
      >
        跳转实时
      </button>
    </div>
  </footer>
</template>

<style scoped lang="scss">
.timeline-bar {
  position: relative;
  height: 52px;
  min-height: 52px;
  padding: 0 12px;
  display: flex;
  align-items: center;
  gap: 14px;
  background: var(--panel);
  border-top: 1px solid var(--line);
  user-select: none;
}

.slice-popover {
  position: absolute;
  right: 12px;
  bottom: calc(100% + 6px);
  z-index: 40;
  padding: 7px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  box-shadow: var(--shadow-elevated);
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 8px 12px;
  max-width: calc(100vw - 24px);
}

.slice-group {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
}

.slice-select {
  height: 24px;
  padding: 0 6px;
  font-size: 11px;
}

.btn-xs {
  height: 24px;
  padding: 0 8px;
  font-size: 11px;
}

.slice-result {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  padding-left: 8px;
  border-left: 1px solid var(--line);
}

.result-bytes {
  font-size: 10px;
  color: var(--text-soft);
}

.slice-download {
  text-decoration: none;
}

.slice-error {
  font-size: 11px;
  color: var(--signal-danger);
}

.timeline-left {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-shrink: 0;
}

.transport-group {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}

.transport-btn {
  width: 28px;
  padding: 0;
  font-size: 11px;

  &--play {
    width: 32px;
  }
}

.speed-group {
  display: inline-flex;
  align-items: center;
  border: 1px solid var(--line-strong);
  border-radius: var(--radius-sm);
  overflow: hidden;
  background: var(--bg);
}

.speed-pill {
  height: 24px;
  padding: 0 6px;
  border: none;
  border-right: 1px solid var(--line);
  background: transparent;
  color: var(--text-faint);
  font-family: var(--mono);
  font-size: 10px;

  &:last-child {
    border-right: none;
  }

  &:hover {
    background: var(--surface-hover);
    color: var(--text);
  }

  &.is-active {
    background: var(--surface-active);
    color: var(--signal-blue);
    font-weight: 600;
  }
}

.timeline-center {
  flex: 1;
  min-width: 140px;
  display: flex;
  align-items: center;
  gap: 12px;
}

.scrubber-track {
  position: relative;
  flex: 1;
  height: 28px;
  display: flex;
  align-items: center;
  cursor: pointer;
  touch-action: none;
}

.scrubber-rail {
  width: 100%;
  height: 5px;
  border-radius: 3px;
  background: var(--panel-soft);
  border: 1px solid var(--line-strong);
  overflow: hidden;
}

.scrubber-fill {
  height: 100%;
  background: var(--signal-blue);
}

.slice-range-band {
  position: absolute;
  top: 50%;
  height: 12px;
  transform: translateY(-50%);
  background: var(--surface-active);
  border-top: 1px solid var(--signal-warn);
  border-bottom: 1px solid var(--signal-warn);
  pointer-events: none;
  z-index: 2;
}

.slice-handle {
  position: absolute;
  top: 50%;
  width: 14px;
  height: 20px;
  padding: 0;
  transform: translate(-50%, -50%);
  border-radius: var(--radius-xs);
  border: 1px solid var(--signal-warn);
  background: var(--panel);
  color: var(--signal-warn);
  font-size: 11px;
  font-weight: 700;
  line-height: 1;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  cursor: ew-resize;
  z-index: 4;

  &:hover {
    background: var(--panel-soft);
  }
}

.scrubber-mark {
  position: absolute;
  top: 50%;
  width: 8px;
  height: 14px;
  padding: 0;
  border-radius: 2px;
  border: 1px solid var(--bg);
  transform: translate(-50%, -50%);
  z-index: 2;

  &--loop {
    background: var(--signal-ok);
  }

  &--warn {
    background: var(--signal-warn);
  }

  &--mark {
    background: var(--signal-blue);
  }

  &:hover {
    transform: translate(-50%, -50%) scale(1.18);
  }
}

.scrubber-thumb {
  position: absolute;
  top: 50%;
  width: 11px;
  height: 16px;
  border-radius: 2px;
  background: var(--text);
  border: 1px solid var(--bg);
  transform: translate(-50%, -50%);
  pointer-events: none;
  z-index: 3;
}

.scrubber-tooltip {
  position: absolute;
  bottom: calc(100% + 4px);
  transform: translateX(-50%);
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 3px 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  color: var(--text);
  font-size: 10px;
  white-space: nowrap;
  box-shadow: var(--shadow-elevated);
  pointer-events: none;
  z-index: 20;
}

.time-readout {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 11px;
  color: var(--text);
  flex-shrink: 0;
}

.time-sep,
.time-total {
  color: var(--text-faint);
}

.timeline-right {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.marks-count {
  font-size: 10px;
  color: var(--text-faint);
}
</style>
