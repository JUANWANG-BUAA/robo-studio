<script setup lang="ts">
import { computed, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { TimelineMark } from '../sdk/types'

const SPEEDS = [0.25, 0.5, 1, 2, 4]

const trackRef = ref<HTMLElement | null>(null)
const isScrubbing = ref(false)
const scrubRatio = ref<number | null>(null)
const hoveredMark = ref<TimelineMark | null>(null)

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

function formatTime(sec: number): string {
  const clamped = Math.max(0, Number.isFinite(sec) ? sec : 0)
  const mins = Math.floor(clamped / 60)
  const rem = clamped - mins * 60
  return `${String(mins).padStart(2, '0')}:${rem.toFixed(1).padStart(4, '0')}`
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
</script>

<template>
  <footer class="timeline-bar">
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
