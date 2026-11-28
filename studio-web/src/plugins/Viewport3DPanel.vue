<template>
  <div class="vp-root">
    <!-- 3D WebGL2 Canvas Mount -->
    <div
      ref="canvasMountRef"
      class="vp-canvas-mount"
      :class="{ 'is-measuring': measureActive }"
      @pointerdown="onPointerDown"
      @pointerup="onPointerUp"
    />

    <!-- Top Compact Ink-Editorial Studio Toolbar -->
    <div class="vp-toolbar" role="toolbar" aria-label="3D 视口控制栏">
      <!-- Camera Presets -->
      <div class="vp-pill-group">
        <button
          v-for="item in cameraPresets"
          :key="item.id"
          type="button"
          class="vp-btn"
          :class="{ 'is-active': item.id !== 'reset' && cameraPreset === item.id }"
          @click="applyCameraPreset(item.id)"
        >
          {{ item.label }}
        </button>
      </div>

      <!-- Eye-Dome Lighting (EDL) -->
      <div class="vp-pill-group">
        <button
          type="button"
          class="vp-btn"
          :class="{ 'is-accent': edlEnabled }"
          @click="toggleEdl"
        >
          EDL: {{ edlEnabled ? '开' : '关' }}
        </button>
        <label class="vp-slider-field" title="EDL 立体阴影强度">
          <span class="vp-field-label">强度</span>
          <input
            v-model.number="edlStrength"
            type="range"
            min="0.4"
            max="2.5"
            step="0.1"
            class="vp-range"
            :disabled="!edlEnabled"
            @input="syncEdlStrength"
          />
          <span class="vp-mono-val">{{ edlStrength.toFixed(1) }}</span>
        </label>
      </div>

      <!-- Color Mode & Point Size -->
      <div class="vp-pill-group">
        <button
          v-for="mode in colorModes"
          :key="mode.id"
          type="button"
          class="vp-btn"
          :class="{ 'is-active': colorMode === mode.id }"
          @click="selectColorMode(mode.id)"
        >
          {{ mode.label }}
        </button>
        <label class="vp-slider-field" title="点云渲染像素尺寸">
          <span class="vp-field-label">点径</span>
          <input
            v-model.number="pointSize"
            type="range"
            min="1.5"
            max="6.0"
            step="0.5"
            class="vp-range"
            @input="syncPointSize"
          />
          <span class="vp-mono-val">{{ pointSize.toFixed(1) }}px</span>
        </label>
      </div>

      <!-- Z-Slice Section Clipping -->
      <div class="vp-pill-group">
        <button
          type="button"
          class="vp-btn"
          :class="{ 'is-warn': zSliceEnabled }"
          @click="toggleZSlice"
        >
          Z切片: {{ zSliceEnabled ? '开' : '关' }}
        </button>
        <template v-if="zSliceEnabled">
          <label class="vp-slider-field" title="Z 切片下限 (m)">
            <span class="vp-field-label">下</span>
            <input
              v-model.number="zSliceMin"
              type="range"
              min="-1.0"
              max="14.0"
              step="0.2"
              class="vp-range vp-range--short"
              @input="syncZSlice('min')"
            />
            <span class="vp-mono-val">{{ zSliceMin.toFixed(1) }}</span>
          </label>
          <label class="vp-slider-field" title="Z 切片上限 (m)">
            <span class="vp-field-label">上</span>
            <input
              v-model.number="zSliceMax"
              type="range"
              min="-1.0"
              max="14.0"
              step="0.2"
              class="vp-range vp-range--short"
              @input="syncZSlice('max')"
            />
            <span class="vp-mono-val">{{ zSliceMax.toFixed(1) }}m</span>
          </label>
        </template>
      </div>

      <!-- 3D Two-Point Measurement -->
      <div class="vp-pill-group">
        <button
          type="button"
          class="vp-btn"
          :class="{ 'is-ok': measureActive }"
          @click="toggleMeasureMode"
        >
          3D测距{{ measureActive ? '中' : '' }}
        </button>
        <button
          v-if="measurement.pointA !== null"
          type="button"
          class="vp-btn vp-btn--subtle"
          @click="clearMeasurement"
        >
          清除
        </button>
      </div>
    </div>

    <!-- 3D Measurement Result HUD Chip -->
    <div v-if="measureActive || measurement.pointA !== null" class="vp-measure-chip">
      <template v-if="measurement.distanceM !== null">
        <span class="vp-measure-title">D = {{ measurement.distanceM.toFixed(2) }} m</span>
        <span class="vp-measure-delta">
          (ΔX {{ formatSigned(measurement.dx) }}, ΔY {{ formatSigned(measurement.dy) }}, ΔZ
          {{ formatSigned(measurement.dz) }})
        </span>
      </template>
      <template v-else-if="measurement.pointA !== null">
        <span class="vp-measure-hint">
          已标定 A ({{ measurement.pointA[0].toFixed(2) }}, {{ measurement.pointA[1].toFixed(2) }},
          {{ measurement.pointA[2].toFixed(2) }}) · 请点击目标点 B
        </span>
      </template>
      <template v-else>
        <span class="vp-measure-hint">3D 测距模式：在点云或地面依次点击两点 A / B</span>
      </template>
    </div>

    <!-- Bottom-Left Live GPU HUD Strip & Quick Layer Pills -->
    <div class="vp-hud-strip">
      <div class="vp-hud-metrics">
        <span class="vp-hud-badge vp-hud-badge--ok">{{ stats.fps }} FPS</span>
        <span class="vp-hud-sep">·</span>
        <span class="vp-hud-badge">地图 {{ formatCount(stats.mapPoints) }} pts</span>
        <span class="vp-hud-sep">·</span>
        <span class="vp-hud-badge">扫描 {{ formatCount(stats.liveScanPoints) }} pts</span>
        <span class="vp-hud-sep">·</span>
        <span class="vp-hud-badge" :class="edlEnabled ? 'vp-hud-badge--blue' : ''">
          EDL {{ edlEnabled ? 'ON' : 'OFF' }}
        </span>
        <template v-if="zSliceEnabled">
          <span class="vp-hud-sep">·</span>
          <span class="vp-hud-badge vp-hud-badge--warn">
            Z切片 [{{ zSliceMin.toFixed(1) }}..{{ zSliceMax.toFixed(1) }}]m
          </span>
        </template>
      </div>

      <div class="vp-layer-pills">
        <button
          v-for="layer in quickLayers"
          :key="layer.id"
          type="button"
          class="vp-layer-pill"
          :class="{ 'is-on': isLayerOn(layer.id) }"
          @click="toggleLayer(layer.id)"
        >
          <span class="vp-layer-dot" :class="{ 'is-on': isLayerOn(layer.id) }" />
          {{ layer.label }}
        </button>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import { studioStream } from '@/sdk/binaryClient'
import { pluginRegistry } from '@/sdk/registry'
import {
  StudioSceneEngine,
  type CameraPreset,
  type PointColorMode,
  type ViewportStats
} from '@/renderer/StudioSceneEngine'
import type { MeasurementResult } from '@/renderer/layers'

const canvasMountRef = ref<HTMLElement | null>(null)
let engine: StudioSceneEngine | null = null

const cameraPreset = ref<CameraPreset>('free')
const edlEnabled = ref(true)
const edlStrength = ref(1.2)
const colorMode = ref<PointColorMode>('height')
const pointSize = ref(3.0)

const zSliceEnabled = ref(false)
const zSliceMin = ref(-1.0)
const zSliceMax = ref(14.0)

const measureActive = ref(false)
const measurement = ref<MeasurementResult>({
  pointA: null,
  pointB: null,
  distanceM: null,
  dx: 0,
  dy: 0,
  dz: 0
})

const stats = reactive<ViewportStats>({
  fps: 60,
  drawCalls: 0,
  mapPoints: 0,
  liveScanPoints: 0,
  edlEnabled: true,
  edlStrength: 1.2,
  cameraPreset: 'free'
})

const cameraPresets: ReadonlyArray<{ id: CameraPreset; label: string }> = [
  { id: 'free', label: '自由' },
  { id: 'top', label: '俯视' },
  { id: 'follow', label: '跟车' },
  { id: 'side', label: '侧视' },
  { id: 'reset', label: '重置' }
]

const colorModes: ReadonlyArray<{ id: PointColorMode; label: string }> = [
  { id: 'height', label: '高程' },
  { id: 'intensity', label: '强度' },
  { id: 'time', label: '等高带' }
]

const quickLayers: ReadonlyArray<{ id: string; label: string }> = [
  { id: 'layer-voxel-map', label: '地图' },
  { id: 'layer-pose-graph', label: '位姿图' },
  { id: 'layer-covariance', label: '协方差' },
  { id: 'layer-truth-heatmap', label: '真值误差' },
  { id: 'layer-vehicle-tf', label: '车体TF' },
  { id: 'layer-vla-overlay', label: 'VLA' }
]

let downX = 0
let downY = 0
let downButton = -1

function applyCameraPreset(preset: CameraPreset): void {
  engine?.setCameraPreset(preset)
  cameraPreset.value = preset === 'reset' ? 'free' : preset
}

function toggleEdl(): void {
  edlEnabled.value = !edlEnabled.value
  engine?.setEdlEnabled(edlEnabled.value)
}

function syncEdlStrength(): void {
  engine?.setEdlStrength(edlStrength.value)
}

function selectColorMode(mode: PointColorMode): void {
  colorMode.value = mode
  engine?.setColorMode(mode)
}

function syncPointSize(): void {
  engine?.setPointSize(pointSize.value)
}

function toggleZSlice(): void {
  zSliceEnabled.value = !zSliceEnabled.value
  if (zSliceEnabled.value) {
    engine?.setClipZ(zSliceMin.value, zSliceMax.value)
  } else {
    engine?.setClipZ(-100, 100)
  }
}

function syncZSlice(changed: 'min' | 'max'): void {
  if (changed === 'min' && zSliceMin.value > zSliceMax.value - 0.2) {
    zSliceMax.value = Math.min(14.0, Number((zSliceMin.value + 0.2).toFixed(1)))
  } else if (changed === 'max' && zSliceMax.value < zSliceMin.value + 0.2) {
    zSliceMin.value = Math.max(-1.0, Number((zSliceMax.value - 0.2).toFixed(1)))
  }
  if (zSliceEnabled.value) {
    engine?.setClipZ(zSliceMin.value, zSliceMax.value)
  }
}

function toggleMeasureMode(): void {
  measureActive.value = !measureActive.value
}

function clearMeasurement(): void {
  engine?.clearMeasure()
  measurement.value = {
    pointA: null,
    pointB: null,
    distanceM: null,
    dx: 0,
    dy: 0,
    dz: 0
  }
}

function onPointerDown(evt: PointerEvent): void {
  downX = evt.clientX
  downY = evt.clientY
  downButton = evt.button
}

function onPointerUp(evt: PointerEvent): void {
  if (!measureActive.value || downButton !== 0 || !engine) return
  const moved = Math.hypot(evt.clientX - downX, evt.clientY - downY)
  if (moved > 5) return // Ignore orbit drags

  const picked = engine.pickWorldPoint(evt.clientX, evt.clientY)
  if (!picked) return
  measurement.value = engine.addMeasurePoint(picked)
}

function isLayerOn(id: string): boolean {
  const map = pluginRegistry.layerVisibility.value
  if (id in map) return Boolean(map[id])
  return pluginRegistry.isLayerVisible(id)
}

function toggleLayer(id: string): void {
  pluginRegistry.toggleLayer(id)
}

function formatCount(n: number): string {
  return n.toLocaleString('en-US')
}

function formatSigned(v: number): string {
  const sign = v >= 0 ? '+' : ''
  return `${sign}${v.toFixed(2)}`
}

const snapshotFn = (): string | null => engine?.capturePngDataUrl() ?? null

onMounted(() => {
  if (!canvasMountRef.value) return
  engine = new StudioSceneEngine(canvasMountRef.value, {
    edlEnabled: edlEnabled.value,
    edlStrength: edlStrength.value,
    onStats: (next) => {
      stats.fps = next.fps
      stats.drawCalls = next.drawCalls
      stats.mapPoints = next.mapPoints
      stats.liveScanPoints = next.liveScanPoints
      stats.edlEnabled = next.edlEnabled
      stats.edlStrength = next.edlStrength
      stats.cameraPreset = next.cameraPreset
    }
  })
  engine.setColorMode(colorMode.value)
  engine.setPointSize(pointSize.value)
  if (zSliceEnabled.value) {
    engine.setClipZ(zSliceMin.value, zSliceMax.value)
  }
  studioStream.viewportSnapshotCallback = snapshotFn
})

onBeforeUnmount(() => {
  if (studioStream.viewportSnapshotCallback === snapshotFn) {
    studioStream.viewportSnapshotCallback = null
  }
  engine?.dispose()
  engine = null
})
</script>

<style scoped lang="scss">
.vp-root {
  position: relative;
  width: 100%;
  height: 100%;
  min-width: 0;
  min-height: 0;
  overflow: hidden;
  background-color: #11171e;
  user-select: none;
}

.vp-canvas-mount {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  background-color: #11171e;
  cursor: grab;

  &:active {
    cursor: grabbing;
  }

  &.is-measuring {
    cursor: crosshair;
  }
}

.vp-toolbar {
  position: absolute;
  top: 8px;
  left: 8px;
  right: 8px;
  z-index: 10;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
  pointer-events: none;
}

.vp-pill-group {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  padding: 3px 5px;
  border-radius: 5px;
  background: rgb(18 24 31 / 0.92);
  border: 1px solid #2b3844;
  pointer-events: auto;
}

.vp-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  height: 22px;
  padding: 0 7px;
  border-radius: 3px;
  border: 1px solid transparent;
  background: transparent;
  color: #b7c3ce;
  font-family: var(--sans, system-ui, sans-serif);
  font-size: 11px;
  font-weight: 500;
  line-height: 1;
  white-space: nowrap;
  transition: background-color 0.12s ease, border-color 0.12s ease, color 0.12s ease;

  &:hover {
    background: #222e3a;
    color: #e6ecf1;
  }

  &.is-active {
    background: #273545;
    border-color: #4e6e94;
    color: #e8eef4;
  }

  &.is-accent {
    background: #233342;
    border-color: #598b8d;
    color: #b8dce0;
  }

  &.is-warn {
    background: #332c1f;
    border-color: #c8a45d;
    color: #e8cf94;
  }

  &.is-ok {
    background: #203229;
    border-color: #7ea882;
    color: #c3e2c6;
  }

  &.vp-btn--subtle {
    color: #96a4b0;
    border-color: #2f3d4a;
  }
}

.vp-slider-field {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 0 4px;
  color: #9ba9b6;
  font-size: 10px;
}

.vp-field-label {
  color: #82919f;
  white-space: nowrap;
}

.vp-range {
  width: 58px;
  height: 14px;
  margin: 0;
  accent-color: #598b8d;
  cursor: pointer;

  &.vp-range--short {
    width: 48px;
  }

  &:disabled {
    opacity: 0.35;
    cursor: not-allowed;
  }
}

.vp-mono-val {
  min-width: 28px;
  font-family: var(--mono, ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  font-size: 10px;
  color: #cfd8e0;
  text-align: right;
}

.vp-measure-chip {
  position: absolute;
  bottom: 50px;
  right: 8px;
  z-index: 10;
  display: inline-flex;
  align-items: center;
  gap: 8px;
  padding: 5px 10px;
  border-radius: 5px;
  background: rgb(18 24 31 / 0.92);
  border: 1px solid #4e6e94;
  color: #e4ebf1;
  font-family: var(--mono, ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  font-size: 11px;
  pointer-events: none;
}

.vp-measure-title {
  color: #e6c574;
  font-weight: 600;
}

.vp-measure-delta {
  color: #b7c4d0;
}

.vp-measure-hint {
  color: #aebbc7;
  font-family: var(--sans, system-ui, sans-serif);
}

.vp-hud-strip {
  position: absolute;
  left: 8px;
  bottom: 8px;
  right: 8px;
  z-index: 10;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  pointer-events: none;
}

.vp-hud-metrics {
  display: inline-flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
  padding: 4px 8px;
  border-radius: 5px;
  background: rgb(18 24 31 / 0.92);
  border: 1px solid #2b3844;
  font-family: var(--mono, ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  font-size: 10px;
  color: #c2cdd6;
  pointer-events: auto;
}

.vp-hud-sep {
  color: #4f6070;
}

.vp-hud-badge {
  white-space: nowrap;

  &.vp-hud-badge--ok {
    color: #7ea882;
    font-weight: 600;
  }

  &.vp-hud-badge--blue {
    color: #8aa0d8;
    font-weight: 600;
  }

  &.vp-hud-badge--warn {
    color: #c8a45d;
  }
}

.vp-layer-pills {
  display: inline-flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 4px;
  padding: 3px 5px;
  border-radius: 5px;
  background: rgb(18 24 31 / 0.92);
  border: 1px solid #2b3844;
  pointer-events: auto;
}

.vp-layer-pill {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 20px;
  padding: 0 7px;
  border-radius: 3px;
  border: 1px solid #2b3844;
  background: #161e27;
  color: #8696a4;
  font-family: var(--sans, system-ui, sans-serif);
  font-size: 10px;
  font-weight: 500;
  line-height: 1;
  white-space: nowrap;
  transition: background-color 0.12s ease, border-color 0.12s ease, color 0.12s ease;

  &:hover {
    border-color: #45586a;
    color: #d7e0e8;
  }

  &.is-on {
    background: #202c38;
    border-color: #4a637a;
    color: #dfe7ee;
  }
}

.vp-layer-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #465564;

  &.is-on {
    background: #7ea882;
  }
}
</style>
