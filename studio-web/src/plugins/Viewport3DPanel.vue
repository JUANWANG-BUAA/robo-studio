<template>
  <div class="vp-root">
    <!-- 3D WebGL2 Canvas Mount -->
    <div
      ref="canvasMountRef"
      class="vp-canvas-mount"
      :class="{ 'is-measuring': measureActive || annotateActive || navGoalActive }"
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

      <!-- 3D Space Measurement Ruler & 3D Box Annotation Tools -->
      <div class="vp-pill-group">
        <button
          type="button"
          class="vp-btn"
          :class="{ 'is-ok': measureActive }"
          title="3D 测距尺：在场景中依次点击 A / B 两点测量 Δd / Δxy / Δz / θ"
          @click="toggleMeasureMode"
        >
          测距{{ measureActive ? '中' : '' }}
        </button>
        <button
          type="button"
          class="vp-btn"
          :class="{ 'is-warn': annotateActive }"
          title="交互式 3D 标注框：点击地面放置带类别标签的 3D 包围盒并支持导出 JSON / KITTI"
          @click="toggleAnnotateMode"
        >
          3D 标注{{ annotateActive ? '中' : '' }}
        </button>
      </div>

      <!-- 2D Nav Goal & 3D Transform Gizmo -->
      <div class="vp-pill-group">
        <button
          type="button"
          class="vp-btn"
          :class="{ 'is-ok': navGoalActive }"
          title="左键按下拖拽地面设定 2D 导航目标与航向"
          @click="toggleNavGoalMode"
        >
          导航目标{{ navGoalActive ? '中' : '' }}
        </button>
        <span v-if="activeNavGoal" class="vp-goal-inline">
          Goal ({{ activeNavGoal.x.toFixed(2) }}, {{ activeNavGoal.y.toFixed(2) }},
          {{ formatDeg(activeNavGoal.yaw) }}°)
        </span>
        <button
          type="button"
          class="vp-btn"
          :class="{
            'is-accent': gizmoMode === 'extrinsics',
            'is-warn': gizmoMode === 'ee_target'
          }"
          title="循环切换 3D 变换控制器：关闭 / 传感器外参 / 机械臂末端目标"
          @click="cycleGizmoMode"
        >
          {{ gizmoLabel }}
        </button>
      </div>

      <!-- Octree Multi-Level LOD Selector -->
      <div class="vp-pill-group" role="group" aria-label="八叉树点云细节层级">
        <button
          v-for="item in lodLevels"
          :key="item.level"
          type="button"
          class="vp-btn"
          :class="{ 'is-active': octreeLod === item.level }"
          @click="selectOctreeLod(item.level)"
        >
          {{ item.label }}
        </button>
      </div>

      <!-- 3DGS Splat Density Quick Selector (visible when 3DGS layer is active) -->
      <div
        v-if="isLayerOn('layer-gaussian-splats')"
        class="vp-pill-group"
        role="group"
        aria-label="3DGS 高斯泼溅密度"
      >
        <span class="vp-field-label vp-gs-tag">3DGS</span>
        <button
          v-for="item in splatDensityPresets"
          :key="item.count"
          type="button"
          class="vp-btn"
          :class="{ 'is-accent': splatDensity === item.count }"
          :disabled="updatingSplatDensity"
          @click="selectSplatDensity(item.count)"
        >
          {{ item.label }}
        </button>
        <span class="vp-mono-val vp-gs-stat">
          {{ formatCount(stats.splatCount) }} · {{ stats.splatSortMs.toFixed(1) }}ms
        </span>
      </div>
    </div>

    <!-- Floating Interaction Hint / Measurement & Annotation HUD Chips -->
    <div
      v-if="measureActive || annotateActive || navGoalActive || gizmoMode !== 'off'"
      class="vp-overlay-stack"
    >
      <div v-if="navGoalActive" class="vp-measure-chip vp-measure-chip--ok">
        <span class="vp-measure-hint">
          导航目标模式：在地面左键按下确定位置，拖拽设定航向角松开下发
        </span>
      </div>

      <div v-if="gizmoMode !== 'off'" class="vp-measure-chip vp-measure-chip--accent">
        <span class="vp-measure-hint">
          {{
            gizmoMode === 'extrinsics'
              ? '3D Gizmo（传感器外参）：拖拽坐标轴实时微调 LiDAR-Camera 平移外参'
              : '3D Gizmo（末端 IK）：拖拽靶标实时求解 6-DoF 逆运动学'
          }}
        </span>
        <template v-if="gizmoMode === 'ee_target' && latestIk">
          <span
            class="vp-ik-tag"
            :class="latestIk.converged ? 'is-ok' : 'is-warn'"
          >
            {{ latestIk.converged ? '收敛 ✓' : '边界夹紧' }}
          </span>
          <span class="vp-measure-delta">
            err {{ latestIk.pos_error_mm.toFixed(1) }}mm · {{ latestIk.iterations }}it · μ={{ latestIk.manipulability.toFixed(3) }}
          </span>
        </template>
      </div>

      <!-- Active 3D Measurement Ruler Chip (only visible when 测距 tool is active) -->
      <div v-if="measureActive" class="vp-measure-chip vp-measure-chip--interactive">
        <template v-if="measurement.distanceM !== null">
          <span class="vp-measure-title">Δd {{ measurement.distanceM.toFixed(2) }} m</span>
          <span class="vp-measure-delta">
            Δxy {{ measurement.horizontalM.toFixed(2) }}m · Δz {{ formatSigned(measurement.verticalM) }}m · θ {{ measurement.bearingDeg.toFixed(1) }}°
          </span>
        </template>
        <template v-else-if="measurement.pointA !== null">
          <span class="vp-measure-hint">
            已标定 A ({{ measurement.pointA[0].toFixed(2) }}, {{ measurement.pointA[1].toFixed(2) }},
            {{ measurement.pointA[2].toFixed(2) }}) · 请点击目标点 B
          </span>
        </template>
        <template v-else>
          <span class="vp-measure-hint">3D 测距尺：在点云或地面依次点击两点 A / B</span>
        </template>
        <button
          v-if="measurement.pointA !== null"
          type="button"
          class="vp-btn vp-btn--subtle"
          @click="clearMeasurement"
        >
          清除测距
        </button>
      </div>

      <!-- Active 3D Box Annotation Chip (only visible when 3D 标注 tool is active) -->
      <div v-if="annotateActive" class="vp-measure-chip vp-measure-chip--warn vp-measure-chip--interactive">
        <span class="vp-measure-hint">点击地面放置</span>
        <div class="vp-ann-classes" role="group" aria-label="3D 标注类别">
          <button
            v-for="cls in annotationClasses"
            :key="cls.id"
            type="button"
            class="vp-btn vp-ann-cls-btn"
            :class="{ 'is-active': activeAnnotationClass === cls.id }"
            @click="activeAnnotationClass = cls.id"
          >
            <span class="vp-ann-dot" :style="{ backgroundColor: cls.colorHex }" />
            {{ cls.id }}
          </button>
        </div>
        <span class="vp-measure-delta">{{ annotations.length }} 框</span>
        <button
          v-if="annotations.length > 0"
          type="button"
          class="vp-btn vp-btn--subtle"
          @click="clearAnnotations"
        >
          清除
        </button>
        <button
          type="button"
          class="vp-btn is-accent"
          :disabled="annotations.length === 0"
          title="导出 3D 标注 (JSON)"
          @click="downloadAnnotations('json')"
        >
          导出 3D 标注 (JSON)
        </button>
        <button
          type="button"
          class="vp-btn vp-btn--subtle"
          :disabled="annotations.length === 0"
          title="导出 KITTI 3D 标注 (.txt)"
          @click="downloadAnnotations('kitti')"
        >
          KITTI
        </button>
      </div>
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
        <span class="vp-hud-sep">·</span>
        <span class="vp-hud-badge">LOD L{{ octreeLod }}</span>
        <template v-if="isLayerOn('layer-gaussian-splats')">
          <span class="vp-hud-sep">·</span>
          <span class="vp-hud-badge vp-hud-badge--blue">
            3DGS {{ formatCount(stats.splatCount) }} splats · sort {{ stats.splatSortMs.toFixed(1) }}ms
          </span>
        </template>
        <template v-if="activeNavGoal">
          <span class="vp-hud-sep">·</span>
          <span class="vp-hud-badge vp-hud-badge--ok">
            Goal ({{ activeNavGoal.x.toFixed(1) }}, {{ activeNavGoal.y.toFixed(1) }},
            {{ formatDeg(activeNavGoal.yaw) }}°)
          </span>
        </template>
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
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import type { NavGoal } from '@/sdk/types'
import { studioStream } from '@/sdk/binaryClient'
import { pluginRegistry } from '@/sdk/registry'
import {
  StudioSceneEngine,
  type CameraPreset,
  type GizmoMode,
  type PointColorMode,
  type ViewportStats
} from '@/renderer/StudioSceneEngine'
import {
  ANNOTATION_CLASSES,
  type AnnotatedBox3D,
  type AnnotationClass,
  type MeasureRulerResult
} from '@/renderer/layers'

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
const measurement = ref<MeasureRulerResult>({
  pointA: null,
  pointB: null,
  distanceM: null,
  horizontalM: 0,
  verticalM: 0,
  bearingDeg: 0,
  dx: 0,
  dy: 0,
  dz: 0
})

const annotateActive = ref(false)
const annotationClasses = ANNOTATION_CLASSES
const activeAnnotationClass = ref<AnnotationClass>('car')
const annotations = ref<AnnotatedBox3D[]>([])

const latestIk = computed(() => studioStream.latestIkSolution.value)

const navGoalActive = ref(false)
const activeNavGoal = ref<NavGoal | null>(null)
const gizmoMode = ref<GizmoMode>('off')
const octreeLod = ref<0 | 1 | 2>(1)
const splatDensity = ref<number>(2400)
const updatingSplatDensity = ref(false)

const stats = reactive<ViewportStats>({
  fps: 60,
  drawCalls: 0,
  mapPoints: 0,
  liveScanPoints: 0,
  edlEnabled: true,
  edlStrength: 1.2,
  cameraPreset: 'free',
  splatCount: 0,
  splatSortMs: 0,
  splatCapacity: 16384
})

const splatDensityPresets: ReadonlyArray<{ count: number; label: string }> = [
  { count: 2400, label: '2.4K' },
  { count: 25000, label: '25K' },
  { count: 100000, label: '100K' }
]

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

const lodLevels: ReadonlyArray<{ level: 0 | 1 | 2; label: string }> = [
  { level: 0, label: 'L0 粗' },
  { level: 1, label: 'L1 中' },
  { level: 2, label: 'L2 精' }
]

const quickLayers: ReadonlyArray<{ id: string; label: string }> = [
  { id: 'layer-voxel-map', label: '地图' },
  { id: 'layer-pose-graph', label: '位姿图' },
  { id: 'layer-covariance', label: '协方差' },
  { id: 'layer-truth-heatmap', label: '真值误差' },
  { id: 'layer-vehicle-tf', label: '车体TF' },
  { id: 'layer-vla-overlay', label: 'VLA' },
  { id: 'layer-urdf-model', label: 'URDF' },
  { id: 'layer-gaussian-splats', label: '3DGS' },
  { id: 'layer-measure-annotate', label: '测距/标注' }
]

const gizmoLabel = computed(() => {
  if (gizmoMode.value === 'extrinsics') return 'Gizmo: 外参'
  if (gizmoMode.value === 'ee_target') return 'Gizmo: 末端'
  return 'Gizmo: 关'
})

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

function deactivateAllPointerTools(): void {
  measureActive.value = false
  annotateActive.value = false
  if (navGoalActive.value) {
    navGoalActive.value = false
    engine?.setNavGoalMode(false)
  }
  if (gizmoMode.value !== 'off') {
    gizmoMode.value = 'off'
    engine?.setGizmoMode('off')
  }
}

function toggleMeasureMode(): void {
  const next = !measureActive.value
  deactivateAllPointerTools()
  measureActive.value = next
}

function clearMeasurement(): void {
  engine?.clearMeasure()
  measurement.value = {
    pointA: null,
    pointB: null,
    distanceM: null,
    horizontalM: 0,
    verticalM: 0,
    bearingDeg: 0,
    dx: 0,
    dy: 0,
    dz: 0
  }
}

function toggleAnnotateMode(): void {
  const next = !annotateActive.value
  deactivateAllPointerTools()
  annotateActive.value = next
}

function clearAnnotations(): void {
  engine?.clearAnnotations()
  annotations.value = []
}

function downloadAnnotations(format: 'json' | 'kitti'): void {
  if (!engine || annotations.value.length === 0) return
  const content =
    format === 'json' ? engine.exportAnnotationsJson() : engine.exportAnnotationsKitti()
  const mime = format === 'json' ? 'application/json;charset=utf-8' : 'text/plain;charset=utf-8'
  const ext = format === 'json' ? 'json' : 'txt'
  const stamp = new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)
  const blob = new Blob([content], { type: mime })
  const url = URL.createObjectURL(blob)
  const anchor = document.createElement('a')
  anchor.href = url
  anchor.download = `robostudio_3d_annotations_${stamp}.${ext}`
  document.body.appendChild(anchor)
  anchor.click()
  document.body.removeChild(anchor)
  URL.revokeObjectURL(url)
}

function toggleNavGoalMode(): void {
  const next = !navGoalActive.value
  deactivateAllPointerTools()
  navGoalActive.value = next
  engine?.setNavGoalMode(next)
}

function cycleGizmoMode(): void {
  const next: GizmoMode =
    gizmoMode.value === 'off'
      ? 'extrinsics'
      : gizmoMode.value === 'extrinsics'
        ? 'ee_target'
        : 'off'
  if (next !== 'off') {
    measureActive.value = false
    annotateActive.value = false
    if (navGoalActive.value) {
      navGoalActive.value = false
      engine?.setNavGoalMode(false)
    }
  }
  gizmoMode.value = next
  engine?.setGizmoMode(next)
}

function selectOctreeLod(level: 0 | 1 | 2): void {
  octreeLod.value = level
  void studioStream.setOctreeLod(level)
}

async function selectSplatDensity(count: number): Promise<void> {
  splatDensity.value = count
  updatingSplatDensity.value = true
  try {
    await studioStream.setGaussianSplatDensity(count)
  } finally {
    updatingSplatDensity.value = false
  }
}

function onPointerDown(evt: PointerEvent): void {
  downX = evt.clientX
  downY = evt.clientY
  downButton = evt.button
}

function onPointerUp(evt: PointerEvent): void {
  if ((!measureActive.value && !annotateActive.value) || navGoalActive.value || gizmoMode.value !== 'off' || downButton !== 0 || !engine) {
    return
  }
  const moved = Math.hypot(evt.clientX - downX, evt.clientY - downY)
  if (moved > 5) return // Ignore orbit drags

  const picked = engine.pickWorldPoint(evt.clientX, evt.clientY)
  if (!picked) return

  if (measureActive.value) {
    measurement.value = engine.addMeasurePoint(picked)
  } else if (annotateActive.value) {
    engine.addAnnotationBox(picked, activeAnnotationClass.value)
    annotations.value = engine.getAnnotations()
  }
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

function formatDeg(rad: number): string {
  return Math.round((rad * 180) / Math.PI).toString()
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
      stats.splatCount = next.splatCount
      stats.splatSortMs = next.splatSortMs
      stats.splatCapacity = next.splatCapacity
    },
    onNavGoalUpdated: (goal) => {
      activeNavGoal.value = goal ? { ...goal } : null
    },
    onNavGoalCommitted: (goal) => {
      activeNavGoal.value = { ...goal }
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

.vp-goal-inline {
  padding: 0 5px;
  font-family: var(--mono, ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  font-size: 10px;
  color: #9fc2a2;
  white-space: nowrap;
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

.vp-gs-tag {
  padding: 0 3px;
  font-size: 10px;
  font-weight: 600;
  color: #8aa0d8;
}

.vp-gs-stat {
  min-width: auto;
  padding: 0 4px;
  color: #9bb8d3;
  white-space: nowrap;
}

.vp-overlay-stack {
  position: absolute;
  top: 8px;
  left: 8px;
  right: 8px;
  z-index: 12;
  display: flex;
  flex-direction: column;
  align-items: flex-end;
  gap: 5px;
  pointer-events: none;
}

.vp-measure-chip {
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

  &.vp-measure-chip--ok {
    border-color: #7ea882;
  }

  &.vp-measure-chip--accent {
    border-color: #598b8d;
  }

  &.vp-measure-chip--warn {
    border-color: #c8a45d;
  }

  &.vp-measure-chip--interactive {
    pointer-events: auto;
    flex-wrap: wrap;
  }
}

.vp-ik-tag {
  padding: 1px 5px;
  border-radius: 3px;
  font-size: 10px;
  font-weight: 600;

  &.is-ok {
    background: #203229;
    border: 1px solid #7ea882;
    color: #c3e2c6;
  }

  &.is-warn {
    background: #332c1f;
    border: 1px solid #c8a45d;
    color: #e8cf94;
  }
}

.vp-ann-classes {
  display: inline-flex;
  align-items: center;
  gap: 3px;
}

.vp-ann-cls-btn {
  gap: 4px;
  height: 20px;
  padding: 0 6px;
  font-size: 10px;
}

.vp-ann-dot {
  display: inline-block;
  width: 6px;
  height: 6px;
  border-radius: 50%;
  flex-shrink: 0;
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
