<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { DEFAULT_EXTRINSICS, studioStream } from '../sdk/binaryClient'
import type { CameraRgbFrame, ExtrinsicsConfig, LiveScanFrame } from '../sdk/types'

const canvasRef = ref<HTMLCanvasElement | null>(null)
const drawerOpen = ref(true)
const showVlmBoxes = ref(true)
const overlayOpacity = ref(0.88)
const pointRadius = ref(1.8)
const lockFocal = ref(true)
const projectedCount = ref(0)
const statusText = ref('')

const vlmDetCount = computed(() => studioStream.latestVla.value?.detections_2d.length ?? 0)

let statusTimer: number | null = null
let rafHandle: number | null = null
let cachedImgData: ImageData | null = null
let cachedW = 0
let cachedH = 0

const cfg = computed<ExtrinsicsConfig>({
  get: () => studioStream.extrinsics.value,
  set: (val) => {
    studioStream.extrinsics.value = val
  }
})

const camInfo = computed(() => {
  const cam = studioStream.latestCamera.value
  return cam ? `${cam.width}×${cam.height} #${cam.seq}` : '320×240 (待连接)'
})

function setTransientStatus(msg: string): void {
  statusText.value = msg
  if (statusTimer !== null) window.clearTimeout(statusTimer)
  statusTimer = window.setTimeout(() => {
    statusText.value = ''
    statusTimer = null
  }, 2400)
}

function updateField<K extends keyof ExtrinsicsConfig>(key: K, raw: number): void {
  if (!Number.isFinite(raw)) return
  const next: ExtrinsicsConfig = { ...studioStream.extrinsics.value, [key]: raw }
  if (lockFocal.value && key === 'fx') {
    next.fy = raw
  } else if (lockFocal.value && key === 'fy') {
    next.fx = raw
  }
  studioStream.extrinsics.value = next
  scheduleDraw()
}

function resetCalibration(): void {
  studioStream.extrinsics.value = { ...DEFAULT_EXTRINSICS }
  setTransientStatus('已重置默认 6-DoF 外参')
  scheduleDraw()
}

async function saveToBackend(): Promise<void> {
  const res = await studioStream.saveExtrinsics({ ...studioStream.extrinsics.value })
  setTransientStatus(res ? '外参已保存至后端' : '已本地应用（后端未响应）')
}

async function copyJson(): Promise<void> {
  const payload = JSON.stringify(studioStream.extrinsics.value, null, 2)
  try {
    await navigator.clipboard.writeText(payload)
    setTransientStatus('已复制标定 JSON')
  } catch {
    setTransientStatus('剪贴板不可用')
  }
}

/** Muted Ink depth ramp: near warm amber -> mid sage -> far slate blue */
function depthColorRgb(depthM: number): [number, number, number] {
  const t = Math.max(0, Math.min(1, (depthM - 0.5) / 22))
  if (t < 0.5) {
    const k = t * 2
    // #c9a75f (201,167,95) -> #7fb08e (127,176,142)
    return [
      Math.round(201 + (127 - 201) * k),
      Math.round(167 + (176 - 167) * k),
      Math.round(95 + (142 - 95) * k)
    ]
  }
  const k = (t - 0.5) * 2
  // #7fb08e (127,176,142) -> #8aa0d8 (138,160,216)
  return [
    Math.round(127 + (138 - 127) * k),
    Math.round(176 + (160 - 176) * k),
    Math.round(142 + (216 - 142) * k)
  ]
}

function scheduleDraw(): void {
  if (rafHandle !== null) return
  rafHandle = window.requestAnimationFrame(() => {
    rafHandle = null
    drawFrame(studioStream.latestCamera.value, studioStream.latestScan.value)
  })
}

function drawFrame(cam: CameraRgbFrame | null, scan: LiveScanFrame | null): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const ctx = canvas.getContext('2d')
  if (!ctx) return

  const width = cam && cam.width > 0 ? cam.width : 320
  const height = cam && cam.height > 0 ? cam.height : 240

  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width
    canvas.height = height
  }

  // 1. Draw RGB camera image or editorial calibration grid placeholder
  if (cam && cam.rgb24.length >= width * height * 3) {
    if (!cachedImgData || cachedW !== width || cachedH !== height) {
      cachedImgData = ctx.createImageData(width, height)
      cachedW = width
      cachedH = height
    }
    const dst = cachedImgData.data
    const src = cam.rgb24
    const totalPixels = width * height
    for (let i = 0, s = 0, d = 0; i < totalPixels; i += 1, s += 3, d += 4) {
      dst[d] = src[s]
      dst[d + 1] = src[s + 1]
      dst[d + 2] = src[s + 2]
      dst[d + 3] = 255
    }
    ctx.putImageData(cachedImgData, 0, 0)
  } else {
    ctx.fillStyle = '#121820'
    ctx.fillRect(0, 0, width, height)
    ctx.strokeStyle = '#26323c'
    ctx.lineWidth = 1
    for (let x = 40; x < width; x += 40) {
      ctx.beginPath()
      ctx.moveTo(x + 0.5, 0)
      ctx.lineTo(x + 0.5, height)
      ctx.stroke()
    }
    for (let y = 40; y < height; y += 40) {
      ctx.beginPath()
      ctx.moveTo(0, y + 0.5)
      ctx.lineTo(width, y + 0.5)
      ctx.stroke()
    }
    ctx.fillStyle = '#7d8a96'
    ctx.font = '11px monospace'
    ctx.textAlign = 'center'
    ctx.fillText('等待 /camera/rgb 图像流...', width / 2, height / 2 - 4)
  }

  // Subtle principal point optical crosshair
  const ext = studioStream.extrinsics.value
  ctx.save()
  ctx.strokeStyle = 'rgba(138, 160, 216, 0.4)'
  ctx.lineWidth = 1
  ctx.beginPath()
  ctx.moveTo(ext.cx - 8, ext.cy)
  ctx.lineTo(ext.cx + 8, ext.cy)
  ctx.moveTo(ext.cx, ext.cy - 8)
  ctx.lineTo(ext.cx, ext.cy + 8)
  ctx.stroke()
  ctx.restore()

  // 2. Project live LiDAR scan points via exact 6-DoF T_cam_lidar + pinhole intrinsics
  if (scan && scan.pointCount > 0 && overlayOpacity.value > 0.01) {
    const deg2rad = Math.PI / 180
    const rx = ext.roll_deg * deg2rad
    const ry = ext.pitch_deg * deg2rad
    const rz = ext.yaw_deg * deg2rad

    const cr = Math.cos(rx)
    const sr = Math.sin(rx)
    const cp = Math.cos(ry)
    const sp = Math.sin(ry)
    const cy = Math.cos(rz)
    const sy = Math.sin(rz)

    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    const r00 = cy * cp
    const r01 = cy * sp * sr - sy * cr
    const r02 = cy * sp * cr + sy * sr
    const r10 = sy * cp
    const r11 = sy * sp * sr + cy * cr
    const r12 = sy * sp * cr - cy * sr
    const r20 = -sp
    const r21 = cp * sr
    const r22 = cp * cr

    const { tx, ty, tz, fx, fy, cx, cy: pcy } = ext
    const xyzi = scan.xyzi
    const n = Math.min(scan.pointCount, Math.floor(xyzi.length / 4))

    // If frameMode === 0 (world frame), transform back into base_link using telemetry odom
    const useWorldInverse = scan.frameMode === 0
    const metrics = studioStream.latestTelemetry.value?.metrics
    const odomX = metrics?.odom_x ?? 0
    const odomY = metrics?.odom_y ?? 0
    const odomZ = metrics?.odom_z ?? 0
    const odomYaw = (metrics?.yaw_deg ?? 0) * deg2rad
    const cosNegYaw = Math.cos(-odomYaw)
    const sinNegYaw = Math.sin(-odomYaw)

    const alpha = Math.max(0, Math.min(1, overlayOpacity.value))
    const rad = Math.max(1, pointRadius.value)
    let visiblePts = 0

    ctx.save()
    ctx.globalAlpha = alpha

    for (let i = 0; i < n; i += 1) {
      const base = i * 4
      let lx = xyzi[base]
      let ly = xyzi[base + 1]
      let lz = xyzi[base + 2]

      if (useWorldInverse) {
        const dx = lx - odomX
        const dy = ly - odomY
        lx = cosNegYaw * dx - sinNegYaw * dy
        ly = sinNegYaw * dx + cosNegYaw * dy
        lz = lz - odomZ
      }

      const xRot = r00 * lx + r01 * ly + r02 * lz + tx
      const yRot = r10 * lx + r11 * ly + r12 * lz + ty
      const zRot = r20 * lx + r21 * ly + r22 * lz + tz

      // ROS sensor frame (+X fwd, +Y left, +Z up) -> optical camera frame (+Z fwd, +X right, +Y down)
      const xCam = -yRot
      const yCam = -zRot
      const zCam = xRot

      if (zCam <= 0.3) continue

      const u = fx * (xCam / zCam) + cx
      const v = fy * (yCam / zCam) + pcy

      if (u < 0 || u >= width || v < 0 || v >= height) continue

      const [crg, cgg, cbg] = depthColorRgb(zCam)
      ctx.fillStyle = `rgb(${crg},${cgg},${cbg})`
      ctx.fillRect(u - rad * 0.5, v - rad * 0.5, rad, rad)
      visiblePts += 1
    }

    ctx.restore()
    projectedCount.value = visiblePts
  } else {
    projectedCount.value = 0
  }

  // 3. Draw VLM 2D semantic bounding boxes + pill tags
  const vla = studioStream.latestVla.value
  if (showVlmBoxes.value && vla && vla.detections_2d.length > 0) {
    ctx.save()
    ctx.font = '10px "JetBrains Mono", Menlo, Consolas, monospace'
    ctx.textBaseline = 'top'
    for (const det of vla.detections_2d) {
      const [nx0, ny0, nx1, ny1] = det.bbox_norm
      const x = Math.max(1, Math.min(width - 2, Math.min(nx0, nx1) * width))
      const y = Math.max(1, Math.min(height - 2, Math.min(ny0, ny1) * height))
      const w = Math.max(6, Math.min(width - x - 1, Math.abs(nx1 - nx0) * width))
      const h = Math.max(6, Math.min(height - y - 1, Math.abs(ny1 - ny0) * height))

      const lower = det.label.toLowerCase()
      const stroke =
        lower.includes('car') || lower.includes('shuttle') || det.label.includes('车')
          ? '#c9a75f'
          : lower.includes('pillar') || lower.includes('bridge') || det.label.includes('柱') || det.label.includes('桥')
            ? '#7fb08e'
            : '#8aa0d8'

      ctx.fillStyle = `${stroke}18`
      ctx.fillRect(x, y, w, h)
      ctx.strokeStyle = stroke
      ctx.lineWidth = 1.5
      ctx.strokeRect(x + 0.5, y + 0.5, w - 1, h - 1)

      // Pill tag: label + confidence%
      const tagText = `${det.label} ${Math.round(det.confidence * 100)}%`
      const textW = Math.ceil(ctx.measureText(tagText).width)
      const pillW = Math.min(width - 4, textW + 10)
      const pillH = 14
      const pillX = Math.max(2, Math.min(width - pillW - 2, x))
      const pillY = y >= pillH + 2 ? y - pillH - 1 : Math.min(height - pillH - 2, y + 2)

      ctx.fillStyle = '#161d24'
      ctx.fillRect(pillX, pillY, pillW, pillH)
      ctx.fillStyle = stroke
      ctx.fillRect(pillX, pillY, 2.5, pillH)
      ctx.fillStyle = '#e8e8e8'
      ctx.fillText(tagText, pillX + 5, pillY + 2)
    }
    ctx.restore()
  }
}

let unsubCam: (() => void) | null = null
let unsubScan: (() => void) | null = null
let unsubVla: (() => void) | null = null

watch(
  [() => studioStream.extrinsics.value, overlayOpacity, pointRadius, showVlmBoxes],
  () => {
    scheduleDraw()
  },
  { deep: true }
)

onMounted(() => {
  unsubCam = studioStream.on('cameraFrame', () => scheduleDraw())
  unsubScan = studioStream.on('liveScan', () => scheduleDraw())
  unsubVla = studioStream.on('vlaOverlay', () => scheduleDraw())
  scheduleDraw()
})

onBeforeUnmount(() => {
  unsubCam?.()
  unsubScan?.()
  unsubVla?.()
  if (rafHandle !== null) window.cancelAnimationFrame(rafHandle)
  if (statusTimer !== null) window.clearTimeout(statusTimer)
})
</script>

<template>
  <div class="proj-panel">
    <div class="proj-toolbar">
      <div class="proj-meta">
        <span class="rs-badge rs-badge--blue">{{ camInfo }}</span>
        <span class="rs-badge rs-badge--ok">投影 {{ projectedCount }} pts</span>
        <span v-if="statusText" class="proj-status">{{ statusText }}</span>
      </div>

      <div class="proj-toolbar-right">
        <button
          type="button"
          class="rs-btn"
          :class="{ 'rs-btn--ok': showVlmBoxes }"
          title="切换 VLM 2D 语义检测框叠加"
          @click="showVlmBoxes = !showVlmBoxes"
        >
          VLM 框{{ vlmDetCount > 0 ? ` (${vlmDetCount})` : '' }}
        </button>
        <label class="opacity-control">
          <span>叠加</span>
          <input
            v-model.number="overlayOpacity"
            type="range"
            min="0"
            max="1"
            step="0.05"
          />
          <span class="rs-mono">{{ Math.round(overlayOpacity * 100) }}%</span>
        </label>
        <button
          type="button"
          class="rs-btn"
          :class="{ 'rs-btn--primary': drawerOpen }"
          @click="drawerOpen = !drawerOpen"
        >
          {{ drawerOpen ? '收起外参' : '6-DoF 外参' }}
        </button>
      </div>
    </div>

    <div class="proj-stage">
      <div class="canvas-frame">
        <canvas ref="canvasRef" class="proj-canvas" />
        <div class="depth-legend rs-mono">
          <span class="legend-near">近 0.5m</span>
          <span class="legend-bar" />
          <span class="legend-far">远 22m+</span>
        </div>
      </div>
    </div>

    <div v-if="drawerOpen" class="extrinsics-drawer">
      <div class="drawer-head">
        <span class="rs-section-label">T_cam_lidar 6-DoF 外参 &amp; 针孔内参微调</span>
        <div class="drawer-actions">
          <label class="lock-toggle">
            <input v-model="lockFocal" type="checkbox" />
            <span>锁定 fx=fy</span>
          </label>
          <button type="button" class="rs-btn" @click="resetCalibration">重置标定</button>
          <button type="button" class="rs-btn" @click="copyJson">复制 JSON</button>
          <button type="button" class="rs-btn rs-btn--primary" @click="saveToBackend">
            保存到后端
          </button>
        </div>
      </div>

      <div class="slider-grid">
        <label class="param-row">
          <span class="param-name rs-mono">tx (m)</span>
          <input
            type="range"
            min="-0.5"
            max="0.5"
            step="0.005"
            :value="cfg.tx"
            @input="updateField('tx', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.tx.toFixed(3) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">roll (°)</span>
          <input
            type="range"
            min="-20"
            max="20"
            step="0.2"
            :value="cfg.roll_deg"
            @input="updateField('roll_deg', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.roll_deg.toFixed(1) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">ty (m)</span>
          <input
            type="range"
            min="-0.5"
            max="0.5"
            step="0.005"
            :value="cfg.ty"
            @input="updateField('ty', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.ty.toFixed(3) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">pitch (°)</span>
          <input
            type="range"
            min="-20"
            max="20"
            step="0.2"
            :value="cfg.pitch_deg"
            @input="updateField('pitch_deg', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.pitch_deg.toFixed(1) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">tz (m)</span>
          <input
            type="range"
            min="-0.5"
            max="0.5"
            step="0.005"
            :value="cfg.tz"
            @input="updateField('tz', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.tz.toFixed(3) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">yaw (°)</span>
          <input
            type="range"
            min="-20"
            max="20"
            step="0.2"
            :value="cfg.yaw_deg"
            @input="updateField('yaw_deg', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.yaw_deg.toFixed(1) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">fx (px)</span>
          <input
            type="range"
            min="120"
            max="480"
            step="1"
            :value="cfg.fx"
            @input="updateField('fx', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.fx.toFixed(0) }}</span>
        </label>

        <label class="param-row">
          <span class="param-name rs-mono">fy (px)</span>
          <input
            type="range"
            min="120"
            max="480"
            step="1"
            :value="cfg.fy"
            @input="updateField('fy', Number(($event.target as HTMLInputElement).value))"
          />
          <span class="param-val rs-mono">{{ cfg.fy.toFixed(0) }}</span>
        </label>
      </div>
    </div>
  </div>
</template>

<style scoped lang="scss">
.proj-panel {
  width: 100%;
  height: 100%;
  min-height: 0;
  display: flex;
  flex-direction: column;
  background: var(--panel);
  overflow: hidden;
}

.proj-toolbar {
  padding: 6px 10px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  border-bottom: 1px solid var(--line);
  background: var(--bg);
}

.proj-meta {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}

.proj-status {
  font-size: 11px;
  color: var(--signal-ok);
}

.proj-toolbar-right {
  display: flex;
  align-items: center;
  gap: 8px;
}

.opacity-control {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 11px;
  color: var(--text-soft);

  input[type='range'] {
    width: 64px;
    accent-color: var(--signal-blue);
  }
}

.proj-stage {
  flex: 1;
  min-height: 120px;
  padding: 8px;
  display: flex;
  align-items: center;
  justify-content: center;
  background: var(--bg);
  overflow: hidden;
}

.canvas-frame {
  position: relative;
  width: 100%;
  height: 100%;
  display: flex;
  align-items: center;
  justify-content: center;
}

.proj-canvas {
  max-width: 100%;
  max-height: 100%;
  aspect-ratio: 4 / 3;
  object-fit: contain;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  image-rendering: pixelated;
}

.depth-legend {
  position: absolute;
  right: 8px;
  bottom: 6px;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 2px 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  font-size: 10px;
  color: var(--text-soft);
}

.legend-bar {
  width: 54px;
  height: 5px;
  border-radius: 2px;
  background: linear-gradient(90deg, #c9a75f 0%, #7fb08e 50%, #8aa0d8 100%);
}

.extrinsics-drawer {
  padding: 8px 10px;
  border-top: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  gap: 8px;
  max-height: 46%;
  overflow-y: auto;
}

.drawer-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}

.drawer-actions {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}

.lock-toggle {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 11px;
  color: var(--text-soft);
  cursor: pointer;

  input {
    accent-color: var(--signal-blue);
  }
}

.slider-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(195px, 1fr));
  gap: 5px 12px;
}

.param-row {
  display: grid;
  grid-template-columns: 60px minmax(60px, 1fr) 42px;
  align-items: center;
  gap: 6px;
  font-size: 11px;
  min-width: 0;

  input[type='range'] {
    width: 100%;
    margin: 0;
    accent-color: var(--signal-blue);
  }
}

.param-name {
  color: var(--text-soft);
  font-size: 10px;
}

.param-val {
  text-align: right;
  font-size: 10px;
  color: var(--text);
}
</style>
