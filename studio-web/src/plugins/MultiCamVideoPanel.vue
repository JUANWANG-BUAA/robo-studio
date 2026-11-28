<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { CompressedVideoFrame } from '../sdk/types'

interface CamMeta {
  camId: number
  label: string
  shortLabel: string
  topic: string
}

interface CamStats {
  fps: number
  compressedKb: number
  rawKb: number
  ratio: number
  width: number
  height: number
  codec: 0 | 1 | 2
  frameSeq: number
  hasFrame: boolean
}

const CAMERAS: ReadonlyArray<CamMeta> = [
  { camId: 0, label: '前视广角 Front Wide', shortLabel: 'CAM0 前视', topic: '/camera/front_wide' },
  { camId: 1, label: '左腕视角 Wrist Left', shortLabel: 'CAM1 左腕', topic: '/camera/wrist_left' },
  { camId: 2, label: '右腕视角 Wrist Right', shortLabel: 'CAM2 右腕', topic: '/camera/wrist_right' },
  { camId: 3, label: '鸟瞰 BEV', shortLabel: 'CAM3 鸟瞰', topic: '/camera/bev' }
]

const webCodecsSupported = typeof window !== 'undefined' && 'VideoDecoder' in window
const soloCamId = ref<number | null>(null)
const canvasMap = new Map<number, HTMLCanvasElement>()

function createEmptyStats(): Record<number, CamStats> {
  return {
    0: { fps: 0, compressedKb: 0, rawKb: 0, ratio: 0, width: 0, height: 0, codec: 0, frameSeq: 0, hasFrame: false },
    1: { fps: 0, compressedKb: 0, rawKb: 0, ratio: 0, width: 0, height: 0, codec: 0, frameSeq: 0, hasFrame: false },
    2: { fps: 0, compressedKb: 0, rawKb: 0, ratio: 0, width: 0, height: 0, codec: 0, frameSeq: 0, hasFrame: false },
    3: { fps: 0, compressedKb: 0, rawKb: 0, ratio: 0, width: 0, height: 0, codec: 0, frameSeq: 0, hasFrame: false }
  }
}

const camStats = ref<Record<number, CamStats>>(createEmptyStats())
const totalBandwidthKbps = ref(0)

const frameCountsInSec: Record<number, number> = { 0: 0, 1: 0, 2: 0, 3: 0 }
const bytesInSec: Record<number, number> = { 0: 0, 1: 0, 2: 0, 3: 0 }
const decodingBusy: Record<number, boolean> = { 0: false, 1: false, 2: false, 3: false }
const pendingFrames: Record<number, CompressedVideoFrame | null> = { 0: null, 1: null, 2: null, 3: null }

let unsubVideo: (() => void) | null = null
let metricsTimer: number | null = null
let unmounted = false

function setCanvasRef(camId: number, el: unknown): void {
  if (el instanceof HTMLCanvasElement) {
    canvasMap.set(camId, el)
  } else {
    canvasMap.delete(camId)
  }
}

function codecLabel(codec: 0 | 1 | 2): string {
  if (codec === 0) return 'JPEG'
  if (codec === 1) return 'H.264'
  return 'PNG'
}

function toggleSolo(camId: number): void {
  soloCamId.value = soloCamId.value === camId ? null : camId
}

const aggregateRatio = computed(() => {
  let sumRaw = 0
  let sumComp = 0
  for (const cam of CAMERAS) {
    const st = camStats.value[cam.camId]
    if (st && st.hasFrame && st.compressedKb > 0) {
      sumRaw += st.rawKb
      sumComp += st.compressedKb
    }
  }
  if (sumComp <= 0) return 0
  return sumRaw / sumComp
})

const activeCameraCount = computed(() => {
  return CAMERAS.filter((c) => camStats.value[c.camId]?.hasFrame).length
})

const totalBandwidthLabel = computed(() => {
  const kbps = totalBandwidthKbps.value
  if (kbps >= 1024) return `${(kbps / 1024).toFixed(2)} MB/s`
  return `${kbps.toFixed(1)} KB/s`
})

async function decodeAndDraw(frame: CompressedVideoFrame): Promise<void> {
  const camId = frame.camId
  if (decodingBusy[camId]) {
    pendingFrames[camId] = frame
    return
  }

  decodingBusy[camId] = true
  try {
    let current: CompressedVideoFrame | null = frame
    while (current && !unmounted) {
      const target = current
      pendingFrames[camId] = null

      const canvas = canvasMap.get(camId)
      if (canvas && target.data.byteLength > 0 && (target.codec === 0 || target.codec === 2)) {
        const mime = target.codec === 2 ? 'image/png' : 'image/jpeg'
        const copy = new Uint8Array(target.data.byteLength)
        copy.set(target.data)
        const blob = new Blob([copy], { type: mime })
        let bitmap: ImageBitmap | null = null
        try {
          bitmap = await createImageBitmap(blob)
          if (!unmounted) {
            const targetW = target.width > 0 ? target.width : bitmap.width
            const targetH = target.height > 0 ? target.height : bitmap.height
            if (canvas.width !== targetW || canvas.height !== targetH) {
              canvas.width = targetW
              canvas.height = targetH
            }
            const ctx = canvas.getContext('2d')
            if (ctx) {
              ctx.drawImage(bitmap, 0, 0, canvas.width, canvas.height)
            }
          }
        } catch {
          // Skip malformed frame silently
        } finally {
          bitmap?.close()
        }
      }

      current = pendingFrames[camId]
    }
  } finally {
    decodingBusy[camId] = false
  }
}

function handleCompressedFrame(frame: CompressedVideoFrame): void {
  const camId = frame.camId
  if (!(camId in frameCountsInSec)) return

  frameCountsInSec[camId] += 1
  bytesInSec[camId] += frame.data.byteLength

  const compressedKb = frame.data.byteLength / 1024
  const rawKb = frame.rawKb > 0 ? frame.rawKb : Math.round((frame.width * frame.height * 3) / 1024)
  const ratio = compressedKb > 0 ? rawKb / compressedKb : 0

  const prev = camStats.value[camId]
  camStats.value = {
    ...camStats.value,
    [camId]: {
      fps: prev ? prev.fps : 0,
      compressedKb,
      rawKb,
      ratio,
      width: frame.width,
      height: frame.height,
      codec: frame.codec,
      frameSeq: frame.frameSeq,
      hasFrame: true
    }
  }

  void decodeAndDraw(frame)
}

onMounted(() => {
  unmounted = false
  unsubVideo = studioStream.on('compressedVideo', handleCompressedFrame)

  // Hydrate any cached frames already received before panel mounted
  const cached = studioStream.latestCompressedCams.value
  for (const cam of CAMERAS) {
    const existing = cached[cam.camId]
    if (existing) {
      handleCompressedFrame(existing)
    }
  }

  metricsTimer = window.setInterval(() => {
    let totalBytes = 0
    const nextStats: Record<number, CamStats> = { ...camStats.value }
    for (const cam of CAMERAS) {
      const id = cam.camId
      const fps = frameCountsInSec[id] ?? 0
      totalBytes += bytesInSec[id] ?? 0
      frameCountsInSec[id] = 0
      bytesInSec[id] = 0
      const cur = nextStats[id]
      if (cur) {
        nextStats[id] = { ...cur, fps }
      }
    }
    camStats.value = nextStats
    totalBandwidthKbps.value = totalBytes / 1024
  }, 1000)
})

onBeforeUnmount(() => {
  unmounted = true
  unsubVideo?.()
  unsubVideo = null
  if (metricsTimer !== null) {
    window.clearInterval(metricsTimer)
    metricsTimer = null
  }
  canvasMap.clear()
})
</script>

<template>
  <div class="multicam-panel">
    <!-- Top Status & Bandwidth Strip -->
    <header class="multicam-head">
      <div class="head-left">
        <span class="rs-section-label">多视角压缩视频流 (0x08)</span>
        <span
          class="rs-badge"
          :class="webCodecsSupported ? 'rs-badge--ok' : 'rs-badge--warn'"
          :title="webCodecsSupported ? '浏览器支持硬件加速 WebCodecs VideoDecoder API' : '回退至 createImageBitmap 异步解码'"
        >
          {{ webCodecsSupported ? 'WebCodecs Ready' : 'Bitmap Decode' }}
        </span>
      </div>

      <div class="head-right rs-mono">
        <span class="bw-chip" title="四路压缩视频实时总带宽">
          总带宽 <strong>{{ totalBandwidthLabel }}</strong>
        </span>
        <span v-if="aggregateRatio > 0" class="rs-badge rs-badge--blue">
          {{ aggregateRatio.toFixed(1) }}× 压缩
        </span>
        <span class="rs-badge">
          {{ activeCameraCount }}/4 通道
        </span>
        <button
          v-if="soloCamId !== null"
          type="button"
          class="rs-btn rs-btn--primary btn-compact"
          @click="soloCamId = null"
        >
          返回 2×2
        </button>
      </div>
    </header>

    <!-- 2x2 Mosaic or Solo Viewport -->
    <div class="cam-grid" :class="{ 'is-solo': soloCamId !== null }">
      <section
        v-for="cam in CAMERAS"
        :key="cam.camId"
        class="cam-tile"
        :class="{
          'is-hidden': soloCamId !== null && soloCamId !== cam.camId,
          'is-solo-tile': soloCamId === cam.camId
        }"
        @click="toggleSolo(cam.camId)"
      >
        <div class="tile-top">
          <div class="tile-title-group">
            <span
              class="rs-status-dot"
              :class="camStats[cam.camId]?.hasFrame ? 'is-ok-static' : ''"
            />
            <span class="tile-title">{{ cam.label }}</span>
          </div>
          <div class="tile-badges rs-mono">
            <span class="rs-badge rs-badge--ok">
              {{ camStats[cam.camId]?.fps ?? 0 }} FPS
            </span>
            <span class="rs-badge">
              {{ codecLabel(camStats[cam.camId]?.codec ?? 0) }}
            </span>
            <button
              type="button"
              class="rs-btn rs-btn--ghost tile-zoom-btn"
              :title="soloCamId === cam.camId ? '退出单屏放大' : '单屏放大此视角'"
              @click.stop="toggleSolo(cam.camId)"
            >
              {{ soloCamId === cam.camId ? '2×2' : 'Solo' }}
            </button>
          </div>
        </div>

        <div class="tile-stage">
          <canvas
            :ref="(el) => setCanvasRef(cam.camId, el)"
            class="tile-canvas"
            width="320"
            height="240"
          />
          <div v-if="!camStats[cam.camId]?.hasFrame" class="tile-empty">
            <span class="rs-mono empty-id">CAM {{ cam.camId }}</span>
            <span>等待 0x08 压缩视频帧 ({{ cam.topic }})</span>
          </div>
        </div>

        <footer class="tile-foot rs-mono">
          <span class="foot-metric">
            {{
              camStats[cam.camId]?.hasFrame
                ? `${camStats[cam.camId].compressedKb.toFixed(1)} KB / ${camStats[cam.camId].rawKb} KB`
                : '-- KB / -- KB'
            }}
          </span>
          <span
            v-if="camStats[cam.camId]?.ratio > 0"
            class="foot-ratio"
          >
            {{ camStats[cam.camId].ratio.toFixed(1) }}×
          </span>
          <span class="foot-res">
            {{
              camStats[cam.camId]?.width
                ? `${camStats[cam.camId].width}×${camStats[cam.camId].height}`
                : '320×240'
            }}
          </span>
        </footer>
      </section>
    </div>
  </div>
</template>

<style scoped lang="scss">
.multicam-panel {
  width: 100%;
  height: 100%;
  min-height: 0;
  display: flex;
  flex-direction: column;
  background: var(--panel);
  overflow: hidden;
}

.multicam-head {
  padding: 6px 8px;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  border-bottom: 1px solid var(--line);
  background: var(--bg);
  flex-shrink: 0;
}

.head-left,
.head-right {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
}

.bw-chip {
  font-size: 10px;
  color: var(--text-soft);

  strong {
    color: var(--text);
    font-weight: 600;
  }
}

.btn-compact {
  height: 20px;
  padding: 0 7px;
  font-size: 10px;
}

.cam-grid {
  flex: 1;
  min-height: 0;
  padding: 6px;
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  grid-template-rows: repeat(2, minmax(0, 1fr));
  gap: 6px;
  background: var(--panel);

  &.is-solo {
    grid-template-columns: minmax(0, 1fr);
    grid-template-rows: minmax(0, 1fr);
  }
}

.cam-tile {
  min-width: 0;
  min-height: 0;
  display: flex;
  flex-direction: column;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  overflow: hidden;
  cursor: pointer;
  transition: border-color 0.14s ease;

  &:hover {
    border-color: var(--signal-blue);
  }

  &.is-hidden {
    display: none;
  }

  &.is-solo-tile {
    border-color: var(--signal-blue);
  }
}

.tile-top {
  padding: 4px 6px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 4px;
  border-bottom: 1px solid var(--line);
  background: var(--panel);
  flex-shrink: 0;
}

.tile-title-group {
  min-width: 0;
  display: flex;
  align-items: center;
  gap: 5px;
}

.is-ok-static {
  background: var(--signal-ok);
}

.tile-title {
  font-size: 11px;
  font-weight: 500;
  color: var(--text);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.tile-badges {
  display: flex;
  align-items: center;
  gap: 4px;
  flex-shrink: 0;
}

.tile-zoom-btn {
  height: 18px;
  padding: 0 5px;
  font-size: 10px;
  border: 1px solid var(--line);
}

.tile-stage {
  position: relative;
  flex: 1;
  min-height: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  background: var(--panel-soft);
  overflow: hidden;
}

.tile-canvas {
  width: 100%;
  height: 100%;
  object-fit: contain;
  display: block;
}

.tile-empty {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 4px;
  padding: 8px;
  text-align: center;
  font-size: 10px;
  color: var(--text-faint);
  background: var(--bg);
}

.empty-id {
  font-size: 11px;
  font-weight: 600;
  color: var(--text-soft);
}

.tile-foot {
  padding: 3px 6px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  border-top: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
  color: var(--text-faint);
  flex-shrink: 0;
}

.foot-metric {
  color: var(--text-soft);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.foot-ratio {
  color: var(--signal-blue);
  font-weight: 600;
}

.foot-res {
  color: var(--text-faint);
}
</style>
