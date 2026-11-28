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

const webCodecsSupported =
  typeof window !== 'undefined' &&
  typeof VideoDecoder !== 'undefined' &&
  typeof EncodedVideoChunk !== 'undefined'

const soloCamId = ref<number | null>(null)
const selectedCodec = ref<'jpeg' | 'h264'>('jpeg')
const switchingCodec = ref(false)
const h264DecodeErrors = ref(0)
const h264IdrCount = ref(0)
const h264PCount = ref(0)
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

// Per-camera hardware WebCodecs VideoDecoder instances (Annex-B H.264)
const h264Decoders = new Map<number, VideoDecoder>()
// Per-camera IDR sync guard: skip leading delta frames until first keyframe arrives
const awaitingKeyframe: Record<number, boolean> = { 0: true, 1: true, 2: true, 3: true }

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

const hasActiveH264Stream = computed(() => {
  return CAMERAS.some((c) => {
    const st = camStats.value[c.camId]
    return st && st.hasFrame && st.codec === 1
  })
})

const isH264HwActive = computed(() => {
  return webCodecsSupported && (hasActiveH264Stream.value || selectedCodec.value === 'h264')
})

const decodePathBadgeText = computed(() => {
  if (isH264HwActive.value) return 'WebCodecs H.264 HW'
  return 'JPEG Bitmap'
})

async function switchStreamCodec(codec: 'jpeg' | 'h264'): Promise<void> {
  if (switchingCodec.value) return
  if (codec === 'h264' && !webCodecsSupported) {
    return
  }
  switchingCodec.value = true
  selectedCodec.value = codec
  try {
    closeAllH264Decoders()
    h264IdrCount.value = 0
    h264PCount.value = 0
    await studioStream.setVideoCodec(codec)
  } finally {
    switchingCodec.value = false
  }
}

function closeH264Decoder(camId: number): void {
  awaitingKeyframe[camId] = true
  const dec = h264Decoders.get(camId)
  h264Decoders.delete(camId)
  if (dec && dec.state !== 'closed') {
    try {
      dec.close()
    } catch {
      // Ignore close errors
    }
  }
}

function closeAllH264Decoders(): void {
  for (const cam of CAMERAS) {
    awaitingKeyframe[cam.camId] = true
  }
  for (const camId of Array.from(h264Decoders.keys())) {
    closeH264Decoder(camId)
  }
}

function ensureH264Decoder(camId: number): VideoDecoder | null {
  if (!webCodecsSupported || unmounted) return null
  const existing = h264Decoders.get(camId)
  if (existing && existing.state === 'configured') {
    return existing
  }
  if (existing) {
    closeH264Decoder(camId)
  }

  try {
    const decoder = new VideoDecoder({
      output: (videoFrame: VideoFrame) => {
        try {
          if (unmounted) return
          const canvas = canvasMap.get(camId)
          if (!canvas) return
          const targetW = videoFrame.displayWidth > 0 ? videoFrame.displayWidth : canvas.width
          const targetH = videoFrame.displayHeight > 0 ? videoFrame.displayHeight : canvas.height
          if (targetW > 0 && targetH > 0 && (canvas.width !== targetW || canvas.height !== targetH)) {
            canvas.width = targetW
            canvas.height = targetH
          }
          const ctx = canvas.getContext('2d')
          if (ctx) {
            ctx.drawImage(videoFrame, 0, 0, canvas.width, canvas.height)
          }
        } finally {
          // Always close immediately to prevent GPU memory leaks
          videoFrame.close()
        }
      },
      error: (err: DOMException) => {
        h264DecodeErrors.value += 1
        console.warn(`[MultiCam] WebCodecs H.264 decoder error on CAM${camId}:`, err)
        closeH264Decoder(camId)
      }
    })

    // Omit description so WebCodecs consumes Annex-B start codes (00 00 00 01) directly
    decoder.configure({
      codec: 'avc1.42001e',
      optimizeForLatency: true
    })
    awaitingKeyframe[camId] = true
    h264Decoders.set(camId, decoder)
    return decoder
  } catch (err) {
    h264DecodeErrors.value += 1
    console.warn(`[MultiCam] Failed to configure WebCodecs VideoDecoder for CAM${camId}:`, err)
    closeH264Decoder(camId)
    return null
  }
}

function decodeH264AnnexB(frame: CompressedVideoFrame): void {
  const camId = frame.camId
  const decoder = ensureH264Decoder(camId)
  if (!decoder || decoder.state !== 'configured') return

  // Per-camera keyframe sync guard: never feed leading P-frames before an IDR keyframe
  if (awaitingKeyframe[camId]) {
    if (!frame.isKeyframe) return
    awaitingKeyframe[camId] = false
  }

  // Drop stale frames if decoder queue builds up under heavy load; resync on next IDR
  if (decoder.decodeQueueSize > 4) {
    if (!frame.isKeyframe) {
      awaitingKeyframe[camId] = true
    }
    return
  }

  try {
    const chunk = new EncodedVideoChunk({
      type: frame.isKeyframe ? 'key' : 'delta',
      timestamp: Math.max(0, Math.round(frame.timestampNs / 1000)),
      data: frame.data
    })
    decoder.decode(chunk)
    if (frame.isKeyframe) {
      h264IdrCount.value += 1
    } else {
      h264PCount.value += 1
    }
  } catch (err) {
    h264DecodeErrors.value += 1
    console.warn(`[MultiCam] H.264 chunk decode failed on CAM${camId}:`, err)
    closeH264Decoder(camId)
  }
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
  if (frame.codec === 1) {
    if (frame.data.byteLength > 0) {
      decodeH264AnnexB(frame)
    }
    return
  }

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

      if (target.codec === 1) {
        if (target.data.byteLength > 0) {
          decodeH264AnnexB(target)
        }
        current = pendingFrames[camId]
        continue
      }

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

  if (frame.codec === 1 && selectedCodec.value !== 'h264') {
    selectedCodec.value = 'h264'
  } else if (frame.codec === 0 && selectedCodec.value !== 'jpeg' && !switchingCodec.value) {
    selectedCodec.value = 'jpeg'
  }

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
  closeAllH264Decoders()
  canvasMap.clear()
})
</script>

<template>
  <div class="multicam-panel">
    <!-- Top Status & Bandwidth Strip -->
    <header class="multicam-head">
      <div class="head-left">
        <span class="rs-section-label">多视角视频流 (0x08)</span>
        <span
          class="rs-badge"
          :class="isH264HwActive ? 'rs-badge--ok' : 'rs-badge--blue'"
          :title="
            isH264HwActive
              ? '硬件加速 WebCodecs VideoDecoder (H.264 Annex-B)'
              : '异步 createImageBitmap JPEG 解码路径'
          "
        >
          {{ decodePathBadgeText }}
        </span>

        <!-- Compact Codec Switcher (JPEG / H.264 HW) -->
        <div class="codec-switch" role="group" aria-label="视频编解码切换">
          <button
            type="button"
            class="codec-btn"
            :class="{ 'is-active': selectedCodec === 'jpeg' }"
            :disabled="switchingCodec"
            @click="switchStreamCodec('jpeg')"
          >
            JPEG
          </button>
          <button
            type="button"
            class="codec-btn"
            :class="{ 'is-active': selectedCodec === 'h264' }"
            :disabled="switchingCodec || !webCodecsSupported"
            :title="
              webCodecsSupported
                ? '切换至硬件加速 H.264 Annex-B (WebCodecs VideoDecoder)'
                : '当前浏览器不支持 WebCodecs VideoDecoder'
            "
            @click="switchStreamCodec('h264')"
          >
            H.264 HW
          </button>
        </div>
      </div>

      <div class="head-right rs-mono">
        <span
          v-if="isH264HwActive"
          class="rs-badge"
          title="WebCodecs H.264 关键帧 (IDR) / 预测帧 (P) 解码计数"
        >
          IDR {{ h264IdrCount }} · P {{ h264PCount }}
        </span>
        <span class="bw-chip" title="四路压缩视频实时总带宽">
          <strong>{{ totalBandwidthLabel }}</strong>
        </span>
        <span v-if="aggregateRatio > 0" class="rs-badge rs-badge--blue">
          {{ aggregateRatio.toFixed(1) }}×
        </span>
        <span class="rs-badge">
          {{ activeCameraCount }}/4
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
          <div class="tile-title-group" :title="cam.label">
            <span
              class="rs-status-dot"
              :class="camStats[cam.camId]?.hasFrame ? 'is-ok-static' : ''"
            />
            <span class="tile-title">
              {{ soloCamId === cam.camId ? cam.label : cam.shortLabel }}
            </span>
          </div>
          <div class="tile-badges rs-mono">
            <span class="tile-fps-chip">
              {{ camStats[cam.camId]?.fps ?? 0 }}fps
            </span>
            <span v-if="soloCamId === cam.camId" class="rs-badge">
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
            <span>等待 0x08 视频帧 ({{ cam.topic }})</span>
          </div>
        </div>

        <footer class="tile-foot rs-mono">
          <span class="foot-metric">
            {{
              camStats[cam.camId]?.hasFrame
                ? `${camStats[cam.camId].compressedKb.toFixed(1)} KB`
                : '-- KB'
            }}
          </span>
          <span class="foot-codec">
            {{ codecLabel(camStats[cam.camId]?.codec ?? 0) }}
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
  padding: 5px 8px;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 5px;
  border-bottom: 1px solid var(--line);
  background: var(--bg);
  flex-shrink: 0;
}

.head-left,
.head-right {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}

.codec-switch {
  display: inline-flex;
  align-items: center;
  gap: 1px;
  padding: 1px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel);
}

.codec-btn {
  height: 18px;
  padding: 0 6px;
  border: 1px solid transparent;
  border-radius: 2px;
  background: transparent;
  color: var(--text-soft);
  font-family: var(--mono);
  font-size: 9.5px;
  font-weight: 500;
  line-height: 1;
  white-space: nowrap;
  transition: background-color 0.12s ease, border-color 0.12s ease, color 0.12s ease;

  &:hover:not(:disabled) {
    color: var(--text);
    background: var(--surface-hover);
  }

  &.is-active {
    background: var(--surface-active);
    border-color: var(--signal-blue);
    color: var(--text);
  }

  &:disabled {
    opacity: 0.45;
    cursor: not-allowed;
  }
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
  padding: 3px 5px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 4px;
  min-width: 0;
  border-bottom: 1px solid var(--line);
  background: var(--panel);
  flex-shrink: 0;
}

.tile-title-group {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  display: flex;
  align-items: center;
  gap: 4px;
}

.is-ok-static {
  background: var(--signal-ok);
}

.tile-title {
  flex: 1;
  min-width: 0;
  font-size: 10.5px;
  font-weight: 500;
  color: var(--text);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.tile-badges {
  display: flex;
  align-items: center;
  gap: 3px;
  flex-shrink: 0;
}

.tile-fps-chip {
  display: inline-flex;
  align-items: center;
  height: 16px;
  padding: 0 4px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--signal-ok);
  background: var(--panel-soft);
  color: var(--signal-ok);
  font-size: 9.5px;
  font-weight: 500;
  line-height: 1;
  white-space: nowrap;
}

.tile-zoom-btn {
  height: 16px;
  padding: 0 4px;
  font-size: 9.5px;
  border: 1px solid var(--line);
  flex-shrink: 0;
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
  padding: 3px 5px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 5px;
  border-top: 1px solid var(--line);
  background: var(--panel);
  font-size: 9.5px;
  color: var(--text-faint);
  flex-shrink: 0;
}

.foot-metric {
  color: var(--text-soft);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.foot-codec {
  color: var(--text-soft);
  flex-shrink: 0;
}

.foot-ratio {
  color: var(--signal-blue);
  font-weight: 600;
  flex-shrink: 0;
}

.foot-res {
  color: var(--text-faint);
  flex-shrink: 0;
}
</style>
