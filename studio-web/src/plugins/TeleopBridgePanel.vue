<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'

const MAX_SPEED_MPS = 1.2
const MAX_STEERING_DEG = 32
const HEARTBEAT_MS = 150

const padRef = ref<HTMLElement | null>(null)
const activePointerId = ref<number | null>(null)
const joyX = ref(0) // -1..1 (right positive -> steering)
const joyY = ref(0) // -1..1 (forward positive -> speed)

const gimbalYaw = ref(0)
const gimbalPitch = ref(0)
const liftHeightMm = ref(0)
const commandHint = ref('')
const carState = ref<Record<string, unknown> | null>(null)

let heartbeatTimer: number | null = null
let statePollTimer: number | null = null
let hintTimer: number | null = null

const metrics = computed(() => studioStream.latestTelemetry.value?.metrics)

const targetSpeedMps = computed(() => Number((joyY.value * MAX_SPEED_MPS).toFixed(2)))
const targetSteeringDeg = computed(() => Number((-joyX.value * MAX_STEERING_DEG).toFixed(1)))

const batterySoc = computed(() => {
  const fromCar = readNestedNumber(carState.value, ['chassis', 'battery_soc'])
  return fromCar ?? metrics.value?.battery_soc ?? 0
})

const batteryVoltage = computed(() => {
  const fromCar = readNestedNumber(carState.value, ['chassis', 'battery_voltage'])
  return fromCar ?? metrics.value?.battery_v ?? 0
})

const currentGear = computed(() => {
  const fromCar = readNestedString(carState.value, ['chassis', 'gear'])
  if (fromCar) return fromCar
  if (Math.abs(targetSpeedMps.value) < 0.02) return 'N'
  return targetSpeedMps.value > 0 ? 'D' : 'R'
})

const odomX = computed(() => {
  const fromCar = readNestedNumber(carState.value, ['chassis', 'odometry', 'x'])
  return fromCar ?? metrics.value?.odom_x ?? 0
})

const odomY = computed(() => {
  const fromCar = readNestedNumber(carState.value, ['chassis', 'odometry', 'y'])
  return fromCar ?? metrics.value?.odom_y ?? 0
})

const odomYaw = computed(() => {
  const fromCar = readNestedNumber(carState.value, ['chassis', 'odometry', 'yaw_deg'])
  return fromCar ?? metrics.value?.yaw_deg ?? 0
})

function readNestedNumber(obj: Record<string, unknown> | null, keys: string[]): number | null {
  let curr: unknown = obj
  for (const k of keys) {
    if (!curr || typeof curr !== 'object') return null
    curr = (curr as Record<string, unknown>)[k]
  }
  return typeof curr === 'number' && Number.isFinite(curr) ? curr : null
}

function readNestedString(obj: Record<string, unknown> | null, keys: string[]): string | null {
  let curr: unknown = obj
  for (const k of keys) {
    if (!curr || typeof curr !== 'object') return null
    curr = (curr as Record<string, unknown>)[k]
  }
  return typeof curr === 'string' ? curr : null
}

function showHint(msg: string): void {
  commandHint.value = msg
  if (hintTimer !== null) window.clearTimeout(hintTimer)
  hintTimer = window.setTimeout(() => {
    commandHint.value = ''
    hintTimer = null
  }, 2000)
}

function updateStickFromEvent(e: PointerEvent): void {
  const pad = padRef.value
  if (!pad) return
  const rect = pad.getBoundingClientRect()
  const cx = rect.left + rect.width / 2
  const cy = rect.top + rect.height / 2
  const maxR = Math.max(1, rect.width / 2 - 18)

  let dx = (e.clientX - cx) / maxR
  let dy = -(e.clientY - cy) / maxR // up is forward (+)
  const mag = Math.hypot(dx, dy)
  if (mag > 1) {
    dx /= mag
    dy /= mag
  }
  joyX.value = dx
  joyY.value = dy
}

function sendChassisDrive(): void {
  void studioStream.proxySimpleCar('/api/chassis/control', {
    speed: targetSpeedMps.value,
    steering: targetSteeringDeg.value,
    gear: targetSpeedMps.value < -0.02 ? 'R' : 'D'
  })
}

function sendChassisStopKeepalive(): void {
  void studioStream.proxySimpleCar(
    '/api/chassis/stop',
    { speed: 0, steering: 0 },
    { method: 'POST', keepalive: true }
  )
}

function stopHeartbeat(): void {
  if (heartbeatTimer !== null) {
    window.clearInterval(heartbeatTimer)
    heartbeatTimer = null
  }
}

function onPadPointerDown(e: PointerEvent): void {
  const pad = padRef.value
  if (!pad || activePointerId.value !== null) return
  e.preventDefault()
  pad.setPointerCapture(e.pointerId)
  activePointerId.value = e.pointerId
  updateStickFromEvent(e)
  sendChassisDrive()
  stopHeartbeat()
  heartbeatTimer = window.setInterval(() => {
    sendChassisDrive()
  }, HEARTBEAT_MS)
}

function onPadPointerMove(e: PointerEvent): void {
  if (activePointerId.value !== e.pointerId) return
  updateStickFromEvent(e)
}

function onPadPointerRelease(e: PointerEvent): void {
  if (activePointerId.value !== e.pointerId) return
  activePointerId.value = null
  stopHeartbeat()
  joyX.value = 0
  joyY.value = 0
  sendChassisStopKeepalive()
}

async function sendGimbal(): Promise<void> {
  await studioStream.proxySimpleCar('/api/gimbal/move', {
    yaw: gimbalYaw.value,
    pitch: gimbalPitch.value,
    roll: 0
  })
  showHint(`云台 Yaw ${gimbalYaw.value}° / Pitch ${gimbalPitch.value}°`)
}

async function centerGimbal(): Promise<void> {
  gimbalYaw.value = 0
  gimbalPitch.value = 0
  await sendGimbal()
}

async function setLiftPreset(mm: number): Promise<void> {
  liftHeightMm.value = mm
  await studioStream.proxySimpleCar('/api/lift/move', {
    position_mm: mm,
    mode: 'absolute'
  })
  showHint(`升降柱目标 ${mm} mm`)
}

async function enableAll(): Promise<void> {
  await studioStream.proxySimpleCar('/api/system/enable', { enable: true })
  showHint('已下发使能全部')
}

async function emergencyStop(): Promise<void> {
  activePointerId.value = null
  stopHeartbeat()
  joyX.value = 0
  joyY.value = 0
  await studioStream.proxySimpleCar('/api/system/estop', {}, { method: 'POST', keepalive: true })
  showHint('已触发急停')
}

async function pollState(): Promise<void> {
  const state = await studioStream.fetchSimpleCarState()
  if (state) {
    carState.value = state
  }
}

onMounted(() => {
  void pollState()
  statePollTimer = window.setInterval(() => {
    void pollState()
  }, 1500)
})

onBeforeUnmount(() => {
  stopHeartbeat()
  if (statePollTimer !== null) window.clearInterval(statePollTimer)
  if (hintTimer !== null) window.clearTimeout(hintTimer)
  if (activePointerId.value !== null) {
    sendChassisStopKeepalive()
  }
})
</script>

<template>
  <div class="teleop-panel">
    <!-- Top Safety & Live Status Bar -->
    <div class="teleop-head">
      <div class="head-badges">
        <span class="rs-badge rs-badge--ok">电量 {{ batterySoc.toFixed(0) }}%</span>
        <span class="rs-badge">{{ batteryVoltage.toFixed(1) }}V</span>
        <span class="rs-badge rs-badge--blue">档位 {{ currentGear }}</span>
      </div>
      <div class="head-actions">
        <button type="button" class="rs-btn rs-btn--ok" @click="enableAll">使能全部</button>
        <button type="button" class="rs-btn rs-btn--danger" @click="emergencyStop">急停</button>
      </div>
    </div>

    <div class="teleop-grid">
      <!-- Pointer-Captured Circular Joystick -->
      <section class="teleop-card joystick-card">
        <div class="card-head">
          <span class="rs-section-label">底盘摇杆</span>
          <span class="rs-mono stick-readout">
            v={{ targetSpeedMps.toFixed(2) }}m/s · δ={{ targetSteeringDeg.toFixed(1) }}°
          </span>
        </div>

        <div class="joystick-wrap">
          <div
            ref="padRef"
            class="joystick-pad"
            :class="{ 'is-active': activePointerId !== null }"
            @pointerdown="onPadPointerDown"
            @pointermove="onPadPointerMove"
            @pointerup="onPadPointerRelease"
            @pointercancel="onPadPointerRelease"
          >
            <div class="pad-cross-h" />
            <div class="pad-cross-v" />
            <div
              class="joystick-knob"
              :style="{
                transform: `translate(${(joyX * 44).toFixed(1)}px, ${(-joyY * 44).toFixed(1)}px)`
              }"
            />
          </div>
        </div>

        <div class="odom-strip rs-mono">
          <span>X {{ odomX.toFixed(2) }}m</span>
          <span>Y {{ odomY.toFixed(2) }}m</span>
          <span>Ψ {{ odomYaw.toFixed(1) }}°</span>
        </div>
      </section>

      <!-- Gimbal & Lift Controls -->
      <section class="teleop-card actuators-card">
        <div class="card-head">
          <span class="rs-section-label">云台姿态 (±30°)</span>
          <button type="button" class="rs-btn rs-btn--ghost" @click="centerGimbal">归中</button>
        </div>

        <label class="ctrl-slider">
          <span class="rs-mono">Yaw</span>
          <input
            v-model.number="gimbalYaw"
            type="range"
            min="-30"
            max="30"
            step="1"
            @change="sendGimbal"
          />
          <span class="rs-mono ctrl-val">{{ gimbalYaw }}°</span>
        </label>

        <label class="ctrl-slider">
          <span class="rs-mono">Pitch</span>
          <input
            v-model.number="gimbalPitch"
            type="range"
            min="-30"
            max="30"
            step="1"
            @change="sendGimbal"
          />
          <span class="rs-mono ctrl-val">{{ gimbalPitch }}°</span>
        </label>

        <div class="divider" />

        <div class="card-head">
          <span class="rs-section-label">升降柱快捷高度</span>
          <span class="rs-mono ctrl-val">{{ (metrics?.lift_mm ?? liftHeightMm).toFixed(0) }} mm</span>
        </div>

        <div class="lift-presets">
          <button
            v-for="mm in [0, 250, 500]"
            :key="mm"
            type="button"
            class="rs-btn"
            :class="{ 'rs-btn--primary': liftHeightMm === mm }"
            @click="setLiftPreset(mm)"
          >
            {{ mm }} mm
          </button>
        </div>

        <div v-if="commandHint" class="cmd-hint">{{ commandHint }}</div>
      </section>
    </div>
  </div>
</template>

<style scoped lang="scss">
.teleop-panel {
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

.teleop-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}

.head-badges,
.head-actions {
  display: flex;
  align-items: center;
  gap: 5px;
}

.teleop-grid {
  flex: 1;
  min-height: 0;
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
  gap: 8px;
}

.teleop-card {
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.card-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.stick-readout {
  font-size: 10px;
  color: var(--text-soft);
}

.joystick-wrap {
  flex: 1;
  min-height: 132px;
  display: flex;
  align-items: center;
  justify-content: center;
}

.joystick-pad {
  position: relative;
  width: 128px;
  height: 128px;
  border-radius: 50%;
  border: 1px solid var(--line-strong);
  background: var(--panel);
  display: flex;
  align-items: center;
  justify-content: center;
  touch-action: none;
  user-select: none;
  cursor: grab;

  &.is-active {
    border-color: var(--signal-blue);
    cursor: grabbing;
  }
}

.pad-cross-h,
.pad-cross-v {
  position: absolute;
  background: var(--line);
  pointer-events: none;
}

.pad-cross-h {
  width: 100%;
  height: 1px;
}

.pad-cross-v {
  width: 1px;
  height: 100%;
}

.joystick-knob {
  width: 34px;
  height: 34px;
  border-radius: 50%;
  border: 1px solid var(--signal-blue);
  background: var(--panel-soft);
  pointer-events: none;
}

.odom-strip {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding-top: 6px;
  border-top: 1px solid var(--line);
  font-size: 10px;
  color: var(--text-soft);
}

.ctrl-slider {
  display: grid;
  grid-template-columns: 38px 1fr 38px;
  align-items: center;
  gap: 6px;
  font-size: 11px;
  color: var(--text-soft);

  input[type='range'] {
    width: 100%;
    margin: 0;
    accent-color: var(--signal-blue);
  }
}

.ctrl-val {
  text-align: right;
  font-size: 10px;
  color: var(--text);
}

.divider {
  height: 1px;
  background: var(--line);
}

.lift-presets {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 6px;
}

.cmd-hint {
  font-size: 11px;
  color: var(--signal-ok);
}
</style>
