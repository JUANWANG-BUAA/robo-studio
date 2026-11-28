<script setup lang="ts">
import { computed, ref } from 'vue'
import { studioStream } from '../../sdk/binaryClient'
import { PYTHON_SDK_SNIPPET, QUICK_STARTERS, type QuickStarterId } from './templates'

const emit = defineEmits<{
  'load-fence': []
  status: [msg: string]
}>()

const activeQuickStarter = ref<QuickStarterId | null>(null)
const controlBusy = ref(false)
const controlFeedback = ref('')
const controlError = ref(false)
const navGoalX = ref(2.5)
const navGoalY = ref(0.0)
const navGoalYaw = ref(0.0)
const sdkTesting = ref(false)
const sdkCopied = ref(false)
const sdkFeedback = ref('')
const sdkError = ref(false)

const healthKpi = computed(() => {
  const m = studioStream.latestTelemetry.value?.metrics
  const pg = studioStream.latestPoseGraph.value?.stats
  const js = studioStream.latestJointStates.value
  const ateCm = (pg?.ate_rmse_m ?? m?.ate_rmse_m ?? 0) * 100
  const degen = pg?.degeneracy ?? m?.degeneracy ?? 0
  const scanHz = m?.scan_hz ?? 0
  const batteryV = m?.battery_v ?? 0
  const batterySoc = m?.battery_soc ?? 0
  const speedMps = m?.speed_mps ?? 0
  const jointCount = js?.names.length ?? 0

  const statusLevel =
    ateCm > 15 || degen > 0.65 || (batterySoc > 0 && batterySoc < 20)
      ? 'danger'
      : ateCm > 8 || degen > 0.4
        ? 'warn'
        : 'ok'

  return {
    ateCm,
    degen,
    scanHz,
    batteryV,
    batterySoc,
    speedMps,
    jointCount,
    statusLevel,
    statusLabel:
      statusLevel === 'danger' ? '需介入' : statusLevel === 'warn' ? '临界波动' : '健康运行'
  }
})

function loadQuickStarter(id: QuickStarterId): void {
  activeQuickStarter.value = id
  if (id === 'fence-3d') {
    emit('load-fence')
    return
  }
  if (id === 'health-hud') {
    studioStream.pushDiyAlert('info', 'Starter-HUD', '已挂载机器人健康 KPI 遥测卡片')
    emit('status', '已载入「机器人健康 KPI 卡片」')
    return
  }
  if (id === 'estop-home') {
    controlFeedback.value = ''
    controlError.value = false
    studioStream.pushDiyAlert('info', 'Starter-CTL', '已打开一键急停 & 机械臂归零交互控制面板')
    emit('status', '已载入「一键急停 & 机械臂归零」')
    return
  }
  if (id === 'python-sdk') {
    sdkFeedback.value = ''
    sdkError.value = false
    emit('status', '已打开 Python SDK 推流接入代码')
  }
}

function buildZeroJointMap(): Record<string, number> {
  const names = studioStream.latestJointStates.value?.names
  if (names && names.length > 0) {
    const out: Record<string, number> = {}
    for (const n of names) out[n] = 0
    return out
  }
  return {
    shoulder_pan: 0,
    shoulder_lift: 0,
    elbow_flex: 0,
    wrist_flex: 0,
    wrist_roll: 0,
    gripper: 0
  }
}

async function triggerStarterEstop(): Promise<void> {
  if (controlBusy.value) return
  controlBusy.value = true
  controlFeedback.value = ''
  controlError.value = false
  try {
    const [navOk, jointsOk] = await Promise.all([
      studioStream.sendNavGoal({ x: 0, y: 0, yaw: 0 }),
      studioStream.setRobotJoints({
        robot_id: studioStream.latestJointStates.value?.robot_id || 'so101_arm',
        positions: buildZeroJointMap(),
        ee_target: [0, 0, 0.25]
      })
    ])
    if (navOk || jointsOk) {
      controlFeedback.value = `急停指令已下发 (nav=${navOk ? 'OK' : 'SKIP'}, joints=${jointsOk ? 'OK' : 'SKIP'})`
      studioStream.pushDiyAlert('warn', 'E-STOP', '已触发一键急停：导航目标重置 (0,0,0) 且机械臂关节锁零')
    } else {
      controlError.value = true
      controlFeedback.value = '后端未响应 /api/nav/goal 或 /api/robot/joints'
    }
  } finally {
    controlBusy.value = false
  }
}

async function triggerArmHome(): Promise<void> {
  if (controlBusy.value) return
  controlBusy.value = true
  controlFeedback.value = ''
  controlError.value = false
  try {
    const ok = await studioStream.setRobotJoints({
      robot_id: studioStream.latestJointStates.value?.robot_id || 'so101_arm',
      positions: buildZeroJointMap(),
      ee_target: [0.22, 0.0, 0.28]
    })
    if (ok) {
      controlFeedback.value = '机械臂全关节已发送归零 (HOME) 指令'
      studioStream.pushDiyAlert('info', 'ARM-HOME', '已通过 POST /api/robot/joints 下发机械臂安全归零姿态')
    } else {
      controlError.value = true
      controlFeedback.value = 'POST /api/robot/joints 请求失败'
    }
  } finally {
    controlBusy.value = false
  }
}

async function triggerStarterNavGoal(): Promise<void> {
  if (controlBusy.value) return
  controlBusy.value = true
  controlFeedback.value = ''
  controlError.value = false
  try {
    const x = Number.isFinite(navGoalX.value) ? navGoalX.value : 0
    const y = Number.isFinite(navGoalY.value) ? navGoalY.value : 0
    const yaw = Number.isFinite(navGoalYaw.value) ? navGoalYaw.value : 0
    const ok = await studioStream.sendNavGoal({ x, y, yaw })
    if (ok) {
      controlFeedback.value = `已下发导航目标 (${x.toFixed(1)}, ${y.toFixed(1)}, yaw=${yaw.toFixed(2)})`
      studioStream.pushDiyAlert('info', 'NAV-GOAL', `POST /api/nav/goal -> (${x.toFixed(2)}, ${y.toFixed(2)}, ${yaw.toFixed(2)})`)
    } else {
      controlError.value = true
      controlFeedback.value = 'POST /api/nav/goal 请求失败'
    }
  } finally {
    controlBusy.value = false
  }
}

async function copyPythonSdkSnippet(): Promise<void> {
  try {
    await navigator.clipboard.writeText(PYTHON_SDK_SNIPPET)
    sdkCopied.value = true
    sdkFeedback.value = '已复制 6 行 robostudio_sdk.py 代码到剪贴板'
    sdkError.value = false
    window.setTimeout(() => {
      sdkCopied.value = false
    }, 1800)
  } catch {
    sdkError.value = true
    sdkFeedback.value = '剪贴板写入受限，请直接选中代码复制'
  }
}

async function testPythonSdkHttpPush(): Promise<void> {
  if (sdkTesting.value) return
  sdkTesting.value = true
  sdkFeedback.value = ''
  sdkError.value = false
  try {
    const t = (Date.now() % 60_000) / 1000
    const payload = {
      'sdk/policy_loss': Number((0.045 + 0.018 * Math.sin(t * 2.1)).toFixed(4)),
      'sdk/reward': Number((0.86 + 0.08 * Math.cos(t * 1.4)).toFixed(4)),
      'sdk/ctrl_latency_ms': Number((8.8 + 1.6 * Math.sin(t * 3.3)).toFixed(2))
    }
    const res = await studioStream.ingestScalars(payload)
    if (res.ok) {
      sdkFeedback.value = `推流成功：已写入 ${res.accepted ?? 3} 个标量至 /api/signals（打开「信号示波器」即可实时绘图）`
      studioStream.pushDiyAlert(
        'info',
        'PythonSDK',
        `POST /api/ingest/scalars -> loss=${payload['sdk/policy_loss']}, reward=${payload['sdk/reward']}, lat=${payload['sdk/ctrl_latency_ms']}ms`
      )
    } else {
      sdkError.value = true
      sdkFeedback.value = res.error ?? 'POST /api/ingest/scalars 失败（请确认后端已升级 Wave 2）'
    }
  } finally {
    sdkTesting.value = false
  }
}
</script>

<template>
  <section class="starter-library">
    <div class="starter-head">
      <span class="rs-section-label">快速模板库 (一键载入)</span>
      <button
        v-if="activeQuickStarter && activeQuickStarter !== 'fence-3d'"
        type="button"
        class="rs-btn rs-btn--ghost btn-xs"
        @click="activeQuickStarter = null"
      >
        收起小部件
      </button>
    </div>
    <div class="starter-grid">
      <button
        v-for="item in QUICK_STARTERS"
        :key="item.id"
        type="button"
        class="starter-card"
        :class="{ 'is-active': activeQuickStarter === item.id }"
        :title="item.desc"
        @click="loadQuickStarter(item.id)"
      >
        <span class="starter-label">{{ item.label }}</span>
        <span class="rs-badge starter-badge">{{ item.badge }}</span>
      </button>
    </div>

    <!-- Starter Widget 2: Live Robot Health KPI Telemetry HUD -->
    <div v-if="activeQuickStarter === 'health-hud'" class="starter-widget">
      <div class="widget-head">
        <span class="widget-title">机器人健康 KPI 遥测卡片</span>
        <span
          class="rs-badge"
          :class="
            healthKpi.statusLevel === 'danger'
              ? 'rs-badge--danger'
              : healthKpi.statusLevel === 'warn'
                ? 'rs-badge--warn'
                : 'rs-badge--ok'
          "
        >
          {{ healthKpi.statusLabel }}
        </span>
      </div>
      <div class="hud-kpi-grid rs-mono">
        <div class="hud-kpi">
          <span class="hud-lbl">ATE RMSE</span>
          <span class="hud-val">{{ healthKpi.ateCm.toFixed(2) }} cm</span>
        </div>
        <div class="hud-kpi">
          <span class="hud-lbl">Scan Hz</span>
          <span class="hud-val">{{ healthKpi.scanHz.toFixed(1) }} Hz</span>
        </div>
        <div class="hud-kpi">
          <span class="hud-lbl">退化度</span>
          <span class="hud-val">{{ healthKpi.degen.toFixed(2) }}</span>
        </div>
        <div class="hud-kpi">
          <span class="hud-lbl">电池</span>
          <span class="hud-val">
            {{ healthKpi.batteryV > 0 ? `${healthKpi.batteryV.toFixed(1)}V` : '—' }}
            <small v-if="healthKpi.batterySoc > 0">({{ Math.round(healthKpi.batterySoc) }}%)</small>
          </span>
        </div>
        <div class="hud-kpi">
          <span class="hud-lbl">线速度</span>
          <span class="hud-val">{{ healthKpi.speedMps.toFixed(2) }} m/s</span>
        </div>
        <div class="hud-kpi">
          <span class="hud-lbl">活跃关节</span>
          <span class="hud-val">{{ healthKpi.jointCount }} DoF</span>
        </div>
      </div>
    </div>

    <!-- Starter Widget 3: Interactive E-Stop & Arm Home Control -->
    <div v-else-if="activeQuickStarter === 'estop-home'" class="starter-widget">
      <div class="widget-head">
        <span class="widget-title">一键急停 &amp; 机械臂归零控制台</span>
        <span class="rs-badge rs-badge--blue">/api/robot/joints · /api/nav/goal</span>
      </div>
      <div class="ctl-btn-row">
        <button
          type="button"
          class="rs-btn rs-btn--danger btn-compact"
          :disabled="controlBusy"
          @click="triggerStarterEstop"
        >
          一键急停 (E-STOP)
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--primary btn-compact"
          :disabled="controlBusy"
          @click="triggerArmHome"
        >
          机械臂归零 (HOME)
        </button>
      </div>
      <form class="nav-goal-row" @submit.prevent="triggerStarterNavGoal">
        <label class="mini-field rs-mono">
          <span>X</span>
          <input v-model.number="navGoalX" type="number" step="0.5" class="rs-input mini-num" />
        </label>
        <label class="mini-field rs-mono">
          <span>Y</span>
          <input v-model.number="navGoalY" type="number" step="0.5" class="rs-input mini-num" />
        </label>
        <label class="mini-field rs-mono">
          <span>Yaw</span>
          <input v-model.number="navGoalYaw" type="number" step="0.1" class="rs-input mini-num" />
        </label>
        <button type="submit" class="rs-btn btn-compact" :disabled="controlBusy">
          下发目标点
        </button>
      </form>
      <span v-if="controlFeedback" class="widget-status" :class="{ 'is-error': controlError }">
        {{ controlFeedback }}
      </span>
    </div>

    <!-- Starter Widget 4: Python SDK Snippet & Live HTTP Push -->
    <div v-else-if="activeQuickStarter === 'python-sdk'" class="starter-widget">
      <div class="widget-head">
        <span class="widget-title">Python SDK 推流接入 (robostudio_sdk.py)</span>
        <span class="rs-badge rs-badge--ok">零第三方依赖</span>
      </div>
      <pre class="sdk-code rs-mono"><code>{{ PYTHON_SDK_SNIPPET }}</code></pre>
      <div class="ctl-btn-row">
        <button type="button" class="rs-btn btn-compact" @click="copyPythonSdkSnippet">
          {{ sdkCopied ? '已复制' : '复制 6 行代码' }}
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--primary btn-compact"
          :disabled="sdkTesting"
          @click="testPythonSdkHttpPush"
        >
          {{ sdkTesting ? '推流测试中...' : '测试 HTTP 推流' }}
        </button>
      </div>
      <span v-if="sdkFeedback" class="widget-status" :class="{ 'is-error': sdkError }">
        {{ sdkFeedback }}
      </span>
    </div>
  </section>
</template>

<style scoped lang="scss">
.starter-library {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 7px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.starter-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.starter-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 4px;
}

.starter-card {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 5px;
  padding: 5px 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 10.5px;
  text-align: left;
  min-width: 0;
  transition: border-color 0.12s ease, background-color 0.12s ease, color 0.12s ease;

  &:hover { border-color: var(--line-strong); color: var(--text); }
  &.is-active { border-color: var(--signal-blue); background: var(--surface-active); color: var(--text); }
}

.starter-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-weight: 500;
}

.starter-badge {
  flex-shrink: 0;
  height: 16px;
  padding: 0 4px;
  font-size: 9px;
}

.starter-widget {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 7px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel);
}

.widget-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 6px;
}

.widget-title {
  font-size: 11px;
  font-weight: 600;
  color: var(--text);
}

.hud-kpi-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 4px;
}

.hud-kpi {
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--bg);
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}

.hud-lbl {
  font-family: var(--sans);
  font-size: 9px;
  color: var(--text-faint);
}

.hud-val {
  font-size: 11px;
  font-weight: 600;
  color: var(--text);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;

  small {
    font-size: 9px;
    font-weight: 400;
    color: var(--text-faint);
  }
}

.ctl-btn-row,
.nav-goal-row {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}

.mini-field {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  font-size: 10px;
  color: var(--text-soft);
}

.mini-num {
  width: 54px;
  height: 22px;
  padding: 0 5px;
  font-size: 10px;
}

.btn-compact {
  height: 24px;
  padding: 0 7px;
  font-size: 10px;
}

.btn-xs {
  height: 20px;
  padding: 0 6px;
  font-size: 10px;
}

.sdk-code {
  margin: 0;
  padding: 7px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--bg);
  color: var(--text);
  font-size: 10px;
  line-height: 1.45;
  overflow-x: auto;
  white-space: pre;
}

.widget-status {
  font-size: 10px;
  color: var(--signal-ok);

  &.is-error { color: var(--signal-danger); }
}
</style>
