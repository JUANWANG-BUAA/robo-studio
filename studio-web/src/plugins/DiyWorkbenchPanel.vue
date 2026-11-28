<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import * as THREE from 'three'
import { studioStream } from '../sdk/binaryClient'
import { pluginRegistry } from '../sdk/registry'
import { rosToThreePos } from '../renderer/coords'
import type {
  LiveScanFrame,
  PersistedDiyPlugin,
  PoseGraphPayload,
  SceneLayerContext,
  SceneLayerPlugin,
  TelemetryTimelinePayload
} from '../sdk/types'

type WorkbenchTab = 'diy' | 'vla'
type TemplateId = 'fence' | 'pointcloud-audit' | 'slam-watchdog'
type QuickStarterId = 'fence-3d' | 'health-hud' | 'estop-home' | 'python-sdk'

interface QuickStarterDef {
  id: QuickStarterId
  label: string
  badge: string
  desc: string
}

const QUICK_STARTERS: ReadonlyArray<QuickStarterDef> = [
  {
    id: 'fence-3d',
    label: '3D 电子安全围栏',
    badge: '3D LAYER',
    desc: '一键载入并热挂载 3D 安全电子围栏图层至主视口'
  },
  {
    id: 'health-hud',
    label: '机器人健康 KPI 卡片',
    badge: 'HUD',
    desc: '实时遥测健康看板（ATE / Scan Hz / 退化度 / 电池 / 关节）'
  },
  {
    id: 'estop-home',
    label: '一键急停 & 机械臂归零',
    badge: 'CTL',
    desc: '联动 /api/robot/joints 与 /api/nav/goal 的交互控制小部件'
  },
  {
    id: 'python-sdk',
    label: 'Python SDK 推流接入',
    badge: 'SDK',
    desc: '6 行零依赖 robostudio_sdk.py 代码片段与实时 HTTP 推流测试'
  }
]

const PYTHON_SDK_SNIPPET = `from robostudio_sdk import RoboStudioClient

rs = RoboStudioClient("http://127.0.0.1:9000")
rs.log_scalars({"sdk/policy_loss": 0.031, "sdk/reward": 0.89, "sdk/ctrl_latency_ms": 9.4})
rs.log_points([[1.2, 0.4, 0.8, 0.9], [1.6, -0.2, 1.0, 0.7]], reset=False)
rs.log_joints({"shoulder_pan": 0.3, "shoulder_lift": -0.4, "elbow_flex": 0.85})`

interface FenceConfig {
  minX: number
  maxX: number
  minY: number
  maxY: number
  height: number
  color?: string
  label?: string
}

interface DiyEvalResult {
  level?: 'info' | 'warn' | 'error'
  msg: string
}

interface TemplateDef {
  id: TemplateId
  name: string
  badge: string
  hint: string
  runLabel: string
  code: string
}

const TEMPLATES: ReadonlyArray<TemplateDef> = [
  {
    id: 'fence',
    name: '自定义 3D 安全围栏图层',
    badge: '3D LAYER',
    hint: '编辑 ROS 坐标系围栏范围，点击热加载即可实时在 3D 视口挂载/更新围栏图层。',
    runLabel: '热加载到 3D 视口',
    code: JSON.stringify(
      {
        minX: -6.0,
        maxX: 14.0,
        minY: -5.0,
        maxY: 5.0,
        height: 2.4,
        color: '#c9a75f',
        label: '安全电子围栏'
      },
      null,
      2
    )
  },
  {
    id: 'pointcloud-audit',
    name: '点云质量实时审计器',
    badge: 'SCAN HOOK',
    hint: '对每帧实时激光扫描执行 JS 审计函数，统计有效率、NaN、Z 轴分布与 3m 内近距障碍物。',
    runLabel: '运行审计脚本',
    code: `// (ctx) => { level?: 'info' | 'warn' | 'error', msg: string } | null
(ctx) => {
  const { pointCount, validRatio, nanCount, minZ, maxZ, meanZ, nearCount } = ctx;
  const level = nanCount > 0 || nearCount > 45 ? 'warn' : 'info';
  return {
    level,
    msg: \`pts=\${pointCount} valid=\${(validRatio * 100).toFixed(1)}% nan=\${nanCount} Z=[\${minZ.toFixed(2)}, \${maxZ.toFixed(2)}] meanZ=\${meanZ.toFixed(2)}m near(<3m)=\${nearCount}\`
  };
}`
  },
  {
    id: 'slam-watchdog',
    name: 'SLAM ATE / 退化度哨兵',
    badge: 'WATCHDOG',
    hint: '监控 ATE 误差与几何退化度，超过设定阈值立即在控制台与诊断报告中记录告警。',
    runLabel: '启动实时哨兵',
    code: `// (ctx) => { level?: 'info' | 'warn' | 'error', msg: string } | null
(ctx) => {
  const ATE_LIMIT_M = 0.12;
  const DEG_LIMIT = 0.45;
  if (ctx.ate_rmse_m > ATE_LIMIT_M || ctx.degeneracy > DEG_LIMIT) {
    return {
      level: 'warn',
      msg: \`越界告警: ATE=\${(ctx.ate_rmse_m * 100).toFixed(1)}cm (上限 \${(ATE_LIMIT_M * 100).toFixed(0)}cm), 退化度=\${ctx.degeneracy.toFixed(2)}\`
    };
  }
  return {
    level: 'info',
    msg: \`状态正常: ATE=\${(ctx.ate_rmse_m * 100).toFixed(1)}cm, RPE=\${(ctx.rpe_rmse_m * 100).toFixed(1)}cm, 退化度=\${ctx.degeneracy.toFixed(2)}, 回环=\${ctx.loop_closures}\`
  };
}`
  }
]

const VLA_PRESET_PROMPTS: ReadonlyArray<string> = [
  '绕过广场柱廊并靠近绿色穿梭车',
  '沿天桥下方走廊低速巡检',
  '定位前方车辆并保持 4m 安全距离'
]

const activeTab = ref<WorkbenchTab>('diy')
const activeQuickStarter = ref<QuickStarterId | null>(null)
const selectedTemplateId = ref<TemplateId>('fence')

// Quick Starter Interactive Widget States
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
    selectTemplate('fence')
    editorBuffers.value.fence = TEMPLATES[0].code
    runCurrentTemplate()
    return
  }
  if (id === 'health-hud') {
    studioStream.pushDiyAlert('info', 'Starter-HUD', '已挂载机器人健康 KPI 遥测卡片')
    setDiyStatus('已载入「机器人健康 KPI 卡片」')
    return
  }
  if (id === 'estop-home') {
    controlFeedback.value = ''
    controlError.value = false
    studioStream.pushDiyAlert('info', 'Starter-CTL', '已打开一键急停 & 机械臂归零交互控制面板')
    setDiyStatus('已载入「一键急停 & 机械臂归零」')
    return
  }
  if (id === 'python-sdk') {
    sdkFeedback.value = ''
    sdkError.value = false
    setDiyStatus('已打开 Python SDK 推流接入代码')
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
const editorBuffers = ref<Record<TemplateId, string>>({
  fence: TEMPLATES[0].code,
  'pointcloud-audit': TEMPLATES[1].code,
  'slam-watchdog': TEMPLATES[2].code
})
const activeScripts = ref<Record<TemplateId, boolean>>({
  fence: false,
  'pointcloud-audit': false,
  'slam-watchdog': false
})
const diyStatus = ref('')

// Persistent DIY Plugin Store (~/.robostudio/plugins/)
const savedPlugins = ref<PersistedDiyPlugin[]>([])
const loadingSavedPlugins = ref(false)
const savingPlugin = ref(false)
const pluginNameInput = ref(TEMPLATES[0].name)
const editingPluginId = ref<string | null>(null)
const runningPersistedIds = ref<Record<string, boolean>>({})
const pluginImportInputRef = ref<HTMLInputElement | null>(null)
const persistedCleanups = new Map<string, () => void>()

function templateIdToKind(id: TemplateId): PersistedDiyPlugin['kind'] {
  if (id === 'fence') return 'layer_3d'
  if (id === 'pointcloud-audit') return 'auditor'
  return 'watchdog'
}

function kindToTemplateId(kind: PersistedDiyPlugin['kind']): TemplateId {
  if (kind === 'layer_3d') return 'fence'
  if (kind === 'auditor') return 'pointcloud-audit'
  return 'slam-watchdog'
}

function kindBadgeLabel(kind: PersistedDiyPlugin['kind']): string {
  if (kind === 'layer_3d') return '3D LAYER'
  if (kind === 'auditor') return 'AUDITOR'
  return 'WATCHDOG'
}

function slugifyPluginId(name: string, kind: PersistedDiyPlugin['kind']): string {
  const cleaned = name
    .trim()
    .toLowerCase()
    .replace(/[^a-z0-9_-]+/g, '-')
    .replace(/^-+|-+$/g, '')
  let hash = 0
  for (let i = 0; i < name.length; i += 1) {
    hash = ((hash << 5) - hash + name.charCodeAt(i)) | 0
  }
  const suffix = Math.abs(hash).toString(36).slice(0, 6) || '1'
  const base = cleaned.length >= 2 ? cleaned : `custom-${suffix}`
  return `${kind}-${base}`.slice(0, 48)
}

function selectTemplate(id: TemplateId): void {
  selectedTemplateId.value = id
  editingPluginId.value = null
  const tpl = TEMPLATES.find((t) => t.id === id)
  if (tpl) {
    pluginNameInput.value = tpl.name
  }
}

// VLA / VLM Tab state
const promptInput = ref('绕过广场柱廊并靠近绿色穿梭车')
const promptDispatching = ref(false)
const promptStatus = ref('')

let unsubScan: (() => void) | null = null
let unsubTelemetry: (() => void) | null = null
let unsubPoseGraph: (() => void) | null = null
let lastScanAuditMs = 0
let lastWatchdogMs = 0
let statusTimer: number | null = null

const currentTemplate = computed<TemplateDef>(
  () => TEMPLATES.find((t) => t.id === selectedTemplateId.value) ?? TEMPLATES[0]
)

const currentCode = computed({
  get: () => editorBuffers.value[selectedTemplateId.value],
  set: (val: string) => {
    editorBuffers.value[selectedTemplateId.value] = val
  }
})

const vla = computed(() => studioStream.latestVla.value)

const latestPromptFromStream = computed(() => vla.value?.prompt || promptInput.value)

watch(
  () => vla.value?.prompt,
  (next) => {
    if (next && !promptDispatching.value && promptInput.value === '') {
      promptInput.value = next
    }
  }
)

function setDiyStatus(msg: string): void {
  diyStatus.value = msg
  if (statusTimer !== null) window.clearTimeout(statusTimer)
  statusTimer = window.setTimeout(() => {
    diyStatus.value = ''
    statusTimer = null
  }, 2600)
}

function createSafetyFenceLayer(cfg: FenceConfig, layerId = 'diy-safety-fence'): SceneLayerPlugin {
  const minX = Number.isFinite(cfg.minX) ? cfg.minX : -6
  const maxX = Number.isFinite(cfg.maxX) ? cfg.maxX : 14
  const minY = Number.isFinite(cfg.minY) ? cfg.minY : -5
  const maxY = Number.isFinite(cfg.maxY) ? cfg.maxY : 5
  const height = Math.max(0.2, Number.isFinite(cfg.height) ? cfg.height : 2.4)
  const hexColor = typeof cfg.color === 'string' && /^#[0-9a-fA-F]{6}$/.test(cfg.color) ? cfg.color : '#c9a75f'
  const label = typeof cfg.label === 'string' && cfg.label.trim() ? cfg.label.trim() : 'DIY 3D 安全围栏'

  const x0 = Math.min(minX, maxX)
  const x1 = Math.max(minX, maxX)
  const y0 = Math.min(minY, maxY)
  const y1 = Math.max(minY, maxY)

  const group = new THREE.Group()
  group.name = layerId

  // Build ROS corners mapped to Three.js coordinates
  const c00b = rosToThreePos(x0, y0, 0.02)
  const c10b = rosToThreePos(x1, y0, 0.02)
  const c11b = rosToThreePos(x1, y1, 0.02)
  const c01b = rosToThreePos(x0, y1, 0.02)
  const c00t = rosToThreePos(x0, y0, height)
  const c10t = rosToThreePos(x1, y0, height)
  const c11t = rosToThreePos(x1, y1, height)
  const c01t = rosToThreePos(x0, y1, height)

  const midH = height * 0.5
  const c00m = rosToThreePos(x0, y0, midH)
  const c10m = rosToThreePos(x1, y0, midH)
  const c11m = rosToThreePos(x1, y1, midH)
  const c01m = rosToThreePos(x0, y1, midH)

  const segPoints: THREE.Vector3[] = [
    // Bottom perimeter
    c00b, c10b, c10b, c11b, c11b, c01b, c01b, c00b,
    // Mid rail
    c00m, c10m, c10m, c11m, c11m, c01m, c01m, c00m,
    // Top perimeter
    c00t, c10t, c10t, c11t, c11t, c01t, c01t, c00t,
    // Vertical edges
    c00b, c00t, c10b, c10t, c11b, c11t, c01b, c01t
  ]

  const lineGeo = new THREE.BufferGeometry().setFromPoints(segPoints)
  const lineMat = new THREE.LineBasicMaterial({
    color: new THREE.Color(hexColor),
    transparent: true,
    opacity: 0.94
  })
  const wireLines = new THREE.LineSegments(lineGeo, lineMat)
  group.add(wireLines)

  // Corner posts
  const postGeo = new THREE.CylinderGeometry(0.06, 0.06, height, 8)
  const postMat = new THREE.MeshStandardMaterial({
    color: new THREE.Color(hexColor),
    roughness: 0.5,
    metalness: 0.15
  })
  const corners = [
    [x0, y0],
    [x1, y0],
    [x1, y1],
    [x0, y1]
  ]
  for (const [cx, cy] of corners) {
    const post = new THREE.Mesh(postGeo, postMat)
    rosToThreePos(cx, cy, height * 0.5, post.position)
    group.add(post)
  }

  // Translucent perimeter skirt box
  const spanX = Math.max(0.2, x1 - x0)
  const spanY = Math.max(0.2, y1 - y0)
  const skirtGeo = new THREE.BoxGeometry(spanX, height, spanY)
  const skirtMat = new THREE.MeshBasicMaterial({
    color: new THREE.Color(hexColor),
    transparent: true,
    opacity: 0.07,
    depthWrite: false,
    side: THREE.DoubleSide
  })
  const skirtMesh = new THREE.Mesh(skirtGeo, skirtMat)
  rosToThreePos((x0 + x1) * 0.5, (y0 + y1) * 0.5, height * 0.5, skirtMesh.position)
  group.add(skirtMesh)

  let mountedCtx: SceneLayerContext | null = null
  let visible = true

  return {
    id: layerId,
    name: label,
    entityPath: layerId === 'diy-safety-fence' ? '/diy/safety_fence' : `/diy/${layerId}`,
    description: `DIY 热加载围栏 X:[${x0.toFixed(1)},${x1.toFixed(1)}] Y:[${y0.toFixed(1)},${y1.toFixed(1)}] H:${height.toFixed(1)}m`,
    defaultVisible: true,
    mount(ctx: SceneLayerContext) {
      mountedCtx = ctx
      group.visible = visible
      ctx.scene.add(group)
      ctx.requestRender()
    },
    setVisible(v: boolean) {
      visible = v
      group.visible = v
      mountedCtx?.requestRender()
    },
    isVisible() {
      return visible
    },
    dispose() {
      if (mountedCtx) {
        mountedCtx.scene.remove(group)
        mountedCtx = null
      }
      lineGeo.dispose()
      lineMat.dispose()
      postGeo.dispose()
      postMat.dispose()
      skirtGeo.dispose()
      skirtMat.dispose()
    }
  }
}

function compileUserEvaluator<T>(source: string): (ctx: T) => DiyEvalResult | string | null | undefined {
  const trimmed = source.trim()
  const fn = new Function(`"use strict"; return (${trimmed});`)()
  if (typeof fn !== 'function') {
    throw new Error('脚本必须返回一个函数，例如 (ctx) => ({ level: "info", msg: "..." })')
  }
  return fn as (ctx: T) => DiyEvalResult | string | null | undefined
}

function evaluateScanFrame(
  scan: LiveScanFrame,
  evaluator: (ctx: Record<string, number>) => DiyEvalResult | string | null | undefined
): void {
  const xyzi = scan.xyzi
  const total = Math.min(scan.pointCount, Math.floor(xyzi.length / 4))
  let valid = 0
  let nanCount = 0
  let minZ = Infinity
  let maxZ = -Infinity
  let sumZ = 0
  let nearCount = 0

  for (let i = 0; i < total; i += 1) {
    const base = i * 4
    const x = xyzi[base]
    const y = xyzi[base + 1]
    const z = xyzi[base + 2]
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) {
      nanCount += 1
      continue
    }
    valid += 1
    if (z < minZ) minZ = z
    if (z > maxZ) maxZ = z
    sumZ += z
    if (x * x + y * y + z * z < 9.0) {
      nearCount += 1
    }
  }

  const ctx = {
    pointCount: total,
    validCount: valid,
    validRatio: total > 0 ? valid / total : 0,
    nanCount,
    minZ: valid > 0 ? minZ : 0,
    maxZ: valid > 0 ? maxZ : 0,
    meanZ: valid > 0 ? sumZ / valid : 0,
    nearCount
  }

  try {
    const res = evaluator(ctx)
    if (!res) return
    if (typeof res === 'string') {
      studioStream.pushDiyAlert('info', 'ScanAudit', res)
    } else if (typeof res.msg === 'string') {
      studioStream.pushDiyAlert(res.level ?? 'info', 'ScanAudit', res.msg)
    }
  } catch (err) {
    studioStream.pushDiyAlert(
      'error',
      'ScanAudit',
      `执行异常: ${err instanceof Error ? err.message : String(err)}`
    )
    stopTemplate('pointcloud-audit')
  }
}

function evaluateWatchdog(
  evaluator: (ctx: Record<string, number>) => DiyEvalResult | string | null | undefined,
  telemetry: TelemetryTimelinePayload | null,
  pg: PoseGraphPayload | null
): void {
  const m = telemetry?.metrics
  const s = pg?.stats
  const ctx = {
    ate_rmse_m: s?.ate_rmse_m ?? m?.ate_rmse_m ?? 0,
    ate_max_m: s?.ate_max_m ?? 0,
    rpe_rmse_m: s?.rpe_rmse_m ?? m?.rpe_rmse_m ?? 0,
    degeneracy: s?.degeneracy ?? m?.degeneracy ?? 0,
    loop_closures: s?.loop_closures ?? 0,
    map_voxels: m?.map_voxels ?? s?.map_points ?? 0,
    scan_hz: m?.scan_hz ?? 0
  }

  try {
    const res = evaluator(ctx)
    if (!res) return
    if (typeof res === 'string') {
      studioStream.pushDiyAlert('info', 'SlamGuard', res)
    } else if (typeof res.msg === 'string') {
      studioStream.pushDiyAlert(res.level ?? 'info', 'SlamGuard', res.msg)
    }
  } catch (err) {
    studioStream.pushDiyAlert(
      'error',
      'SlamGuard',
      `执行异常: ${err instanceof Error ? err.message : String(err)}`
    )
    stopTemplate('slam-watchdog')
  }
}

function runCurrentTemplate(): void {
  const id = selectedTemplateId.value
  const src = editorBuffers.value[id]

  if (id === 'fence') {
    try {
      const parsed = new Function(`"use strict"; return (${src.trim()});`)() as FenceConfig
      if (!parsed || typeof parsed !== 'object') {
        throw new Error('配置必须为 JSON 对象')
      }
      const layer = createSafetyFenceLayer(parsed)
      pluginRegistry.defineSceneLayerPlugin(layer)
      pluginRegistry.setLayerVisible(layer.id, true)
      activeScripts.value.fence = true
      studioStream.pushDiyAlert('info', 'DIY-Fence', `已热加载 3D 图层: ${layer.description}`)
      setDiyStatus('3D 安全围栏已热加载到视口')
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err)
      studioStream.pushDiyAlert('error', 'DIY-Fence', `解析失败: ${msg}`)
      setDiyStatus(`配置错误: ${msg}`)
    }
    return
  }

  if (id === 'pointcloud-audit') {
    stopTemplate('pointcloud-audit')
    try {
      const evaluator = compileUserEvaluator<Record<string, number>>(src)
      lastScanAuditMs = 0
      unsubScan = studioStream.on('liveScan', (scan) => {
        const now = performance.now()
        if (now - lastScanAuditMs < 600) return
        lastScanAuditMs = now
        evaluateScanFrame(scan, evaluator)
      })
      activeScripts.value['pointcloud-audit'] = true
      studioStream.pushDiyAlert('info', 'ScanAudit', '点云质量实时审计器已启动 (~1.6 Hz 采样)')
      if (studioStream.latestScan.value) {
        evaluateScanFrame(studioStream.latestScan.value, evaluator)
      }
      setDiyStatus('点云审计脚本运行中')
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err)
      studioStream.pushDiyAlert('error', 'ScanAudit', `编译失败: ${msg}`)
      setDiyStatus(`脚本错误: ${msg}`)
    }
    return
  }

  if (id === 'slam-watchdog') {
    stopTemplate('slam-watchdog')
    try {
      const evaluator = compileUserEvaluator<Record<string, number>>(src)
      lastWatchdogMs = 0
      const trigger = () => {
        const now = performance.now()
        if (now - lastWatchdogMs < 750) return
        lastWatchdogMs = now
        evaluateWatchdog(evaluator, studioStream.latestTelemetry.value, studioStream.latestPoseGraph.value)
      }
      unsubTelemetry = studioStream.on('telemetry', trigger)
      unsubPoseGraph = studioStream.on('poseGraph', trigger)
      activeScripts.value['slam-watchdog'] = true
      studioStream.pushDiyAlert('info', 'SlamGuard', 'SLAM ATE / 退化度哨兵已上线')
      evaluateWatchdog(evaluator, studioStream.latestTelemetry.value, studioStream.latestPoseGraph.value)
      setDiyStatus('SLAM 哨兵运行中')
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err)
      studioStream.pushDiyAlert('error', 'SlamGuard', `编译失败: ${msg}`)
      setDiyStatus(`脚本错误: ${msg}`)
    }
  }
}

function stopTemplate(id: TemplateId): void {
  if (id === 'fence') {
    pluginRegistry.removeSceneLayerPlugin('diy-safety-fence')
    if (activeScripts.value.fence) {
      studioStream.pushDiyAlert('info', 'DIY-Fence', '已卸载 3D 安全围栏图层')
    }
    activeScripts.value.fence = false
    setDiyStatus('已卸载 3D 围栏图层')
    return
  }
  if (id === 'pointcloud-audit') {
    unsubScan?.()
    unsubScan = null
    if (activeScripts.value['pointcloud-audit']) {
      studioStream.pushDiyAlert('info', 'ScanAudit', '点云审计脚本已停止')
    }
    activeScripts.value['pointcloud-audit'] = false
    setDiyStatus('点云审计已停止')
    return
  }
  if (id === 'slam-watchdog') {
    unsubTelemetry?.()
    unsubTelemetry = null
    unsubPoseGraph?.()
    unsubPoseGraph = null
    if (activeScripts.value['slam-watchdog']) {
      studioStream.pushDiyAlert('info', 'SlamGuard', 'SLAM 哨兵已停止')
    }
    activeScripts.value['slam-watchdog'] = false
    setDiyStatus('SLAM 哨兵已停止')
  }
}

function stopPersistedPlugin(id: string): void {
  const stop = persistedCleanups.get(id)
  if (stop) {
    stop()
    persistedCleanups.delete(id)
  }
  if (runningPersistedIds.value[id]) {
    const next = { ...runningPersistedIds.value }
    delete next[id]
    runningPersistedIds.value = next
  }
}

function startPersistedPlugin(plugin: PersistedDiyPlugin): boolean {
  stopPersistedPlugin(plugin.id)

  if (plugin.kind === 'layer_3d') {
    try {
      const parsed = new Function(`"use strict"; return (${plugin.code.trim()});`)() as FenceConfig
      if (!parsed || typeof parsed !== 'object') {
        throw new Error('3D 图层配置必须为 JSON 对象')
      }
      const layerId = `diy-persisted-${plugin.id}`
      const layer = createSafetyFenceLayer({ ...parsed, label: parsed.label || plugin.name }, layerId)
      pluginRegistry.defineSceneLayerPlugin(layer)
      pluginRegistry.setLayerVisible(layer.id, true)
      persistedCleanups.set(plugin.id, () => {
        pluginRegistry.removeSceneLayerPlugin(layerId)
      })
      runningPersistedIds.value = { ...runningPersistedIds.value, [plugin.id]: true }
      studioStream.pushDiyAlert('info', `Plugin:${plugin.name}`, `已挂载持久化 3D 图层 (${layer.description})`)
      return true
    } catch (err) {
      studioStream.pushDiyAlert(
        'error',
        `Plugin:${plugin.name}`,
        `启动失败: ${err instanceof Error ? err.message : String(err)}`
      )
      return false
    }
  }

  if (plugin.kind === 'auditor') {
    try {
      const evaluator = compileUserEvaluator<Record<string, number>>(plugin.code)
      let lastMs = 0
      const unsub = studioStream.on('liveScan', (scan) => {
        const now = performance.now()
        if (now - lastMs < 650) return
        lastMs = now
        evaluateScanFrame(scan, evaluator)
      })
      persistedCleanups.set(plugin.id, unsub)
      runningPersistedIds.value = { ...runningPersistedIds.value, [plugin.id]: true }
      studioStream.pushDiyAlert('info', `Plugin:${plugin.name}`, '持久化点云审计器已自动启动')
      if (studioStream.latestScan.value) {
        evaluateScanFrame(studioStream.latestScan.value, evaluator)
      }
      return true
    } catch (err) {
      studioStream.pushDiyAlert(
        'error',
        `Plugin:${plugin.name}`,
        `审计编译失败: ${err instanceof Error ? err.message : String(err)}`
      )
      return false
    }
  }

  // watchdog
  try {
    const evaluator = compileUserEvaluator<Record<string, number>>(plugin.code)
    let lastMs = 0
    const trigger = () => {
      const now = performance.now()
      if (now - lastMs < 800) return
      lastMs = now
      evaluateWatchdog(evaluator, studioStream.latestTelemetry.value, studioStream.latestPoseGraph.value)
    }
    const u1 = studioStream.on('telemetry', trigger)
    const u2 = studioStream.on('poseGraph', trigger)
    persistedCleanups.set(plugin.id, () => {
      u1()
      u2()
    })
    runningPersistedIds.value = { ...runningPersistedIds.value, [plugin.id]: true }
    studioStream.pushDiyAlert('info', `Plugin:${plugin.name}`, '持久化 SLAM 哨兵已自动启动')
    evaluateWatchdog(evaluator, studioStream.latestTelemetry.value, studioStream.latestPoseGraph.value)
    return true
  } catch (err) {
    studioStream.pushDiyAlert(
      'error',
      `Plugin:${plugin.name}`,
      `哨兵编译失败: ${err instanceof Error ? err.message : String(err)}`
    )
    return false
  }
}

async function refreshPersistedPlugins(autoRunEnabled = false): Promise<void> {
  loadingSavedPlugins.value = true
  try {
    const list = await studioStream.fetchDiyPlugins()
    savedPlugins.value = list
    if (autoRunEnabled) {
      let autoCount = 0
      for (const plugin of list) {
        if (plugin.enabled) {
          if (startPersistedPlugin(plugin)) {
            autoCount += 1
          }
        }
      }
      if (autoCount > 0) {
        setDiyStatus(`已自动恢复 ${autoCount} 个持久化插件`)
      }
    }
  } finally {
    loadingSavedPlugins.value = false
  }
}

function loadPluginIntoEditor(plugin: PersistedDiyPlugin): void {
  const tplId = kindToTemplateId(plugin.kind)
  selectedTemplateId.value = tplId
  editorBuffers.value[tplId] = plugin.code
  pluginNameInput.value = plugin.name
  editingPluginId.value = plugin.id
  setDiyStatus(`已载入插件「${plugin.name}」`)
}

async function saveCurrentAsPersistedPlugin(): Promise<void> {
  if (savingPlugin.value) return
  savingPlugin.value = true
  try {
    const kind = templateIdToKind(selectedTemplateId.value)
    const name = pluginNameInput.value.trim() || currentTemplate.value.name
    const id = editingPluginId.value || slugifyPluginId(name, kind)
    const plugin: PersistedDiyPlugin = {
      id,
      name,
      kind,
      code: editorBuffers.value[selectedTemplateId.value],
      enabled: true,
      updated_at_ms: Date.now()
    }
    const ok = await studioStream.saveDiyPlugin(plugin)
    if (!ok) {
      setDiyStatus('持久化保存失败（请检查后端 /api/plugins/diy）')
      studioStream.pushDiyAlert('error', 'PluginStore', `保存失败: ${plugin.name}`)
      return
    }
    editingPluginId.value = plugin.id
    startPersistedPlugin(plugin)
    await refreshPersistedPlugins(false)
    setDiyStatus(`已持久化保存「${plugin.name}」至 ~/.robostudio/plugins/`)
  } finally {
    savingPlugin.value = false
  }
}

async function togglePersistedPlugin(plugin: PersistedDiyPlugin): Promise<void> {
  const next: PersistedDiyPlugin = {
    ...plugin,
    enabled: !plugin.enabled,
    updated_at_ms: Date.now()
  }
  const ok = await studioStream.saveDiyPlugin(next)
  if (!ok) {
    setDiyStatus(`切换状态失败：${plugin.name}`)
    return
  }
  if (next.enabled) {
    startPersistedPlugin(next)
    setDiyStatus(`已启用「${next.name}」`)
  } else {
    stopPersistedPlugin(next.id)
    setDiyStatus(`已停用「${next.name}」`)
  }
  await refreshPersistedPlugins(false)
}

async function deletePersistedPlugin(plugin: PersistedDiyPlugin): Promise<void> {
  stopPersistedPlugin(plugin.id)
  const ok = await studioStream.deleteDiyPlugin(plugin.id)
  if (!ok) {
    setDiyStatus(`删除失败：${plugin.name}`)
    return
  }
  if (editingPluginId.value === plugin.id) {
    editingPluginId.value = null
  }
  await refreshPersistedPlugins(false)
  studioStream.pushDiyAlert('info', 'PluginStore', `已删除持久化插件: ${plugin.name}`)
  setDiyStatus(`已删除「${plugin.name}」`)
}

function exportRoboPluginJson(): void {
  const kind = templateIdToKind(selectedTemplateId.value)
  const name = pluginNameInput.value.trim() || currentTemplate.value.name
  const id = editingPluginId.value || slugifyPluginId(name, kind)
  const payload: PersistedDiyPlugin = {
    id,
    name,
    kind,
    code: editorBuffers.value[selectedTemplateId.value],
    enabled: true,
    updated_at_ms: Date.now()
  }
  const json = JSON.stringify(payload, null, 2)
  const blob = new Blob([json], { type: 'application/json;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = `${id}.robo-plugin.json`
  a.click()
  URL.revokeObjectURL(url)
  studioStream.pushDiyAlert('info', 'PluginStore', `已导出 ${id}.robo-plugin.json`)
  setDiyStatus(`已导出 ${id}.robo-plugin.json`)
}

function triggerImportRoboPlugin(): void {
  pluginImportInputRef.value?.click()
}

async function handleImportRoboPluginChange(evt: Event): Promise<void> {
  const input = evt.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return

  try {
    const raw = await file.text()
    const parsed = JSON.parse(raw) as Partial<PersistedDiyPlugin> | Array<Partial<PersistedDiyPlugin>>
    const items = Array.isArray(parsed) ? parsed : [parsed]
    let importedCount = 0

    for (const item of items) {
      if (!item || typeof item.code !== 'string') continue
      const kind: PersistedDiyPlugin['kind'] =
        item.kind === 'layer_3d' || item.kind === 'auditor' || item.kind === 'watchdog'
          ? item.kind
          : 'layer_3d'
      const name = typeof item.name === 'string' && item.name.trim() ? item.name.trim() : file.name.replace(/\.robo-plugin\.json$/i, '')
      const id = typeof item.id === 'string' && item.id.trim() ? item.id.trim() : slugifyPluginId(name, kind)
      const plugin: PersistedDiyPlugin = {
        id,
        name,
        kind,
        code: item.code,
        enabled: item.enabled !== false,
        updated_at_ms: Date.now()
      }
      await studioStream.saveDiyPlugin(plugin)
      loadPluginIntoEditor(plugin)
      if (plugin.enabled) {
        startPersistedPlugin(plugin)
      }
      importedCount += 1
    }

    if (importedCount === 0) {
      setDiyStatus('导入失败：无效的 .robo-plugin.json 格式')
      return
    }
    await refreshPersistedPlugins(false)
    studioStream.pushDiyAlert('info', 'PluginStore', `已导入 ${importedCount} 个插件 (${file.name})`)
    setDiyStatus(`已导入 ${importedCount} 个插件`)
  } catch (err) {
    setDiyStatus(`导入解析异常: ${err instanceof Error ? err.message : String(err)}`)
  }
}

function exportTsPluginTemplate(): void {
  const templateCode = `import * as THREE from 'three'
import type { SceneLayerContext, SceneLayerPlugin } from '@/sdk/types'
import { pluginRegistry } from '@/sdk/registry'
import { rosToThreePos } from '@/renderer/coords'

// 1. Register a custom 3D SceneLayerPlugin (hot-mounted by StudioSceneEngine)
export function registerCustomSceneLayer(): void {
  const group = new THREE.Group()
  const geo = new THREE.BoxGeometry(4, 2, 4)
  const edges = new THREE.EdgesGeometry(geo)
  const mat = new THREE.LineBasicMaterial({ color: '#c9a75f' })
  const wire = new THREE.LineSegments(edges, mat)
  rosToThreePos(4, 0, 1, wire.position)
  group.add(wire)

  let ctxRef: SceneLayerContext | null = null
  let visible = true

  const layer: SceneLayerPlugin = {
    id: 'custom-user-layer',
    name: '自定义 3D 图层插件',
    entityPath: '/diy/custom_layer',
    description: '用户自定义 3D 场景图层模板',
    defaultVisible: true,
    mount(ctx) {
      ctxRef = ctx
      group.visible = visible
      ctx.scene.add(group)
    },
    setVisible(v) {
      visible = v
      group.visible = v
      ctxRef?.requestRender()
    },
    isVisible: () => visible,
    dispose() {
      ctxRef?.scene.remove(group)
      geo.dispose()
      edges.dispose()
      mat.dispose()
    }
  }

  pluginRegistry.defineSceneLayerPlugin(layer)
}

// 2. Register a custom PanelPlugin (available in DockLayout & CommandPalette)
// import MyPanel from './MyPanel.vue'
// pluginRegistry.definePanelPlugin({
//   id: 'custom-user-panel',
//   title: '自定义扩展面板',
//   defaultTitle: '自定义面板',
//   category: 'Developer',
//   description: '通过 RoboStudio SDK 注册的自定义可视化面板',
//   icon: 'EXT',
//   component: MyPanel
// })
`

  const blob = new Blob([templateCode], { type: 'text/typescript;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = 'robostudio-custom-plugin.ts'
  a.click()
  URL.revokeObjectURL(url)
  void navigator.clipboard?.writeText(templateCode).catch(() => {})
  studioStream.pushDiyAlert('info', 'SDK-Export', '已导出 robostudio-custom-plugin.ts 插件模板')
  setDiyStatus('已导出 .ts 插件模板')
}

async function dispatchVlaPrompt(text?: string): Promise<void> {
  const target = (text ?? promptInput.value).trim()
  if (!target) return
  promptInput.value = target
  promptDispatching.value = true
  promptStatus.value = ''
  try {
    const res = await studioStream.setVlaPrompt(target)
    promptStatus.value = res ? '指令已下发至 VLA 策略引擎' : '已发送指令（等待后端响应）'
    studioStream.pushDiyAlert('info', 'VLA-Prompt', `下发自然语言任务: "${target}"`)
  } finally {
    promptDispatching.value = false
  }
}

// SVG Action-Chunk Horizon Chart computation
const SVG_W = 320
const SVG_H = 104
const PAD_L = 28
const PAD_R = 10
const PAD_T = 10
const PAD_B = 18

const actionChart = computed(() => {
  const steps = vla.value?.action_chunk ?? []
  const plotW = SVG_W - PAD_L - PAD_R
  const plotH = SVG_H - PAD_T - PAD_B
  const midY = PAD_T + plotH * 0.5

  if (steps.length === 0) {
    return {
      hasData: false,
      vxPath: '',
      yawPath: '',
      vxRange: 2.0,
      yawRange: 1.0,
      midY,
      plotW,
      plotH,
      steps: [] as Array<{ step: number; vx: number; yaw_rate: number; gripper: number }>
    }
  }

  let maxAbsVx = 1.5
  let maxAbsYaw = 0.8
  for (const s of steps) {
    maxAbsVx = Math.max(maxAbsVx, Math.abs(s.vx))
    maxAbsYaw = Math.max(maxAbsYaw, Math.abs(s.yaw_rate))
  }

  const vxPts: string[] = []
  const yawPts: string[] = []
  const denom = Math.max(1, steps.length - 1)

  for (let i = 0; i < steps.length; i += 1) {
    const s = steps[i]
    const x = PAD_L + (i / denom) * plotW
    const yVx = midY - (s.vx / maxAbsVx) * (plotH * 0.44)
    const yYaw = midY - (s.yaw_rate / maxAbsYaw) * (plotH * 0.44)
    vxPts.push(`${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${yVx.toFixed(1)}`)
    yawPts.push(`${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${yYaw.toFixed(1)}`)
  }

  return {
    hasData: true,
    vxPath: vxPts.join(' '),
    yawPath: yawPts.join(' '),
    vxRange: maxAbsVx,
    yawRange: maxAbsYaw,
    midY,
    plotW,
    plotH,
    steps
  }
})

const latestActionStep = computed(() => {
  const steps = vla.value?.action_chunk
  return steps && steps.length > 0 ? steps[0] : null
})

const avgGripper = computed(() => {
  const steps = vla.value?.action_chunk
  if (!steps || steps.length === 0) return 0
  const sum = steps.reduce((acc, s) => acc + s.gripper, 0)
  return sum / steps.length
})

const recentAlerts = computed(() => [...studioStream.diyAlerts.value].reverse())

onMounted(() => {
  void refreshPersistedPlugins(true)
})

onBeforeUnmount(() => {
  unsubScan?.()
  unsubTelemetry?.()
  unsubPoseGraph?.()
  for (const stop of persistedCleanups.values()) {
    stop()
  }
  persistedCleanups.clear()
  if (statusTimer !== null) window.clearTimeout(statusTimer)
})
</script>

<template>
  <div class="diy-panel">
    <!-- Top 2-Tab Bar -->
    <div class="diy-tabs" role="tablist">
      <button
        type="button"
        role="tab"
        class="diy-tab"
        :class="{ 'is-active': activeTab === 'diy' }"
        :aria-selected="activeTab === 'diy'"
        @click="activeTab = 'diy'"
      >
        DIY 热加载工坊
      </button>
      <button
        type="button"
        role="tab"
        class="diy-tab"
        :class="{ 'is-active': activeTab === 'vla' }"
        :aria-selected="activeTab === 'vla'"
        @click="activeTab = 'vla'"
      >
        VLA / VLM 具身台
        <span v-if="vla && vla.bboxes_3d.length > 0" class="tab-count rs-mono">
          {{ vla.bboxes_3d.length }}
        </span>
      </button>
    </div>

    <!-- TAB 1: DIY Hot-Reload Workbench -->
    <div v-if="activeTab === 'diy'" class="diy-body">
      <!-- 1-Click Starter Templates Library -->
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
            <button
              type="submit"
              class="rs-btn btn-compact"
              :disabled="controlBusy"
            >
              下发目标点
            </button>
          </form>
          <span
            v-if="controlFeedback"
            class="widget-status"
            :class="{ 'is-error': controlError }"
          >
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
            <button
              type="button"
              class="rs-btn btn-compact"
              @click="copyPythonSdkSnippet"
            >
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
          <span
            v-if="sdkFeedback"
            class="widget-status"
            :class="{ 'is-error': sdkError }"
          >
            {{ sdkFeedback }}
          </span>
        </div>
      </section>

      <div class="tpl-bar">
        <button
          v-for="tpl in TEMPLATES"
          :key="tpl.id"
          type="button"
          class="tpl-btn"
          :class="{
            'is-selected': selectedTemplateId === tpl.id && !editingPluginId,
            'is-running': activeScripts[tpl.id]
          }"
          @click="selectTemplate(tpl.id)"
        >
          <span class="tpl-dot" :class="{ 'is-on': activeScripts[tpl.id] }" />
          <span>{{ tpl.name }}</span>
        </button>
      </div>

      <div class="tpl-hint-row">
        <span class="rs-badge rs-badge--blue">{{ currentTemplate.badge }}</span>
        <span class="tpl-hint">{{ currentTemplate.hint }}</span>
      </div>

      <!-- Plugin Name & Import/Export Row -->
      <div class="plugin-meta-row">
        <input
          v-model="pluginNameInput"
          type="text"
          class="rs-input plugin-name-input"
          placeholder="自定义插件名称（保存至 ~/.robostudio/plugins/）"
        />
        <input
          ref="pluginImportInputRef"
          type="file"
          class="hidden-file-input"
          accept=".json,.robo-plugin.json,application/json"
          @change="handleImportRoboPluginChange"
        />
        <button
          type="button"
          class="rs-btn btn-compact"
          title="导入 .robo-plugin.json 插件包"
          @click="triggerImportRoboPlugin"
        >
          导入 .robo-plugin.json
        </button>
        <button
          type="button"
          class="rs-btn btn-compact"
          title="导出当前插件为 .robo-plugin.json"
          @click="exportRoboPluginJson"
        >
          导出 .robo-plugin.json
        </button>
      </div>

      <textarea
        v-model="currentCode"
        class="diy-editor rs-mono"
        spellcheck="false"
        aria-label="DIY 插件脚本与配置编辑器"
      />

      <div class="diy-actions">
        <button type="button" class="rs-btn rs-btn--primary" @click="runCurrentTemplate">
          {{ currentTemplate.runLabel }}
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--ok"
          :disabled="savingPlugin"
          @click="saveCurrentAsPersistedPlugin"
        >
          {{ savingPlugin ? '保存中...' : '持久化保存' }}
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--danger"
          :disabled="!activeScripts[selectedTemplateId]"
          @click="stopTemplate(selectedTemplateId)"
        >
          停止
        </button>
        <button type="button" class="rs-btn" @click="exportTsPluginTemplate">
          导出 .ts 模板
        </button>
        <span v-if="diyStatus" class="diy-status">{{ diyStatus }}</span>
      </div>

      <!-- Persistent DIY Plugin Store List -->
      <div class="persisted-store">
        <div class="console-head">
          <span class="rs-section-label">已持久化插件 (~/.robostudio/plugins/)</span>
          <div class="console-tools">
            <span class="rs-mono console-count">{{ savedPlugins.length }} 个</span>
            <button
              type="button"
              class="rs-btn rs-btn--ghost console-clear"
              :disabled="loadingSavedPlugins"
              @click="refreshPersistedPlugins(false)"
            >
              {{ loadingSavedPlugins ? '刷新中' : '刷新' }}
            </button>
          </div>
        </div>
        <div v-if="savedPlugins.length === 0" class="store-empty">
          暂无已保存插件，点击「持久化保存」后重启或刷新页面将自动恢复运行。
        </div>
        <div v-else class="store-list">
          <div
            v-for="plugin in savedPlugins"
            :key="plugin.id"
            class="store-item"
            :class="{ 'is-editing': editingPluginId === plugin.id }"
          >
            <button
              type="button"
              class="store-item-main"
              :title="`点击载入编辑 (${plugin.id})`"
              @click="loadPluginIntoEditor(plugin)"
            >
              <span
                class="tpl-dot"
                :class="{ 'is-on': plugin.enabled && runningPersistedIds[plugin.id] }"
              />
              <span class="store-name">{{ plugin.name }}</span>
              <span class="rs-badge">{{ kindBadgeLabel(plugin.kind) }}</span>
            </button>
            <div class="store-item-actions">
              <button
                type="button"
                class="rs-btn btn-xs"
                :class="plugin.enabled ? 'rs-btn--ok' : ''"
                @click="togglePersistedPlugin(plugin)"
              >
                {{ plugin.enabled ? '已启用' : '已停用' }}
              </button>
              <button
                type="button"
                class="rs-btn rs-btn--danger btn-xs"
                title="永久删除此持久化插件"
                @click="deletePersistedPlugin(plugin)"
              >
                删除
              </button>
            </div>
          </div>
        </div>
      </div>

      <!-- Compact Live DIY Console -->
      <div class="diy-console">
        <div class="console-head">
          <span class="rs-section-label">DIY 实时输出控制台</span>
          <div class="console-tools">
            <span class="rs-mono console-count">{{ studioStream.diyAlerts.value.length }} 条</span>
            <button
              type="button"
              class="rs-btn rs-btn--ghost console-clear"
              @click="studioStream.clearDiyAlerts()"
            >
              清空
            </button>
          </div>
        </div>
        <div class="console-log rs-mono">
          <div v-if="recentAlerts.length === 0" class="console-empty">
            选择模板后点击「{{ currentTemplate.runLabel }}」，实时输出将显示在此处。
          </div>
          <div
            v-for="(item, idx) in recentAlerts"
            :key="`${item.ts}-${idx}`"
            class="log-line"
            :class="`is-${item.level}`"
          >
            <span class="log-ts">{{ item.ts }}</span>
            <span class="log-src">[{{ item.source }}]</span>
            <span class="log-msg">{{ item.msg }}</span>
          </div>
        </div>
      </div>
    </div>

    <!-- TAB 2: VLA / VLM Embodied Console -->
    <div v-else class="vla-body">
      <!-- Natural Language Prompt Control -->
      <section class="vla-section">
        <div class="section-head">
          <span class="rs-section-label">自然语言任务指令 (VLA Prompt)</span>
          <span v-if="promptStatus" class="vla-feedback">{{ promptStatus }}</span>
        </div>

        <form class="prompt-form" @submit.prevent="dispatchVlaPrompt()">
          <input
            v-model="promptInput"
            type="text"
            class="rs-input prompt-input"
            placeholder="输入自然语言导航或操作目标..."
          />
          <button
            type="submit"
            class="rs-btn rs-btn--primary"
            :disabled="promptDispatching"
          >
            {{ promptDispatching ? '下发中...' : '下发指令' }}
          </button>
        </form>

        <div class="preset-prompts">
          <button
            v-for="p in VLA_PRESET_PROMPTS"
            :key="p"
            type="button"
            class="preset-chip"
            :class="{ 'is-active': latestPromptFromStream === p }"
            @click="dispatchVlaPrompt(p)"
          >
            {{ p }}
          </button>
        </div>

        <!-- Inference Latency & Policy Badges -->
        <div class="vla-metrics-row">
          <span class="rs-badge rs-badge--blue">
            Policy: {{ vla?.policy_name ?? '等待 0x07 流' }}
          </span>
          <span class="rs-badge rs-badge--ok">
            VLM {{ (vla?.vlm_latency_ms ?? 0).toFixed(1) }} ms
          </span>
          <span class="rs-badge rs-badge--warn">
            VLA {{ (vla?.vla_latency_ms ?? 0).toFixed(1) }} ms
          </span>
          <span class="rs-badge">
            Horizon {{ vla?.action_chunk.length ?? 0 }} 步
          </span>
        </div>
      </section>

      <!-- 16-Step VLA Action-Chunk Horizon SVG Plot -->
      <section class="vla-section">
        <div class="section-head">
          <span class="rs-section-label">16 步动作块未来视界 (Action Chunk)</span>
          <div class="chart-legend rs-mono">
            <span class="leg-vx">
              vx {{ latestActionStep ? latestActionStep.vx.toFixed(2) : '0.00' }} m/s
            </span>
            <span class="leg-yaw">
              ω {{ latestActionStep ? latestActionStep.yaw_rate.toFixed(2) : '0.00' }} rad/s
            </span>
          </div>
        </div>

        <div class="chart-box">
          <svg :viewBox="`0 0 ${SVG_W} ${SVG_H}`" class="action-svg" preserveAspectRatio="none">
            <!-- Gridlines -->
            <line
              :x1="PAD_L"
              :y1="PAD_T"
              :x2="SVG_W - PAD_R"
              :y2="PAD_T"
              class="svg-grid"
            />
            <line
              :x1="PAD_L"
              :y1="actionChart.midY"
              :x2="SVG_W - PAD_R"
              :y2="actionChart.midY"
              class="svg-zero"
            />
            <line
              :x1="PAD_L"
              :y1="SVG_H - PAD_B"
              :x2="SVG_W - PAD_R"
              :y2="SVG_H - PAD_B"
              class="svg-grid"
            />

            <!-- Axis Labels -->
            <text x="2" :y="PAD_T + 7" class="svg-label">+{{ actionChart.vxRange.toFixed(1) }}</text>
            <text x="2" :y="actionChart.midY + 3" class="svg-label">0.0</text>
            <text x="2" :y="SVG_H - PAD_B" class="svg-label">-{{ actionChart.vxRange.toFixed(1) }}</text>
            <text :x="PAD_L" :y="SVG_H - 4" class="svg-label">t+1</text>
            <text :x="SVG_W - PAD_R - 24" :y="SVG_H - 4" class="svg-label">
              t+{{ Math.max(16, actionChart.steps.length) }}
            </text>

            <!-- Curves -->
            <path v-if="actionChart.hasData" :d="actionChart.vxPath" class="svg-curve-vx" />
            <path v-if="actionChart.hasData" :d="actionChart.yawPath" class="svg-curve-yaw" />
          </svg>
        </div>

        <!-- Gripper Openness Strip -->
        <div class="gripper-row">
          <span class="gripper-label">夹爪开合度</span>
          <div class="gripper-bar-track">
            <div
              class="gripper-bar-fill"
              :style="{ width: `${Math.round(Math.max(0, Math.min(1, avgGripper)) * 100)}%` }"
            />
          </div>
          <span class="rs-mono gripper-val">{{ Math.round(avgGripper * 100) }}%</span>
        </div>
      </section>

      <!-- VLM 3D Grounding Table -->
      <section class="vla-section vla-table-sec">
        <div class="section-head">
          <span class="rs-section-label">VLM 3D 语义目标定位表</span>
          <span class="rs-badge">{{ vla?.bboxes_3d.length ?? 0 }} 个目标</span>
        </div>

        <div v-if="!vla || vla.bboxes_3d.length === 0" class="table-empty">
          等待后端 RSB1 0x07 语义帧（当前 0 个 3D 目标）。
        </div>
        <div v-else class="grounding-table-wrap">
          <table class="grounding-table rs-mono">
            <thead>
              <tr>
                <th>类别</th>
                <th>置信度</th>
                <th>3D 中心 (x, y, z) m</th>
                <th>航向</th>
              </tr>
            </thead>
            <tbody>
              <tr v-for="box in vla.bboxes_3d" :key="box.id">
                <td class="td-label">{{ box.label }}</td>
                <td class="td-conf">{{ Math.round(box.confidence * 100) }}%</td>
                <td>
                  ({{ box.center[0].toFixed(1) }}, {{ box.center[1].toFixed(1) }},
                  {{ box.center[2].toFixed(1) }})
                </td>
                <td>{{ ((box.yaw_rad * 180) / Math.PI).toFixed(0) }}°</td>
              </tr>
            </tbody>
          </table>
        </div>
      </section>
    </div>
  </div>
</template>

<style scoped lang="scss">
.diy-panel {
  width: 100%;
  height: 100%;
  min-height: 0;
  display: flex;
  flex-direction: column;
  background: var(--panel);
  overflow: hidden;
}

.diy-tabs {
  display: flex;
  align-items: center;
  gap: 2px;
  padding: 5px 8px 0;
  border-bottom: 1px solid var(--line);
  background: var(--bg);
  flex-shrink: 0;
}

.diy-tab {
  height: 28px;
  padding: 0 10px;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  border: 1px solid transparent;
  border-bottom: none;
  border-radius: var(--radius-xs) var(--radius-xs) 0 0;
  background: transparent;
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 11px;
  font-weight: 500;
  white-space: nowrap;

  &:hover {
    color: var(--text);
    background: var(--surface-hover);
  }

  &.is-active {
    background: var(--panel);
    border-color: var(--line);
    color: var(--text);
    margin-bottom: -1px;
    padding-bottom: 1px;
  }
}

.tab-count {
  padding: 0 5px;
  height: 15px;
  line-height: 15px;
  border-radius: var(--radius-xs);
  background: var(--panel-soft);
  border: 1px solid var(--line-strong);
  color: var(--signal-blue);
  font-size: 10px;
}

.diy-body,
.vla-body {
  flex: 1;
  min-height: 0;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  overflow-y: auto;
}

.tpl-bar {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}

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

  &:hover {
    border-color: var(--line-strong);
    color: var(--text);
  }

  &.is-active {
    border-color: var(--signal-blue);
    background: var(--surface-active);
    color: var(--text);
  }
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

.ctl-btn-row {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}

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

  &.is-error {
    color: var(--signal-danger);
  }
}

.tpl-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 24px;
  padding: 0 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--bg);
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 11px;

  &:hover {
    border-color: var(--line-strong);
    color: var(--text);
  }

  &.is-selected {
    background: var(--panel-soft);
    border-color: var(--signal-blue);
    color: var(--text);
  }
}

.tpl-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--line-strong);

  &.is-on {
    background: var(--signal-ok);
  }
}

.tpl-hint-row {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}

.tpl-hint {
  font-size: 11px;
  color: var(--text-soft);
  line-height: 1.35;
}

.plugin-meta-row {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
}

.plugin-name-input {
  flex: 1 1 130px;
  min-width: 110px;
  height: 24px;
}

.hidden-file-input {
  display: none;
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

.persisted-store {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.store-empty {
  font-size: 10px;
  color: var(--text-faint);
}

.store-list {
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 116px;
  overflow-y: auto;
}

.store-item {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 4px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);

  &.is-editing {
    border-color: var(--signal-blue);
    background: var(--surface-active);
  }
}

.store-item-main {
  flex: 1;
  min-width: 0;
  padding: 0;
  border: none;
  background: transparent;
  display: inline-flex;
  align-items: center;
  gap: 5px;
  text-align: left;
  color: var(--text);
}

.store-name {
  font-size: 11px;
  font-weight: 500;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.store-item-actions {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  flex-shrink: 0;
}

.diy-editor {
  width: 100%;
  min-height: 120px;
  flex: 1 1 130px;
  padding: 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line-strong);
  background: var(--bg);
  color: var(--text);
  font-size: 11px;
  line-height: 1.45;
  resize: vertical;
  tab-size: 2;
}

.diy-actions {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
}

.diy-status,
.vla-feedback {
  font-size: 11px;
  color: var(--signal-ok);
}

.diy-console {
  display: flex;
  flex-direction: column;
  gap: 4px;
  min-height: 92px;
  max-height: 150px;
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.console-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.console-tools {
  display: flex;
  align-items: center;
  gap: 6px;
}

.console-count {
  font-size: 10px;
  color: var(--text-faint);
}

.console-clear {
  height: 20px;
  padding: 0 6px;
  font-size: 10px;
}

.console-log {
  flex: 1;
  min-height: 0;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 10px;
}

.console-empty {
  color: var(--text-faint);
  font-family: var(--sans);
  font-size: 11px;
  padding: 6px 0;
}

.log-line {
  display: flex;
  align-items: baseline;
  gap: 5px;
  line-height: 1.35;
  color: var(--text-soft);

  &.is-warn .log-msg {
    color: var(--signal-warn);
  }

  &.is-error .log-msg {
    color: var(--signal-danger);
  }
}

.log-ts {
  color: var(--text-faint);
  flex-shrink: 0;
}

.log-src {
  color: var(--signal-blue);
  flex-shrink: 0;
}

.log-msg {
  word-break: break-word;
}

// VLA / VLM Tab
.vla-section {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.prompt-form {
  display: flex;
  align-items: center;
  gap: 6px;
}

.prompt-input {
  flex: 1;
  min-width: 0;
}

.preset-prompts {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}

.preset-chip {
  padding: 3px 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 10px;
  text-align: left;

  &:hover {
    border-color: var(--line-strong);
    color: var(--text);
  }

  &.is-active {
    border-color: var(--signal-blue);
    background: var(--surface-active);
    color: var(--text);
  }
}

.vla-metrics-row {
  display: flex;
  flex-wrap: wrap;
  gap: 5px;
}

.chart-legend {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 10px;
}

.leg-vx {
  color: var(--signal-blue);
}

.leg-yaw {
  color: var(--signal-warn);
}

.chart-box {
  width: 100%;
  height: 104px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  overflow: hidden;
}

.action-svg {
  width: 100%;
  height: 100%;
  display: block;
}

.svg-grid {
  stroke: var(--line);
  stroke-width: 1;
}

.svg-zero {
  stroke: var(--line-strong);
  stroke-width: 1;
  stroke-dasharray: 3 3;
}

.svg-label {
  fill: var(--text-faint);
  font-family: var(--mono);
  font-size: 8px;
}

.svg-curve-vx {
  fill: none;
  stroke: var(--signal-blue);
  stroke-width: 1.8;
  stroke-linejoin: round;
}

.svg-curve-yaw {
  fill: none;
  stroke: var(--signal-warn);
  stroke-width: 1.6;
  stroke-linejoin: round;
}

.gripper-row {
  display: flex;
  align-items: center;
  gap: 8px;
}

.gripper-label {
  font-size: 10px;
  color: var(--text-soft);
  white-space: nowrap;
}

.gripper-bar-track {
  flex: 1;
  height: 6px;
  border-radius: 3px;
  background: var(--panel-soft);
  border: 1px solid var(--line);
  overflow: hidden;
}

.gripper-bar-fill {
  height: 100%;
  background: var(--signal-ok);
  transition: width 0.16s ease;
}

.gripper-val {
  font-size: 10px;
  color: var(--text);
  min-width: 30px;
  text-align: right;
}

.table-empty {
  font-size: 11px;
  color: var(--text-faint);
  padding: 6px 2px;
}

.grounding-table-wrap {
  overflow-x: auto;
}

.grounding-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 10px;

  th,
  td {
    padding: 4px 6px;
    border-bottom: 1px solid var(--line);
    text-align: left;
    white-space: nowrap;
  }

  th {
    color: var(--text-faint);
    font-weight: 500;
  }

  td {
    color: var(--text-soft);
  }
}

.td-label {
  color: var(--text);
  font-family: var(--sans);
  font-weight: 500;
}

.td-conf {
  color: var(--signal-ok);
}
</style>
