<script setup lang="ts">
import { computed, onBeforeUnmount, ref, watch } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { IkSolution, UrdfPresetId } from '../sdk/types'

interface JointDef {
  name: string
  label: string
  min: number
  max: number
  maxEffortNm: number
}

const SO101_JOINTS: ReadonlyArray<JointDef> = [
  { name: 'shoulder_pan', label: '肩部偏航', min: -2.2, max: 2.2, maxEffortNm: 6.0 },
  { name: 'shoulder_lift', label: '肩部俯仰', min: -1.8, max: 1.8, maxEffortNm: 8.0 },
  { name: 'elbow_flex', label: '肘部弯曲', min: -2.2, max: 2.2, maxEffortNm: 6.0 },
  { name: 'wrist_flex', label: '腕部俯仰', min: -1.8, max: 1.8, maxEffortNm: 4.0 },
  { name: 'wrist_roll', label: '腕部滚转', min: -3.14, max: 3.14, maxEffortNm: 3.0 },
  { name: 'gripper', label: '末端夹爪', min: 0.0, max: 1.2, maxEffortNm: 2.5 }
]

const ZERO_POSE: Record<string, number> = {
  shoulder_pan: 0,
  shoulder_lift: 0,
  elbow_flex: 0,
  wrist_flex: 0,
  wrist_roll: 0,
  gripper: 0
}

const GRASP_DEMO_POSE: Record<string, number> = {
  shoulder_pan: 0.35,
  shoulder_lift: -0.62,
  elbow_flex: 1.15,
  wrist_flex: -0.53,
  wrist_roll: 0.2,
  gripper: 0.78
}

const urdfFileInputRef = ref<HTMLInputElement | null>(null)
const meshFileInputRef = ref<HTMLInputElement | null>(null)
const isDraggingUrdf = ref(false)
const uploadingMesh = ref(false)
const uploadedMeshUris = ref<Array<{ filename: string; packageUri: string; sizeBytes: number }>>([])
const customUrdfInfo = ref<{ filename: string; robotName: string; links: number; joints: number } | null>(null)
const statusMsg = ref('')
const statusError = ref(false)

const PRESET_OPTIONS: ReadonlyArray<{ id: Exclude<UrdfPresetId, 'custom'>; label: string; title: string }> = [
  { id: 'so101_mesh', label: 'SO-101 STL', title: 'SO-101 Pro (STL 网格 CAD 模型)' },
  { id: 'simplecar_mesh', label: 'SimpleCar STL', title: 'SimpleCar CAD (STL 网格模型)' },
  { id: 'so101_arm', label: 'SO-101 基础', title: 'SO-101 6-DoF 几何体模型' },
  { id: 'simplecar_mobile', label: 'SimpleCar 基础', title: 'SimpleCar 移动平台几何体模型' }
]

const sliderPositions = ref<Record<string, number>>({ ...ZERO_POSE })
const draggingJoint = ref<string | null>(null)
let lastUserEditMs = 0
let throttleTimer: number | null = null
let statusTimer: number | null = null

// 6-DoF MoveIt-style Live IK state
const ikTargetX = ref<number>(0.24)
const ikTargetY = ref<number>(0.0)
const ikTargetZ = ref<number>(0.32)
const ikTargetUserEdited = ref(false)
const solvingIk = ref(false)
const latestIkSolution = computed<IkSolution | null>(() => studioStream.latestIkSolution.value)

const activePreset = computed(() => studioStream.activeUrdfPreset.value)
const jointStates = computed(() => studioStream.latestJointStates.value)

function showStatus(msg: string, isErr = false): void {
  statusMsg.value = msg
  statusError.value = isErr
  if (statusTimer !== null) window.clearTimeout(statusTimer)
  statusTimer = window.setTimeout(() => {
    statusMsg.value = ''
    statusTimer = null
  }, 2600)
}

function selectPreset(preset: Exclude<UrdfPresetId, 'custom'>): void {
  studioStream.activeUrdfPreset.value = preset
  studioStream.activeUrdfXml.value = null
  const found = PRESET_OPTIONS.find((p) => p.id === preset)
  showStatus(`已切换 URDF 模型：${found?.title ?? preset}`)
}

function triggerUrdfPicker(): void {
  urdfFileInputRef.value?.click()
}

function triggerMeshPicker(): void {
  meshFileInputRef.value?.click()
}

async function handleMeshFiles(files: FileList | null): Promise<void> {
  if (!files || files.length === 0) return
  uploadingMesh.value = true
  try {
    let okCount = 0
    for (const file of Array.from(files)) {
      const safeName = file.name.replace(/[^a-zA-Z0-9._-]/g, '_')
      const res = await studioStream.uploadUrdfAsset(file, `custom/meshes/${safeName}`)
      if (res.ok && res.packageUri) {
        okCount += 1
        const existingIdx = uploadedMeshUris.value.findIndex((u) => u.packageUri === res.packageUri)
        const entry = {
          filename: safeName,
          packageUri: res.packageUri,
          sizeBytes: res.sizeBytes ?? file.size
        }
        if (existingIdx >= 0) {
          const next = [...uploadedMeshUris.value]
          next[existingIdx] = entry
          uploadedMeshUris.value = next
        } else {
          uploadedMeshUris.value = [entry, ...uploadedMeshUris.value].slice(0, 12)
        }
      } else {
        showStatus(res.error ?? `上传 ${file.name} 失败`, true)
      }
    }
    if (okCount > 0) {
      showStatus(`已上传 ${okCount} 个 3D 网格资产至 package://custom/meshes/`)
    }
  } finally {
    uploadingMesh.value = false
  }
}

function onMeshFileChange(evt: Event): void {
  const input = evt.target as HTMLInputElement
  void handleMeshFiles(input.files)
  input.value = ''
}

async function copyPackageUri(uri: string): Promise<void> {
  try {
    await navigator.clipboard.writeText(uri)
    showStatus(`已复制 ${uri}`)
  } catch {
    showStatus(`URI: ${uri}`)
  }
}

function formatMeshBytes(bytes: number): string {
  if (bytes >= 1024 * 1024) return `${(bytes / (1024 * 1024)).toFixed(2)} MB`
  if (bytes >= 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${bytes} B`
}

async function loadUrdfFile(file: File | undefined): Promise<void> {
  if (!file) return
  try {
    const xmlText = await file.text()
    if (!xmlText.trim().includes('<robot')) {
      showStatus('无效的 URDF 文件：缺少 <robot> 根节点', true)
      return
    }
    const parser = new DOMParser()
    const doc = parser.parseFromString(xmlText, 'application/xml')
    const parseErr = doc.querySelector('parsererror')
    if (parseErr) {
      showStatus('URDF XML 解析错误，请检查语法', true)
      return
    }
    const robotEl = doc.querySelector('robot')
    const robotName = robotEl?.getAttribute('name') || file.name.replace(/\.urdf$/i, '')
    const links = doc.querySelectorAll('link').length
    const joints = doc.querySelectorAll('joint').length

    studioStream.activeUrdfXml.value = xmlText
    studioStream.activeUrdfPreset.value = 'custom'
    customUrdfInfo.value = {
      filename: file.name,
      robotName,
      links,
      joints
    }
    showStatus(`已加载自定义 URDF：${robotName} (${links} links / ${joints} joints)`)
  } catch (err) {
    showStatus(`读取失败: ${err instanceof Error ? err.message : String(err)}`, true)
  }
}

function onUrdfFileChange(evt: Event): void {
  const input = evt.target as HTMLInputElement
  const file = input.files?.[0]
  void loadUrdfFile(file)
  input.value = ''
}

function onUrdfDrop(evt: DragEvent): void {
  isDraggingUrdf.value = false
  const file = evt.dataTransfer?.files?.[0]
  void loadUrdfFile(file)
}

// Keep sliders synchronized with incoming 0x09 telemetry when user isn't actively dragging
watch(
  jointStates,
  (payload) => {
    if (!payload) return
    if (draggingJoint.value !== null || performance.now() - lastUserEditMs < 450) {
      return
    }
    const next: Record<string, number> = { ...sliderPositions.value }
    for (let i = 0; i < payload.names.length; i += 1) {
      const name = payload.names[i]
      const pos = payload.positions[i]
      if (name in next && typeof pos === 'number' && Number.isFinite(pos)) {
        next[name] = pos
      }
    }
    sliderPositions.value = next
    if (
      !ikTargetUserEdited.value &&
      Array.isArray(payload.ee_target) &&
      payload.ee_target.length >= 3 &&
      payload.ee_target.every((n) => Number.isFinite(n))
    ) {
      ikTargetX.value = Number(payload.ee_target[0].toFixed(3))
      ikTargetY.value = Number(payload.ee_target[1].toFixed(3))
      ikTargetZ.value = Number(payload.ee_target[2].toFixed(3))
    }
  },
  { immediate: true }
)

watch(latestIkSolution, (sol) => {
  if (!sol || !sol.ok) return
  if (!ikTargetUserEdited.value) {
    ikTargetX.value = Number(sol.target_ee[0].toFixed(3))
    ikTargetY.value = Number(sol.target_ee[1].toFixed(3))
    ikTargetZ.value = Number(sol.target_ee[2].toFixed(3))
  }
})

async function solveAndExecuteIk(): Promise<void> {
  if (solvingIk.value) return
  const tx = Number(ikTargetX.value)
  const ty = Number(ikTargetY.value)
  const tz = Number(ikTargetZ.value)
  if (!Number.isFinite(tx) || !Number.isFinite(ty) || !Number.isFinite(tz)) {
    showStatus('请输入有效的三维末端目标坐标 (m)', true)
    return
  }

  solvingIk.value = true
  try {
    const seedJoints = SO101_JOINTS.map((j) => sliderPositions.value[j.name] ?? 0)
    const res = await studioStream.solveRobotIk([tx, ty, tz], seedJoints)
    if (!res.ok) {
      showStatus(res.error ?? 'IK 求解失败（请检查后端 /api/robot/ik）', true)
      return
    }
    ikTargetUserEdited.value = false
    if (res.joints.length > 0) {
      lastUserEditMs = performance.now()
      const next: Record<string, number> = { ...sliderPositions.value }
      const count = Math.min(res.joints.length, Math.max(res.names.length, SO101_JOINTS.length))
      for (let i = 0; i < count; i += 1) {
        const name = res.names[i] ?? SO101_JOINTS[i]?.name
        if (name && name in next && Number.isFinite(res.joints[i])) {
          next[name] = res.joints[i]
        }
      }
      sliderPositions.value = next
    }
    const badgeText = res.converged ? '收敛 ✓' : '边界夹紧'
    showStatus(
      `IK ${badgeText} · 误差 ${res.pos_error_mm.toFixed(2)}mm (${res.iterations} iter)`
    )
  } finally {
    solvingIk.value = false
  }
}

const liveJointRows = computed(() => {
  const payload = jointStates.value
  const indexByName = new Map<string, number>()
  if (payload) {
    payload.names.forEach((n, idx) => indexByName.set(n, idx))
  }

  return SO101_JOINTS.map((def) => {
    const idx = indexByName.get(def.name)
    const livePos = idx !== undefined ? (payload?.positions[idx] ?? 0) : sliderPositions.value[def.name] ?? 0
    const velocity = idx !== undefined ? (payload?.velocities[idx] ?? 0) : 0
    const effort = idx !== undefined ? (payload?.efforts[idx] ?? 0) : 0
    const effortRatio = Math.min(1, Math.abs(effort) / def.maxEffortNm)
    const effortLevel =
      effortRatio >= 0.75 ? 'is-danger' : effortRatio >= 0.45 ? 'is-warn' : 'is-ok'
    return {
      ...def,
      livePos,
      targetPos: sliderPositions.value[def.name] ?? 0,
      velocity,
      effort,
      effortPercent: Math.round(effortRatio * 100),
      effortLevel
    }
  })
})

function dispatchJointsNow(): void {
  const robotId =
    activePreset.value === 'custom' && customUrdfInfo.value
      ? customUrdfInfo.value.robotName
      : activePreset.value
  void studioStream.setRobotJoints({
    robot_id: robotId,
    positions: { ...sliderPositions.value }
  })
}

function scheduleDispatchJoints(): void {
  if (throttleTimer !== null) return
  throttleTimer = window.setTimeout(() => {
    throttleTimer = null
    dispatchJointsNow()
  }, 55)
}

function onSliderInput(jointName: string, evt: Event): void {
  const val = Number((evt.target as HTMLInputElement).value)
  if (!Number.isFinite(val)) return
  draggingJoint.value = jointName
  lastUserEditMs = performance.now()
  sliderPositions.value = {
    ...sliderPositions.value,
    [jointName]: val
  }
  scheduleDispatchJoints()
}

function onSliderCommit(): void {
  draggingJoint.value = null
  lastUserEditMs = performance.now()
  if (throttleTimer !== null) {
    window.clearTimeout(throttleTimer)
    throttleTimer = null
  }
  dispatchJointsNow()
}

async function applyNamedPose(poseName: string, pose: Record<string, number>): Promise<void> {
  lastUserEditMs = performance.now()
  sliderPositions.value = { ...pose }
  const ok = await studioStream.setRobotJoints({
    robot_id: activePreset.value === 'custom' && customUrdfInfo.value
      ? customUrdfInfo.value.robotName
      : activePreset.value,
    positions: { ...pose }
  })
  showStatus(ok ? `已执行「${poseName}」` : `已下发「${poseName}」（等待后端响应）`)
}

function radToDeg(rad: number): string {
  return `${((rad * 180) / Math.PI).toFixed(1)}°`
}

onBeforeUnmount(() => {
  if (throttleTimer !== null) window.clearTimeout(throttleTimer)
  if (statusTimer !== null) window.clearTimeout(statusTimer)
})
</script>

<template>
  <div class="urdf-panel">
    <!-- Model Selector & Custom URDF Upload -->
    <section class="urdf-section">
      <div class="section-head">
        <span class="rs-section-label">URDF 运动学模型</span>
        <span v-if="statusMsg" class="urdf-status" :class="{ 'is-error': statusError }">
          {{ statusMsg }}
        </span>
      </div>

      <div class="preset-row">
        <button
          v-for="opt in PRESET_OPTIONS"
          :key="opt.id"
          type="button"
          class="preset-btn"
          :class="{ 'is-active': activePreset === opt.id }"
          :title="opt.title"
          @click="selectPreset(opt.id)"
        >
          {{ opt.label }}
        </button>
        <span v-if="activePreset === 'custom'" class="rs-badge rs-badge--ok">
          CUSTOM URDF
        </span>
      </div>

      <div class="mesh-upload-bar">
        <input
          ref="meshFileInputRef"
          type="file"
          class="hidden-input"
          accept=".stl,.glb,.gltf,.obj,.dae"
          multiple
          @change="onMeshFileChange"
        />
        <button
          type="button"
          class="rs-btn rs-btn--primary mesh-upload-btn"
          :disabled="uploadingMesh"
          @click="triggerMeshPicker"
        >
          {{ uploadingMesh ? '上传网格中...' : '上传网格 (.stl/.glb/.obj/.dae)' }}
        </button>
        <span class="rs-mono mesh-upload-hint">package://custom/meshes/</span>
      </div>

      <div v-if="uploadedMeshUris.length > 0" class="uploaded-mesh-list">
        <div
          v-for="item in uploadedMeshUris"
          :key="item.packageUri"
          class="uploaded-mesh-row rs-mono"
        >
          <span class="mesh-uri" :title="item.packageUri">{{ item.packageUri }}</span>
          <span class="mesh-size">{{ formatMeshBytes(item.sizeBytes) }}</span>
          <button
            type="button"
            class="rs-btn rs-btn--ghost mesh-copy-btn"
            title="复制 package:// URI 到剪贴板"
            @click="copyPackageUri(item.packageUri)"
          >
            复制
          </button>
        </div>
      </div>

      <div
        class="urdf-dropzone"
        :class="{ 'is-dragging': isDraggingUrdf }"
        role="button"
        tabindex="0"
        @click="triggerUrdfPicker"
        @keydown.enter.prevent="triggerUrdfPicker"
        @dragover.prevent="isDraggingUrdf = true"
        @dragleave.prevent="isDraggingUrdf = false"
        @drop.prevent="onUrdfDrop"
      >
        <input
          ref="urdfFileInputRef"
          type="file"
          class="hidden-input"
          accept=".urdf,.xml"
          @change="onUrdfFileChange"
        />
        <span class="drop-label">
          {{
            customUrdfInfo && activePreset === 'custom'
              ? `已挂载: ${customUrdfInfo.filename} (${customUrdfInfo.links}L / ${customUrdfInfo.joints}J)`
              : '拖拽或点击导入自定义 .urdf XML 文件'
          }}
        </span>
        <span class="rs-mono drop-hint">支持任意标准 ROS URDF 运动树</span>
      </div>
    </section>

    <!-- End-Effector & Telemetry Summary -->
    <section class="urdf-section">
      <div class="section-head">
        <span class="rs-section-label">实时关节遥测 (0x09)</span>
        <span class="rs-badge rs-badge--blue">
          {{ jointStates?.robot_id ?? activePreset }}
        </span>
      </div>

      <div class="ee-strip rs-mono">
        <div class="ee-cell">
          <span class="ee-key">EE 目标 (m)</span>
          <span class="ee-val">
            {{
              jointStates
                ? `(${jointStates.ee_target[0].toFixed(3)}, ${jointStates.ee_target[1].toFixed(3)}, ${jointStates.ee_target[2].toFixed(3)})`
                : '(0.000, 0.000, 0.000)'
            }}
          </span>
        </div>
        <div v-if="jointStates?.nav_goal" class="ee-cell">
          <span class="ee-key">Nav Goal</span>
          <span class="ee-val">
            x={{ jointStates.nav_goal.x.toFixed(2) }} y={{ jointStates.nav_goal.y.toFixed(2) }}
          </span>
        </div>
      </div>

      <!-- Pose Presets -->
      <div class="pose-actions">
        <button
          type="button"
          class="rs-btn"
          @click="applyNamedPose('归零姿态', ZERO_POSE)"
        >
          归零姿态
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--primary"
          @click="applyNamedPose('抓取演示位', GRASP_DEMO_POSE)"
        >
          抓取演示位
        </button>
      </div>
    </section>

    <!-- 6-DoF Live IK Solver (MoveIt2 Style) -->
    <section class="urdf-section">
      <div class="section-head">
        <span class="rs-section-label">6-DoF 实时 IK 求解 (MoveIt 风格)</span>
        <span
          v-if="latestIkSolution"
          class="rs-badge"
          :class="latestIkSolution.converged ? 'rs-badge--ok' : 'rs-badge--warn'"
        >
          {{ latestIkSolution.converged ? '收敛 ✓' : '边界夹紧' }}
        </span>
      </div>

      <form class="ik-form" @submit.prevent="solveAndExecuteIk">
        <div class="ik-xyz-grid">
          <label class="ik-coord-field">
            <span class="ik-axis ik-axis--x rs-mono">X</span>
            <input
              v-model.number="ikTargetX"
              type="number"
              step="0.01"
              class="rs-input rs-mono ik-coord-input"
              aria-label="IK 目标 X (m)"
              @input="ikTargetUserEdited = true"
            />
          </label>
          <label class="ik-coord-field">
            <span class="ik-axis ik-axis--y rs-mono">Y</span>
            <input
              v-model.number="ikTargetY"
              type="number"
              step="0.01"
              class="rs-input rs-mono ik-coord-input"
              aria-label="IK 目标 Y (m)"
              @input="ikTargetUserEdited = true"
            />
          </label>
          <label class="ik-coord-field">
            <span class="ik-axis ik-axis--z rs-mono">Z</span>
            <input
              v-model.number="ikTargetZ"
              type="number"
              step="0.01"
              class="rs-input rs-mono ik-coord-input"
              aria-label="IK 目标 Z (m)"
              @input="ikTargetUserEdited = true"
            />
          </label>
        </div>

        <button
          type="submit"
          class="rs-btn rs-btn--primary ik-solve-btn"
          :disabled="solvingIk"
        >
          {{ solvingIk ? '求解 IK 中...' : '求解 IK 并执行' }}
        </button>
      </form>

      <div v-if="latestIkSolution" class="ik-metrics rs-mono">
        <span>误差 {{ latestIkSolution.pos_error_mm.toFixed(2) }} mm</span>
        <span>迭代 {{ latestIkSolution.iterations }}</span>
        <span>可操作度 μ={{ latestIkSolution.manipulability.toFixed(4) }}</span>
        <span class="ik-achieved">
          EE ({{ latestIkSolution.achieved_ee[0].toFixed(3) }},
          {{ latestIkSolution.achieved_ee[1].toFixed(3) }},
          {{ latestIkSolution.achieved_ee[2].toFixed(3) }})
        </span>
      </div>
    </section>

    <!-- 6-DoF Interactive Sliders & Effort Heatmaps -->
    <section class="urdf-section joints-section">
      <div class="section-head">
        <span class="rs-section-label">6-DoF 关节伺服控制与力矩热力条</span>
        <span class="rs-mono joints-unit">rad / deg · rad/s · Nm</span>
      </div>

      <div class="joint-list">
        <div v-for="j in liveJointRows" :key="j.name" class="joint-card">
          <div class="joint-top">
            <div class="joint-name-group">
              <span class="joint-cn">{{ j.label }}</span>
              <span class="joint-id rs-mono">{{ j.name }}</span>
            </div>
            <div class="joint-readout rs-mono">
              <span class="val-pos">{{ j.livePos.toFixed(2) }} rad</span>
              <span class="val-deg">({{ radToDeg(j.livePos) }})</span>
              <span class="val-vel">{{ j.velocity.toFixed(2) }} r/s</span>
            </div>
          </div>

          <div class="slider-row">
            <span class="rs-mono lim-label">{{ j.min.toFixed(1) }}</span>
            <input
              type="range"
              class="joint-slider"
              :min="j.min"
              :max="j.max"
              step="0.01"
              :value="j.targetPos"
              :aria-label="`${j.label} (${j.name})`"
              @input="onSliderInput(j.name, $event)"
              @change="onSliderCommit"
              @pointerup="onSliderCommit"
            />
            <span class="rs-mono lim-label">{{ j.max.toFixed(1) }}</span>
          </div>

          <!-- Effort Heatmap Bar (Nm) -->
          <div class="effort-row">
            <span class="effort-label">力矩</span>
            <div class="effort-track">
              <div
                class="effort-fill"
                :class="j.effortLevel"
                :style="{ width: `${j.effortPercent}%` }"
              />
            </div>
            <span class="rs-mono effort-val" :class="j.effortLevel">
              {{ Math.abs(j.effort).toFixed(2) }} Nm
            </span>
          </div>
        </div>
      </div>
    </section>
  </div>
</template>

<style scoped lang="scss">
.urdf-panel {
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

.urdf-section {
  padding: 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  display: flex;
  flex-direction: column;
  gap: 7px;
}

.section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.urdf-status {
  font-size: 10px;
  color: var(--signal-ok);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;

  &.is-error {
    color: var(--signal-danger);
  }
}

.preset-row {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
}

.preset-btn {
  height: 24px;
  padding: 0 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 11px;
  font-weight: 500;
  transition: border-color 0.14s ease, background-color 0.14s ease, color 0.14s ease;

  &:hover {
    color: var(--text);
    background: var(--surface-hover);
  }

  &.is-active {
    border-color: var(--signal-blue);
    background: var(--surface-active);
    color: var(--text);
  }
}

.mesh-upload-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  flex-wrap: wrap;
}

.mesh-upload-btn {
  height: 24px;
  padding: 0 8px;
  font-size: 10.5px;
}

.mesh-upload-hint {
  font-size: 10px;
  color: var(--text-faint);
}

.uploaded-mesh-list {
  display: flex;
  flex-direction: column;
  gap: 3px;
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
}

.uploaded-mesh-row {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 10px;
  min-width: 0;
}

.mesh-uri {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  color: var(--signal-ok);
}

.mesh-size {
  color: var(--text-faint);
  flex-shrink: 0;
}

.mesh-copy-btn {
  height: 18px;
  padding: 0 5px;
  font-size: 10px;
  flex-shrink: 0;
}

.urdf-dropzone {
  padding: 7px 8px;
  border-radius: var(--radius-xs);
  border: 1px dashed var(--line-strong);
  background: var(--panel);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  cursor: pointer;
  transition: border-color 0.14s ease, background-color 0.14s ease;

  &:hover,
  &.is-dragging {
    border-color: var(--signal-blue);
    background: var(--surface-active);
  }
}

.hidden-input {
  display: none;
}

.drop-label {
  font-size: 11px;
  color: var(--text);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.drop-hint {
  font-size: 10px;
  color: var(--text-faint);
  flex-shrink: 0;
}

.ee-strip {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  padding: 5px 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
}

.ee-cell {
  display: inline-flex;
  align-items: center;
  gap: 5px;
}

.ee-key {
  color: var(--text-faint);
}

.ee-val {
  color: var(--text);
}

.pose-actions {
  display: flex;
  align-items: center;
  gap: 6px;
}

.ik-form {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.ik-xyz-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 5px;
}

.ik-coord-field {
  display: flex;
  align-items: center;
  gap: 4px;
  min-width: 0;
}

.ik-axis {
  font-size: 10px;
  font-weight: 600;
  flex-shrink: 0;

  &--x {
    color: #c26e5a;
  }

  &--y {
    color: var(--signal-ok);
  }

  &--z {
    color: var(--signal-blue);
  }
}

.ik-coord-input {
  width: 100%;
  min-width: 0;
  height: 24px;
  padding: 0 5px;
  font-size: 10.5px;
}

.ik-solve-btn {
  width: 100%;
  height: 24px;
  font-size: 10.5px;
}

.ik-metrics {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px 8px;
  padding: 5px 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  font-size: 10px;
  color: var(--text-soft);
}

.ik-achieved {
  color: var(--text-faint);
}

.joints-unit {
  font-size: 10px;
  color: var(--text-faint);
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.joint-card {
  padding: 6px 8px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.joint-top {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 6px;
  flex-wrap: wrap;
}

.joint-name-group {
  display: inline-flex;
  align-items: baseline;
  gap: 5px;
}

.joint-cn {
  font-size: 11px;
  font-weight: 600;
  color: var(--text);
}

.joint-id {
  font-size: 10px;
  color: var(--text-faint);
}

.joint-readout {
  display: inline-flex;
  align-items: baseline;
  gap: 5px;
  font-size: 10px;
}

.val-pos {
  color: var(--signal-blue);
  font-weight: 600;
}

.val-deg {
  color: var(--text-soft);
}

.val-vel {
  color: var(--text-faint);
}

.slider-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

.lim-label {
  font-size: 9px;
  color: var(--text-faint);
  min-width: 24px;
  text-align: center;
}

.joint-slider {
  flex: 1;
  min-width: 0;
  height: 4px;
  accent-color: var(--signal-blue);
  cursor: pointer;
}

.effort-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

.effort-label {
  font-size: 10px;
  color: var(--text-faint);
  flex-shrink: 0;
}

.effort-track {
  flex: 1;
  height: 5px;
  border-radius: 3px;
  border: 1px solid var(--line);
  background: var(--bg);
  overflow: hidden;
}

.effort-fill {
  height: 100%;
  transition: width 0.12s ease;

  &.is-ok {
    background: var(--signal-ok);
  }

  &.is-warn {
    background: var(--signal-warn);
  }

  &.is-danger {
    background: var(--signal-danger);
  }
}

.effort-val {
  font-size: 10px;
  min-width: 48px;
  text-align: right;

  &.is-ok {
    color: var(--signal-ok);
  }

  &.is-warn {
    color: var(--signal-warn);
  }

  &.is-danger {
    color: var(--signal-danger);
  }
}
</style>
