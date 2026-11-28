<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import { pluginRegistry } from '../sdk/registry'
import type { PersistedDiyPlugin } from '../sdk/types'
import StarterWidgetsBar from './diy/StarterWidgetsBar.vue'
import VlaEmbodiedTab from './diy/VlaEmbodiedTab.vue'
import {
  TEMPLATES,
  type TemplateDef,
  type TemplateId,
  type WorkbenchTab
} from './diy/templates'
import {
  compileUserEvaluator,
  createSafetyFenceLayer,
  downloadPluginJson,
  downloadTsPluginTemplate,
  evaluateScanFrame,
  evaluateWatchdog,
  kindBadgeLabel,
  kindToTemplateId,
  mountPersistedDiyPlugin,
  parseFenceConfigSource,
  parseImportedPluginsJson,
  slugifyPluginId,
  templateIdToKind
} from './diy/pluginHelpers'

const activeTab = ref<WorkbenchTab>('diy')
const selectedTemplateId = ref<TemplateId>('fence')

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

const vlaBboxCount = computed(() => studioStream.latestVla.value?.bboxes_3d.length ?? 0)
const recentAlerts = computed(() => [...studioStream.diyAlerts.value].reverse())

function setDiyStatus(msg: string): void {
  diyStatus.value = msg
  if (statusTimer !== null) window.clearTimeout(statusTimer)
  statusTimer = window.setTimeout(() => {
    diyStatus.value = ''
    statusTimer = null
  }, 2600)
}

function selectTemplate(id: TemplateId): void {
  selectedTemplateId.value = id
  editingPluginId.value = null
  const tpl = TEMPLATES.find((t) => t.id === id)
  if (tpl) pluginNameInput.value = tpl.name
}

function handleStarterLoadFence(): void {
  selectTemplate('fence')
  editorBuffers.value.fence = TEMPLATES[0].code
  runCurrentTemplate()
}

function runCurrentTemplate(): void {
  const id = selectedTemplateId.value
  const src = editorBuffers.value[id]

  if (id === 'fence') {
    try {
      const layer = createSafetyFenceLayer(parseFenceConfigSource(src))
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
      const evaluator = compileUserEvaluator(src)
      lastScanAuditMs = 0
      unsubScan = studioStream.on('liveScan', (scan) => {
        const now = performance.now()
        if (now - lastScanAuditMs < 600) return
        lastScanAuditMs = now
        evaluateScanFrame(scan, evaluator, () => stopTemplate('pointcloud-audit'))
      })
      activeScripts.value['pointcloud-audit'] = true
      studioStream.pushDiyAlert('info', 'ScanAudit', '点云质量实时审计器已启动 (~1.6 Hz 采样)')
      if (studioStream.latestScan.value) {
        evaluateScanFrame(studioStream.latestScan.value, evaluator, () => stopTemplate('pointcloud-audit'))
      }
      setDiyStatus('点云审计脚本运行中')
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err)
      studioStream.pushDiyAlert('error', 'ScanAudit', `编译失败: ${msg}`)
      setDiyStatus(`脚本错误: ${msg}`)
    }
    return
  }

  stopTemplate('slam-watchdog')
  try {
    const evaluator = compileUserEvaluator(src)
    lastWatchdogMs = 0
    const trigger = () => {
      const now = performance.now()
      if (now - lastWatchdogMs < 750) return
      lastWatchdogMs = now
      evaluateWatchdog(
        evaluator,
        studioStream.latestTelemetry.value,
        studioStream.latestPoseGraph.value,
        () => stopTemplate('slam-watchdog')
      )
    }
    unsubTelemetry = studioStream.on('telemetry', trigger)
    unsubPoseGraph = studioStream.on('poseGraph', trigger)
    activeScripts.value['slam-watchdog'] = true
    studioStream.pushDiyAlert('info', 'SlamGuard', 'SLAM ATE / 退化度哨兵已上线')
    evaluateWatchdog(
      evaluator,
      studioStream.latestTelemetry.value,
      studioStream.latestPoseGraph.value,
      () => stopTemplate('slam-watchdog')
    )
    setDiyStatus('SLAM 哨兵运行中')
  } catch (err) {
    const msg = err instanceof Error ? err.message : String(err)
    studioStream.pushDiyAlert('error', 'SlamGuard', `编译失败: ${msg}`)
    setDiyStatus(`脚本错误: ${msg}`)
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
  const cleanup = mountPersistedDiyPlugin(plugin)
  if (!cleanup) return false
  persistedCleanups.set(plugin.id, cleanup)
  runningPersistedIds.value = { ...runningPersistedIds.value, [plugin.id]: true }
  return true
}

async function refreshPersistedPlugins(autoRunEnabled = false): Promise<void> {
  loadingSavedPlugins.value = true
  try {
    const list = await studioStream.fetchDiyPlugins()
    savedPlugins.value = list
    if (autoRunEnabled) {
      let autoCount = 0
      for (const plugin of list) {
        if (plugin.enabled && startPersistedPlugin(plugin)) autoCount += 1
      }
      if (autoCount > 0) setDiyStatus(`已自动恢复 ${autoCount} 个持久化插件`)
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

function buildCurrentPluginDraft(): PersistedDiyPlugin {
  const kind = templateIdToKind(selectedTemplateId.value)
  const name = pluginNameInput.value.trim() || currentTemplate.value.name
  const id = editingPluginId.value || slugifyPluginId(name, kind)
  return {
    id,
    name,
    kind,
    code: editorBuffers.value[selectedTemplateId.value],
    enabled: true,
    updated_at_ms: Date.now()
  }
}

async function saveCurrentAsPersistedPlugin(): Promise<void> {
  if (savingPlugin.value) return
  savingPlugin.value = true
  try {
    const plugin = buildCurrentPluginDraft()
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
  const next: PersistedDiyPlugin = { ...plugin, enabled: !plugin.enabled, updated_at_ms: Date.now() }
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
  if (editingPluginId.value === plugin.id) editingPluginId.value = null
  await refreshPersistedPlugins(false)
  studioStream.pushDiyAlert('info', 'PluginStore', `已删除持久化插件: ${plugin.name}`)
  setDiyStatus(`已删除「${plugin.name}」`)
}

function exportRoboPluginJson(): void {
  const payload = buildCurrentPluginDraft()
  downloadPluginJson(payload)
  studioStream.pushDiyAlert('info', 'PluginStore', `已导出 ${payload.id}.robo-plugin.json`)
  setDiyStatus(`已导出 ${payload.id}.robo-plugin.json`)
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
    const plugins = parseImportedPluginsJson(await file.text(), file.name)
    if (plugins.length === 0) {
      setDiyStatus('导入失败：无效的 .robo-plugin.json 格式')
      return
    }
    for (const plugin of plugins) {
      await studioStream.saveDiyPlugin(plugin)
      loadPluginIntoEditor(plugin)
      if (plugin.enabled) startPersistedPlugin(plugin)
    }
    await refreshPersistedPlugins(false)
    studioStream.pushDiyAlert('info', 'PluginStore', `已导入 ${plugins.length} 个插件 (${file.name})`)
    setDiyStatus(`已导入 ${plugins.length} 个插件`)
  } catch (err) {
    setDiyStatus(`导入解析异常: ${err instanceof Error ? err.message : String(err)}`)
  }
}

function exportTsPluginTemplate(): void {
  downloadTsPluginTemplate()
  studioStream.pushDiyAlert('info', 'SDK-Export', '已导出 robostudio-custom-plugin.ts 插件模板')
  setDiyStatus('已导出 .ts 插件模板')
}

onMounted(() => {
  void refreshPersistedPlugins(true)
})

onBeforeUnmount(() => {
  unsubScan?.()
  unsubTelemetry?.()
  unsubPoseGraph?.()
  for (const stop of persistedCleanups.values()) stop()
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
        <span v-if="vlaBboxCount > 0" class="tab-count rs-mono">
          {{ vlaBboxCount }}
        </span>
      </button>
    </div>

    <!-- TAB 1: DIY Hot-Reload Workbench -->
    <div v-if="activeTab === 'diy'" class="diy-body">
      <StarterWidgetsBar @load-fence="handleStarterLoadFence" @status="setDiyStatus" />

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
    <VlaEmbodiedTab v-else />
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

  &:hover { color: var(--text); background: var(--surface-hover); }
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

.diy-body {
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

  &:hover { border-color: var(--line-strong); color: var(--text); }
  &.is-selected { background: var(--panel-soft); border-color: var(--signal-blue); color: var(--text); }
}

.tpl-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--line-strong);

  &.is-on { background: var(--signal-ok); }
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

.hidden-file-input { display: none; }
.btn-compact { height: 24px; padding: 0 7px; font-size: 10px; }
.btn-xs { height: 20px; padding: 0 6px; font-size: 10px; }

.persisted-store {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.store-empty { font-size: 10px; color: var(--text-faint); }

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

  &.is-editing { border-color: var(--signal-blue); background: var(--surface-active); }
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

.diy-status { font-size: 11px; color: var(--signal-ok); }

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

.console-tools { display: flex; align-items: center; gap: 6px; }
.console-count { font-size: 10px; color: var(--text-faint); }
.console-clear { height: 20px; padding: 0 6px; font-size: 10px; }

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

  &.is-warn .log-msg { color: var(--signal-warn); }
  &.is-error .log-msg { color: var(--signal-danger); }
}

.log-ts { color: var(--text-faint); flex-shrink: 0; }
.log-src { color: var(--signal-blue); flex-shrink: 0; }
.log-msg { word-break: break-word; }
</style>
