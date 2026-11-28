<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { studioStream } from './sdk/binaryClient'
import { pluginRegistry, registerBuiltinPlugins } from './sdk/registry'
import type { DockLeafNode, DockNode, DockTabItem } from './sdk/types'
import { WORKSPACE_PRESETS, cloneDockNode, getPresetById } from './shell/presets'
import DockLayout from './shell/DockLayout.vue'
import TimelineBar from './shell/TimelineBar.vue'
import CommandPalette from './shell/CommandPalette.vue'

const LAYOUT_STORAGE_KEY = 'robostudio.layout.v1'
const THEME_STORAGE_KEY = 'robostudio.theme.v1'

interface StoredLayoutState {
  version: 1
  presetId: string
  layout: DockNode
}

registerBuiltinPlugins()

function isValidDockNode(node: unknown): node is DockNode {
  if (!node || typeof node !== 'object') return false
  const rec = node as Record<string, unknown>
  if (rec.type === 'leaf') {
    return (
      typeof rec.id === 'string' &&
      Array.isArray(rec.tabs) &&
      rec.tabs.length > 0 &&
      typeof rec.activeTabId === 'string'
    )
  }
  if (rec.type === 'split') {
    return (
      typeof rec.id === 'string' &&
      (rec.direction === 'row' || rec.direction === 'column') &&
      Array.isArray(rec.children) &&
      rec.children.length > 0 &&
      Array.isArray(rec.sizes) &&
      rec.children.every((c) => isValidDockNode(c))
    )
  }
  return false
}

function loadInitialLayout(): { presetId: string; layout: DockNode } {
  try {
    const raw = window.localStorage.getItem(LAYOUT_STORAGE_KEY)
    if (raw) {
      const parsed = JSON.parse(raw) as Partial<StoredLayoutState>
      if (parsed.version === 1 && typeof parsed.presetId === 'string' && isValidDockNode(parsed.layout)) {
        return { presetId: parsed.presetId, layout: parsed.layout }
      }
    }
  } catch {
    // Fallback to default preset
  }
  const preset = WORKSPACE_PRESETS[0]
  return { presetId: preset.id, layout: cloneDockNode(preset.layout) }
}

function loadInitialTheme(): 'dark' | 'light' {
  try {
    const saved = window.localStorage.getItem(THEME_STORAGE_KEY)
    if (saved === 'light' || saved === 'dark') return saved
  } catch {
    // Ignore storage error
  }
  return 'dark'
}

const initial = loadInitialLayout()
const activePresetId = ref<string>(initial.presetId)
const rootLayout = ref<DockNode>(initial.layout)
const maximizedLeafId = ref<string | null>(null)
const paletteOpen = ref(false)
const theme = ref<'dark' | 'light'>(loadInitialTheme())
const toastMsg = ref('')
const importInputRef = ref<HTMLInputElement | null>(null)

let toastTimer: number | null = null

const activeSourceLabel = computed(() => {
  const id = studioStream.latestTelemetry.value?.source_id ?? 'slam_demo'
  if (id === 'slam_demo') return 'SLAM 演示'
  if (id === 'open_dataset') return '开源数据集'
  if (id === 'foxglove_simplecar') return 'SimpleCar 实车'
  if (id === 'mcap_replay') return 'MCAP 回放'
  if (id === 'zenoh_ros2' || id === 'zenoh_ros2_dds') return 'Zenoh / ROS2'
  return id
})

const throughputLabel = computed(() => {
  const bps = studioStream.wsRxBytesPerSec.value
  if (bps >= 1024 * 1024) return `${(bps / (1024 * 1024)).toFixed(2)} MB/s`
  return `${(bps / 1024).toFixed(1)} KB/s`
})

function showToast(msg: string): void {
  toastMsg.value = msg
  if (toastTimer !== null) window.clearTimeout(toastTimer)
  toastTimer = window.setTimeout(() => {
    toastMsg.value = ''
    toastTimer = null
  }, 2200)
}

function applyTheme(next: 'dark' | 'light'): void {
  theme.value = next
  document.documentElement.dataset.theme = next
  try {
    window.localStorage.setItem(THEME_STORAGE_KEY, next)
  } catch {
    // Ignore
  }
}

function toggleTheme(): void {
  applyTheme(theme.value === 'dark' ? 'light' : 'dark')
}

function persistLayout(): void {
  try {
    const payload: StoredLayoutState = {
      version: 1,
      presetId: activePresetId.value,
      layout: rootLayout.value
    }
    window.localStorage.setItem(LAYOUT_STORAGE_KEY, JSON.stringify(payload))
  } catch {
    // Ignore quota errors
  }
}

function selectPreset(presetId: string): void {
  const preset = getPresetById(presetId)
  activePresetId.value = preset.id
  rootLayout.value = cloneDockNode(preset.layout)
  maximizedLeafId.value = null
  persistLayout()
}

function resetLayout(): void {
  selectPreset(activePresetId.value)
  showToast('已重置当前工作区布局')
}

function triggerImportLayout(): void {
  importInputRef.value?.click()
}

async function handleImportLayoutChange(evt: Event): Promise<void> {
  const input = evt.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return

  try {
    const raw = await file.text()
    const parsed = JSON.parse(raw) as Partial<StoredLayoutState> | DockNode
    const candidate =
      parsed && typeof parsed === 'object' && 'layout' in parsed
        ? (parsed as Partial<StoredLayoutState>).layout
        : parsed

    if (!isValidDockNode(candidate)) {
      showToast('布局 JSON 格式无效（未通过 DockNode 校验）')
      return
    }

    if (
      parsed &&
      typeof parsed === 'object' &&
      'presetId' in parsed &&
      typeof parsed.presetId === 'string'
    ) {
      activePresetId.value = parsed.presetId
    }
    rootLayout.value = cloneDockNode(candidate)
    maximizedLeafId.value = null
    persistLayout()
    showToast(`已导入自定义布局：${file.name}`)
  } catch {
    showToast('导入失败：JSON 解析异常')
  }
}

async function exportLayout(): Promise<void> {
  const json = JSON.stringify(
    {
      version: 1,
      presetId: activePresetId.value,
      layout: rootLayout.value
    },
    null,
    2
  )
  try {
    await navigator.clipboard.writeText(json)
    showToast('布局 JSON 已复制到剪贴板')
  } catch {
    const blob = new Blob([json], { type: 'application/json' })
    const url = URL.createObjectURL(blob)
    const a = document.createElement('a')
    a.href = url
    a.download = `robostudio-layout-${activePresetId.value}.json`
    a.click()
    URL.revokeObjectURL(url)
    showToast('已导出布局 JSON 文件')
  }
}

function handleLayoutUpdate(next: DockNode | null): void {
  if (!next) {
    resetLayout()
    return
  }
  rootLayout.value = next
  persistLayout()
}

function handleToggleMaximize(leafId: string): void {
  maximizedLeafId.value = maximizedLeafId.value === leafId ? null : leafId
}

function addPanelToFirstLeaf(pluginId: string): void {
  const manifest = pluginRegistry.getPanel(pluginId)
  const newTab: DockTabItem = {
    id: `tab-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 5)}`,
    pluginId,
    title: manifest?.defaultTitle ?? manifest?.title ?? pluginId
  }

  let inserted = false
  function visit(node: DockNode): DockNode {
    if (inserted) return node
    if (node.type === 'leaf') {
      inserted = true
      const leaf: DockLeafNode = {
        ...node,
        tabs: [...node.tabs, newTab],
        activeTabId: newTab.id
      }
      return leaf
    }
    return {
      ...node,
      children: node.children.map((c) => visit(c))
    }
  }

  rootLayout.value = visit(cloneDockNode(rootLayout.value))
  maximizedLeafId.value = null
  persistLayout()
  showToast(`已打开面板：${newTab.title}`)
}

function handleSelectSource(sourceId: string): void {
  const extra =
    sourceId === 'foxglove_simplecar'
      ? { url: 'ws://127.0.0.1:8765' }
      : sourceId === 'zenoh_ros2'
        ? { url: 'http://127.0.0.1:8000' }
        : undefined
  void studioStream.selectSource({ source_id: sourceId, ...extra })
  showToast(`已切换数据源：${sourceId}`)
}

function onGlobalKeydown(e: KeyboardEvent): void {
  if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'k') {
    e.preventDefault()
    paletteOpen.value = !paletteOpen.value
  }
}

watch(theme, (next) => {
  document.documentElement.dataset.theme = next
})

onMounted(() => {
  applyTheme(theme.value)
  studioStream.connect()
  window.addEventListener('keydown', onGlobalKeydown)
})

onBeforeUnmount(() => {
  window.removeEventListener('keydown', onGlobalKeydown)
  if (toastTimer !== null) window.clearTimeout(toastTimer)
  studioStream.disconnect()
})
</script>

<template>
  <div class="studio-shell">
    <!-- Top IDE Header Bar (38px) -->
    <header class="studio-topbar">
      <div class="topbar-left">
        <span class="brand-wordmark">RoboStudio</span>
        <span class="rs-badge rs-badge--blue">{{ activeSourceLabel }}</span>

        <nav class="preset-nav" aria-label="工作区预设">
          <button
            v-for="preset in WORKSPACE_PRESETS"
            :key="preset.id"
            type="button"
            class="preset-pill"
            :class="{ 'is-active': activePresetId === preset.id }"
            :title="preset.description"
            @click="selectPreset(preset.id)"
          >
            {{ preset.name }}
          </button>
        </nav>
      </div>

      <div class="topbar-right">
        <span v-if="toastMsg" class="topbar-toast">{{ toastMsg }}</span>

        <input
          ref="importInputRef"
          type="file"
          class="hidden-file-input"
          accept=".json,application/json"
          @change="handleImportLayoutChange"
        />
        <button type="button" class="rs-btn rs-btn--ghost" title="导入自定义布局 JSON" @click="triggerImportLayout">
          导入
        </button>
        <button type="button" class="rs-btn rs-btn--ghost" title="导出当前布局 JSON" @click="exportLayout">
          导出
        </button>
        <button type="button" class="rs-btn rs-btn--ghost" title="恢复当前预设默认布局" @click="resetLayout">
          重置
        </button>
        <button
          type="button"
          class="rs-btn cmd-trigger"
          title="打开命令面板 (Cmd+K / Ctrl+K)"
          @click="paletteOpen = true"
        >
          <kbd class="rs-mono">⌘K</kbd>
        </button>
        <button
          type="button"
          class="rs-btn"
          :title="theme === 'dark' ? '切换为 Ink Light 浅色主题' : '切换为 Ink Dark 深色主题'"
          @click="toggleTheme"
        >
          {{ theme === 'dark' ? '浅色' : '深色' }}
        </button>

        <div
          class="ws-pill rs-mono"
          :class="{ 'is-connected': studioStream.connected.value }"
          :title="`累计接收帧数: ${studioStream.wsRxFrames.value}`"
        >
          <span
            class="rs-status-dot"
            :class="studioStream.connected.value ? 'is-live' : 'is-danger'"
          />
          <span>{{ studioStream.connected.value ? 'WS' : '离线' }}</span>
          <span class="ws-rate">{{ throughputLabel }}</span>
        </div>
      </div>
    </header>

    <!-- Main Docking Workspace -->
    <main class="studio-workspace">
      <DockLayout
        :node="rootLayout"
        :maximized-leaf-id="maximizedLeafId"
        :is-root="true"
        @update:node="handleLayoutUpdate"
        @toggle-maximize="handleToggleMaximize"
      />
    </main>

    <!-- Bottom Time-Travel Bar (52px) -->
    <TimelineBar />

    <!-- Cmd+K Command Palette -->
    <CommandPalette
      :open="paletteOpen"
      :theme="theme"
      :active-preset-id="activePresetId"
      @close="paletteOpen = false"
      @select-preset="selectPreset"
      @add-panel="addPanelToFirstLeaf"
      @toggle-layer="(id) => pluginRegistry.toggleLayer(id)"
      @select-source="handleSelectSource"
      @toggle-theme="toggleTheme"
      @reset-layout="resetLayout"
    />
  </div>
</template>

<style scoped lang="scss">
.studio-shell {
  width: 100vw;
  height: 100vh;
  display: flex;
  flex-direction: column;
  overflow: hidden;
  background: var(--bg);
  color: var(--text);
}

.studio-topbar {
  height: 36px;
  min-height: 36px;
  padding: 0 8px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 5px;
  background: var(--panel);
  border-bottom: 1px solid var(--line);
  user-select: none;
}

.topbar-left {
  display: flex;
  align-items: center;
  gap: 5px;
  min-width: 0;
  flex: 1;
}

.brand-wordmark {
  font-family: var(--serif);
  font-size: 14px;
  font-weight: 600;
  letter-spacing: 0.01em;
  color: var(--text);
  white-space: nowrap;
  flex-shrink: 0;
}

.preset-nav {
  display: inline-flex;
  align-items: center;
  gap: 1px;
  padding: 1px 2px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  min-width: 0;
  overflow-x: auto;
  scrollbar-width: none;

  &::-webkit-scrollbar {
    display: none;
  }
}

.preset-pill {
  height: 21px;
  padding: 0 5px;
  border: 1px solid transparent;
  border-radius: var(--radius-xs);
  background: transparent;
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 10.5px;
  font-weight: 500;
  white-space: nowrap;
  flex-shrink: 0;
  transition: background-color 0.12s ease, color 0.12s ease, border-color 0.12s ease;

  &:hover {
    background: var(--surface-hover);
    color: var(--text);
  }

  &.is-active {
    background: var(--panel-soft);
    border-color: var(--line-strong);
    color: var(--text);
  }
}

.topbar-right {
  display: flex;
  align-items: center;
  gap: 3px;
  flex-shrink: 0;

  .rs-btn {
    height: 24px;
    padding: 0 7px;
    font-size: 10.5px;
  }
}

.hidden-file-input {
  display: none;
}

.topbar-toast {
  font-size: 10.5px;
  color: var(--signal-ok);
  white-space: nowrap;
}

.cmd-trigger {
  kbd {
    padding: 1px 4px;
    border-radius: var(--radius-xs);
    border: 1px solid var(--line-strong);
    background: var(--bg);
    font-size: 10px;
    color: var(--text-soft);
  }
}

.ws-pill {
  height: 24px;
  padding: 0 7px;
  display: inline-flex;
  align-items: center;
  gap: 5px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line-strong);
  background: var(--bg);
  font-size: 10px;
  color: var(--text-soft);

  &.is-connected {
    border-color: var(--signal-ok);
    color: var(--text);
  }
}

.ws-rate {
  color: var(--text-faint);
}

.studio-workspace {
  flex: 1;
  min-width: 0;
  min-height: 0;
  display: flex;
  overflow: hidden;
}
</style>
