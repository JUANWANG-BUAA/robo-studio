<script setup lang="ts">
import { computed, nextTick, ref, watch } from 'vue'
import { pluginRegistry } from '../sdk/registry'
import { WORKSPACE_PRESETS } from './presets'

interface PaletteItem {
  id: string
  group: string
  title: string
  subtitle: string
  badge?: string
  keywords: string
  run: () => void
}

const props = defineProps<{
  open: boolean
  theme: 'dark' | 'light'
  activePresetId: string
}>()

const emit = defineEmits<{
  (e: 'close'): void
  (e: 'select-preset', presetId: string): void
  (e: 'add-panel', pluginId: string): void
  (e: 'toggle-layer', layerId: string): void
  (e: 'select-source', sourceId: string): void
  (e: 'toggle-theme'): void
  (e: 'reset-layout'): void
}>()

const query = ref('')
const activeIndex = ref(0)
const inputRef = ref<HTMLInputElement | null>(null)

const allItems = computed<PaletteItem[]>(() => {
  const items: PaletteItem[] = []

  for (const preset of WORKSPACE_PRESETS) {
    items.push({
      id: `preset:${preset.id}`,
      group: '工作区预设',
      title: preset.name,
      subtitle: preset.description,
      badge: preset.id === props.activePresetId ? '当前' : 'PRESET',
      keywords: `${preset.id} ${preset.name} ${preset.description} preset layout 布局`,
      run: () => emit('select-preset', preset.id)
    })
  }

  for (const panel of pluginRegistry.panels.value) {
    items.push({
      id: `panel:${panel.id}`,
      group: '添加面板插件',
      title: `打开面板：${panel.title}`,
      subtitle: panel.description,
      badge: panel.icon,
      keywords: `${panel.id} ${panel.title} ${panel.category} ${panel.description} panel 面板`,
      run: () => emit('add-panel', panel.id)
    })
  }

  for (const layer of pluginRegistry.sceneLayers.value) {
    const visible = pluginRegistry.isLayerVisible(layer.id)
    items.push({
      id: `layer:${layer.id}`,
      group: '3D 场景图层',
      title: `${visible ? '隐藏' : '显示'}图层：${layer.name}`,
      subtitle: `${layer.entityPath} — ${layer.description}`,
      badge: visible ? 'ON' : 'OFF',
      keywords: `${layer.id} ${layer.name} ${layer.entityPath} layer 图层`,
      run: () => emit('toggle-layer', layer.id)
    })
  }

  items.push(
    {
      id: 'source:slam_demo',
      group: '数据源切换',
      title: '切换数据源：SLAM 基准演示',
      subtitle: '高密度 3D 园区建图 + 回环闭合 + 雷视标定对齐',
      badge: 'DEMO',
      keywords: 'slam demo benchmark 演示 数据源',
      run: () => emit('select-source', 'slam_demo')
    },
    {
      id: 'source:foxglove_simplecar',
      group: '数据源切换',
      title: '切换数据源：SimpleCar-RS 实车直连 (:8765)',
      subtitle: '连接 Foxglove WebSocket ws://127.0.0.1:8765',
      badge: 'LIVE',
      keywords: 'simplecar foxglove live 8765 实车 数据源',
      run: () => emit('select-source', 'foxglove_simplecar')
    },
    {
      id: 'source:mcap_replay',
      group: '数据源切换',
      title: '切换数据源：MCAP 离线时间旅行回放',
      subtitle: '浏览并加载本地 .mcap 录制数据包',
      badge: 'MCAP',
      keywords: 'mcap replay 离线 回放 数据源',
      run: () => emit('select-source', 'mcap_replay')
    },
    {
      id: 'sys:theme',
      group: '界面与工作台',
      title: props.theme === 'dark' ? '切换为浅色主题 (Ink Light)' : '切换为深色主题 (Ink Dark)',
      subtitle: '切换 RoboStudio 编辑台配色模式',
      badge: props.theme === 'dark' ? 'LIGHT' : 'DARK',
      keywords: 'theme dark light 主题 浅色 深色',
      run: () => emit('toggle-theme')
    },
    {
      id: 'sys:reset',
      group: '界面与工作台',
      title: '重置当前工作区布局',
      subtitle: '恢复当前预设的默认分屏比例与面板组合',
      badge: 'RESET',
      keywords: 'reset layout 重置 布局',
      run: () => emit('reset-layout')
    }
  )

  return items
})

const filteredItems = computed<PaletteItem[]>(() => {
  const q = query.value.trim().toLowerCase()
  if (!q) return allItems.value
  const tokens = q.split(/\s+/).filter(Boolean)
  return allItems.value.filter((item) => {
    const haystack = `${item.group} ${item.title} ${item.subtitle} ${item.keywords}`.toLowerCase()
    return tokens.every((tok) => fuzzyContains(haystack, tok))
  })
})

function fuzzyContains(text: string, token: string): boolean {
  if (text.includes(token)) return true
  let pos = 0
  for (let i = 0; i < token.length; i += 1) {
    const idx = text.indexOf(token[i], pos)
    if (idx < 0) return false
    pos = idx + 1
  }
  return true
}

watch(
  () => props.open,
  async (opened) => {
    if (opened) {
      query.value = ''
      activeIndex.value = 0
      await nextTick()
      inputRef.value?.focus()
    }
  }
)

watch(filteredItems, () => {
  activeIndex.value = 0
})

function executeItem(item: PaletteItem): void {
  item.run()
  emit('close')
}

function onKeydown(e: KeyboardEvent): void {
  if (e.key === 'Escape') {
    e.preventDefault()
    emit('close')
    return
  }
  if (e.key === 'ArrowDown') {
    e.preventDefault()
    if (filteredItems.value.length > 0) {
      activeIndex.value = (activeIndex.value + 1) % filteredItems.value.length
    }
    return
  }
  if (e.key === 'ArrowUp') {
    e.preventDefault()
    if (filteredItems.value.length > 0) {
      activeIndex.value =
        (activeIndex.value - 1 + filteredItems.value.length) % filteredItems.value.length
    }
    return
  }
  if (e.key === 'Enter') {
    e.preventDefault()
    const selected = filteredItems.value[activeIndex.value]
    if (selected) {
      executeItem(selected)
    }
  }
}
</script>

<template>
  <Teleport to="body">
    <div
      v-if="open"
      class="palette-scrim"
      role="dialog"
      aria-modal="true"
      aria-label="RoboStudio 命令面板"
      @pointerdown.self="emit('close')"
      @keydown="onKeydown"
    >
      <div class="palette-modal">
        <div class="palette-input-row">
          <span class="palette-prompt rs-mono">&gt;</span>
          <input
            ref="inputRef"
            v-model="query"
            type="text"
            class="palette-input"
            placeholder="搜索预设、面板插件、3D 图层、数据源或主题..."
          />
          <kbd class="palette-kbd rs-mono">ESC</kbd>
        </div>

        <div class="palette-list">
          <div v-if="filteredItems.length === 0" class="palette-empty">
            未找到匹配的命令，请尝试输入 preset / lidar / slam / mcap / theme。
          </div>

          <button
            v-for="(item, idx) in filteredItems"
            :key="item.id"
            type="button"
            class="palette-row"
            :class="{ 'is-active': idx === activeIndex }"
            @mouseenter="activeIndex = idx"
            @click="executeItem(item)"
          >
            <div class="palette-row-main">
              <div class="palette-row-head">
                <span class="palette-group">{{ item.group }}</span>
                <span class="palette-title">{{ item.title }}</span>
              </div>
              <div class="palette-sub">{{ item.subtitle }}</div>
            </div>
            <span v-if="item.badge" class="rs-badge">{{ item.badge }}</span>
          </button>
        </div>

        <div class="palette-footer rs-mono">
          <span>↑↓ 导航</span>
          <span>↵ 执行</span>
          <span>ESC 关闭</span>
        </div>
      </div>
    </div>
  </Teleport>
</template>

<style scoped lang="scss">
.palette-scrim {
  position: fixed;
  inset: 0;
  display: flex;
  align-items: flex-start;
  justify-content: center;
  padding-top: 10vh;
  background: var(--scrim);
  z-index: 100;
}

.palette-modal {
  width: min(580px, calc(100vw - 32px));
  max-height: 70vh;
  display: flex;
  flex-direction: column;
  border-radius: var(--radius-md);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  box-shadow: var(--shadow-elevated);
  overflow: hidden;
}

.palette-input-row {
  height: 44px;
  padding: 0 12px;
  display: flex;
  align-items: center;
  gap: 8px;
  border-bottom: 1px solid var(--line);
  background: var(--bg);
}

.palette-prompt {
  color: var(--signal-blue);
  font-size: 13px;
  font-weight: 600;
}

.palette-input {
  flex: 1;
  border: none;
  background: transparent;
  color: var(--text);
  font-size: 13px;
  outline: none;

  &:focus-visible {
    box-shadow: none;
  }

  &::placeholder {
    color: var(--text-faint);
  }
}

.palette-kbd {
  padding: 2px 5px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel-soft);
  color: var(--text-faint);
  font-size: 10px;
}

.palette-list {
  flex: 1;
  overflow-y: auto;
  padding: 6px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.palette-empty {
  padding: 24px 12px;
  text-align: center;
  color: var(--text-faint);
}

.palette-row {
  width: 100%;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 8px 10px;
  border: 1px solid transparent;
  border-radius: var(--radius-sm);
  background: transparent;
  text-align: left;
  color: var(--text);

  &.is-active {
    background: var(--surface-active);
    border-color: var(--line-strong);
  }
}

.palette-row-main {
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.palette-row-head {
  display: flex;
  align-items: center;
  gap: 8px;
}

.palette-group {
  font-size: 10px;
  font-weight: 600;
  color: var(--signal-blue);
  white-space: nowrap;
}

.palette-title {
  font-size: 12px;
  font-weight: 500;
  color: var(--text);
}

.palette-sub {
  font-size: 11px;
  color: var(--text-faint);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.palette-footer {
  height: 28px;
  padding: 0 12px;
  display: flex;
  align-items: center;
  gap: 14px;
  border-top: 1px solid var(--line);
  background: var(--bg);
  font-size: 10px;
  color: var(--text-faint);
}
</style>
