<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import type { DockLeafNode, DockNode, DockSplitNode, DockTabItem } from '../sdk/types'
import { pluginRegistry } from '../sdk/registry'

defineOptions({ name: 'DockLayout' })

export interface MoveTabPayload {
  sourceLeafId: string
  tabId: string
  targetLeafId: string
  targetIndex?: number
}

const props = withDefaults(
  defineProps<{
    node: DockNode
    maximizedLeafId?: string | null
    isRoot?: boolean
  }>(),
  {
    maximizedLeafId: null,
    isRoot: true
  }
)

const emit = defineEmits<{
  (e: 'update:node', next: DockNode | null): void
  (e: 'toggle-maximize', leafId: string): void
  (e: 'move-tab', payload: MoveTabPayload): void
}>()

const splitContainerRef = ref<HTMLElement | null>(null)
const addMenuOpen = ref(false)
const dragOverLeaf = ref(false)
const draggingSashIndex = ref<number | null>(null)

const isMaximizedSelf = computed(
  () => props.node.type === 'leaf' && props.maximizedLeafId === props.node.id
)

const maximizedLeafNode = computed<DockLeafNode | null>(() => {
  if (!props.isRoot || !props.maximizedLeafId) return null
  return findLeafById(props.node, props.maximizedLeafId)
})

const activeTab = computed<DockTabItem | null>(() => {
  if (props.node.type !== 'leaf') return null
  const leaf = props.node
  return leaf.tabs.find((t) => t.id === leaf.activeTabId) ?? leaf.tabs[0] ?? null
})

const activePlugin = computed(() => {
  if (!activeTab.value) return undefined
  return pluginRegistry.getPanel(activeTab.value.pluginId)
})

function findLeafById(tree: DockNode, id: string): DockLeafNode | null {
  if (tree.type === 'leaf') {
    return tree.id === id ? tree : null
  }
  for (const child of tree.children) {
    const hit = findLeafById(child, id)
    if (hit) return hit
  }
  return null
}

function makeUid(prefix: string): string {
  return `${prefix}-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 6)}`
}

function getTabTitle(tab: DockTabItem): string {
  if (tab.title) return tab.title
  const manifest = pluginRegistry.getPanel(tab.pluginId)
  return manifest?.defaultTitle ?? manifest?.title ?? tab.pluginId
}

function getTabIcon(tab: DockTabItem): string {
  return pluginRegistry.getPanel(tab.pluginId)?.icon ?? 'PNL'
}

// ==================== Split Container Operations ====================

function onChildUpdate(index: number, nextChild: DockNode | null): void {
  if (props.node.type !== 'split') return
  const split = props.node

  if (nextChild === null) {
    // Child leaf closed all tabs -> remove from split and renormalize sizes
    const remainingChildren = split.children.filter((_, i) => i !== index)
    if (remainingChildren.length === 0) {
      emit('update:node', null)
      return
    }
    if (remainingChildren.length === 1) {
      emit('update:node', remainingChildren[0])
      return
    }
    const remainingSizes = split.sizes.filter((_, i) => i !== index)
    const sum = remainingSizes.reduce((acc, v) => acc + v, 0) || 1
    const normalized = remainingSizes.map((v) => v / sum)
    emit('update:node', {
      ...split,
      children: remainingChildren,
      sizes: normalized
    })
    return
  }

  const nextChildren = split.children.map((c, i) => (i === index ? nextChild : c))
  emit('update:node', {
    ...split,
    children: nextChildren
  })
}

function onSashPointerDown(index: number, e: PointerEvent): void {
  if (props.node.type !== 'split' || !splitContainerRef.value) return
  const target = e.currentTarget as HTMLElement | null
  if (!target) return

  e.preventDefault()
  target.setPointerCapture(e.pointerId)
  draggingSashIndex.value = index

  const split = props.node
  const rect = splitContainerRef.value.getBoundingClientRect()
  const totalPx = split.direction === 'row' ? rect.width : rect.height
  if (totalPx <= 0) return

  const startCoord = split.direction === 'row' ? e.clientX : e.clientY
  const initialSizes = [...split.sizes]
  const pairSum = (initialSizes[index] ?? 0.5) + (initialSizes[index + 1] ?? 0.5)
  const minFraction = Math.min(0.12, pairSum * 0.4)

  const onMove = (moveEvent: PointerEvent) => {
    const currCoord = split.direction === 'row' ? moveEvent.clientX : moveEvent.clientY
    const deltaFrac = (currCoord - startCoord) / totalPx
    let leftSize = (initialSizes[index] ?? 0.5) + deltaFrac
    leftSize = Math.max(minFraction, Math.min(pairSum - minFraction, leftSize))
    const rightSize = pairSum - leftSize

    const nextSizes = [...initialSizes]
    nextSizes[index] = Number(leftSize.toFixed(4))
    nextSizes[index + 1] = Number(rightSize.toFixed(4))

    emit('update:node', {
      ...split,
      sizes: nextSizes
    })
  }

  const onUp = () => {
    draggingSashIndex.value = null
    target.removeEventListener('pointermove', onMove)
    target.removeEventListener('pointerup', onUp)
    target.removeEventListener('pointercancel', onUp)
  }

  target.addEventListener('pointermove', onMove)
  target.addEventListener('pointerup', onUp)
  target.addEventListener('pointercancel', onUp)
}

// ==================== Leaf Tab Operations ====================

function selectTab(tabId: string): void {
  if (props.node.type !== 'leaf') return
  if (props.node.activeTabId === tabId) return
  emit('update:node', {
    ...props.node,
    activeTabId: tabId
  })
}

function closeTab(tabId: string): void {
  if (props.node.type !== 'leaf') return
  const nextTabs = props.node.tabs.filter((t) => t.id !== tabId)
  if (nextTabs.length === 0) {
    if (props.isRoot) {
      // Keep at least one viewport panel if user closes last root tab
      const fallback: DockTabItem = {
        id: makeUid('tab'),
        pluginId: 'viewport-3d',
        title: '3D 视口'
      }
      emit('update:node', {
        ...props.node,
        tabs: [fallback],
        activeTabId: fallback.id
      })
    } else {
      emit('update:node', null)
    }
    return
  }
  const nextActive =
    props.node.activeTabId === tabId ? nextTabs[nextTabs.length - 1].id : props.node.activeTabId
  emit('update:node', {
    ...props.node,
    tabs: nextTabs,
    activeTabId: nextActive
  })
}

function addPluginTab(pluginId: string): void {
  if (props.node.type !== 'leaf') return
  addMenuOpen.value = false
  const manifest = pluginRegistry.getPanel(pluginId)
  const newTab: DockTabItem = {
    id: makeUid('tab'),
    pluginId,
    title: manifest?.defaultTitle ?? manifest?.title ?? pluginId
  }
  emit('update:node', {
    ...props.node,
    tabs: [...props.node.tabs, newTab],
    activeTabId: newTab.id
  })
}

function splitLeaf(direction: 'row' | 'column'): void {
  if (props.node.type !== 'leaf') return
  const leaf = props.node

  // Pick a sensible companion plugin for the new split pane
  const currentPluginId = activeTab.value?.pluginId ?? 'viewport-3d'
  const candidate =
    pluginRegistry.panels.value.find((p) => p.id !== currentPluginId) ??
    pluginRegistry.panels.value[0]
  const companionPluginId = candidate?.id ?? 'slam-diagnostics'
  const newTab: DockTabItem = {
    id: makeUid('tab'),
    pluginId: companionPluginId,
    title: candidate?.defaultTitle ?? candidate?.title ?? companionPluginId
  }

  const siblingLeaf: DockLeafNode = {
    type: 'leaf',
    id: makeUid('leaf'),
    tabs: [newTab],
    activeTabId: newTab.id
  }

  const splitNode: DockSplitNode = {
    type: 'split',
    id: makeUid('split'),
    direction,
    sizes: [0.5, 0.5],
    children: [leaf, siblingLeaf]
  }
  emit('update:node', splitNode)
}

// ==================== Drag & Drop Tab Moving ====================

function onTabDragStart(tab: DockTabItem, e: DragEvent): void {
  if (props.node.type !== 'leaf' || !e.dataTransfer) return
  e.dataTransfer.effectAllowed = 'move'
  e.dataTransfer.setData(
    'application/x-robostudio-tab',
    JSON.stringify({
      sourceLeafId: props.node.id,
      tabId: tab.id
    })
  )
}

function onLeafDragOver(e: DragEvent): void {
  if (e.dataTransfer?.types.includes('application/x-robostudio-tab')) {
    e.preventDefault()
    e.dataTransfer.dropEffect = 'move'
    dragOverLeaf.value = true
  }
}

function onLeafDragLeave(): void {
  dragOverLeaf.value = false
}

function onLeafDrop(e: DragEvent, targetIndex?: number): void {
  dragOverLeaf.value = false
  if (props.node.type !== 'leaf' || !e.dataTransfer) return
  const raw = e.dataTransfer.getData('application/x-robostudio-tab')
  if (!raw) return
  e.preventDefault()
  try {
    const parsed = JSON.parse(raw) as { sourceLeafId?: string; tabId?: string }
    if (!parsed.sourceLeafId || !parsed.tabId) return
    const payload: MoveTabPayload = {
      sourceLeafId: parsed.sourceLeafId,
      tabId: parsed.tabId,
      targetLeafId: props.node.id,
      targetIndex
    }
    if (props.isRoot) {
      applyMoveTab(payload)
    } else {
      emit('move-tab', payload)
    }
  } catch {
    // Ignore malformed drag payload
  }
}

function handleChildMoveTab(payload: MoveTabPayload): void {
  if (props.isRoot) {
    applyMoveTab(payload)
  } else {
    emit('move-tab', payload)
  }
}

function applyMoveTab(payload: MoveTabPayload): void {
  const cloned = JSON.parse(JSON.stringify(props.node)) as DockNode
  let extracted: DockTabItem | null = null

  function removeFromSource(tree: DockNode): DockNode | null {
    if (tree.type === 'leaf') {
      if (tree.id !== payload.sourceLeafId) return tree
      const idx = tree.tabs.findIndex((t) => t.id === payload.tabId)
      if (idx < 0) return tree
      extracted = tree.tabs[idx]
      if (payload.sourceLeafId === payload.targetLeafId) {
        // Reorder within same leaf
        const nextTabs = [...tree.tabs]
        nextTabs.splice(idx, 1)
        const insertAt =
          payload.targetIndex !== undefined
            ? Math.max(0, Math.min(nextTabs.length, payload.targetIndex))
            : nextTabs.length
        nextTabs.splice(insertAt, 0, extracted)
        return {
          ...tree,
          tabs: nextTabs,
          activeTabId: extracted.id
        }
      }
      const remaining = tree.tabs.filter((t) => t.id !== payload.tabId)
      if (remaining.length === 0) return null
      return {
        ...tree,
        tabs: remaining,
        activeTabId:
          tree.activeTabId === payload.tabId ? remaining[remaining.length - 1].id : tree.activeTabId
      }
    }

    const nextChildren: DockNode[] = []
    const nextSizes: number[] = []
    tree.children.forEach((child, i) => {
      const updated = removeFromSource(child)
      if (updated) {
        nextChildren.push(updated)
        nextSizes.push(tree.sizes[i] ?? 1 / tree.children.length)
      }
    })
    if (nextChildren.length === 0) return null
    if (nextChildren.length === 1) return nextChildren[0]
    const sum = nextSizes.reduce((acc, v) => acc + v, 0) || 1
    return {
      ...tree,
      children: nextChildren,
      sizes: nextSizes.map((s) => s / sum)
    }
  }

  function insertIntoTarget(tree: DockNode, tab: DockTabItem): DockNode {
    if (tree.type === 'leaf') {
      if (tree.id !== payload.targetLeafId) return tree
      const nextTabs = [...tree.tabs]
      const insertAt =
        payload.targetIndex !== undefined
          ? Math.max(0, Math.min(nextTabs.length, payload.targetIndex))
          : nextTabs.length
      nextTabs.splice(insertAt, 0, tab)
      return {
        ...tree,
        tabs: nextTabs,
        activeTabId: tab.id
      }
    }
    return {
      ...tree,
      children: tree.children.map((c) => insertIntoTarget(c, tab))
    }
  }

  const afterRemove = removeFromSource(cloned)
  if (!afterRemove || !extracted) return
  if (payload.sourceLeafId === payload.targetLeafId) {
    emit('update:node', afterRemove)
    return
  }
  const finalTree = insertIntoTarget(afterRemove, extracted)
  emit('update:node', finalTree)
}

function handleMaximizedLeafUpdate(nextLeaf: DockNode | null): void {
  if (!props.maximizedLeafId) return
  if (nextLeaf === null) {
    emit('toggle-maximize', props.maximizedLeafId)
  }
  const replaceLeaf = (tree: DockNode): DockNode | null => {
    if (tree.type === 'leaf') {
      return tree.id === props.maximizedLeafId ? nextLeaf : tree
    }
    const nextChildren: DockNode[] = []
    const nextSizes: number[] = []
    tree.children.forEach((child, i) => {
      const updated = replaceLeaf(child)
      if (updated) {
        nextChildren.push(updated)
        nextSizes.push(tree.sizes[i] ?? 1 / tree.children.length)
      }
    })
    if (nextChildren.length === 0) return null
    if (nextChildren.length === 1) return nextChildren[0]
    const sum = nextSizes.reduce((acc, v) => acc + v, 0) || 1
    return { ...tree, children: nextChildren, sizes: nextSizes.map((s) => s / sum) }
  }
  const updated = replaceLeaf(props.node)
  if (updated) {
    emit('update:node', updated)
  }
}

function onGlobalPointerDown(e: MouseEvent): void {
  if (!addMenuOpen.value) return
  const target = e.target as HTMLElement | null
  if (target?.closest('.dock-add-wrap')) return
  addMenuOpen.value = false
}

onMounted(() => {
  window.addEventListener('pointerdown', onGlobalPointerDown)
})

onBeforeUnmount(() => {
  window.removeEventListener('pointerdown', onGlobalPointerDown)
})
</script>

<template>
  <!-- Maximized Leaf Override at Root -->
  <div v-if="maximizedLeafNode" class="dock-maximized-shell">
    <DockLayout
      :node="maximizedLeafNode"
      :maximized-leaf-id="maximizedLeafId"
      :is-root="false"
      @update:node="handleMaximizedLeafUpdate"
      @toggle-maximize="(id) => emit('toggle-maximize', id)"
      @move-tab="handleChildMoveTab"
    />
  </div>

  <!-- Split Container -->
  <div
    v-else-if="node.type === 'split'"
    ref="splitContainerRef"
    class="dock-split"
    :class="`dock-split--${node.direction}`"
  >
    <template v-for="(child, idx) in node.children" :key="child.id">
      <div
        class="dock-split-pane"
        :style="{ flex: `${Math.max(0.05, node.sizes[idx] ?? 1 / node.children.length)} 1 0%` }"
      >
        <DockLayout
          :node="child"
          :maximized-leaf-id="maximizedLeafId"
          :is-root="false"
          @update:node="(next) => onChildUpdate(idx, next)"
          @toggle-maximize="(id) => emit('toggle-maximize', id)"
          @move-tab="handleChildMoveTab"
        />
      </div>

      <div
        v-if="idx < node.children.length - 1"
        class="dock-sash"
        :class="[
          `dock-sash--${node.direction}`,
          { 'is-dragging': draggingSashIndex === idx }
        ]"
        role="separator"
        :aria-orientation="node.direction === 'row' ? 'vertical' : 'horizontal'"
        @pointerdown="(e) => onSashPointerDown(idx, e)"
      />
    </template>
  </div>

  <!-- Leaf Pane with Tab Bar -->
  <section
    v-else
    class="dock-leaf"
    :class="{ 'is-drag-over': dragOverLeaf }"
    @dragover="onLeafDragOver"
    @dragleave="onLeafDragLeave"
    @drop="(e) => onLeafDrop(e)"
  >
    <header class="dock-tabbar">
      <div class="dock-tabs" role="tablist">
        <div
          v-for="(tab, tIdx) in node.tabs"
          :key="tab.id"
          class="dock-tab"
          :class="{ 'is-active': tab.id === activeTab?.id }"
          role="tab"
          :aria-selected="tab.id === activeTab?.id"
          draggable="true"
          @click="selectTab(tab.id)"
          @dragstart="(e) => onTabDragStart(tab, e)"
          @drop.stop="(e) => onLeafDrop(e, tIdx)"
        >
          <span class="dock-tab-code">{{ getTabIcon(tab) }}</span>
          <span class="dock-tab-label">{{ getTabTitle(tab) }}</span>
          <button
            type="button"
            class="dock-tab-close"
            title="关闭标签页"
            @click.stop="closeTab(tab.id)"
          >
            ×
          </button>
        </div>
      </div>

      <div class="dock-actions">
        <div class="dock-add-wrap">
          <button
            type="button"
            class="dock-action-btn"
            title="添加面板插件"
            @click.stop="addMenuOpen = !addMenuOpen"
          >
            +
          </button>
          <div v-if="addMenuOpen" class="dock-add-menu">
            <div class="dock-add-header">添加面板插件</div>
            <button
              v-for="panel in pluginRegistry.panels.value"
              :key="panel.id"
              type="button"
              class="dock-add-item"
              @click="addPluginTab(panel.id)"
            >
              <span class="dock-add-code">{{ panel.icon }}</span>
              <span class="dock-add-meta">
                <span class="dock-add-title">{{ panel.title }}</span>
                <span class="dock-add-cat">{{ panel.category }}</span>
              </span>
            </button>
          </div>
        </div>

        <button
          type="button"
          class="dock-action-btn"
          title="向右分屏"
          @click="splitLeaf('row')"
        >
          ◫
        </button>
        <button
          type="button"
          class="dock-action-btn"
          title="向下分屏"
          @click="splitLeaf('column')"
        >
          ⬓
        </button>
        <button
          type="button"
          class="dock-action-btn"
          :class="{ 'is-active': isMaximizedSelf }"
          :title="isMaximizedSelf ? '还原分屏' : '最大化当前面板'"
          @click="emit('toggle-maximize', node.id)"
        >
          ⤢
        </button>
      </div>
    </header>

    <div class="dock-body">
      <component
        :is="activePlugin.component"
        v-if="activePlugin"
        :key="activeTab?.id"
      />
      <div v-else class="dock-missing">
        <span>未注册的面板插件：</span>
        <code class="rs-mono">{{ activeTab?.pluginId }}</code>
      </div>
    </div>
  </section>
</template>

<style scoped lang="scss">
.dock-maximized-shell {
  width: 100%;
  height: 100%;
  min-width: 0;
  min-height: 0;
  display: flex;
}

.dock-split {
  width: 100%;
  height: 100%;
  min-width: 0;
  min-height: 0;
  display: flex;
  overflow: hidden;

  &--row {
    flex-direction: row;
  }

  &--column {
    flex-direction: column;
  }
}

.dock-split-pane {
  min-width: 0;
  min-height: 0;
  display: flex;
  overflow: hidden;
}

.dock-sash {
  position: relative;
  flex-shrink: 0;
  background: var(--line);
  transition: background-color 0.14s ease;
  z-index: 4;

  &--row {
    width: 1px;
    cursor: col-resize;

    &::after {
      content: '';
      position: absolute;
      inset: 0 -3px;
    }
  }

  &--column {
    height: 1px;
    cursor: row-resize;

    &::after {
      content: '';
      position: absolute;
      inset: -3px 0;
    }
  }

  &:hover,
  &.is-dragging {
    background: var(--signal-blue);
  }
}

.dock-leaf {
  width: 100%;
  height: 100%;
  min-width: 0;
  min-height: 0;
  display: flex;
  flex-direction: column;
  background: var(--panel);
  overflow: hidden;

  &.is-drag-over {
    outline: 1px solid var(--signal-blue);
    outline-offset: -1px;
  }
}

.dock-tabbar {
  height: 30px;
  min-height: 30px;
  display: flex;
  align-items: stretch;
  justify-content: space-between;
  background: var(--bg);
  border-bottom: 1px solid var(--line);
  user-select: none;
}

.dock-tabs {
  display: flex;
  align-items: stretch;
  min-width: 0;
  flex: 1;
  overflow-x: auto;
  overflow-y: hidden;

  &::-webkit-scrollbar {
    height: 2px;
  }
}

.dock-tab {
  position: relative;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 0 8px 0 10px;
  border-right: 1px solid var(--line);
  background: transparent;
  color: var(--text-faint);
  font-family: var(--sans);
  font-size: 11px;
  font-weight: 500;
  white-space: nowrap;
  cursor: pointer;
  transition: background-color 0.12s ease, color 0.12s ease;

  &:hover {
    background: var(--surface-hover);
    color: var(--text-soft);

    .dock-tab-close {
      opacity: 1;
    }
  }

  &.is-active {
    background: var(--panel);
    color: var(--text);

    &::after {
      content: '';
      position: absolute;
      left: 0;
      right: 0;
      bottom: 0;
      height: 2px;
      background: var(--signal-blue);
    }

    .dock-tab-code {
      color: var(--signal-blue);
    }

    .dock-tab-close {
      opacity: 0.75;
    }
  }
}

.dock-tab-code {
  font-family: var(--mono);
  font-size: 9px;
  letter-spacing: 0.04em;
  color: var(--text-faint);
}

.dock-tab-label {
  max-width: 140px;
  overflow: hidden;
  text-overflow: ellipsis;
}

.dock-tab-close {
  width: 16px;
  height: 16px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  border: none;
  border-radius: var(--radius-xs);
  background: transparent;
  color: var(--text-faint);
  font-size: 13px;
  line-height: 1;
  padding: 0;
  opacity: 0;
  transition: opacity 0.12s ease, background-color 0.12s ease, color 0.12s ease;

  &:hover {
    opacity: 1;
    background: var(--surface-hover);
    color: var(--text);
  }
}

.dock-actions {
  display: flex;
  align-items: center;
  gap: 1px;
  padding: 0 4px;
  border-left: 1px solid var(--line);
  background: var(--bg);
  flex-shrink: 0;
}

.dock-action-btn {
  width: 22px;
  height: 22px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  border: none;
  border-radius: var(--radius-xs);
  background: transparent;
  color: var(--text-faint);
  font-family: var(--sans);
  font-size: 12px;
  line-height: 1;
  padding: 0;
  transition: background-color 0.12s ease, color 0.12s ease;

  &:hover {
    background: var(--surface-hover);
    color: var(--text);
  }

  &.is-active {
    background: var(--surface-active);
    color: var(--signal-blue);
  }
}

.dock-add-wrap {
  position: relative;
}

.dock-add-menu {
  position: absolute;
  top: calc(100% + 4px);
  right: 0;
  width: 228px;
  padding: 4px;
  border-radius: var(--radius-md);
  border: 1px solid var(--line-strong);
  background: var(--panel);
  box-shadow: var(--shadow-elevated);
  z-index: 40;
}

.dock-add-header {
  padding: 4px 8px 6px;
  font-size: 10px;
  font-weight: 600;
  letter-spacing: 0.05em;
  color: var(--text-faint);
  border-bottom: 1px solid var(--line);
  margin-bottom: 4px;
}

.dock-add-item {
  width: 100%;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 6px 8px;
  border: none;
  border-radius: var(--radius-sm);
  background: transparent;
  text-align: left;
  color: var(--text);
  font-family: var(--sans);

  &:hover {
    background: var(--surface-hover);
  }
}

.dock-add-code {
  width: 28px;
  height: 18px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line-strong);
  background: var(--panel-soft);
  font-family: var(--mono);
  font-size: 9px;
  color: var(--signal-blue);
  flex-shrink: 0;
}

.dock-add-meta {
  display: flex;
  flex-direction: column;
  min-width: 0;
}

.dock-add-title {
  font-size: 11px;
  font-weight: 500;
  color: var(--text);
}

.dock-add-cat {
  font-family: var(--mono);
  font-size: 9px;
  color: var(--text-faint);
}

.dock-body {
  position: relative;
  flex: 1;
  min-width: 0;
  min-height: 0;
  overflow: hidden;
  display: flex;
  flex-direction: column;
}

.dock-missing {
  padding: 20px;
  color: var(--text-soft);
  display: flex;
  align-items: center;
  gap: 6px;
}
</style>
