<script setup lang="ts">
import { computed } from 'vue'
import { pluginRegistry } from '../sdk/registry'
import { studioStream } from '../sdk/binaryClient'
import type { EntitySummary } from '../sdk/types'

const DEFAULT_ENTITIES: EntitySummary[] = [
  { path: '/map/voxels', kind: 'VoxelMap', rate_hz: 0, count: 0 },
  { path: '/lidar/scan', kind: 'PointCloud', rate_hz: 0, count: 0 },
  { path: '/camera/rgb', kind: 'ImageRGB24', rate_hz: 0, count: 0 },
  { path: '/slam/pose_graph', kind: 'PoseGraph', rate_hz: 0, count: 0 },
  { path: '/tf', kind: 'TransformTree', rate_hz: 0, count: 0 },
  { path: '/vla/plan_and_semantics', kind: 'VlaVlmOverlay', rate_hz: 0, count: 0 }
]

const telemetry = computed(() => studioStream.latestTelemetry.value)

const entityList = computed<EntitySummary[]>(() => {
  const fromStream = telemetry.value?.entities ?? []
  const byPath = new Map<string, EntitySummary>()

  for (const fallback of DEFAULT_ENTITIES) {
    byPath.set(fallback.path, { ...fallback })
  }

  // Enrich fallback counts from live binary streams even before entity array arrives
  const metrics = telemetry.value?.metrics
  if (metrics) {
    const voxels = byPath.get('/map/voxels')
    if (voxels) voxels.count = metrics.map_voxels
    const scan = byPath.get('/lidar/scan')
    if (scan) {
      scan.rate_hz = metrics.scan_hz
      scan.count = studioStream.latestScan.value?.pointCount ?? 0
    }
    const cam = byPath.get('/camera/rgb')
    if (cam) {
      cam.rate_hz = metrics.camera_fps
      const frame = studioStream.latestCamera.value
      cam.count = frame ? frame.width * frame.height : 0
    }
  }
  const pg = studioStream.latestPoseGraph.value
  if (pg) {
    const pgEnt = byPath.get('/slam/pose_graph')
    if (pgEnt) pgEnt.count = pg.nodes.length
  }
  const tf = studioStream.latestTf.value
  if (tf) {
    const tfEnt = byPath.get('/tf')
    if (tfEnt) tfEnt.count = tf.transforms.length
  }
  const vla = studioStream.latestVla.value
  if (vla) {
    const vlaEnt = byPath.get('/vla/plan_and_semantics')
    if (vlaEnt) vlaEnt.count = vla.bboxes_3d.length + vla.action_chunk.length
  }

  for (const ent of fromStream) {
    byPath.set(ent.path, ent)
  }

  return Array.from(byPath.values())
})

function entityCountForPath(path: string): string | null {
  const hit = entityList.value.find((e) => e.path === path)
  if (!hit || hit.count <= 0) return null
  if (hit.count >= 1000) return `${(hit.count / 1000).toFixed(1)}k`
  return String(hit.count)
}

function formatCount(n: number): string {
  if (n >= 1_000_000) return `${(n / 1_000_000).toFixed(2)}M`
  if (n >= 1_000) return `${(n / 1_000).toFixed(1)}k`
  return String(Math.round(n))
}
</script>

<template>
  <div class="entity-panel">
    <!-- Section 1: 3D Scene Layer Plugins -->
    <section class="explorer-section">
      <div class="section-head">
        <span class="rs-section-label">3D 图层插件开关</span>
        <span class="rs-badge">{{ pluginRegistry.sceneLayers.value.length }} 层</span>
      </div>

      <div v-if="pluginRegistry.sceneLayers.value.length === 0" class="empty-hint">
        等待 3D 场景视口注册图层插件...
      </div>

      <div v-else class="layer-list">
        <label
          v-for="layer in pluginRegistry.sceneLayers.value"
          :key="layer.id"
          class="layer-row"
        >
          <input
            type="checkbox"
            :checked="pluginRegistry.isLayerVisible(layer.id)"
            @change="pluginRegistry.toggleLayer(layer.id)"
          />
          <div class="layer-info">
            <span class="layer-name">{{ layer.name }}</span>
            <span class="layer-path rs-mono">{{ layer.entityPath }}</span>
          </div>
          <span v-if="entityCountForPath(layer.entityPath)" class="rs-badge">
            {{ entityCountForPath(layer.entityPath) }}
          </span>
        </label>
      </div>
    </section>

    <!-- Section 2: Live EntityPath Stream Tree -->
    <section class="explorer-section">
      <div class="section-head">
        <span class="rs-section-label">实时数据流 EntityPath</span>
        <span class="rs-badge" :class="studioStream.connected.value ? 'rs-badge--ok' : ''">
          {{ studioStream.connected.value ? '在线' : '离线' }}
        </span>
      </div>

      <div class="entity-list">
        <div v-for="ent in entityList" :key="ent.path" class="entity-row">
          <div class="entity-left">
            <span
              class="rs-status-dot"
              :class="ent.rate_hz > 0 || ent.count > 0 ? 'is-live' : ''"
            />
            <div class="entity-meta">
              <span class="entity-path rs-mono">{{ ent.path }}</span>
              <span class="entity-kind">{{ ent.kind }}</span>
            </div>
          </div>
          <div class="entity-stats rs-mono">
            <span class="entity-hz">{{ ent.rate_hz.toFixed(1) }} Hz</span>
            <span class="entity-count">{{ formatCount(ent.count) }}</span>
          </div>
        </div>
      </div>
    </section>

    <!-- Section 3: Registered Plugin Registry Summary -->
    <section class="explorer-section">
      <div class="section-head">
        <span class="rs-section-label">已注册插件清单</span>
      </div>

      <div class="registry-summary">
        <div class="reg-stat">
          <span class="reg-label">Panels</span>
          <span class="reg-val rs-mono">{{ pluginRegistry.panels.value.length }}</span>
        </div>
        <div class="reg-stat">
          <span class="reg-label">Layers</span>
          <span class="reg-val rs-mono">{{ pluginRegistry.sceneLayers.value.length }}</span>
        </div>
        <div class="reg-stat">
          <span class="reg-label">Protocols</span>
          <span class="reg-val rs-mono">{{ pluginRegistry.protocols.value.length }}</span>
        </div>
      </div>

      <div class="plugin-chips">
        <span
          v-for="p in pluginRegistry.panels.value"
          :key="p.id"
          class="rs-badge"
          :title="p.description"
        >
          {{ p.icon }} · {{ p.defaultTitle ?? p.title }}
        </span>
      </div>
    </section>
  </div>
</template>

<style scoped lang="scss">
.entity-panel {
  width: 100%;
  height: 100%;
  min-height: 0;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 10px;
  background: var(--panel);
  overflow-y: auto;
}

.explorer-section {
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

.empty-hint {
  font-size: 11px;
  color: var(--text-faint);
  padding: 6px 2px;
}

.layer-list,
.entity-list {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.layer-row {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  background: var(--panel);
  border: 1px solid transparent;
  cursor: pointer;

  &:hover {
    border-color: var(--line-strong);
  }

  input[type='checkbox'] {
    margin: 0;
    accent-color: var(--signal-blue);
    flex-shrink: 0;
  }
}

.layer-info {
  flex: 1;
  min-width: 0;
  display: flex;
  flex-direction: column;
}

.layer-name {
  font-size: 11px;
  font-weight: 500;
  color: var(--text);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.layer-path {
  font-size: 10px;
  color: var(--text-faint);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.entity-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  background: var(--panel);
}

.entity-left {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
}

.entity-meta {
  display: flex;
  flex-direction: column;
  min-width: 0;
}

.entity-path {
  font-size: 11px;
  color: var(--text);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.entity-kind {
  font-size: 10px;
  color: var(--text-faint);
}

.entity-stats {
  display: flex;
  flex-direction: column;
  align-items: flex-end;
  font-size: 10px;
  flex-shrink: 0;
}

.entity-hz {
  color: var(--signal-blue);
}

.entity-count {
  color: var(--text-faint);
}

.registry-summary {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 6px;
}

.reg-stat {
  padding: 5px 6px;
  border-radius: var(--radius-xs);
  background: var(--panel);
  border: 1px solid var(--line);
  display: flex;
  align-items: center;
  justify-content: space-between;
}

.reg-label {
  font-size: 10px;
  color: var(--text-faint);
}

.reg-val {
  font-size: 11px;
  font-weight: 600;
  color: var(--text);
}

.plugin-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
</style>
