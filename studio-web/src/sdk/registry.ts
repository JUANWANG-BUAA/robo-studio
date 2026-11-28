import { markRaw, ref, type Ref } from 'vue'
import type {
  PanelPluginManifest,
  ProtocolPluginManifest,
  SceneLayerPlugin
} from './types'
import Viewport3DPanel from '../plugins/Viewport3DPanel.vue'
import LidarCameraProjPanel from '../plugins/LidarCameraProjPanel.vue'
import SlamDiagnosticsPanel from '../plugins/SlamDiagnosticsPanel.vue'
import EntityTreePanel from '../plugins/EntityTreePanel.vue'
import SourceManagerPanel from '../plugins/SourceManagerPanel.vue'
import TeleopBridgePanel from '../plugins/TeleopBridgePanel.vue'

class StudioPluginRegistry {
  readonly panels: Ref<PanelPluginManifest[]> = ref([])
  readonly sceneLayers: Ref<SceneLayerPlugin[]> = ref([])
  readonly protocols: Ref<ProtocolPluginManifest[]> = ref([])
  readonly layerVisibility: Ref<Record<string, boolean>> = ref({})

  definePanelPlugin(manifest: PanelPluginManifest): void {
    const normalized: PanelPluginManifest = {
      ...manifest,
      component: markRaw(manifest.component)
    }
    const idx = this.panels.value.findIndex((p) => p.id === manifest.id)
    if (idx >= 0) {
      const next = [...this.panels.value]
      next[idx] = normalized
      this.panels.value = next
    } else {
      this.panels.value = [...this.panels.value, normalized]
    }
  }

  defineSceneLayerPlugin(layer: SceneLayerPlugin): void {
    const rawLayer = markRaw(layer)
    const idx = this.sceneLayers.value.findIndex((l) => l.id === layer.id)
    if (idx >= 0) {
      const next = [...this.sceneLayers.value]
      next[idx] = rawLayer
      this.sceneLayers.value = next
    } else {
      this.sceneLayers.value = [...this.sceneLayers.value, rawLayer]
    }
    if (!(layer.id in this.layerVisibility.value)) {
      this.layerVisibility.value = {
        ...this.layerVisibility.value,
        [layer.id]: layer.defaultVisible
      }
    }
  }

  defineProtocolPlugin(protocol: ProtocolPluginManifest): void {
    const idx = this.protocols.value.findIndex((p) => p.id === protocol.id)
    if (idx >= 0) {
      const next = [...this.protocols.value]
      next[idx] = protocol
      this.protocols.value = next
    } else {
      this.protocols.value = [...this.protocols.value, protocol]
    }
  }

  getPanel(id: string): PanelPluginManifest | undefined {
    return this.panels.value.find((p) => p.id === id)
  }

  setLayerVisible(id: string, visible: boolean): void {
    this.layerVisibility.value = {
      ...this.layerVisibility.value,
      [id]: visible
    }
    const layer = this.sceneLayers.value.find((l) => l.id === id)
    if (layer) {
      try {
        layer.setVisible(visible)
      } catch (err) {
        console.error(`[PluginRegistry] setVisible failed for layer "${id}":`, err)
      }
    }
  }

  toggleLayer(id: string): void {
    this.setLayerVisible(id, !this.isLayerVisible(id))
  }

  isLayerVisible(id: string): boolean {
    if (id in this.layerVisibility.value) {
      return Boolean(this.layerVisibility.value[id])
    }
    const layer = this.sceneLayers.value.find((l) => l.id === id)
    return layer ? layer.defaultVisible : true
  }
}

export const pluginRegistry = new StudioPluginRegistry()

let builtinsRegistered = false

export function registerBuiltinPlugins(): void {
  if (builtinsRegistered) return
  builtinsRegistered = true

  // 6 Built-in Panel Plugins
  pluginRegistry.definePanelPlugin({
    id: 'viewport-3d',
    title: '3D 场景视口',
    defaultTitle: '3D 视口',
    category: '3D',
    description: '高密度体素地图、实时激光扫描、位姿图回环、TF 坐标树与机器人模型 GPU 渲染视口',
    icon: '3D',
    entityPaths: ['/map/voxels', '/lidar/scan', '/slam/pose_graph', '/tf'],
    component: Viewport3DPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'lidar-camera-proj',
    title: '雷视融合与外参标定',
    defaultTitle: '雷视外参',
    category: 'Calibration',
    description: '实时 6-DoF 外参矩阵投影叠加、焦距内参调节与激光点云边缘对齐标定台',
    icon: 'CAL',
    entityPaths: ['/camera/rgb', '/lidar/scan'],
    component: LidarCameraProjPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'slam-diagnostics',
    title: 'SLAM 诊断与回环',
    defaultTitle: 'SLAM 诊断',
    category: 'SLAM',
    description: 'ATE/RPE 精度指标、实时多通道波形示波器、退化度监控与关键帧回环残差审计',
    icon: 'DIA',
    entityPaths: ['/slam/pose_graph', '/slam/metrics'],
    component: SlamDiagnosticsPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'entity-tree',
    title: '场景实体与图层',
    defaultTitle: '实体图层',
    category: 'System',
    description: '3D 图层插件显隐开关、实时数据流 EntityPath 频率监控与已注册插件清单',
    icon: 'ENT',
    entityPaths: ['/map/voxels', '/lidar/scan', '/camera/rgb', '/slam/pose_graph', '/tf'],
    component: EntityTreePanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'source-manager',
    title: '数据源与 MCAP',
    defaultTitle: '数据源',
    category: 'System',
    description: '切换高密度 SLAM 基准演示、SimpleCar-RS 实车 Foxglove 直连与 MCAP 离线回放',
    icon: 'SRC',
    component: SourceManagerPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'teleop-bridge',
    title: '实车联调遥控',
    defaultTitle: '实车遥控',
    category: 'Control',
    description: 'SimpleCar-RS 双向控制桥接：虚拟摇杆、云台偏航/俯仰、升降柱快捷档位与急停',
    icon: 'CTL',
    component: TeleopBridgePanel
  })

  // 4 Built-in Protocol Plugins
  pluginRegistry.defineProtocolPlugin({
    id: 'slam_demo',
    name: 'SLAM 基准演示引擎',
    protocol: 'RSB1 / Internal Generator',
    description: '内置高密度 3D 园区体素地图、实时激光雷达扫描、回环闭合与同步 RGB 相机标定流',
    bidirectional: false
  })

  pluginRegistry.defineProtocolPlugin({
    id: 'foxglove_simplecar',
    name: 'SimpleCar-RS 实车直连',
    protocol: 'Foxglove WebSocket v1',
    description: '直连 SimpleCar-RS 嵌入式控制器 Foxglove WS 端口并启用 REST 双向控制桥接',
    defaultUrl: 'ws://127.0.0.1:8765',
    bidirectional: true
  })

  pluginRegistry.defineProtocolPlugin({
    id: 'mcap_replay',
    name: 'MCAP 离线时间旅行',
    protocol: 'MCAP v1 / Indexed Seek',
    description: '读取本地标准 .mcap 录制包，支持倍速回放、单步帧进、时间轴拖动与回环事件跳转',
    bidirectional: false
  })

  pluginRegistry.defineProtocolPlugin({
    id: 'zenoh_ros2_stub',
    name: 'Zenoh / ROS2 DDS 扩展接口',
    protocol: 'Zenoh 1.0 / CDR (SDK Ready)',
    description: '预留 ProtocolPlugin 扩展桩，支持后续零拷贝接入 ROS2 CycloneDDS / Zenoh 与 SocketCAN',
    defaultUrl: 'tcp/127.0.0.1:7447',
    bidirectional: true
  })
}
