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
import DiyWorkbenchPanel from '../plugins/DiyWorkbenchPanel.vue'
import DevInspectorPanel from '../plugins/DevInspectorPanel.vue'
import MultiCamVideoPanel from '../plugins/MultiCamVideoPanel.vue'
import UrdfControlPanel from '../plugins/UrdfControlPanel.vue'
import { WAVE2_PANEL_MANIFESTS } from '../plugins/index'
import { MeasureAnnotateLayer } from '../renderer/layers/MeasureAnnotateLayer'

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

  removeSceneLayerPlugin(id: string): void {
    const idx = this.sceneLayers.value.findIndex((l) => l.id === id)
    if (idx < 0) return
    this.sceneLayers.value = this.sceneLayers.value.filter((l) => l.id !== id)
    if (id in this.layerVisibility.value) {
      const next = { ...this.layerVisibility.value }
      delete next[id]
      this.layerVisibility.value = next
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

  // 10 Built-in Panel Plugins
  pluginRegistry.definePanelPlugin({
    id: 'viewport-3d',
    title: '3D 场景视口',
    defaultTitle: '3D 视口',
    category: '3D',
    description: '高密度体素地图、实时激光扫描、位姿图回环、VLA 规划轨迹与机器人模型 GPU 渲染视口',
    icon: '3D',
    entityPaths: [
      '/map/voxels',
      '/lidar/scan',
      '/slam/pose_graph',
      '/tf',
      '/vla/plan_and_semantics',
      '/tools/measure_annotate'
    ],
    component: Viewport3DPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'lidar-camera-proj',
    title: '雷视融合与外参标定',
    defaultTitle: '雷视外参',
    category: 'Calibration',
    description: '实时 6-DoF 外参矩阵投影叠加、VLM 2D 检测框与激光点云边缘对齐标定台',
    icon: 'CAL',
    entityPaths: ['/camera/rgb', '/lidar/scan', '/vla/plan_and_semantics'],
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
    entityPaths: [
      '/map/voxels',
      '/lidar/scan',
      '/camera/rgb',
      '/slam/pose_graph',
      '/tf',
      '/vla/plan_and_semantics',
      '/tools/measure_annotate'
    ],
    component: EntityTreePanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'source-manager',
    title: '数据源与开放数据集',
    defaultTitle: '数据源',
    category: 'System',
    description: '加载开源点云/轨迹数据集 (PCD/KITTI/TUM/MCAP)、拖拽上传本地文件与切换实车直连',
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

  pluginRegistry.definePanelPlugin({
    id: 'diy-workbench',
    title: 'DIY / VLA 工坊',
    defaultTitle: 'DIY / VLA 工坊',
    category: 'Developer',
    description: '热加载自定义 3D 图层/实时审计脚本，并操控 VLA 自然语言指令与 16 步动作规划视界',
    icon: 'DIY',
    entityPaths: ['/vla/plan_and_semantics', '/diy/safety_fence'],
    component: DiyWorkbenchPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'dev-inspector',
    title: '开发剖析器',
    defaultTitle: '开发剖析器',
    category: 'Developer',
    description: 'RSB1 帧协议流量剖析、实时 SE(3) 位姿矩阵、ROS 2 Topic 映射与一键诊断/论文图导出',
    icon: 'DEV',
    entityPaths: ['/tf', '/vla/plan_and_semantics'],
    component: DevInspectorPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'multi-cam',
    title: '多视角视频流',
    defaultTitle: '多视角视频',
    category: 'VLA',
    description: '硬件加速 2×2 VLA 四视角压缩视频矩阵（前视/左腕/右腕/鸟瞰），支持单屏放大与压缩比监控',
    icon: 'CAM',
    entityPaths: ['/camera/front_wide', '/camera/wrist_left', '/camera/wrist_right', '/camera/bev'],
    component: MultiCamVideoPanel
  })

  pluginRegistry.definePanelPlugin({
    id: 'urdf-control',
    title: 'URDF 关节控制',
    defaultTitle: 'URDF 关节',
    category: 'Control',
    description: 'SO-101 6-DoF 机械臂 / SimpleCar / 自定义 .urdf 运动学模型切换与实时关节伺服、力矩监控',
    icon: 'ARM',
    entityPaths: ['/robot/joint_states', '/robot/urdf'],
    component: UrdfControlPanel
  })

  for (const manifest of WAVE2_PANEL_MANIFESTS) {
    pluginRegistry.definePanelPlugin(manifest)
  }

  // Register standalone 3D Measurement Ruler & Box Annotation layer plugin
  pluginRegistry.defineSceneLayerPlugin(new MeasureAnnotateLayer())

  // 6 Built-in Protocol Plugins
  pluginRegistry.defineProtocolPlugin({
    id: 'slam_demo',
    name: 'SLAM 基准演示引擎',
    protocol: 'RSB1 / Internal Generator',
    description: '内置高密度 3D 园区体素地图、实时激光雷达扫描、回环闭合、VLA 轨迹与同步 RGB 流',
    bidirectional: false
  })

  pluginRegistry.defineProtocolPlugin({
    id: 'open_dataset',
    name: '开源数据集实测引擎',
    protocol: 'PCD / PLY / KITTI / TUM / MCAP',
    description: '原生 Rust 解析标准开源点云与位姿轨迹基准数据集，支持拖拽上传本地文件即时可视化',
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
    id: 'zenoh_ros2',
    name: 'Zenoh / ROS2 原生桥接',
    protocol: 'Zenoh REST / ROS 2 CDR',
    description: '原生桥接 ROS 2 Humble / Zenoh 1.0 实时话题流，支持零拷贝点云、TF 与多相机订阅',
    defaultUrl: 'http://127.0.0.1:8000',
    bidirectional: true
  })

  pluginRegistry.defineProtocolPlugin({
    id: 'ros1_master_bag',
    name: '原生 ROS 1 Master / .bag v2.0',
    protocol: 'XML-RPC / TCPROS / ROSBAG V2.0',
    description: '零 rospy 依赖直连 ROS 1 Melodic/Noetic Master 并原生解析离线 .bag v2.0 数据包',
    defaultUrl: 'http://127.0.0.1:11311',
    bidirectional: false
  })
}
