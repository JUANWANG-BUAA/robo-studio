import type { DockNode, WorkspacePreset } from '../sdk/types'

export const WORKSPACE_PRESETS: WorkspacePreset[] = [
  {
    id: 'slam-debug',
    name: 'SLAM 建图',
    description: '左侧实体图层与数据源、中央 3D 主视口、右侧雷视融合与 SLAM 精度示波器',
    layout: {
      type: 'split',
      id: 'split-slam-root',
      direction: 'row',
      sizes: [0.18, 0.51, 0.31],
      children: [
        {
          type: 'leaf',
          id: 'leaf-slam-left',
          activeTabId: 'tab-entity-tree',
          tabs: [
            { id: 'tab-entity-tree', pluginId: 'entity-tree', title: '实体图层' },
            { id: 'tab-source-mgr', pluginId: 'source-manager', title: '数据源' }
          ]
        },
        {
          type: 'leaf',
          id: 'leaf-slam-center',
          activeTabId: 'tab-viewport-main',
          tabs: [{ id: 'tab-viewport-main', pluginId: 'viewport-3d', title: '3D 视口' }]
        },
        {
          type: 'split',
          id: 'split-slam-right',
          direction: 'column',
          sizes: [0.52, 0.48],
          children: [
            {
              type: 'leaf',
              id: 'leaf-slam-right-top',
              activeTabId: 'tab-lidar-cam',
              tabs: [{ id: 'tab-lidar-cam', pluginId: 'lidar-camera-proj', title: '雷视外参' }]
            },
            {
              type: 'leaf',
              id: 'leaf-slam-right-bottom',
              activeTabId: 'tab-slam-diag',
              tabs: [
                { id: 'tab-slam-diag', pluginId: 'slam-diagnostics', title: 'SLAM 诊断' },
                { id: 'tab-slam-plotter', pluginId: 'signal-plotter', title: '信号示波器' }
              ]
            }
          ]
        }
      ]
    }
  },
  {
    id: 'calibration',
    name: '外参标定',
    description: '宽幅雷视投影画布与 6-DoF 外参微调抽屉并排对照 3D 扫描点云',
    layout: {
      type: 'split',
      id: 'split-cal-root',
      direction: 'row',
      sizes: [0.48, 0.52],
      children: [
        {
          type: 'leaf',
          id: 'leaf-cal-left',
          activeTabId: 'tab-cal-3d',
          tabs: [
            { id: 'tab-cal-3d', pluginId: 'viewport-3d', title: '3D 视口' },
            { id: 'tab-cal-ent', pluginId: 'entity-tree', title: '实体图层' }
          ]
        },
        {
          type: 'leaf',
          id: 'leaf-cal-right',
          activeTabId: 'tab-cal-proj',
          tabs: [{ id: 'tab-cal-proj', pluginId: 'lidar-camera-proj', title: '雷视外参标定' }]
        }
      ]
    }
  },
  {
    id: 'teleop',
    name: '实车遥控',
    description: '主 3D 视口联动 SimpleCar-RS 摇杆、云台、升降柱与数据源切换',
    layout: {
      type: 'split',
      id: 'split-teleop-root',
      direction: 'row',
      sizes: [0.58, 0.42],
      children: [
        {
          type: 'leaf',
          id: 'leaf-teleop-left',
          activeTabId: 'tab-teleop-3d',
          tabs: [{ id: 'tab-teleop-3d', pluginId: 'viewport-3d', title: '3D 视口' }]
        },
        {
          type: 'split',
          id: 'split-teleop-right',
          direction: 'column',
          sizes: [0.56, 0.44],
          children: [
            {
              type: 'leaf',
              id: 'leaf-teleop-top',
              activeTabId: 'tab-teleop-ctl',
              tabs: [
                { id: 'tab-teleop-ctl', pluginId: 'teleop-bridge', title: '实车遥控' },
                { id: 'tab-teleop-urdf', pluginId: 'urdf-control', title: 'URDF 关节' }
              ]
            },
            {
              type: 'leaf',
              id: 'leaf-teleop-bottom',
              activeTabId: 'tab-teleop-src',
              tabs: [
                { id: 'tab-teleop-src', pluginId: 'source-manager', title: '数据源' },
                { id: 'tab-teleop-diag', pluginId: 'slam-diagnostics', title: 'SLAM 诊断' }
              ]
            }
          ]
        }
      ]
    }
  },
  {
    id: 'mcap-audit',
    name: 'MCAP 审计',
    description: '面向离线数据包回放：左侧数据与实体、中央 3D、右侧精度与雷视核查',
    layout: {
      type: 'split',
      id: 'split-mcap-root',
      direction: 'row',
      sizes: [0.22, 0.48, 0.3],
      children: [
        {
          type: 'leaf',
          id: 'leaf-mcap-left',
          activeTabId: 'tab-mcap-src',
          tabs: [
            { id: 'tab-mcap-src', pluginId: 'source-manager', title: '数据源 / MCAP' },
            { id: 'tab-mcap-ent', pluginId: 'entity-tree', title: '实体图层' }
          ]
        },
        {
          type: 'leaf',
          id: 'leaf-mcap-center',
          activeTabId: 'tab-mcap-3d',
          tabs: [{ id: 'tab-mcap-3d', pluginId: 'viewport-3d', title: '3D 视口' }]
        },
        {
          type: 'split',
          id: 'split-mcap-right',
          direction: 'column',
          sizes: [0.52, 0.48],
          children: [
            {
              type: 'leaf',
              id: 'leaf-mcap-right-top',
              activeTabId: 'tab-mcap-diag',
              tabs: [{ id: 'tab-mcap-diag', pluginId: 'slam-diagnostics', title: 'SLAM 诊断' }]
            },
            {
              type: 'leaf',
              id: 'leaf-mcap-right-bottom',
              activeTabId: 'tab-mcap-proj',
              tabs: [{ id: 'tab-mcap-proj', pluginId: 'lidar-camera-proj', title: '雷视外参' }]
            }
          ]
        }
      ]
    }
  },
  {
    id: 'dev-vla',
    name: '开发 / VLA',
    description: '左侧开源数据集与实体图层、中央 3D 主视口、右侧 DIY 热加载/VLA 具身台与开发剖析器',
    layout: {
      type: 'split',
      id: 'split-dev-vla-root',
      direction: 'row',
      sizes: [0.22, 0.46, 0.32],
      children: [
        {
          type: 'leaf',
          id: 'leaf-dev-left',
          activeTabId: 'tab-dev-src',
          tabs: [
            { id: 'tab-dev-src', pluginId: 'source-manager', title: '数据源' },
            { id: 'tab-dev-ent', pluginId: 'entity-tree', title: '实体图层' }
          ]
        },
        {
          type: 'leaf',
          id: 'leaf-dev-center',
          activeTabId: 'tab-dev-3d',
          tabs: [{ id: 'tab-dev-3d', pluginId: 'viewport-3d', title: '3D 视口' }]
        },
        {
          type: 'split',
          id: 'split-dev-right',
          direction: 'column',
          sizes: [0.56, 0.44],
          children: [
            {
              type: 'leaf',
              id: 'leaf-dev-right-top',
              activeTabId: 'tab-dev-diy',
              tabs: [
                { id: 'tab-dev-diy', pluginId: 'diy-workbench', title: 'DIY / VLA 工坊' },
                { id: 'tab-dev-multicam', pluginId: 'multi-cam', title: '多视角视频' }
              ]
            },
            {
              type: 'leaf',
              id: 'leaf-dev-right-bottom',
              activeTabId: 'tab-dev-inspector',
              tabs: [
                { id: 'tab-dev-inspector', pluginId: 'dev-inspector', title: '开发剖析器' },
                { id: 'tab-dev-plotter', pluginId: 'signal-plotter', title: '信号示波器' },
                { id: 'tab-dev-proj', pluginId: 'lidar-camera-proj', title: '雷视外参' },
                { id: 'tab-dev-urdf', pluginId: 'urdf-control', title: 'URDF 关节' }
              ]
            }
          ]
        }
      ]
    }
  }
]

export function cloneDockNode(node: DockNode): DockNode {
  return JSON.parse(JSON.stringify(node)) as DockNode
}

export function getPresetById(id: string): WorkspacePreset {
  return WORKSPACE_PRESETS.find((p) => p.id === id) ?? WORKSPACE_PRESETS[0]
}
