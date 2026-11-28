export type WorkbenchTab = 'diy' | 'vla'
export type TemplateId = 'fence' | 'pointcloud-audit' | 'slam-watchdog'
export type QuickStarterId = 'fence-3d' | 'health-hud' | 'estop-home' | 'python-sdk'

export interface QuickStarterDef {
  id: QuickStarterId
  label: string
  badge: string
  desc: string
}

export interface TemplateDef {
  id: TemplateId
  name: string
  badge: string
  hint: string
  runLabel: string
  code: string
}

export const QUICK_STARTERS: ReadonlyArray<QuickStarterDef> = [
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

export function buildPythonSdkSnippet(endpointUrl = 'http://127.0.0.1:9000'): string {
  return `from robostudio_sdk import RoboStudioClient

rs = RoboStudioClient("${endpointUrl}")
rs.log_scalars({"sdk/policy_loss": 0.031, "sdk/reward": 0.89, "sdk/ctrl_latency_ms": 9.4})
rs.log_points([[1.2, 0.4, 0.8, 0.9], [1.6, -0.2, 1.0, 0.7]], reset=False)
rs.log_joints({"shoulder_pan": 0.3, "shoulder_lift": -0.4, "elbow_flex": 0.85})`
}

export const PYTHON_SDK_SNIPPET = buildPythonSdkSnippet()

export const TEMPLATES: ReadonlyArray<TemplateDef> = [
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

export const VLA_PRESET_PROMPTS: ReadonlyArray<string> = [
  '绕过广场柱廊并靠近绿色穿梭车',
  '沿天桥下方走廊低速巡检',
  '定位前方车辆并保持 4m 安全距离'
]

export const TS_PLUGIN_EXPORT_TEMPLATE = `import * as THREE from 'three'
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
