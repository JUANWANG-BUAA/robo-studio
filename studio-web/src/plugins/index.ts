import type { PanelPluginManifest } from '../sdk/types'
import SignalPlotPanel from './SignalPlotPanel.vue'

export { SignalPlotPanel }

export const SIGNAL_PLOT_PANEL_MANIFEST: PanelPluginManifest = {
  id: 'signal-plotter',
  title: '多通道信号示波器 (PlotJuggler)',
  defaultTitle: '信号示波器',
  category: 'Telemetry',
  description:
    'PlotJuggler 级实时多通道曲线示波器：融合 WS 遥测、机械臂关节与 HTTP SDK/ROS 标量总线，支持安全公式衍生通道与 CSV 导出',
  icon: 'PLT',
  entityPaths: ['/signals/bus', '/slam/metrics', '/robot/joint_states'],
  component: SignalPlotPanel
}

export const WAVE2_PANEL_MANIFESTS: ReadonlyArray<PanelPluginManifest> = [
  SIGNAL_PLOT_PANEL_MANIFEST
]
