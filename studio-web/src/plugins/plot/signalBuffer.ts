import type {
  JointStatesPayload,
  PoseGraphStats,
  SignalSamplePoint,
  TelemetryTimelinePayload
} from '../../sdk/types'
import type { PlotSample } from './mathExpr'

export type WindowChoice = '10' | '30' | '60' | 'all'

export const MAX_POINTS_PER_SERIES = 1800
export const DEFAULT_PREFERRED_SIGNALS = ['slam/vx', 'slam/ate_m', 'arm/shoulder_pan'] as const

export interface YawTracker {
  t: number
  yawDeg: number
}

export function appendSeriesSample(
  buffers: Map<string, PlotSample[]>,
  name: string,
  t: number,
  v: number
): void {
  if (!Number.isFinite(t) || !Number.isFinite(v)) return
  let arr = buffers.get(name)
  if (!arr) {
    arr = []
    buffers.set(name, arr)
  }
  const last = arr[arr.length - 1]
  if (last && t <= last.t) {
    if (Math.abs(t - last.t) < 1e-4) last.v = v
    return
  }
  arr.push({ t, v })
  if (arr.length > MAX_POINTS_PER_SERIES) {
    arr.splice(0, arr.length - MAX_POINTS_PER_SERIES)
  }
}

export function computeDefaultSignalSelection(
  buffers: Map<string, PlotSample[]>,
  current: string[]
): string[] {
  if (current.length >= 3 || buffers.size === 0) return current
  const next = [...current]
  for (const pref of DEFAULT_PREFERRED_SIGNALS) {
    if (next.length >= 3) break
    if (buffers.has(pref) && !next.includes(pref)) next.push(pref)
  }
  for (const key of buffers.keys()) {
    if (next.length >= 3) break
    if (!next.includes(key)) next.push(key)
  }
  return next
}

export function ingestTelemetryIntoBuffers(
  buffers: Map<string, PlotSample[]>,
  payload: TelemetryTimelinePayload,
  pgStats: PoseGraphStats | undefined,
  fallbackYawRate: number,
  prevYaw: YawTracker | null
): YawTracker {
  const nowSec = Date.now() / 1000
  const m = payload.metrics
  const rawMetrics = m as unknown as Record<string, unknown>

  const vx =
    typeof rawMetrics.vx === 'number' && Number.isFinite(rawMetrics.vx) ? rawMetrics.vx : m.speed_mps
  let yawRate =
    typeof rawMetrics.yaw_rate === 'number' && Number.isFinite(rawMetrics.yaw_rate)
      ? rawMetrics.yaw_rate
      : NaN

  if (!Number.isFinite(yawRate)) {
    if (prevYaw && nowSec - prevYaw.t > 0.015) {
      let dDeg = m.yaw_deg - prevYaw.yawDeg
      if (dDeg > 180) dDeg -= 360
      if (dDeg < -180) dDeg += 360
      yawRate = ((dDeg * Math.PI) / 180) / (nowSec - prevYaw.t)
    } else {
      yawRate = fallbackYawRate
    }
  }

  appendSeriesSample(buffers, 'slam/vx', nowSec, vx)
  appendSeriesSample(buffers, 'slam/yaw_rate', nowSec, yawRate)
  appendSeriesSample(buffers, 'slam/ate_m', nowSec, pgStats?.ate_rmse_m ?? m.ate_rmse_m ?? 0)
  appendSeriesSample(buffers, 'slam/loop_closures', nowSec, pgStats?.loop_closures ?? 0)
  appendSeriesSample(buffers, 'slam/degeneracy', nowSec, pgStats?.degeneracy ?? m.degeneracy ?? 0)
  appendSeriesSample(buffers, 'slam/scan_hz', nowSec, m.scan_hz ?? 0)
  if (Number.isFinite(m.battery_v) && m.battery_v > 0) {
    appendSeriesSample(buffers, 'chassis/battery_v', nowSec, m.battery_v)
  }

  return { t: nowSec, yawDeg: m.yaw_deg }
}

export function ingestJointsIntoBuffers(
  buffers: Map<string, PlotSample[]>,
  payload: JointStatesPayload
): void {
  const nowSec = Date.now() / 1000
  for (let i = 0; i < payload.names.length; i += 1) {
    const name = payload.names[i]
    if (!name) continue
    const pos = payload.positions[i]
    if (typeof pos === 'number' && Number.isFinite(pos)) {
      appendSeriesSample(buffers, `arm/${name}`, nowSec, pos)
    }
    const eff = payload.efforts[i]
    if (typeof eff === 'number' && Number.isFinite(eff)) {
      appendSeriesSample(buffers, `arm_effort/${name}`, nowSec, eff)
    }
  }
}

export function mergeServerSeriesIntoBuffers(
  buffers: Map<string, PlotSample[]>,
  lastServerTsMap: Map<string, number>,
  series: Record<string, SignalSamplePoint[]>
): boolean {
  const entries = Object.entries(series)
  if (entries.length === 0) return false

  const nowSec = Date.now() / 1000
  let updated = false

  for (const [name, pts] of entries) {
    if (pts.length === 0) continue
    const maxRawNs = pts[pts.length - 1].ts_ns
    const prevRawNs = lastServerTsMap.get(name)
    if (prevRawNs !== undefined && maxRawNs <= prevRawNs && buffers.has(name)) continue
    lastServerTsMap.set(name, maxRawNs)

    const maxRawSec = maxRawNs / 1e9
    const isRecentEpoch = maxRawSec > 1_577_836_800 && Math.abs(nowSec - maxRawSec) < 86_400

    for (const pt of pts) {
      const ptSec = isRecentEpoch ? pt.ts_ns / 1e9 : nowSec - (maxRawNs - pt.ts_ns) / 1e9
      appendSeriesSample(buffers, name, ptSec, pt.value)
    }
    updated = true
  }

  return updated
}

export function getLatestBufferTimestamp(
  buffers: Map<string, PlotSample[]>,
  selectedSignals: string[]
): number {
  let maxT = 0
  for (const name of selectedSignals) {
    const arr = buffers.get(name)
    if (arr && arr.length > 0) maxT = Math.max(maxT, arr[arr.length - 1].t)
  }
  if (maxT > 0) return maxT
  for (const arr of buffers.values()) {
    if (arr.length > 0) maxT = Math.max(maxT, arr[arr.length - 1].t)
  }
  return maxT > 0 ? maxT : Date.now() / 1000
}

export function computeWindowTimeBounds(
  buffers: Map<string, PlotSample[]>,
  selectedSignals: string[],
  windowChoice: WindowChoice,
  paused: boolean,
  frozenNowSec: number
): { tMin: number; tMax: number } {
  const tMax =
    paused && frozenNowSec > 0 ? frozenNowSec : getLatestBufferTimestamp(buffers, selectedSignals)
  if (windowChoice !== 'all') {
    const span = Number(windowChoice) || 30
    return { tMin: tMax - span, tMax }
  }
  let earliest = Infinity
  for (const name of selectedSignals) {
    const arr = buffers.get(name)
    if (arr && arr.length > 0) earliest = Math.min(earliest, arr[0].t)
  }
  return !Number.isFinite(earliest) || earliest >= tMax
    ? { tMin: tMax - 10, tMax }
    : { tMin: earliest, tMax }
}

export function buildSdkBurstPayload(step: number, phaseOffset: number): Record<string, number> {
  const t = step * 0.15
  return {
    'sdk/policy_loss': Number(
      (0.32 * Math.exp(-t * 0.55) + 0.03 + 0.014 * Math.sin(t * 4.5 + phaseOffset)).toFixed(4)
    ),
    'sdk/reward': Number(
      (0.25 + 0.72 * (1 - Math.exp(-t * 0.65)) + 0.04 * Math.cos(t * 3.2 + phaseOffset)).toFixed(4)
    ),
    'sdk/ctrl_latency_ms': Number(
      (8.4 + 2.1 * Math.sin(t * 5.0 + phaseOffset) + 0.9 * Math.cos(t * 11.0)).toFixed(2)
    )
  }
}
