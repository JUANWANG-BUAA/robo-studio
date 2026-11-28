import { sampleAtTime, type PlotSample } from './mathExpr'

// Editorial high-contrast curve palette (Ink + Serif Console)
export const CURVE_PALETTE = [
  '#c2593f',
  '#2f6f5e',
  '#3c6496',
  '#b5822a',
  '#7c4f8a',
  '#3d7c98'
] as const

export const DERIVED_COLOR = '#c2593f'

export interface PlotCurve {
  name: string
  color: string
  points: PlotSample[]
  dashed: boolean
}

export interface PlotRenderParams {
  tMin: number
  tMax: number
  activeCurves: PlotCurve[]
  hasSelectedSignals: boolean
  hoverPointer: { x: number; y: number } | null
}

export interface ExportCsvParams {
  selectedSignals: string[]
  seriesBuffers: Map<string, PlotSample[]>
  derivedPoints: PlotSample[]
  formulaText: string
  tMin: number
  tMax: number
}

export interface ExportCsvResult {
  ok: boolean
  message: string
  isError: boolean
}

export function formatNum(v: number): string {
  if (!Number.isFinite(v)) return 'NaN'
  const abs = Math.abs(v)
  if (abs === 0) return '0.00'
  if (abs >= 1000) return v.toFixed(1)
  if (abs >= 10) return v.toFixed(2)
  if (abs >= 0.01) return v.toFixed(3)
  return v.toExponential(2)
}

export function renderOscilloscopeCanvas(
  canvas: HTMLCanvasElement,
  wrap: HTMLDivElement,
  params: PlotRenderParams
): void {
  const rect = wrap.getBoundingClientRect()
  const cssW = Math.max(120, Math.floor(rect.width))
  const cssH = Math.max(120, Math.floor(rect.height))
  const dpr = Math.min(window.devicePixelRatio || 1, 2.5)

  if (canvas.width !== Math.round(cssW * dpr) || canvas.height !== Math.round(cssH * dpr)) {
    canvas.width = Math.round(cssW * dpr)
    canvas.height = Math.round(cssH * dpr)
  }

  const ctx = canvas.getContext('2d')
  if (!ctx) return

  ctx.save()
  ctx.scale(dpr, dpr)

  const style = getComputedStyle(canvas)
  const bgColor = style.getPropertyValue('--bg').trim() || '#0f1419'
  const panelColor = style.getPropertyValue('--panel').trim() || '#161d24'
  const lineColor = style.getPropertyValue('--line').trim() || '#26323c'
  const lineStrong = style.getPropertyValue('--line-strong').trim() || '#34424e'
  const textColor = style.getPropertyValue('--text').trim() || '#e8e8e8'
  const textFaint = style.getPropertyValue('--text-faint').trim() || '#7d8a96'
  const monoFont =
    style.getPropertyValue('--mono').trim() || 'JetBrains Mono, Menlo, monospace'

  // Background fill (matte editorial surface, zero glow)
  ctx.fillStyle = bgColor
  ctx.fillRect(0, 0, cssW, cssH)

  const padL = 52
  const padR = 12
  const padT = 12
  const padB = 22
  const plotW = Math.max(20, cssW - padL - padR)
  const plotH = Math.max(20, cssH - padT - padB)

  ctx.fillStyle = panelColor
  ctx.fillRect(padL, padT, plotW, plotH)

  const { tMin, tMax, activeCurves, hasSelectedSignals, hoverPointer } = params
  const tSpan = Math.max(0.5, tMax - tMin)

  let yMin = Infinity
  let yMax = -Infinity
  for (const curve of activeCurves) {
    for (const p of curve.points) {
      if (p.v < yMin) yMin = p.v
      if (p.v > yMax) yMax = p.v
    }
  }

  if (!Number.isFinite(yMin) || !Number.isFinite(yMax)) {
    yMin = -1
    yMax = 1
  } else if (Math.abs(yMax - yMin) < 1e-6) {
    const pad = Math.max(0.5, Math.abs(yMax) * 0.2)
    yMin -= pad
    yMax += pad
  } else {
    const pad = (yMax - yMin) * 0.1
    yMin -= pad
    yMax += pad
  }
  const ySpan = Math.max(1e-6, yMax - yMin)

  const toX = (t: number) => padL + ((t - tMin) / tSpan) * plotW
  const toY = (v: number) => padT + (1 - (v - yMin) / ySpan) * plotH

  // Horizontal & vertical editorial gridlines
  ctx.strokeStyle = lineColor
  ctx.lineWidth = 1
  ctx.font = `10px ${monoFont}`
  ctx.fillStyle = textFaint

  const yTicks = 4
  ctx.textAlign = 'right'
  ctx.textBaseline = 'middle'
  for (let i = 0; i <= yTicks; i += 1) {
    const frac = i / yTicks
    const y = Math.round(padT + frac * plotH) + 0.5
    const val = yMax - frac * ySpan
    ctx.beginPath()
    ctx.moveTo(padL, y)
    ctx.lineTo(padL + plotW, y)
    ctx.stroke()
    ctx.fillText(formatNum(val), padL - 6, y)
  }

  // Zero reference line if visible
  if (yMin < 0 && yMax > 0) {
    const y0 = Math.round(toY(0)) + 0.5
    ctx.save()
    ctx.strokeStyle = lineStrong
    ctx.setLineDash([3, 3])
    ctx.beginPath()
    ctx.moveTo(padL, y0)
    ctx.lineTo(padL + plotW, y0)
    ctx.stroke()
    ctx.restore()
  }

  const xTicks = 5
  ctx.textAlign = 'center'
  ctx.textBaseline = 'top'
  for (let i = 0; i <= xTicks; i += 1) {
    const frac = i / xTicks
    const x = Math.round(padL + frac * plotW) + 0.5
    ctx.beginPath()
    ctx.moveTo(x, padT)
    ctx.lineTo(x, padT + plotH)
    ctx.stroke()
    const rel = -(1 - frac) * tSpan
    const lbl = Math.abs(rel) < 0.05 ? 'now' : `${rel.toFixed(1)}s`
    ctx.fillText(lbl, x, padT + plotH + 5)
  }

  ctx.strokeStyle = lineStrong
  ctx.strokeRect(padL + 0.5, padT + 0.5, plotW - 1, plotH - 1)

  // Clip & render curves
  ctx.save()
  ctx.beginPath()
  ctx.rect(padL + 1, padT + 1, plotW - 2, plotH - 2)
  ctx.clip()

  for (const curve of activeCurves) {
    if (curve.points.length === 0) continue
    ctx.save()
    ctx.strokeStyle = curve.color
    ctx.lineWidth = curve.dashed ? 1.8 : 1.65
    ctx.lineJoin = 'round'
    ctx.lineCap = 'round'
    if (curve.dashed) {
      ctx.setLineDash([6, 4])
    }
    ctx.beginPath()
    curve.points.forEach((pt, idx) => {
      const px = toX(pt.t)
      const py = toY(pt.v)
      if (idx === 0) ctx.moveTo(px, py)
      else ctx.lineTo(px, py)
    })
    ctx.stroke()
    ctx.restore()
  }

  ctx.restore()

  // Empty state guidance
  if (activeCurves.length === 0 || activeCurves.every((c) => c.points.length === 0)) {
    ctx.fillStyle = textFaint
    ctx.textAlign = 'center'
    ctx.textBaseline = 'middle'
    ctx.font = `11px ${monoFont}`
    ctx.fillText(
      !hasSelectedSignals
        ? '在上方信号浏览器中勾选 1~6 条曲线开始实时绘图'
        : '等待遥测流或点击「推送 SDK 测试波形」...',
      padL + plotW * 0.5,
      padT + plotH * 0.5
    )
  }

  // Interactive Hover Crosshair + Multi-Curve Readout Card
  if (
    hoverPointer &&
    hoverPointer.x >= padL &&
    hoverPointer.x <= padL + plotW &&
    hoverPointer.y >= padT &&
    hoverPointer.y <= padT + plotH &&
    activeCurves.length > 0
  ) {
    const hoverT = tMin + ((hoverPointer.x - padL) / plotW) * tSpan
    const cx = Math.round(hoverPointer.x) + 0.5
    const cy = Math.round(hoverPointer.y) + 0.5

    ctx.save()
    ctx.strokeStyle = lineStrong
    ctx.lineWidth = 1
    ctx.setLineDash([3, 3])
    ctx.beginPath()
    ctx.moveTo(cx, padT)
    ctx.lineTo(cx, padT + plotH)
    ctx.moveTo(padL, cy)
    ctx.lineTo(padL + plotW, cy)
    ctx.stroke()
    ctx.restore()

    const rows: Array<{ name: string; color: string; value: number; dashed: boolean }> = []
    for (const curve of activeCurves) {
      const val = sampleAtTime(curve.points, hoverT)
      if (val === null || !Number.isFinite(val)) continue
      rows.push({ name: curve.name, color: curve.color, value: val, dashed: curve.dashed })
      const py = toY(val)
      if (py >= padT && py <= padT + plotH) {
        ctx.beginPath()
        ctx.arc(hoverPointer.x, py, 3.2, 0, Math.PI * 2)
        ctx.fillStyle = curve.color
        ctx.fill()
        ctx.strokeStyle = panelColor
        ctx.lineWidth = 1.2
        ctx.stroke()
      }
    }

    if (rows.length > 0) {
      const relStr = `t = ${(hoverT - tMax).toFixed(2)}s`
      const dateObj = new Date(hoverT * 1000)
      const clockStr = Number.isFinite(dateObj.getTime())
        ? `${String(dateObj.getHours()).padStart(2, '0')}:${String(dateObj.getMinutes()).padStart(2, '0')}:${String(dateObj.getSeconds()).padStart(2, '0')}.${String(Math.floor(dateObj.getMilliseconds() / 10)).padStart(2, '0')}`
        : ''
      const header = clockStr ? `${relStr}  (${clockStr})` : relStr

      ctx.font = `10px ${monoFont}`
      let maxW = ctx.measureText(header).width
      const formattedRows = rows.map((r) => {
        const valText = formatNum(r.value)
        const line = `${r.name}: ${valText}`
        maxW = Math.max(maxW, ctx.measureText(line).width + 14)
        return { ...r, valText }
      })

      const boxW = Math.min(plotW - 12, Math.ceil(maxW + 16))
      const rowH = 14
      const boxH = 20 + formattedRows.length * rowH + 6
      let bx = hoverPointer.x + 10
      if (bx + boxW > padL + plotW - 4) {
        bx = Math.max(padL + 4, hoverPointer.x - boxW - 10)
      }
      let by = padT + 8
      if (by + boxH > padT + plotH - 4) {
        by = Math.max(padT + 4, padT + plotH - boxH - 4)
      }

      ctx.fillStyle = bgColor
      ctx.globalAlpha = 0.94
      ctx.fillRect(bx, by, boxW, boxH)
      ctx.globalAlpha = 1
      ctx.strokeStyle = lineStrong
      ctx.lineWidth = 1
      ctx.strokeRect(bx + 0.5, by + 0.5, boxW - 1, boxH - 1)

      ctx.textAlign = 'left'
      ctx.textBaseline = 'top'
      ctx.fillStyle = textFaint
      ctx.fillText(header, bx + 8, by + 6)

      formattedRows.forEach((r, idx) => {
        const ry = by + 20 + idx * rowH
        ctx.fillStyle = r.color
        if (r.dashed) {
          ctx.fillRect(bx + 8, ry + 4, 3, 2)
          ctx.fillRect(bx + 12, ry + 4, 3, 2)
        } else {
          ctx.fillRect(bx + 8, ry + 3, 7, 4)
        }
        ctx.fillStyle = textColor
        ctx.fillText(`${r.name}: ${r.valText}`, bx + 20, ry)
      })
    }
  }

  ctx.restore()
}

export function exportSeriesToCsv(params: ExportCsvParams): ExportCsvResult {
  const { selectedSignals, seriesBuffers, derivedPoints, formulaText, tMin, tMax } = params
  if (selectedSignals.length === 0) {
    return { ok: false, message: '请先选择至少 1 条信号曲线', isError: true }
  }

  const timeSet = new Set<number>()
  for (const name of selectedSignals) {
    const arr = seriesBuffers.get(name) ?? []
    for (const pt of arr) {
      if (pt.t >= tMin && pt.t <= tMax) {
        timeSet.add(Number(pt.t.toFixed(4)))
      }
    }
  }
  const times = Array.from(timeSet).sort((a, b) => a - b)
  if (times.length === 0) {
    return { ok: false, message: '当前时间窗口内暂无可导出的采样点', isError: true }
  }

  const hasDerived = derivedPoints.length > 0 && Boolean(formulaText.trim())
  const escapeCsv = (s: string) =>
    s.includes(',') || s.includes('"') || s.includes('\n') ? `"${s.replace(/"/g, '""')}"` : s

  const headers = ['timestamp_s', 'rel_time_s', ...selectedSignals]
  if (hasDerived) headers.push(`derived(${formulaText.trim()})`)

  const lines: string[] = [headers.map(escapeCsv).join(',')]
  for (const t of times) {
    const row: string[] = [t.toFixed(4), (t - tMax).toFixed(4)]
    for (const name of selectedSignals) {
      const val = sampleAtTime(seriesBuffers.get(name) ?? [], t)
      row.push(val !== null && Number.isFinite(val) ? val.toFixed(6) : '')
    }
    if (hasDerived) {
      const dv = sampleAtTime(derivedPoints, t)
      row.push(dv !== null && Number.isFinite(dv) ? dv.toFixed(6) : '')
    }
    lines.push(row.join(','))
  }

  const csv = `\uFEFF${lines.join('\n')}\n`
  const blob = new Blob([csv], { type: 'text/csv;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const a = document.createElement('a')
  a.href = url
  a.download = `robostudio-signals-${new Date().toISOString().replace(/[:.]/g, '-').slice(0, 19)}.csv`
  a.click()
  URL.revokeObjectURL(url)
  return {
    ok: true,
    message: `已导出 CSV (${times.length} 行 × ${selectedSignals.length} 通道)`,
    isError: false
  }
}
