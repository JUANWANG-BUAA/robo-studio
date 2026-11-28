<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { studioStream } from '../sdk/binaryClient'
import type { JointStatesPayload, TelemetryTimelinePayload } from '../sdk/types'

interface PlotSample {
  t: number
  v: number
}

type WindowChoice = '10' | '30' | '60' | 'all'

// Editorial high-contrast curve palette (Ink + Serif Console)
const CURVE_PALETTE = [
  '#c2593f',
  '#2f6f5e',
  '#3c6496',
  '#b5822a',
  '#7c4f8a',
  '#3d7c98'
] as const

const DERIVED_COLOR = '#c2593f'
const MAX_POINTS_PER_SERIES = 1800
const DEFAULT_PREFERRED_SIGNALS = ['slam/vx', 'slam/ate_m', 'arm/shoulder_pan']
const FORMULA_PRESETS = ['a - b', 'abs(a)', 'a * 57.2958', 'sqrt(a*a + b*b)', 'diff(a)'] as const

// ==================== Safe Recursive-Descent Math Parser (Zero eval / Zero new Function) ====================

type TokenKind = 'num' | 'ident' | 'op' | 'lparen' | 'rparen' | 'comma' | 'eof'

interface MathToken {
  kind: TokenKind
  text: string
  num?: number
}

type MathAstNode =
  | { type: 'num'; value: number }
  | { type: 'var'; name: string }
  | { type: 'unary'; op: '+' | '-'; arg: MathAstNode }
  | { type: 'binary'; op: '+' | '-' | '*' | '/' | '^'; left: MathAstNode; right: MathAstNode }
  | { type: 'call'; name: string; args: MathAstNode[] }

interface EvalSeriesFrame {
  t: number
  a: number
  b: number
  c: number
}

function tokenizeMath(input: string): MathToken[] {
  const tokens: MathToken[] = []
  let i = 0
  const n = input.length

  while (i < n) {
    const ch = input[i]
    if (ch === ' ' || ch === '\t' || ch === '\r' || ch === '\n') {
      i += 1
      continue
    }
    if ((ch >= '0' && ch <= '9') || (ch === '.' && i + 1 < n && input[i + 1] >= '0' && input[i + 1] <= '9')) {
      const start = i
      let hasDot = ch === '.'
      i += 1
      while (i < n) {
        const c = input[i]
        if (c >= '0' && c <= '9') {
          i += 1
        } else if (c === '.' && !hasDot) {
          hasDot = true
          i += 1
        } else {
          break
        }
      }
      if (i < n && (input[i] === 'e' || input[i] === 'E')) {
        const expStart = i
        i += 1
        if (i < n && (input[i] === '+' || input[i] === '-')) i += 1
        const digitsStart = i
        while (i < n && input[i] >= '0' && input[i] <= '9') i += 1
        if (i === digitsStart) {
          i = expStart
        }
      }
      const text = input.slice(start, i)
      const num = Number(text)
      if (!Number.isFinite(num)) {
        throw new Error(`非法数字: ${text}`)
      }
      tokens.push({ kind: 'num', text, num })
      continue
    }
    if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || ch === '_') {
      const start = i
      i += 1
      while (
        i < n &&
        ((input[i] >= 'a' && input[i] <= 'z') ||
          (input[i] >= 'A' && input[i] <= 'Z') ||
          (input[i] >= '0' && input[i] <= '9') ||
          input[i] === '_')
      ) {
        i += 1
      }
      tokens.push({ kind: 'ident', text: input.slice(start, i).toLowerCase() })
      continue
    }
    if (ch === '+' || ch === '-' || ch === '*' || ch === '/' || ch === '^') {
      tokens.push({ kind: 'op', text: ch })
      i += 1
      continue
    }
    if (ch === '(') {
      tokens.push({ kind: 'lparen', text: ch })
      i += 1
      continue
    }
    if (ch === ')') {
      tokens.push({ kind: 'rparen', text: ch })
      i += 1
      continue
    }
    if (ch === ',') {
      tokens.push({ kind: 'comma', text: ch })
      i += 1
      continue
    }
    throw new Error(`不支持的字符: "${ch}"`)
  }

  tokens.push({ kind: 'eof', text: '' })
  return tokens
}

function parseMathExpression(input: string): MathAstNode {
  const tokens = tokenizeMath(input)
  let pos = 0

  function peek(): MathToken {
    return tokens[pos] ?? tokens[tokens.length - 1]
  }

  function consume(): MathToken {
    const tok = peek()
    if (pos < tokens.length - 1) pos += 1
    return tok
  }

  function parseExpr(): MathAstNode {
    let node = parseTerm()
    while (peek().kind === 'op' && (peek().text === '+' || peek().text === '-')) {
      const op = consume().text as '+' | '-'
      const right = parseTerm()
      node = { type: 'binary', op, left: node, right }
    }
    return node
  }

  function parseTerm(): MathAstNode {
    let node = parseUnary()
    while (peek().kind === 'op' && (peek().text === '*' || peek().text === '/')) {
      const op = consume().text as '*' | '/'
      const right = parseUnary()
      node = { type: 'binary', op, left: node, right }
    }
    return node
  }

  function parseUnary(): MathAstNode {
    if (peek().kind === 'op' && (peek().text === '+' || peek().text === '-')) {
      const op = consume().text as '+' | '-'
      return { type: 'unary', op, arg: parseUnary() }
    }
    return parsePower()
  }

  function parsePower(): MathAstNode {
    const base = parsePrimary()
    if (peek().kind === 'op' && peek().text === '^') {
      consume()
      const exp = parseUnary()
      return { type: 'binary', op: '^', left: base, right: exp }
    }
    return base
  }

  function parsePrimary(): MathAstNode {
    const tok = peek()
    if (tok.kind === 'num') {
      consume()
      return { type: 'num', value: tok.num ?? 0 }
    }
    if (tok.kind === 'ident') {
      consume()
      if (peek().kind === 'lparen') {
        consume()
        const args: MathAstNode[] = []
        if (peek().kind !== 'rparen') {
          args.push(parseExpr())
          while (peek().kind === 'comma') {
            consume()
            args.push(parseExpr())
          }
        }
        if (peek().kind !== 'rparen') {
          throw new Error(`函数 ${tok.text}() 缺少右括号`)
        }
        consume()
        return { type: 'call', name: tok.text, args }
      }
      return { type: 'var', name: tok.text }
    }
    if (tok.kind === 'lparen') {
      consume()
      const inner = parseExpr()
      if (peek().kind !== 'rparen') {
        throw new Error('缺少右括号 ")"')
      }
      consume()
      return inner
    }
    throw new Error(`意外符号: "${tok.text || 'EOF'}"`)
  }

  const ast = parseExpr()
  if (peek().kind !== 'eof') {
    throw new Error(`多余符号: "${peek().text}"`)
  }
  return ast
}

function evalAstAt(node: MathAstNode, frames: EvalSeriesFrame[], idx: number): number {
  const frame = frames[idx]
  switch (node.type) {
    case 'num':
      return node.value
    case 'var': {
      if (node.name === 'a') return frame.a
      if (node.name === 'b') return frame.b
      if (node.name === 'c') return frame.c
      if (node.name === 'pi') return Math.PI
      if (node.name === 'e') return Math.E
      throw new Error(`未知变量 "${node.name}"（可用 a, b, c, pi, e）`)
    }
    case 'unary': {
      const val = evalAstAt(node.arg, frames, idx)
      return node.op === '-' ? -val : val
    }
    case 'binary': {
      const l = evalAstAt(node.left, frames, idx)
      const r = evalAstAt(node.right, frames, idx)
      switch (node.op) {
        case '+':
          return l + r
        case '-':
          return l - r
        case '*':
          return l * r
        case '/':
          return Math.abs(r) < 1e-12 ? NaN : l / r
        case '^':
          return Math.pow(l, r)
      }
      return NaN
    }
    case 'call': {
      const fn = node.name
      if (fn === 'diff') {
        if (node.args.length !== 1) throw new Error('diff(x) 需要 1 个参数')
        if (idx <= 0) return 0
        const cur = evalAstAt(node.args[0], frames, idx)
        const prev = evalAstAt(node.args[0], frames, idx - 1)
        const dt = frames[idx].t - frames[idx - 1].t
        return dt > 1e-5 ? (cur - prev) / dt : 0
      }
      const vals = node.args.map((a) => evalAstAt(a, frames, idx))
      switch (fn) {
        case 'abs':
          return Math.abs(vals[0] ?? NaN)
        case 'sqrt':
          return Math.sqrt(Math.max(0, vals[0] ?? 0))
        case 'sin':
          return Math.sin(vals[0] ?? NaN)
        case 'cos':
          return Math.cos(vals[0] ?? NaN)
        case 'tan':
          return Math.tan(vals[0] ?? NaN)
        case 'exp':
          return Math.exp(vals[0] ?? NaN)
        case 'log':
        case 'ln':
          return (vals[0] ?? 0) > 0 ? Math.log(vals[0]) : NaN
        case 'floor':
          return Math.floor(vals[0] ?? NaN)
        case 'ceil':
          return Math.ceil(vals[0] ?? NaN)
        case 'round':
          return Math.round(vals[0] ?? NaN)
        case 'min':
          return vals.length >= 2 ? Math.min(vals[0], vals[1]) : (vals[0] ?? NaN)
        case 'max':
          return vals.length >= 2 ? Math.max(vals[0], vals[1]) : (vals[0] ?? NaN)
        case 'clamp':
          if (vals.length < 3) throw new Error('clamp(x, lo, hi) 需要 3 个参数')
          return Math.min(vals[2], Math.max(vals[1], vals[0]))
        default:
          throw new Error(`不支持的函数 "${fn}()"`)
      }
    }
  }
}

// ==================== Component Reactive State ====================

const canvasWrapRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)

const searchQuery = ref('')
const windowChoice = ref<WindowChoice>('30')
const paused = ref(false)
const frozenNowSec = ref(0)
const formulaText = ref('')
const formulaError = ref('')
const pushingBurst = ref(false)
const actionFeedback = ref('')
const actionError = ref(false)
const httpBusOnline = ref(false)

// Signal ring buffers kept in a non-reactive Map for 60 FPS zero-GC rendering;
// metadata version bumps only when keys/values update.
const seriesBuffers = new Map<string, PlotSample[]>()
const lastServerTsMap = new Map<string, number>()
const signalListVersion = ref(0)
const selectedSignals = ref<string[]>([])
const userTouchedSelection = ref(false)

// Hover state (CSS coordinates inside canvas)
const hoverPointer = ref<{ x: number; y: number } | null>(null)

let unsubTelemetry: (() => void) | null = null
let unsubJoints: (() => void) | null = null
let pollTimer: number | null = null
let burstTimer: number | null = null
let feedbackTimer: number | null = null
let resizeObserver: ResizeObserver | null = null
let rafHandle: number | null = null
let dirtyDraw = true

let prevYawSample: { t: number; yawDeg: number } | null = null

function setFeedback(msg: string, isError = false): void {
  actionFeedback.value = msg
  actionError.value = isError
  if (feedbackTimer !== null) window.clearTimeout(feedbackTimer)
  feedbackTimer = window.setTimeout(() => {
    actionFeedback.value = ''
    actionError.value = false
    feedbackTimer = null
  }, 3000)
}

function appendSample(name: string, t: number, v: number): void {
  if (!Number.isFinite(t) || !Number.isFinite(v)) return
  let arr = seriesBuffers.get(name)
  if (!arr) {
    arr = []
    seriesBuffers.set(name, arr)
  }
  const last = arr[arr.length - 1]
  if (last && t <= last.t) {
    // Allow overwriting exact same timestamp or advance slightly for monotonic plotting
    if (Math.abs(t - last.t) < 1e-4) {
      last.v = v
      return
    }
    return
  }
  arr.push({ t, v })
  if (arr.length > MAX_POINTS_PER_SERIES) {
    arr.splice(0, arr.length - MAX_POINTS_PER_SERIES)
  }
}

function ensureDefaultSelection(): void {
  if (userTouchedSelection.value || selectedSignals.value.length >= 3) return
  const available = Array.from(seriesBuffers.keys())
  if (available.length === 0) return

  const next = [...selectedSignals.value]
  for (const pref of DEFAULT_PREFERRED_SIGNALS) {
    if (next.length >= 3) break
    if (seriesBuffers.has(pref) && !next.includes(pref)) {
      next.push(pref)
    }
  }
  for (const key of available) {
    if (next.length >= 3) break
    if (!next.includes(key)) {
      next.push(key)
    }
  }
  if (next.length !== selectedSignals.value.length) {
    selectedSignals.value = next
  }
}

function ingestTelemetryFrame(payload: TelemetryTimelinePayload): void {
  const nowSec = Date.now() / 1000
  const m = payload.metrics
  const rawMetrics = m as unknown as Record<string, unknown>
  const pgStats = studioStream.latestPoseGraph.value?.stats

  const vx = typeof rawMetrics.vx === 'number' && Number.isFinite(rawMetrics.vx) ? rawMetrics.vx : m.speed_mps
  let yawRate =
    typeof rawMetrics.yaw_rate === 'number' && Number.isFinite(rawMetrics.yaw_rate)
      ? rawMetrics.yaw_rate
      : NaN

  if (!Number.isFinite(yawRate)) {
    if (prevYawSample && nowSec - prevYawSample.t > 0.015) {
      let dDeg = m.yaw_deg - prevYawSample.yawDeg
      if (dDeg > 180) dDeg -= 360
      if (dDeg < -180) dDeg += 360
      yawRate = ((dDeg * Math.PI) / 180) / (nowSec - prevYawSample.t)
    } else {
      yawRate = studioStream.latestVla.value?.action_chunk?.[0]?.yaw_rate ?? 0
    }
  }
  prevYawSample = { t: nowSec, yawDeg: m.yaw_deg }

  const ateM = pgStats?.ate_rmse_m ?? m.ate_rmse_m ?? 0
  const loopClosures = pgStats?.loop_closures ?? 0

  appendSample('slam/vx', nowSec, vx)
  appendSample('slam/yaw_rate', nowSec, yawRate)
  appendSample('slam/ate_m', nowSec, ateM)
  appendSample('slam/loop_closures', nowSec, loopClosures)
  appendSample('slam/degeneracy', nowSec, pgStats?.degeneracy ?? m.degeneracy ?? 0)
  appendSample('slam/scan_hz', nowSec, m.scan_hz ?? 0)
  if (Number.isFinite(m.battery_v) && m.battery_v > 0) {
    appendSample('chassis/battery_v', nowSec, m.battery_v)
  }

  ensureDefaultSelection()
  signalListVersion.value += 1
  scheduleDraw()
}

function ingestJointFrame(payload: JointStatesPayload): void {
  const nowSec = Date.now() / 1000
  const count = payload.names.length
  for (let i = 0; i < count; i += 1) {
    const name = payload.names[i]
    if (!name) continue
    const pos = payload.positions[i]
    if (typeof pos === 'number' && Number.isFinite(pos)) {
      appendSample(`arm/${name}`, nowSec, pos)
    }
    const eff = payload.efforts[i]
    if (typeof eff === 'number' && Number.isFinite(eff)) {
      appendSample(`arm_effort/${name}`, nowSec, eff)
    }
  }

  ensureDefaultSelection()
  signalListVersion.value += 1
  scheduleDraw()
}

async function pollServerSignals(): Promise<void> {
  const res = await studioStream.fetchSignals(400)
  if (!res) {
    httpBusOnline.value = false
    return
  }
  httpBusOnline.value = true
  const entries = Object.entries(res.series)
  if (entries.length === 0) return

  const nowSec = Date.now() / 1000
  let updated = false

  for (const [name, pts] of entries) {
    if (pts.length === 0) continue
    const maxRawNs = pts[pts.length - 1].ts_ns
    const prevRawNs = lastServerTsMap.get(name)
    if (prevRawNs !== undefined && maxRawNs <= prevRawNs && seriesBuffers.has(name)) {
      continue
    }
    lastServerTsMap.set(name, maxRawNs)

    // Align timestamps: recent Unix epoch timestamps map directly; synthetic/bag relative
    // timestamps anchor cleanly to wall-clock while preserving exact delta spacing.
    const maxRawSec = maxRawNs / 1e9
    const isRecentEpoch = maxRawSec > 1_577_836_800 && Math.abs(nowSec - maxRawSec) < 86_400

    for (const pt of pts) {
      const ptSec = isRecentEpoch ? pt.ts_ns / 1e9 : nowSec - (maxRawNs - pt.ts_ns) / 1e9
      appendSample(name, ptSec, pt.value)
    }
    updated = true
  }

  if (updated) {
    ensureDefaultSelection()
    signalListVersion.value += 1
    scheduleDraw()
  }
}

// ==================== Signal Browser Computeds ====================

interface SignalChipItem {
  name: string
  lastValue: number
  selectedIndex: number
  color: string | null
  count: number
}

const allSignals = computed<SignalChipItem[]>(() => {
  void signalListVersion.value
  const names = Array.from(seriesBuffers.keys()).sort((a, b) => a.localeCompare(b))
  return names.map((name) => {
    const arr = seriesBuffers.get(name) ?? []
    const last = arr.length > 0 ? arr[arr.length - 1].v : 0
    const selectedIndex = selectedSignals.value.indexOf(name)
    return {
      name,
      lastValue: last,
      selectedIndex,
      color: selectedIndex >= 0 ? CURVE_PALETTE[selectedIndex % CURVE_PALETTE.length] : null,
      count: arr.length
    }
  })
})

const filteredSignals = computed<SignalChipItem[]>(() => {
  const q = searchQuery.value.trim().toLowerCase()
  if (!q) return allSignals.value
  return allSignals.value.filter((s) => s.name.toLowerCase().includes(q))
})

const compiledFormula = computed<MathAstNode | null>(() => {
  const expr = formulaText.value.trim()
  if (!expr) {
    formulaError.value = ''
    return null
  }
  try {
    const ast = parseMathExpression(expr)
    formulaError.value = ''
    return ast
  } catch (err) {
    formulaError.value = err instanceof Error ? err.message : '公式语法错误'
    return null
  }
})

function toggleSignal(name: string): void {
  userTouchedSelection.value = true
  const idx = selectedSignals.value.indexOf(name)
  if (idx >= 0) {
    selectedSignals.value = selectedSignals.value.filter((s) => s !== name)
  } else {
    selectedSignals.value = [...selectedSignals.value, name]
  }
  scheduleDraw()
}

function clearSelection(): void {
  userTouchedSelection.value = true
  selectedSignals.value = []
  scheduleDraw()
}

function togglePause(): void {
  if (!paused.value) {
    frozenNowSec.value = getLatestTimestampSec()
    paused.value = true
  } else {
    paused.value = false
  }
  scheduleDraw()
}

function applyFormulaPreset(expr: string): void {
  formulaText.value = expr
  scheduleDraw()
}

function formatNum(v: number): string {
  if (!Number.isFinite(v)) return 'NaN'
  const abs = Math.abs(v)
  if (abs === 0) return '0.00'
  if (abs >= 1000) return v.toFixed(1)
  if (abs >= 10) return v.toFixed(2)
  if (abs >= 0.01) return v.toFixed(3)
  return v.toExponential(2)
}

function getLatestTimestampSec(): number {
  let maxT = 0
  for (const name of selectedSignals.value) {
    const arr = seriesBuffers.get(name)
    if (arr && arr.length > 0) {
      maxT = Math.max(maxT, arr[arr.length - 1].t)
    }
  }
  if (maxT > 0) return maxT
  for (const arr of seriesBuffers.values()) {
    if (arr.length > 0) {
      maxT = Math.max(maxT, arr[arr.length - 1].t)
    }
  }
  return maxT > 0 ? maxT : Date.now() / 1000
}

function getTimeBounds(): { tMin: number; tMax: number } {
  const tMax = paused.value && frozenNowSec.value > 0 ? frozenNowSec.value : getLatestTimestampSec()
  if (windowChoice.value !== 'all') {
    const span = Number(windowChoice.value) || 30
    return { tMin: tMax - span, tMax }
  }
  let earliest = Infinity
  for (const name of selectedSignals.value) {
    const arr = seriesBuffers.get(name)
    if (arr && arr.length > 0) {
      earliest = Math.min(earliest, arr[0].t)
    }
  }
  if (!Number.isFinite(earliest) || earliest >= tMax) {
    return { tMin: tMax - 10, tMax }
  }
  return { tMin: earliest, tMax }
}

function sampleAtTime(arr: PlotSample[], t: number): number | null {
  if (arr.length === 0) return null
  if (t < arr[0].t - 0.5 || t > arr[arr.length - 1].t + 0.5) return null
  if (t <= arr[0].t) return arr[0].v
  if (t >= arr[arr.length - 1].t) return arr[arr.length - 1].v

  let lo = 0
  let hi = arr.length - 1
  while (lo + 1 < hi) {
    const mid = (lo + hi) >> 1
    if (arr[mid].t <= t) lo = mid
    else hi = mid
  }
  const p0 = arr[lo]
  const p1 = arr[hi]
  const dt = p1.t - p0.t
  if (dt <= 1e-6) return p1.v
  const alpha = (t - p0.t) / dt
  return p0.v + (p1.v - p0.v) * alpha
}

function computeDerivedSeries(tMin: number, tMax: number): PlotSample[] {
  const ast = compiledFormula.value
  if (!ast || selectedSignals.value.length === 0) return []

  const sigA = seriesBuffers.get(selectedSignals.value[0]) ?? []
  const sigB = selectedSignals.value[1] ? (seriesBuffers.get(selectedSignals.value[1]) ?? []) : []
  const sigC = selectedSignals.value[2] ? (seriesBuffers.get(selectedSignals.value[2]) ?? []) : []

  const base = sigA.filter((p) => p.t >= tMin && p.t <= tMax)
  if (base.length === 0) return []

  const frames: EvalSeriesFrame[] = base.map((p) => ({
    t: p.t,
    a: p.v,
    b: sampleAtTime(sigB, p.t) ?? 0,
    c: sampleAtTime(sigC, p.t) ?? 0
  }))

  const out: PlotSample[] = []
  try {
    for (let i = 0; i < frames.length; i += 1) {
      const val = evalAstAt(ast, frames, i)
      if (Number.isFinite(val)) {
        out.push({ t: frames[i].t, v: val })
      }
    }
    formulaError.value = ''
  } catch (err) {
    formulaError.value = err instanceof Error ? err.message : '公式求值错误'
    return []
  }
  return out
}

// ==================== High-DPI Multi-Curve Canvas Renderer ====================

function scheduleDraw(): void {
  dirtyDraw = true
  if (rafHandle !== null) return
  rafHandle = window.requestAnimationFrame(() => {
    rafHandle = null
    if (dirtyDraw) {
      dirtyDraw = false
      drawCanvas()
    }
  })
}

function drawCanvas(): void {
  const canvas = canvasRef.value
  const wrap = canvasWrapRef.value
  if (!canvas || !wrap) return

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

  // Plot area inner frame
  ctx.fillStyle = panelColor
  ctx.fillRect(padL, padT, plotW, plotH)

  const { tMin, tMax } = getTimeBounds()
  const tSpan = Math.max(0.5, tMax - tMin)

  // Collect visible series slices
  const activeCurves: Array<{ name: string; color: string; points: PlotSample[]; dashed: boolean }> = []
  let yMin = Infinity
  let yMax = -Infinity

  selectedSignals.value.forEach((name, idx) => {
    const raw = seriesBuffers.get(name) ?? []
    const pts = raw.filter((p) => p.t >= tMin - 0.25 && p.t <= tMax + 0.05)
    for (const p of pts) {
      if (p.v < yMin) yMin = p.v
      if (p.v > yMax) yMax = p.v
    }
    activeCurves.push({
      name,
      color: CURVE_PALETTE[idx % CURVE_PALETTE.length],
      points: pts,
      dashed: false
    })
  })

  const derivedPts = computeDerivedSeries(tMin, tMax)
  if (derivedPts.length > 0) {
    for (const p of derivedPts) {
      if (p.v < yMin) yMin = p.v
      if (p.v > yMax) yMax = p.v
    }
    activeCurves.push({
      name: `f(a,b): ${formulaText.value.trim()}`,
      color: DERIVED_COLOR,
      points: derivedPts,
      dashed: true
    })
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

  // Border around plot area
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
      selectedSignals.value.length === 0
        ? '在上方信号浏览器中勾选 1~6 条曲线开始实时绘图'
        : '等待遥测流或点击「推送 SDK 测试波形」...',
      padL + plotW * 0.5,
      padT + plotH * 0.5
    )
  }

  // Interactive Hover Crosshair + Multi-Curve Readout Card
  const ptr = hoverPointer.value
  if (
    ptr &&
    ptr.x >= padL &&
    ptr.x <= padL + plotW &&
    ptr.y >= padT &&
    ptr.y <= padT + plotH &&
    activeCurves.length > 0
  ) {
    const hoverT = tMin + ((ptr.x - padL) / plotW) * tSpan
    const cx = Math.round(ptr.x) + 0.5
    const cy = Math.round(ptr.y) + 0.5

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
        ctx.arc(ptr.x, py, 3.2, 0, Math.PI * 2)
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
      let bx = ptr.x + 10
      if (bx + boxW > padL + plotW - 4) {
        bx = Math.max(padL + 4, ptr.x - boxW - 10)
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

function onCanvasPointerMove(e: PointerEvent): void {
  const canvas = canvasRef.value
  if (!canvas) return
  const rect = canvas.getBoundingClientRect()
  hoverPointer.value = {
    x: e.clientX - rect.left,
    y: e.clientY - rect.top
  }
  scheduleDraw()
}

function onCanvasPointerLeave(): void {
  hoverPointer.value = null
  scheduleDraw()
}

// ==================== Actions: SDK Synthetic Burst & CSV Export ====================

async function pushSdkTestBurst(): Promise<void> {
  if (pushingBurst.value) return
  pushingBurst.value = true
  actionFeedback.value = ''
  actionError.value = false

  const totalSteps = 12
  let step = 0
  const phaseOffset = (Date.now() % 10_000) / 1000

  const sendOne = async (): Promise<boolean> => {
    const t = step * 0.15
    const policyLoss = Number((0.32 * Math.exp(-t * 0.55) + 0.03 + 0.014 * Math.sin(t * 4.5 + phaseOffset)).toFixed(4))
    const reward = Number((0.25 + 0.72 * (1 - Math.exp(-t * 0.65)) + 0.04 * Math.cos(t * 3.2 + phaseOffset)).toFixed(4))
    const ctrlLatency = Number((8.4 + 2.1 * Math.sin(t * 5.0 + phaseOffset) + 0.9 * Math.cos(t * 11.0)).toFixed(2))
    const res = await studioStream.ingestScalars({
      'sdk/policy_loss': policyLoss,
      'sdk/reward': reward,
      'sdk/ctrl_latency_ms': ctrlLatency
    })
    return res.ok
  }

  try {
    const firstOk = await sendOne()
    if (!firstOk) {
      setFeedback('POST /api/ingest/scalars 未就绪（等待后端支持 Wave 2 接口）', true)
      pushingBurst.value = false
      return
    }
    step += 1

    // Auto-select SDK test signals so the user immediately sees the curves animate
    const targetNames = ['sdk/policy_loss', 'sdk/reward', 'sdk/ctrl_latency_ms']
    const merged = [...selectedSignals.value]
    for (const n of targetNames) {
      if (!merged.includes(n)) merged.push(n)
    }
    selectedSignals.value = merged.slice(-6)
    userTouchedSelection.value = true
    void pollServerSignals()

    await new Promise<void>((resolve) => {
      burstTimer = window.setInterval(() => {
        if (step >= totalSteps) {
          if (burstTimer !== null) {
            window.clearInterval(burstTimer)
            burstTimer = null
          }
          resolve()
          return
        }
        step += 1
        void sendOne()
      }, 75)
    })

    await pollServerSignals()
    setFeedback(`已推送 ${totalSteps} 帧 SDK 测试波形 (policy_loss / reward / latency)`)
  } finally {
    pushingBurst.value = false
  }
}

function exportCsv(): void {
  if (selectedSignals.value.length === 0) {
    setFeedback('请先选择至少 1 条信号曲线', true)
    return
  }

  const { tMin, tMax } = getTimeBounds()
  const timeSet = new Set<number>()
  for (const name of selectedSignals.value) {
    const arr = seriesBuffers.get(name) ?? []
    for (const pt of arr) {
      if (pt.t >= tMin && pt.t <= tMax) {
        timeSet.add(Number(pt.t.toFixed(4)))
      }
    }
  }
  const times = Array.from(timeSet).sort((a, b) => a - b)
  if (times.length === 0) {
    setFeedback('当前时间窗口内暂无可导出的采样点', true)
    return
  }

  const derived = computeDerivedSeries(tMin, tMax)
  const hasDerived = derived.length > 0 && Boolean(formulaText.value.trim())

  const escapeCsv = (s: string) =>
    s.includes(',') || s.includes('"') || s.includes('\n') ? `"${s.replace(/"/g, '""')}"` : s

  const headers = ['timestamp_s', 'rel_time_s', ...selectedSignals.value]
  if (hasDerived) {
    headers.push(`derived(${formulaText.value.trim()})`)
  }

  const lines: string[] = [headers.map(escapeCsv).join(',')]
  for (const t of times) {
    const row: string[] = [t.toFixed(4), (t - tMax).toFixed(4)]
    for (const name of selectedSignals.value) {
      const val = sampleAtTime(seriesBuffers.get(name) ?? [], t)
      row.push(val !== null && Number.isFinite(val) ? val.toFixed(6) : '')
    }
    if (hasDerived) {
      const dv = sampleAtTime(derived, t)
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
  setFeedback(`已导出 CSV (${times.length} 行 × ${selectedSignals.value.length} 通道)`)
}

watch([windowChoice, formulaText], () => {
  scheduleDraw()
})

onMounted(() => {
  if (studioStream.latestTelemetry.value) {
    ingestTelemetryFrame(studioStream.latestTelemetry.value)
  }
  if (studioStream.latestJointStates.value) {
    ingestJointFrame(studioStream.latestJointStates.value)
  }

  unsubTelemetry = studioStream.on('telemetry', ingestTelemetryFrame)
  unsubJoints = studioStream.on('jointStates', ingestJointFrame)

  void pollServerSignals()
  pollTimer = window.setInterval(() => {
    void pollServerSignals()
  }, 300)

  if (canvasWrapRef.value && typeof ResizeObserver !== 'undefined') {
    resizeObserver = new ResizeObserver(() => {
      scheduleDraw()
    })
    resizeObserver.observe(canvasWrapRef.value)
  }
  scheduleDraw()
})

onBeforeUnmount(() => {
  unsubTelemetry?.()
  unsubJoints?.()
  if (pollTimer !== null) window.clearInterval(pollTimer)
  if (burstTimer !== null) window.clearInterval(burstTimer)
  if (feedbackTimer !== null) window.clearTimeout(feedbackTimer)
  if (rafHandle !== null) window.cancelAnimationFrame(rafHandle)
  resizeObserver?.disconnect()
})
</script>

<template>
  <div class="plotter-panel">
    <!-- Top Control Strip -->
    <header class="plotter-toolbar">
      <div class="toolbar-left">
        <span class="rs-section-label">多信号示波器</span>
        <span
          class="rs-badge"
          :class="httpBusOnline ? 'rs-badge--ok' : ''"
          title="轮询后端 /api/signals?limit=400 标量总线 (300ms)"
        >
          {{ httpBusOnline ? 'SDK/ROS 总线在线' : 'WS 直采' }}
        </span>
        <div class="win-group" role="group" aria-label="时间窗口">
          <button
            v-for="w in (['10', '30', '60', 'all'] as const)"
            :key="w"
            type="button"
            class="win-btn rs-mono"
            :class="{ 'is-active': windowChoice === w }"
            @click="windowChoice = w"
          >
            {{ w === 'all' ? '全部' : `${w}s` }}
          </button>
        </div>
      </div>

      <div class="toolbar-right">
        <button
          type="button"
          class="rs-btn btn-compact"
          :class="paused ? 'rs-btn--primary' : ''"
          @click="togglePause"
        >
          {{ paused ? '继续' : '冻结' }}
        </button>
        <button
          type="button"
          class="rs-btn rs-btn--primary btn-compact"
          :disabled="pushingBurst"
          @click="pushSdkTestBurst"
        >
          {{ pushingBurst ? '推送中...' : '推送 SDK 测试波形' }}
        </button>
        <button
          type="button"
          class="rs-btn btn-compact"
          :disabled="selectedSignals.length === 0"
          @click="exportCsv"
        >
          导出 CSV
        </button>
      </div>
    </header>

    <!-- Signal Browser Strip -->
    <section class="signal-browser">
      <div class="browser-head">
        <input
          v-model="searchQuery"
          type="text"
          class="rs-input rs-mono browser-search"
          placeholder="筛选信号 (slam/*, arm/*, sdk/*, dds/*, ros1/*, cdr/*)..."
        />
        <span class="rs-mono browser-count">
          已选 {{ selectedSignals.length }} / {{ allSignals.length }}
        </span>
        <button
          v-if="selectedSignals.length > 0"
          type="button"
          class="rs-btn rs-btn--ghost btn-compact"
          @click="clearSelection"
        >
          清空
        </button>
      </div>

      <div v-if="filteredSignals.length === 0" class="browser-empty">
        暂无匹配信号（等待实时流或点击「推送 SDK 测试波形」注入数据）。
      </div>
      <div v-else class="signal-chips">
        <button
          v-for="sig in filteredSignals"
          :key="sig.name"
          type="button"
          class="sig-chip rs-mono"
          :class="{ 'is-selected': sig.selectedIndex >= 0 }"
          :title="`${sig.name} (${sig.count} 采样)`"
          @click="toggleSignal(sig.name)"
        >
          <span
            class="sig-swatch"
            :style="{ backgroundColor: sig.color ?? 'var(--line-strong)' }"
          />
          <span v-if="sig.selectedIndex >= 0 && sig.selectedIndex < 3" class="sig-var">
            {{ ['a', 'b', 'c'][sig.selectedIndex] }}
          </span>
          <span class="sig-name">{{ sig.name }}</span>
          <span class="sig-val">{{ formatNum(sig.lastValue) }}</span>
        </button>
      </div>
    </section>

    <!-- High-DPI Multi-Curve Canvas -->
    <div ref="canvasWrapRef" class="canvas-wrap">
      <canvas
        ref="canvasRef"
        class="plot-canvas"
        @pointermove="onCanvasPointerMove"
        @pointerleave="onCanvasPointerLeave"
      />
    </div>

    <!-- Safe Live Math Derived Channel Bar -->
    <footer class="formula-bar">
      <div class="formula-row">
        <span class="rs-badge formula-tag">f(a,b)</span>
        <input
          v-model="formulaText"
          type="text"
          class="rs-input rs-mono formula-input"
          placeholder="实时衍生公式 (如 a - b, abs(a), a * 57.2958, sqrt(a*a + b*b), diff(a))"
        />
        <button
          v-if="formulaText"
          type="button"
          class="rs-btn rs-btn--ghost btn-compact"
          @click="formulaText = ''"
        >
          清除
        </button>
      </div>

      <div class="formula-presets">
        <button
          v-for="preset in FORMULA_PRESETS"
          :key="preset"
          type="button"
          class="formula-chip rs-mono"
          :class="{ 'is-active': formulaText.trim() === preset }"
          @click="applyFormulaPreset(preset)"
        >
          {{ preset }}
        </button>
        <span v-if="formulaError" class="formula-err">{{ formulaError }}</span>
        <span
          v-else-if="actionFeedback"
          class="formula-feedback"
          :class="{ 'is-error': actionError }"
        >
          {{ actionFeedback }}
        </span>
      </div>
    </footer>
  </div>
</template>

<style scoped lang="scss">
.plotter-panel {
  width: 100%;
  height: 100%;
  min-height: 0;
  padding: 7px 8px;
  display: flex;
  flex-direction: column;
  gap: 6px;
  background: var(--panel);
  overflow: hidden;
}

.plotter-toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 5px;
  flex-shrink: 0;
}

.toolbar-left,
.toolbar-right {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}

.win-group {
  display: inline-flex;
  align-items: center;
  border: 1px solid var(--line-strong);
  border-radius: var(--radius-xs);
  background: var(--bg);
  overflow: hidden;
}

.win-btn {
  height: 20px;
  padding: 0 6px;
  border: none;
  border-right: 1px solid var(--line);
  background: transparent;
  color: var(--text-soft);
  font-size: 10px;

  &:last-child {
    border-right: none;
  }

  &:hover {
    color: var(--text);
    background: var(--surface-hover);
  }

  &.is-active {
    background: var(--surface-active);
    color: var(--text);
  }
}

.btn-compact {
  height: 22px;
  padding: 0 7px;
  font-size: 10px;
}

.signal-browser {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 6px 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  flex-shrink: 0;
}

.browser-head {
  display: flex;
  align-items: center;
  gap: 6px;
}

.browser-search {
  flex: 1;
  min-width: 100px;
  height: 22px;
  font-size: 10.5px;
}

.browser-count {
  font-size: 10px;
  color: var(--text-faint);
  white-space: nowrap;
}

.browser-empty {
  font-size: 10.5px;
  color: var(--text-faint);
  padding: 2px 0;
}

.signal-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  max-height: 76px;
  overflow-y: auto;
}

.sig-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 22px;
  padding: 0 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  color: var(--text-soft);
  font-size: 10px;
  max-width: 100%;

  &:hover {
    border-color: var(--line-strong);
    color: var(--text);
  }

  &.is-selected {
    border-color: var(--line-strong);
    background: var(--panel-soft);
    color: var(--text);
  }
}

.sig-swatch {
  width: 7px;
  height: 7px;
  border-radius: 2px;
  flex-shrink: 0;
}

.sig-var {
  padding: 0 3px;
  border-radius: 2px;
  background: var(--bg);
  border: 1px solid var(--line);
  color: var(--signal-blue);
  font-size: 9px;
  line-height: 1.3;
}

.sig-name {
  max-width: 150px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.sig-val {
  color: var(--text-faint);
  font-size: 9.5px;
}

.canvas-wrap {
  flex: 1;
  min-height: 130px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  overflow: hidden;
  position: relative;
}

.plot-canvas {
  width: 100%;
  height: 100%;
  display: block;
  cursor: crosshair;
}

.formula-bar {
  display: flex;
  flex-direction: column;
  gap: 4px;
  padding: 6px 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
  flex-shrink: 0;
}

.formula-row {
  display: flex;
  align-items: center;
  gap: 5px;
}

.formula-tag {
  border-style: dashed;
  border-color: #c2593f;
  color: #c2593f;
}

.formula-input {
  flex: 1;
  min-width: 0;
  height: 22px;
  font-size: 10.5px;
}

.formula-presets {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 4px;
}

.formula-chip {
  height: 18px;
  padding: 0 6px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  color: var(--text-soft);
  font-size: 9.5px;

  &:hover {
    border-color: var(--line-strong);
    color: var(--text);
  }

  &.is-active {
    border-color: #c2593f;
    color: var(--text);
  }
}

.formula-err {
  font-size: 10px;
  color: var(--signal-danger);
  margin-left: auto;
}

.formula-feedback {
  font-size: 10px;
  color: var(--signal-ok);
  margin-left: auto;

  &.is-error {
    color: var(--signal-danger);
  }
}
</style>
