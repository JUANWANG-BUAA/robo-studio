/**
 * Safe recursive-descent math expression parser & evaluator for derived signal series.
 * Zero `eval`, zero `new Function`. Supports variables `a`, `b`, `c`, constants `pi`, `e`,
 * operators `+ - * / ^`, unary `+/-`, and functions `abs`, `sqrt`, `sin`, `cos`, `tan`,
 * `exp`, `log`/`ln`, `floor`, `ceil`, `round`, `min`, `max`, `clamp`, `diff`.
 */

export interface PlotSample {
  t: number
  v: number
}

export const FORMULA_PRESETS = [
  'a - b',
  'abs(a)',
  'a * 57.2958',
  'sqrt(a*a + b*b)',
  'diff(a)'
] as const

type TokenKind = 'num' | 'ident' | 'op' | 'lparen' | 'rparen' | 'comma' | 'eof'

interface MathToken {
  kind: TokenKind
  text: string
  num?: number
}

export type MathAstNode =
  | { type: 'num'; value: number }
  | { type: 'var'; name: string }
  | { type: 'unary'; op: '+' | '-'; arg: MathAstNode }
  | { type: 'binary'; op: '+' | '-' | '*' | '/' | '^'; left: MathAstNode; right: MathAstNode }
  | { type: 'call'; name: string; args: MathAstNode[] }

export interface EvalSeriesFrame {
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
        if (i === digitsStart) i = expStart
      }
      const text = input.slice(start, i)
      const num = Number(text)
      if (!Number.isFinite(num)) throw new Error(`非法数字: ${text}`)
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

export function parseMathExpression(input: string): MathAstNode {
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
      node = { type: 'binary', op, left: node, right: parseTerm() }
    }
    return node
  }

  function parseTerm(): MathAstNode {
    let node = parseUnary()
    while (peek().kind === 'op' && (peek().text === '*' || peek().text === '/')) {
      const op = consume().text as '*' | '/'
      node = { type: 'binary', op, left: node, right: parseUnary() }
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
      return { type: 'binary', op: '^', left: base, right: parseUnary() }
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
        if (peek().kind !== 'rparen') throw new Error(`函数 ${tok.text}() 缺少右括号`)
        consume()
        return { type: 'call', name: tok.text, args }
      }
      return { type: 'var', name: tok.text }
    }
    if (tok.kind === 'lparen') {
      consume()
      const inner = parseExpr()
      if (peek().kind !== 'rparen') throw new Error('缺少右括号 ")"')
      consume()
      return inner
    }
    throw new Error(`意外符号: "${tok.text || 'EOF'}"`)
  }

  const ast = parseExpr()
  if (peek().kind !== 'eof') throw new Error(`多余符号: "${peek().text}"`)
  return ast
}

export function evalAstAt(node: MathAstNode, frames: EvalSeriesFrame[], idx: number): number {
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

export function sampleAtTime(arr: PlotSample[], t: number): number | null {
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
  return p0.v + (p1.v - p0.v) * ((t - p0.t) / dt)
}

export interface FormulaSeriesResult {
  points: PlotSample[]
  error: string
}

export function evaluateFormulaSeries(
  ast: MathAstNode | null,
  sigA: PlotSample[],
  sigB: PlotSample[],
  sigC: PlotSample[],
  tMin: number,
  tMax: number
): FormulaSeriesResult {
  if (!ast || sigA.length === 0) return { points: [], error: '' }

  const base = sigA.filter((p) => p.t >= tMin && p.t <= tMax)
  if (base.length === 0) return { points: [], error: '' }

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
    return { points: out, error: '' }
  } catch (err) {
    return {
      points: [],
      error: err instanceof Error ? err.message : '公式求值错误'
    }
  }
}
