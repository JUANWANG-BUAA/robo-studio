/// <reference lib="webworker" />

interface SetPositionsMsg {
  type: 'set_positions'
  positions: Float32Array
  count: number
  version: number
}

interface SortMsg {
  type: 'sort'
  vx: number
  vy: number
  vz: number
  count: number
  version: number
  jobId: number
}

type IncomingMsg = SetPositionsMsg | SortMsg

interface SortedResponseMsg {
  type: 'sorted'
  indices: Uint32Array
  count: number
  version: number
  jobId: number
  sortMs: number
}

const BUCKET_COUNT = 65536
const MAX_BUCKET = BUCKET_COUNT - 1

let storedPositions: Float32Array = new Float32Array(0)
let storedCount = 0
let storedVersion = 0

// Reusable scratch arrays to avoid per-sort GC allocations
const bucketCounts = new Uint32Array(BUCKET_COUNT)
let depthsBuf = new Float32Array(0)
let bucketsBuf = new Uint16Array(0)

function ensureScratch(count: number): void {
  if (depthsBuf.length < count) {
    let next = Math.max(16384, depthsBuf.length || 16384)
    while (next < count) next *= 2
    depthsBuf = new Float32Array(next)
    bucketsBuf = new Uint16Array(next)
  }
}

const workerScope = self as unknown as DedicatedWorkerGlobalScope

workerScope.onmessage = (evt: MessageEvent<IncomingMsg>) => {
  const msg = evt.data
  if (!msg) return

  if (msg.type === 'set_positions') {
    storedPositions = msg.positions
    storedCount = Math.min(msg.count, Math.floor(msg.positions.length / 3))
    storedVersion = msg.version
    ensureScratch(storedCount)
    return
  }

  if (msg.type === 'sort') {
    const t0 = performance.now()
    const n = Math.min(msg.count, storedCount)

    if (n <= 0) {
      const empty = new Uint32Array(0)
      const res: SortedResponseMsg = {
        type: 'sorted',
        indices: empty,
        count: 0,
        version: msg.version,
        jobId: msg.jobId,
        sortMs: 0
      }
      workerScope.postMessage(res, [empty.buffer])
      return
    }

    ensureScratch(n)
    const pos = storedPositions
    const vx = msg.vx
    const vy = msg.vy
    const vz = msg.vz

    // Pass 1: project splat centers onto camera forward axis & find depth bounds
    let minDepth = Infinity
    let maxDepth = -Infinity
    let pIdx = 0
    for (let i = 0; i < n; i += 1) {
      const d = pos[pIdx] * vx + pos[pIdx + 1] * vy + pos[pIdx + 2] * vz
      pIdx += 3
      depthsBuf[i] = d
      if (d < minDepth) minDepth = d
      if (d > maxDepth) maxDepth = d
    }

    const sortedIndices = new Uint32Array(n)
    const span = maxDepth - minDepth

    if (!Number.isFinite(span) || span < 1e-6) {
      for (let i = 0; i < n; i += 1) {
        sortedIndices[i] = i
      }
      const res: SortedResponseMsg = {
        type: 'sorted',
        indices: sortedIndices,
        count: n,
        version: storedVersion,
        jobId: msg.jobId,
        sortMs: performance.now() - t0
      }
      workerScope.postMessage(res, [sortedIndices.buffer])
      return
    }

    // Pass 2: 16-bit counting sort histogram (descending depth = back-to-front painter order)
    bucketCounts.fill(0)
    const scale = MAX_BUCKET / span
    for (let i = 0; i < n; i += 1) {
      const norm = ((depthsBuf[i] - minDepth) * scale) | 0
      const clamped = norm < 0 ? 0 : norm > MAX_BUCKET ? MAX_BUCKET : norm
      const bucket = MAX_BUCKET - clamped
      bucketsBuf[i] = bucket
      bucketCounts[bucket] += 1
    }

    // Pass 3: exclusive prefix sum over 65,536 buckets
    let running = 0
    for (let b = 0; b < BUCKET_COUNT; b += 1) {
      const c = bucketCounts[b]
      bucketCounts[b] = running
      running += c
    }

    // Pass 4: scatter indices into back-to-front order
    for (let i = 0; i < n; i += 1) {
      const b = bucketsBuf[i]
      const dst = bucketCounts[b]
      bucketCounts[b] = dst + 1
      sortedIndices[dst] = i
    }

    const sortMs = performance.now() - t0
    const res: SortedResponseMsg = {
      type: 'sorted',
      indices: sortedIndices,
      count: n,
      version: storedVersion,
      jobId: msg.jobId,
      sortMs
    }
    workerScope.postMessage(res, [sortedIndices.buffer])
  }
}
