<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import { studioStream } from '../../sdk/binaryClient'
import { VLA_PRESET_PROMPTS } from './templates'

const promptInput = ref('绕过广场柱廊并靠近绿色穿梭车')
const promptDispatching = ref(false)
const promptStatus = ref('')

const vla = computed(() => studioStream.latestVla.value)
const latestPromptFromStream = computed(() => vla.value?.prompt || promptInput.value)

watch(
  () => vla.value?.prompt,
  (next) => {
    if (next && !promptDispatching.value && promptInput.value === '') {
      promptInput.value = next
    }
  }
)

async function dispatchVlaPrompt(text?: string): Promise<void> {
  const target = (text ?? promptInput.value).trim()
  if (!target) return
  promptInput.value = target
  promptDispatching.value = true
  promptStatus.value = ''
  try {
    const res = await studioStream.setVlaPrompt(target)
    promptStatus.value = res ? '指令已下发至 VLA 策略引擎' : '已发送指令（等待后端响应）'
    studioStream.pushDiyAlert('info', 'VLA-Prompt', `下发自然语言任务: "${target}"`)
  } finally {
    promptDispatching.value = false
  }
}

const SVG_W = 320
const SVG_H = 104
const PAD_L = 28
const PAD_R = 10
const PAD_T = 10
const PAD_B = 18

const actionChart = computed(() => {
  const steps = vla.value?.action_chunk ?? []
  const plotW = SVG_W - PAD_L - PAD_R
  const plotH = SVG_H - PAD_T - PAD_B
  const midY = PAD_T + plotH * 0.5

  if (steps.length === 0) {
    return {
      hasData: false,
      vxPath: '',
      yawPath: '',
      vxRange: 2.0,
      yawRange: 1.0,
      midY,
      plotW,
      plotH,
      steps: [] as Array<{ step: number; vx: number; yaw_rate: number; gripper: number }>
    }
  }

  let maxAbsVx = 1.5
  let maxAbsYaw = 0.8
  for (const s of steps) {
    maxAbsVx = Math.max(maxAbsVx, Math.abs(s.vx))
    maxAbsYaw = Math.max(maxAbsYaw, Math.abs(s.yaw_rate))
  }

  const vxPts: string[] = []
  const yawPts: string[] = []
  const denom = Math.max(1, steps.length - 1)

  for (let i = 0; i < steps.length; i += 1) {
    const s = steps[i]
    const x = PAD_L + (i / denom) * plotW
    const yVx = midY - (s.vx / maxAbsVx) * (plotH * 0.44)
    const yYaw = midY - (s.yaw_rate / maxAbsYaw) * (plotH * 0.44)
    vxPts.push(`${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${yVx.toFixed(1)}`)
    yawPts.push(`${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${yYaw.toFixed(1)}`)
  }

  return {
    hasData: true,
    vxPath: vxPts.join(' '),
    yawPath: yawPts.join(' '),
    vxRange: maxAbsVx,
    yawRange: maxAbsYaw,
    midY,
    plotW,
    plotH,
    steps
  }
})

const latestActionStep = computed(() => {
  const steps = vla.value?.action_chunk
  return steps && steps.length > 0 ? steps[0] : null
})

const avgGripper = computed(() => {
  const steps = vla.value?.action_chunk
  if (!steps || steps.length === 0) return 0
  return steps.reduce((acc, s) => acc + s.gripper, 0) / steps.length
})
</script>

<template>
  <div class="vla-body">
    <!-- Natural Language Prompt Control -->
    <section class="vla-section">
      <div class="section-head">
        <span class="rs-section-label">自然语言任务指令 (VLA Prompt)</span>
        <span v-if="promptStatus" class="vla-feedback">{{ promptStatus }}</span>
      </div>

      <form class="prompt-form" @submit.prevent="dispatchVlaPrompt()">
        <input
          v-model="promptInput"
          type="text"
          class="rs-input prompt-input"
          placeholder="输入自然语言导航或操作目标..."
        />
        <button type="submit" class="rs-btn rs-btn--primary" :disabled="promptDispatching">
          {{ promptDispatching ? '下发中...' : '下发指令' }}
        </button>
      </form>

      <div class="preset-prompts">
        <button
          v-for="p in VLA_PRESET_PROMPTS"
          :key="p"
          type="button"
          class="preset-chip"
          :class="{ 'is-active': latestPromptFromStream === p }"
          @click="dispatchVlaPrompt(p)"
        >
          {{ p }}
        </button>
      </div>

      <div class="vla-metrics-row">
        <span class="rs-badge rs-badge--blue">
          Policy: {{ vla?.policy_name ?? '等待 0x07 流' }}
        </span>
        <span class="rs-badge rs-badge--ok">
          VLM {{ (vla?.vlm_latency_ms ?? 0).toFixed(1) }} ms
        </span>
        <span class="rs-badge rs-badge--warn">
          VLA {{ (vla?.vla_latency_ms ?? 0).toFixed(1) }} ms
        </span>
        <span class="rs-badge">
          Horizon {{ vla?.action_chunk.length ?? 0 }} 步
        </span>
      </div>
    </section>

    <!-- 16-Step VLA Action-Chunk Horizon SVG Plot -->
    <section class="vla-section">
      <div class="section-head">
        <span class="rs-section-label">16 步动作块未来视界 (Action Chunk)</span>
        <div class="chart-legend rs-mono">
          <span class="leg-vx">
            vx {{ latestActionStep ? latestActionStep.vx.toFixed(2) : '0.00' }} m/s
          </span>
          <span class="leg-yaw">
            ω {{ latestActionStep ? latestActionStep.yaw_rate.toFixed(2) : '0.00' }} rad/s
          </span>
        </div>
      </div>

      <div class="chart-box">
        <svg :viewBox="`0 0 ${SVG_W} ${SVG_H}`" class="action-svg" preserveAspectRatio="none">
          <line :x1="PAD_L" :y1="PAD_T" :x2="SVG_W - PAD_R" :y2="PAD_T" class="svg-grid" />
          <line :x1="PAD_L" :y1="actionChart.midY" :x2="SVG_W - PAD_R" :y2="actionChart.midY" class="svg-zero" />
          <line :x1="PAD_L" :y1="SVG_H - PAD_B" :x2="SVG_W - PAD_R" :y2="SVG_H - PAD_B" class="svg-grid" />

          <text x="2" :y="PAD_T + 7" class="svg-label">+{{ actionChart.vxRange.toFixed(1) }}</text>
          <text x="2" :y="actionChart.midY + 3" class="svg-label">0.0</text>
          <text x="2" :y="SVG_H - PAD_B" class="svg-label">-{{ actionChart.vxRange.toFixed(1) }}</text>
          <text :x="PAD_L" :y="SVG_H - 4" class="svg-label">t+1</text>
          <text :x="SVG_W - PAD_R - 24" :y="SVG_H - 4" class="svg-label">
            t+{{ Math.max(16, actionChart.steps.length) }}
          </text>

          <path v-if="actionChart.hasData" :d="actionChart.vxPath" class="svg-curve-vx" />
          <path v-if="actionChart.hasData" :d="actionChart.yawPath" class="svg-curve-yaw" />
        </svg>
      </div>

      <div class="gripper-row">
        <span class="gripper-label">夹爪开合度</span>
        <div class="gripper-bar-track">
          <div
            class="gripper-bar-fill"
            :style="{ width: `${Math.round(Math.max(0, Math.min(1, avgGripper)) * 100)}%` }"
          />
        </div>
        <span class="rs-mono gripper-val">{{ Math.round(avgGripper * 100) }}%</span>
      </div>
    </section>

    <!-- VLM 3D Grounding Table -->
    <section class="vla-section vla-table-sec">
      <div class="section-head">
        <span class="rs-section-label">VLM 3D 语义目标定位表</span>
        <span class="rs-badge">{{ vla?.bboxes_3d.length ?? 0 }} 个目标</span>
      </div>

      <div v-if="!vla || vla.bboxes_3d.length === 0" class="table-empty">
        等待后端 RSB1 0x07 语义帧（当前 0 个 3D 目标）。
      </div>
      <div v-else class="grounding-table-wrap">
        <table class="grounding-table rs-mono">
          <thead>
            <tr>
              <th>类别</th>
              <th>置信度</th>
              <th>3D 中心 (x, y, z) m</th>
              <th>航向</th>
            </tr>
          </thead>
          <tbody>
            <tr v-for="box in vla.bboxes_3d" :key="box.id">
              <td class="td-label">{{ box.label }}</td>
              <td class="td-conf">{{ Math.round(box.confidence * 100) }}%</td>
              <td>
                ({{ box.center[0].toFixed(1) }}, {{ box.center[1].toFixed(1) }},
                {{ box.center[2].toFixed(1) }})
              </td>
              <td>{{ ((box.yaw_rad * 180) / Math.PI).toFixed(0) }}°</td>
            </tr>
          </tbody>
        </table>
      </div>
    </section>
  </div>
</template>

<style scoped lang="scss">
.vla-body {
  flex: 1;
  min-height: 0;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  overflow-y: auto;
}

.vla-section {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--line);
  background: var(--bg);
}

.section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.vla-feedback {
  font-size: 11px;
  color: var(--signal-ok);
}

.prompt-form {
  display: flex;
  align-items: center;
  gap: 6px;
}

.prompt-input {
  flex: 1;
  min-width: 0;
}

.preset-prompts {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}

.preset-chip {
  padding: 3px 7px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  color: var(--text-soft);
  font-family: var(--sans);
  font-size: 10px;
  text-align: left;

  &:hover { border-color: var(--line-strong); color: var(--text); }
  &.is-active { border-color: var(--signal-blue); background: var(--surface-active); color: var(--text); }
}

.vla-metrics-row {
  display: flex;
  flex-wrap: wrap;
  gap: 5px;
}

.chart-legend {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 10px;
}

.leg-vx { color: var(--signal-blue); }
.leg-yaw { color: var(--signal-warn); }

.chart-box {
  width: 100%;
  height: 104px;
  border-radius: var(--radius-xs);
  border: 1px solid var(--line);
  background: var(--panel);
  overflow: hidden;
}

.action-svg {
  width: 100%;
  height: 100%;
  display: block;
}

.svg-grid { stroke: var(--line); stroke-width: 1; }
.svg-zero { stroke: var(--line-strong); stroke-width: 1; stroke-dasharray: 3 3; }
.svg-label { fill: var(--text-faint); font-family: var(--mono); font-size: 8px; }
.svg-curve-vx { fill: none; stroke: var(--signal-blue); stroke-width: 1.8; stroke-linejoin: round; }
.svg-curve-yaw { fill: none; stroke: var(--signal-warn); stroke-width: 1.6; stroke-linejoin: round; }

.gripper-row {
  display: flex;
  align-items: center;
  gap: 8px;
}

.gripper-label {
  font-size: 10px;
  color: var(--text-soft);
  white-space: nowrap;
}

.gripper-bar-track {
  flex: 1;
  height: 6px;
  border-radius: 3px;
  background: var(--panel-soft);
  border: 1px solid var(--line);
  overflow: hidden;
}

.gripper-bar-fill {
  height: 100%;
  background: var(--signal-ok);
  transition: width 0.16s ease;
}

.gripper-val {
  font-size: 10px;
  color: var(--text);
  min-width: 30px;
  text-align: right;
}

.table-empty {
  font-size: 11px;
  color: var(--text-faint);
  padding: 6px 2px;
}

.grounding-table-wrap { overflow-x: auto; }

.grounding-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 10px;

  th,
  td {
    padding: 4px 6px;
    border-bottom: 1px solid var(--line);
    text-align: left;
    white-space: nowrap;
  }

  th { color: var(--text-faint); font-weight: 500; }
  td { color: var(--text-soft); }
}

.td-label { color: var(--text); font-family: var(--sans); font-weight: 500; }
.td-conf { color: var(--signal-ok); }
</style>
