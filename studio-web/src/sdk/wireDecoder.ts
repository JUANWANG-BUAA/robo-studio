import type {
  CameraRgbFrame,
  CompressedVideoFrame,
  GaussianSplatBatch,
  JointStatesPayload,
  LiveScanFrame,
  PoseGraphPayload,
  TelemetryTimelinePayload,
  TfBatch,
  VlaVlmOverlayPayload,
  VoxelChunkDelta
} from './types'

const MAGIC_R = 0x52
const MAGIC_S = 0x53
const MAGIC_B = 0x42
const MAGIC_1 = 0x31

export const MSG_VOXEL_CHUNK_DELTA = 0x01
export const MSG_LIVE_SCAN_POINTS = 0x02
export const MSG_TF_BATCH = 0x03
export const MSG_POSE_GRAPH = 0x04
export const MSG_CAMERA_RGB24 = 0x05
export const MSG_TELEMETRY_TIMELINE = 0x06
export const MSG_VLA_VLM_OVERLAY = 0x07
export const MSG_COMPRESSED_VIDEO = 0x08
export const MSG_JOINT_STATES = 0x09
export const MSG_GAUSSIAN_SPLATS = 0x0a

export interface RsbFrameStat {
  count: number
  bytes: number
}

export type DecodedRsbFrame =
  | { kind: 'voxelDelta'; msgType: number; byteLength: number; payload: VoxelChunkDelta }
  | { kind: 'liveScan'; msgType: number; byteLength: number; payload: LiveScanFrame }
  | { kind: 'tfBatch'; msgType: number; byteLength: number; payload: TfBatch }
  | { kind: 'poseGraph'; msgType: number; byteLength: number; payload: PoseGraphPayload }
  | { kind: 'cameraFrame'; msgType: number; byteLength: number; payload: CameraRgbFrame }
  | { kind: 'telemetry'; msgType: number; byteLength: number; payload: TelemetryTimelinePayload }
  | { kind: 'vlaOverlay'; msgType: number; byteLength: number; payload: VlaVlmOverlayPayload }
  | { kind: 'compressedVideo'; msgType: number; byteLength: number; payload: CompressedVideoFrame }
  | { kind: 'jointStates'; msgType: number; byteLength: number; payload: JointStatesPayload }
  | { kind: 'gaussianSplats'; msgType: number; byteLength: number; payload: GaussianSplatBatch }
  | { kind: 'unknown'; msgType: number; byteLength: number; payload: null }

const utf8Decoder = new TextDecoder('utf-8')

export function createEmptyRsbStats(): Record<number, RsbFrameStat> {
  return {
    [MSG_VOXEL_CHUNK_DELTA]: { count: 0, bytes: 0 },
    [MSG_LIVE_SCAN_POINTS]: { count: 0, bytes: 0 },
    [MSG_TF_BATCH]: { count: 0, bytes: 0 },
    [MSG_POSE_GRAPH]: { count: 0, bytes: 0 },
    [MSG_CAMERA_RGB24]: { count: 0, bytes: 0 },
    [MSG_TELEMETRY_TIMELINE]: { count: 0, bytes: 0 },
    [MSG_VLA_VLM_OVERLAY]: { count: 0, bytes: 0 },
    [MSG_COMPRESSED_VIDEO]: { count: 0, bytes: 0 },
    [MSG_JOINT_STATES]: { count: 0, bytes: 0 },
    [MSG_GAUSSIAN_SPLATS]: { count: 0, bytes: 0 }
  }
}

function decodeJsonPayload<T>(bytes: Uint8Array, offset: number): T | null {
  try {
    const jsonText = utf8Decoder.decode(bytes.subarray(offset))
    return JSON.parse(jsonText) as T
  } catch (err) {
    console.error('[RsbWireDecoder] Failed to parse JSON frame:', err)
    return null
  }
}

/**
 * Stateless RSB1 binary wire protocol decoder (`0x01..0x0A`).
 * Returns `null` if the buffer does not start with a valid `RSB1` 20-byte header.
 */
export function decodeRsbFrame(buf: ArrayBuffer): DecodedRsbFrame | null {
  if (buf.byteLength < 20) return null
  const bytes = new Uint8Array(buf)
  if (
    bytes[0] !== MAGIC_R ||
    bytes[1] !== MAGIC_S ||
    bytes[2] !== MAGIC_B ||
    bytes[3] !== MAGIC_1
  ) {
    return null
  }

  const view = new DataView(buf)
  const msgType = view.getUint8(4)
  const timestampNs = Number(view.getBigUint64(8, true))
  const seq = view.getUint32(16, true)
  const byteLength = buf.byteLength

  switch (msgType) {
    case MSG_VOXEL_CHUNK_DELTA: {
      if (byteLength < 32) return { kind: 'unknown', msgType, byteLength, payload: null }
      const flags = view.getUint8(20)
      const resetMap = (flags & 1) !== 0
      const pointCount = view.getUint32(24, true)
      const voxelSizeMm = view.getUint16(28, true)
      const availableFloats = Math.floor((byteLength - 32) / 4)
      const floatLen = Math.min(pointCount * 4, availableFloats)
      const xyzi = new Float32Array(buf, 32, floatLen)
      return {
        kind: 'voxelDelta',
        msgType,
        byteLength,
        payload: {
          timestampNs,
          seq,
          resetMap,
          voxelSizeMm,
          pointCount: Math.floor(floatLen / 4),
          xyzi
        }
      }
    }

    case MSG_LIVE_SCAN_POINTS: {
      if (byteLength < 32) return { kind: 'unknown', msgType, byteLength, payload: null }
      const pointCount = view.getUint32(20, true)
      const frameMode = (view.getUint8(24) === 1 ? 1 : 0) as 0 | 1
      const availableFloats = Math.floor((byteLength - 32) / 4)
      const floatLen = Math.min(pointCount * 4, availableFloats)
      const xyzi = new Float32Array(buf, 32, floatLen)
      return {
        kind: 'liveScan',
        msgType,
        byteLength,
        payload: {
          timestampNs,
          seq,
          frameMode,
          pointCount: Math.floor(floatLen / 4),
          xyzi
        }
      }
    }

    case MSG_TF_BATCH: {
      const parsed = decodeJsonPayload<Partial<TfBatch>>(bytes, 20)
      if (!parsed) return { kind: 'unknown', msgType, byteLength, payload: null }
      return {
        kind: 'tfBatch',
        msgType,
        byteLength,
        payload: {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          transforms: Array.isArray(parsed.transforms) ? parsed.transforms : []
        }
      }
    }

    case MSG_POSE_GRAPH: {
      const parsed = decodeJsonPayload<Partial<PoseGraphPayload>>(bytes, 20)
      if (!parsed) return { kind: 'unknown', msgType, byteLength, payload: null }
      return {
        kind: 'poseGraph',
        msgType,
        byteLength,
        payload: {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          nodes: Array.isArray(parsed.nodes) ? parsed.nodes : [],
          edges: Array.isArray(parsed.edges) ? parsed.edges : [],
          gt_path: Array.isArray(parsed.gt_path) ? parsed.gt_path : [],
          stats: parsed.stats ?? {
            ate_rmse_m: 0,
            ate_max_m: 0,
            rpe_rmse_m: 0,
            loop_closures: 0,
            degeneracy: 0,
            map_points: 0
          }
        }
      }
    }

    case MSG_CAMERA_RGB24: {
      if (byteLength < 32) return { kind: 'unknown', msgType, byteLength, payload: null }
      const width = view.getUint32(20, true)
      const height = view.getUint32(24, true)
      const camSeq = view.getUint32(28, true)
      const expected = width * height * 3
      const available = Math.max(0, byteLength - 32)
      const rgb24 = new Uint8Array(buf, 32, Math.min(expected, available))
      return {
        kind: 'cameraFrame',
        msgType,
        byteLength,
        payload: {
          timestampNs,
          seq: camSeq,
          width,
          height,
          rgb24
        }
      }
    }

    case MSG_TELEMETRY_TIMELINE: {
      const parsed = decodeJsonPayload<Partial<TelemetryTimelinePayload>>(bytes, 20)
      if (!parsed || !parsed.metrics) return { kind: 'unknown', msgType, byteLength, payload: null }
      return {
        kind: 'telemetry',
        msgType,
        byteLength,
        payload: {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          source_id: parsed.source_id ?? 'slam_demo',
          mode: parsed.mode === 'replay' ? 'replay' : 'live',
          playing: parsed.playing ?? true,
          speed: typeof parsed.speed === 'number' ? parsed.speed : 1,
          cursor_ns: typeof parsed.cursor_ns === 'number' ? parsed.cursor_ns : 0,
          start_ns: typeof parsed.start_ns === 'number' ? parsed.start_ns : 0,
          end_ns: typeof parsed.end_ns === 'number' ? parsed.end_ns : 0,
          marks: Array.isArray(parsed.marks) ? parsed.marks : [],
          metrics: parsed.metrics,
          entities: Array.isArray(parsed.entities) ? parsed.entities : []
        }
      }
    }

    case MSG_VLA_VLM_OVERLAY: {
      const parsed = decodeJsonPayload<Partial<VlaVlmOverlayPayload>>(bytes, 20)
      if (!parsed) return { kind: 'unknown', msgType, byteLength, payload: null }
      return {
        kind: 'vlaOverlay',
        msgType,
        byteLength,
        payload: {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          prompt: typeof parsed.prompt === 'string' ? parsed.prompt : '',
          policy_name: typeof parsed.policy_name === 'string' ? parsed.policy_name : 'VLA-Policy',
          vlm_latency_ms: typeof parsed.vlm_latency_ms === 'number' ? parsed.vlm_latency_ms : 0,
          vla_latency_ms: typeof parsed.vla_latency_ms === 'number' ? parsed.vla_latency_ms : 0,
          detections_2d: Array.isArray(parsed.detections_2d) ? parsed.detections_2d : [],
          bboxes_3d: Array.isArray(parsed.bboxes_3d) ? parsed.bboxes_3d : [],
          action_chunk: Array.isArray(parsed.action_chunk) ? parsed.action_chunk : []
        }
      }
    }

    case MSG_COMPRESSED_VIDEO: {
      if (byteLength < 36) return { kind: 'unknown', msgType, byteLength, payload: null }
      const camId = view.getUint8(20)
      const codecByte = view.getUint8(21)
      const rawCodec = codecByte & 0x0f
      const codec = (rawCodec === 1 ? 1 : rawCodec === 2 ? 2 : 0) as 0 | 1 | 2
      const isKeyframe = (codecByte & 0x80) === 0
      const rawKb = view.getUint16(22, true)
      const width = view.getUint32(24, true)
      const height = view.getUint32(28, true)
      const frameSeq = view.getUint32(32, true)
      const data = new Uint8Array(buf, 36)
      return {
        kind: 'compressedVideo',
        msgType,
        byteLength,
        payload: {
          timestampNs,
          seq,
          camId,
          codec,
          isKeyframe,
          rawKb,
          width,
          height,
          frameSeq,
          data
        }
      }
    }

    case MSG_JOINT_STATES: {
      const parsed = decodeJsonPayload<Partial<JointStatesPayload>>(bytes, 20)
      if (!parsed) return { kind: 'unknown', msgType, byteLength, payload: null }
      const rawEe = parsed.ee_target
      const eeTarget: [number, number, number] =
        Array.isArray(rawEe) && rawEe.length >= 3
          ? [Number(rawEe[0]) || 0, Number(rawEe[1]) || 0, Number(rawEe[2]) || 0]
          : [0, 0, 0]
      return {
        kind: 'jointStates',
        msgType,
        byteLength,
        payload: {
          timestampNs: typeof parsed.timestampNs === 'number' ? parsed.timestampNs : timestampNs,
          robot_id: typeof parsed.robot_id === 'string' ? parsed.robot_id : 'so101_arm',
          names: Array.isArray(parsed.names) ? parsed.names : [],
          positions: Array.isArray(parsed.positions) ? parsed.positions : [],
          velocities: Array.isArray(parsed.velocities) ? parsed.velocities : [],
          efforts: Array.isArray(parsed.efforts) ? parsed.efforts : [],
          ee_target: eeTarget,
          nav_goal: parsed.nav_goal ?? null
        }
      }
    }

    case MSG_GAUSSIAN_SPLATS: {
      if (byteLength < 28) return { kind: 'unknown', msgType, byteLength, payload: null }
      const splatCount = view.getUint32(20, true)
      const flags = view.getUint8(24)
      const reset = (flags & 1) !== 0
      const availableFloats = Math.floor((byteLength - 28) / 4)
      const actualCount = Math.min(splatCount, Math.floor(availableFloats / 14))
      const data = new Float32Array(buf, 28, actualCount * 14)
      return {
        kind: 'gaussianSplats',
        msgType,
        byteLength,
        payload: {
          timestampNs,
          seq,
          reset,
          splatCount: actualCount,
          data
        }
      }
    }

    default:
      return { kind: 'unknown', msgType, byteLength, payload: null }
  }
}
