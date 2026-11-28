import type { Component } from 'vue'
import type * as THREE from 'three'

// ==================== RSB1 Binary Stream Data Structures ====================

export interface VoxelChunkDelta {
  timestampNs: number
  seq: number
  resetMap: boolean
  voxelSizeMm: number
  pointCount: number
  /** Packed Float32Array [x, y, z, intensity, ...] in meters (ROS Z-up) */
  xyzi: Float32Array
}

export interface LiveScanFrame {
  timestampNs: number
  seq: number
  /** 0 = world frame, 1 = sensor/base_link frame */
  frameMode: 0 | 1
  pointCount: number
  /** Packed Float32Array [x, y, z, intensity, ...] */
  xyzi: Float32Array
}

export interface TfTransform {
  parent: string
  child: string
  t: [number, number, number]
  q: [number, number, number, number] // [x, y, z, w]
}

export interface TfBatch {
  timestampNs: number
  transforms: TfTransform[]
}

export interface PoseGraphNode {
  id: number
  ts_ns: number
  x: number
  y: number
  z: number
  yaw: number
  cov: [number, number, number] // 1-sigma std dev [sx, sy, sz] in meters
  ate_m: number
}

export interface PoseGraphEdge {
  from: number
  to: number
  kind: 'odom' | 'loop' | 'gps'
  residual: number
}

export interface PoseGraphStats {
  ate_rmse_m: number
  ate_max_m: number
  rpe_rmse_m: number
  loop_closures: number
  degeneracy: number
  map_points: number
}

export interface PoseGraphPayload {
  timestampNs: number
  nodes: PoseGraphNode[]
  edges: PoseGraphEdge[]
  gt_path: [number, number, number][]
  stats: PoseGraphStats
}

export interface CameraRgbFrame {
  timestampNs: number
  seq: number
  width: number
  height: number
  rgb24: Uint8Array
}

export interface TimelineMark {
  ts_ns: number
  label: string
  kind: 'loop' | 'mark' | 'warn'
}

export interface StudioMetrics {
  scan_hz: number
  camera_fps: number
  map_voxels: number
  degeneracy: number
  ate_rmse_m: number
  rpe_rmse_m: number
  odom_x: number
  odom_y: number
  odom_z: number
  yaw_deg: number
  lift_mm: number
  gimbal_yaw: number
  gimbal_pitch: number
  gimbal_roll: number
  battery_soc: number
  battery_v: number
  speed_mps: number
  steering_deg: number
}

export interface EntitySummary {
  path: string
  kind: string
  rate_hz: number
  count: number
}

export interface TelemetryTimelinePayload {
  timestampNs: number
  source_id: string
  mode: 'live' | 'replay'
  playing: boolean
  speed: number
  cursor_ns: number
  start_ns: number
  end_ns: number
  marks: TimelineMark[]
  metrics: StudioMetrics
  entities: EntitySummary[]
}

export interface ExtrinsicsConfig {
  tx: number
  ty: number
  tz: number
  roll_deg: number
  pitch_deg: number
  yaw_deg: number
  fx: number
  fy: number
  cx: number
  cy: number
}

export interface DataSourceManifest {
  id: string
  name: string
  protocol: string
  description: string
  capabilities: string[]
  status: 'active' | 'available' | 'stub'
  default_url?: string
}

export interface McapFileSummary {
  name: string
  path: string
  size_bytes: number
  message_count: number
  duration_s: number
  topics: string[]
}

export interface VlmDetection2D {
  id: number
  label: string
  confidence: number
  bbox_norm: [number, number, number, number]
}

export interface VlmBbox3D {
  id: number
  label: string
  confidence: number
  center: [number, number, number]
  size: [number, number, number]
  yaw_rad: number
}

export interface VlaActionStep {
  step: number
  x: number
  y: number
  z: number
  yaw_rad: number
  vx: number
  yaw_rate: number
  gripper: number
}

export interface VlaVlmOverlayPayload {
  timestampNs: number
  prompt: string
  policy_name: string
  vlm_latency_ms: number
  vla_latency_ms: number
  detections_2d: VlmDetection2D[]
  bboxes_3d: VlmBbox3D[]
  action_chunk: VlaActionStep[]
}

export interface OpenDatasetSummary {
  id: string
  name: string
  format: string
  category: 'pointcloud' | 'trajectory' | 'mcap'
  path: string
  gt_path?: string | null
  size_bytes: number
  summary_text: string
  points_or_frames: number
}

export interface DebugStatsPayload {
  ok: boolean
  active_source: string
  mode: string
  ws_clients: number
  frames_broadcast: number
  map_voxels: number
  uptime_s: number
  last_parse_info: string
  ros2_topic_map: Record<string, string>
}

export interface DiyAlertEntry {
  ts: string
  level: 'info' | 'warn' | 'error'
  source: string
  msg: string
}

export interface CompressedVideoFrame {
  timestampNs: number
  seq: number
  camId: number
  /** 0 = jpeg/mjpeg, 1 = h264_annexb, 2 = png/bmp */
  codec: 0 | 1 | 2
  /** True for IDR / keyframe (bit 7 == 0), false for P-frame delta (bit 7 == 1) */
  isKeyframe: boolean
  rawKb: number
  width: number
  height: number
  frameSeq: number
  data: Uint8Array
}

export interface NavGoal {
  x: number
  y: number
  yaw: number
}

export interface JointStatesPayload {
  timestampNs: number
  robot_id: string
  names: string[]
  positions: number[]
  velocities: number[]
  efforts: number[]
  ee_target: [number, number, number]
  nav_goal?: NavGoal | null
}

export interface IkSolution {
  ok: boolean
  joints: number[]
  names: string[]
  achieved_ee: [number, number, number]
  target_ee: [number, number, number]
  pos_error_mm: number
  iterations: number
  converged: boolean
  manipulability: number
  error?: string
}

export interface Ros1SubscribeResult {
  ok: boolean
  topic: string
  msg_type?: string
  subscribed?: boolean
  message?: string
  error?: string
}

export interface GaussianSplatBatch {
  timestampNs: number
  seq: number
  reset: boolean
  splatCount: number
  /** Packed Float32Array stride 14: [cx,cy,cz, sx,sy,sz, qx,qy,qz,qw, r,g,b, opacity] (ROS Z-up) */
  data: Float32Array
}

export interface OctreeLevelStat {
  level: number
  voxel_m: number
  point_count: number
}

export interface OctreeStats {
  ok: boolean
  total_points: number
  levels: OctreeLevelStat[]
  memory_mb: number
}

export interface EpisodeSliceResult {
  ok: boolean
  filename?: string
  download_url?: string
  format?: string
  tag?: string
  frames_kept?: number
  bytes_written?: number
  crc_verified?: boolean
  error?: string
}

export interface PersistedDiyPlugin {
  id: string
  name: string
  kind: 'layer_3d' | 'auditor' | 'watchdog'
  code: string
  enabled: boolean
  updated_at_ms?: number
}

export type UrdfPresetId =
  | 'so101_mesh'
  | 'simplecar_mesh'
  | 'so101_arm'
  | 'simplecar_mobile'
  | 'custom'

export interface UrdfAssetUploadResult {
  ok: boolean
  path?: string
  packageUri?: string
  url?: string
  sizeBytes?: number
  error?: string
}

export interface GaussianSplatStats {
  splatCount: number
  sortMs: number
  capacity: number
}

export interface Ros2DdsParticipant {
  guid: string
  name: string
  vendor: string
  unicastLocators?: string[]
  lastSeenMs?: number
}

export interface Ros2DdsTopic {
  name: string
  typeName: string
  count: number
}

export interface Ros2DdsStatus {
  ok: boolean
  domain_id: number
  multicast_active: boolean
  bind_addr: string
  multicast_group?: string
  participants: Ros2DdsParticipant[]
  topics: Ros2DdsTopic[]
  decoded_count: number
  packets_received: number
  frags_reassembled?: number
  heartbeats_received?: number
  error?: string
}

export interface DatasetStreamStats {
  active: boolean
  path?: string
  file_bytes: number
  total_chunks: number
  cached_chunks: number
  max_cached_chunks: number
  cache_hits: number
  cache_misses: number
  ram_budget_bytes?: number
  ram_budget_mb?: number
}

export interface Ros2CdrDecodeRequest {
  msg_type: string
  schema: string
  payload: Record<string, unknown>
}

export interface Ros2CdrNumericPoint {
  path: string
  value: number
}

export interface Ros2CdrDecodeResponse {
  ok: boolean
  msg_type?: string
  cdr_bytes?: number
  cdr_hex?: string
  decoded?: unknown
  numeric_series?: Ros2CdrNumericPoint[]
  error?: string
}

export interface Ros1TopicInfo {
  name: string
  msgType: string
  count?: number
}

export interface Ros1Status {
  ok: boolean
  connected: boolean
  master_uri: string
  nodes: string[]
  topics: Ros1TopicInfo[]
  bag_loaded?: string
  bag_records?: number
  bag_topics?: number
  bag_points?: number
  error?: string
  message?: string
}

export interface Ros1DemoBagResult {
  ok: boolean
  filename?: string
  path?: string
  records: number
  topics: Ros1TopicInfo[]
  points_emitted?: number
  scalars_emitted?: number
  bytes?: number
  message?: string
  error?: string
}

export interface SignalSamplePoint {
  ts_ns: number
  value: number
}

export interface SignalsResponse {
  ok: boolean
  series: Record<string, SignalSamplePoint[]>
}

export interface IngestScalarsResult {
  ok: boolean
  accepted?: number
  ts_ns?: number
  error?: string
}

// ==================== Studio Plugin SDK Contracts ====================

export interface PanelPluginManifest {
  id: string
  title: string
  category: '3D' | 'SLAM' | 'Calibration' | 'Telemetry' | 'Control' | 'System' | 'Developer' | 'VLA'
  description: string
  icon: string
  entityPaths?: string[]
  defaultTitle?: string
  component: Component
}

export interface SceneLayerContext {
  scene: THREE.Scene
  camera: THREE.PerspectiveCamera
  renderer: THREE.WebGLRenderer
  requestRender: () => void
}

export interface SceneLayerPlugin {
  id: string
  name: string
  entityPath: string
  description: string
  defaultVisible: boolean
  /** Called once when the 3D engine initializes */
  mount(ctx: SceneLayerContext): void
  setVisible(visible: boolean): void
  isVisible(): boolean
  onVoxelDelta?(delta: VoxelChunkDelta): void
  onLiveScan?(scan: LiveScanFrame): void
  onTfBatch?(tf: TfBatch): void
  onPoseGraph?(pg: PoseGraphPayload): void
  onCameraFrame?(cam: CameraRgbFrame): void
  onMetrics?(metrics: StudioMetrics): void
  onVlaOverlay?(vla: VlaVlmOverlayPayload): void
  onJointStates?(joints: JointStatesPayload): void
  onGaussianSplats?(batch: GaussianSplatBatch): void
  /** Optional per-frame tick */
  update?(dtSec: number): void
  /** Optional slice & shader uniform updates */
  setClipZ?(zMin: number, zMax: number): void
  setColorMode?(mode: 'height' | 'intensity' | 'time'): void
  setPointSize?(px: number): void
  dispose(): void
}

export interface ProtocolPluginManifest {
  id: string
  name: string
  protocol: string
  description: string
  defaultUrl?: string
  bidirectional: boolean
}

// ==================== Docking Layout AST ====================

export type DockNode = DockSplitNode | DockLeafNode

export interface DockSplitNode {
  type: 'split'
  id: string
  direction: 'row' | 'column'
  /** Normalized ratios summing to 1 */
  sizes: number[]
  children: DockNode[]
}

export interface DockLeafNode {
  type: 'leaf'
  id: string
  tabs: DockTabItem[]
  activeTabId: string
}

export interface DockTabItem {
  id: string
  pluginId: string
  title?: string
}

export interface WorkspacePreset {
  id: string
  name: string
  description: string
  layout: DockNode
}

// ==================== Studio Binary Client Event Bus Interface ====================

export interface StudioStreamEvents {
  voxelDelta: VoxelChunkDelta
  liveScan: LiveScanFrame
  tfBatch: TfBatch
  poseGraph: PoseGraphPayload
  cameraFrame: CameraRgbFrame
  telemetry: TelemetryTimelinePayload
  vlaOverlay: VlaVlmOverlayPayload
  compressedVideo: CompressedVideoFrame
  jointStates: JointStatesPayload
  gaussianSplats: GaussianSplatBatch
  connected: boolean
}
