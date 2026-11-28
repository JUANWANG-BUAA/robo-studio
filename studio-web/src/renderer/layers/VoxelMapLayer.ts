import * as THREE from 'three'
import type {
  LiveScanFrame,
  SceneLayerContext,
  SceneLayerPlugin,
  StudioMetrics,
  TfBatch,
  VoxelChunkDelta
} from '@/sdk/types'
import { rosToThreePos, rosToThreeQuat, rosYawToThreeYaw } from '../coords'
import {
  MAX_MAP_POINTS,
  VoxelPointCloudGpu,
  type PointColorModeCode,
  type PointPickHit
} from '../VoxelPointCloudGpu'

const LIVE_SCAN_MAX_POINTS = 16_000

/**
 * Resolves the world-frame Matrix4 of a target TF frame from a TfBatch.
 */
function resolveTfWorldMatrix(
  tf: TfBatch,
  targetCandidates: readonly string[],
  outPos: THREE.Vector3,
  outQuat: THREE.Quaternion
): boolean {
  const byChild = new Map<string, (typeof tf.transforms)[number]>()
  for (const tr of tf.transforms) {
    byChild.set(tr.child, tr)
  }

  let matched: string | null = null
  for (const cand of targetCandidates) {
    if (byChild.has(cand)) {
      matched = cand
      break
    }
  }
  if (!matched) return false

  // Walk from child up to root, collecting chain
  const chain: Array<(typeof tf.transforms)[number]> = []
  const visited = new Set<string>()
  let cur: string | undefined = matched
  while (cur && !visited.has(cur)) {
    visited.add(cur)
    const link = byChild.get(cur)
    if (!link) break
    chain.push(link)
    cur = link.parent
  }

  const acc = new THREE.Matrix4().identity()
  const stepMat = new THREE.Matrix4()
  const stepPos = new THREE.Vector3()
  const stepQuat = new THREE.Quaternion()
  const unitScale = new THREE.Vector3(1, 1, 1)

  for (let i = chain.length - 1; i >= 0; i--) {
    const link = chain[i]
    rosToThreePos(link.t[0], link.t[1], link.t[2], stepPos)
    rosToThreeQuat(link.q[0], link.q[1], link.q[2], link.q[3], stepQuat)
    stepMat.compose(stepPos, stepQuat, unitScale)
    acc.multiply(stepMat)
  }

  acc.decompose(outPos, outQuat, unitScale)
  return true
}

export class VoxelMapLayer implements SceneLayerPlugin {
  public readonly id = 'layer-voxel-map'
  public readonly name = '体素地图与实时扫描'
  public readonly entityPath = '/map/voxels'
  public readonly description = '50万点零GC GPU体素增量地图 + 实时激光扫描高亮叠加'
  public readonly defaultVisible = true

  private ctx: SceneLayerContext | null = null
  private readonly group = new THREE.Group()
  private readonly mapCloud: VoxelPointCloudGpu
  private readonly liveScanCloud: VoxelPointCloudGpu

  private visible = true
  private liveFrameMode: 0 | 1 = 0
  private readonly robotPos = new THREE.Vector3()
  private readonly robotQuat = new THREE.Quaternion()
  private hasRobotPose = false

  constructor() {
    this.group.name = 'layer-voxel-map'

    this.mapCloud = new VoxelPointCloudGpu({
      maxPoints: MAX_MAP_POINTS,
      pointSize: 3.0,
      colorMode: 0,
      alpha: 0.96,
      highlightColor: null,
      zClipRange: [-100, 100],
      zColorRange: [-0.5, 8.0]
    })

    // Bright muted gold/ivory highlight so live LiDAR hits gleam cleanly against EDL map
    this.liveScanCloud = new VoxelPointCloudGpu({
      maxPoints: LIVE_SCAN_MAX_POINTS,
      pointSize: 4.2,
      colorMode: 0,
      alpha: 0.98,
      highlightColor: '#e6c574',
      zClipRange: [-100, 100],
      zColorRange: [-0.5, 8.0]
    })

    this.group.add(this.mapCloud.points)
    this.group.add(this.liveScanCloud.points)
  }

  public mount(ctx: SceneLayerContext): void {
    this.ctx = ctx
    const pr = Math.min(ctx.renderer.getPixelRatio(), 2)
    this.mapCloud.setPixelRatio(pr)
    this.liveScanCloud.setPixelRatio(pr)
    this.group.visible = this.visible
    ctx.scene.add(this.group)
  }

  public setVisible(visible: boolean): void {
    this.visible = visible
    this.group.visible = visible
    this.ctx?.requestRender()
  }

  public isVisible(): boolean {
    return this.visible
  }

  public onVoxelDelta(delta: VoxelChunkDelta): void {
    this.mapCloud.appendDelta(delta.xyzi, delta.resetMap)
    this.ctx?.requestRender()
  }

  public onLiveScan(scan: LiveScanFrame): void {
    this.liveFrameMode = scan.frameMode
    this.liveScanCloud.setPoints(scan.xyzi)
    this.applyLiveScanTransform()
    this.ctx?.requestRender()
  }

  public onTfBatch(tf: TfBatch): void {
    const resolved = resolveTfWorldMatrix(
      tf,
      ['lidar_link', 'velodyne', 'livox_frame', 'base_link', 'base_footprint'],
      this.robotPos,
      this.robotQuat
    )
    if (resolved) {
      this.hasRobotPose = true
      if (this.liveFrameMode === 1) {
        this.applyLiveScanTransform()
      }
    }
  }

  public onMetrics(metrics: StudioMetrics): void {
    if (!this.hasRobotPose) {
      rosToThreePos(metrics.odom_x, metrics.odom_y, metrics.odom_z, this.robotPos)
      this.robotQuat.setFromAxisAngle(
        new THREE.Vector3(0, 1, 0),
        rosYawToThreeYaw((metrics.yaw_deg * Math.PI) / 180)
      )
      if (this.liveFrameMode === 1) {
        this.applyLiveScanTransform()
      }
    }
  }

  private applyLiveScanTransform(): void {
    if (this.liveFrameMode === 1) {
      this.liveScanCloud.points.position.copy(this.robotPos)
      this.liveScanCloud.points.quaternion.copy(this.robotQuat)
    } else {
      this.liveScanCloud.points.position.set(0, 0, 0)
      this.liveScanCloud.points.quaternion.identity()
    }
  }

  public setClipZ(zMin: number, zMax: number): void {
    this.mapCloud.setClipZ(zMin, zMax)
    this.liveScanCloud.setClipZ(zMin, zMax)
    this.ctx?.requestRender()
  }

  public setColorMode(mode: 'height' | 'intensity' | 'time'): void {
    const code: PointColorModeCode = mode === 'intensity' ? 1 : mode === 'time' ? 2 : 0
    this.mapCloud.setColorMode(code)
    this.ctx?.requestRender()
  }

  public setPointSize(px: number): void {
    this.mapCloud.setPointSize(px)
    this.liveScanCloud.setPointSize(Math.min(14, px * 1.32))
    this.ctx?.requestRender()
  }

  public setPixelRatio(pixelRatio: number): void {
    this.mapCloud.setPixelRatio(pixelRatio)
    this.liveScanCloud.setPixelRatio(pixelRatio)
  }

  public getMapPointCount(): number {
    return this.mapCloud.getActiveCount()
  }

  public getLiveScanPointCount(): number {
    return this.liveScanCloud.getActiveCount()
  }

  public pickNearestPoint(ray: THREE.Ray, maxDistM: number): PointPickHit | null {
    if (!this.visible) return null
    const mapHit = this.mapCloud.pickNearestPoint(ray, maxDistM)
    const scanHit = this.liveScanCloud.pickNearestPoint(ray, maxDistM)
    if (!mapHit) return scanHit
    if (!scanHit) return mapHit
    return scanHit.distanceToRay < mapHit.distanceToRay ? scanHit : mapHit
  }

  public dispose(): void {
    if (this.ctx) {
      this.ctx.scene.remove(this.group)
      this.ctx = null
    }
    this.mapCloud.dispose()
    this.liveScanCloud.dispose()
  }
}
