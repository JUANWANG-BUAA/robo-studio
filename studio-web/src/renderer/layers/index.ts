import type { SceneLayerPlugin } from '@/sdk/types'
import { CovarianceLayer } from './CovarianceLayer'
import { MeasureLayer, type MeasurementResult } from './MeasureLayer'
import { PoseGraphLayer } from './PoseGraphLayer'
import { TruthHeatmapLayer } from './TruthHeatmapLayer'
import { VehicleTfLayer } from './VehicleTfLayer'
import { VlaOverlayLayer } from './VlaOverlayLayer'
import { VoxelMapLayer } from './VoxelMapLayer'

export {
  rosToThreePos,
  threeToRosPos,
  rosToThreeQuat,
  rosYawToThreeYaw,
  sampleScientificRamp,
  sampleAteErrorColor
} from '../coords'

export {
  VoxelMapLayer,
  PoseGraphLayer,
  CovarianceLayer,
  TruthHeatmapLayer,
  VehicleTfLayer,
  MeasureLayer,
  VlaOverlayLayer
}
export type { MeasurementResult }

export interface BuiltinSceneLayerSet {
  voxelMap: VoxelMapLayer
  poseGraph: PoseGraphLayer
  covariance: CovarianceLayer
  truthHeatmap: TruthHeatmapLayer
  vehicleTf: VehicleTfLayer
  measure: MeasureLayer
  vlaOverlay: VlaOverlayLayer
  all: SceneLayerPlugin[]
}

export function createBuiltinSceneLayers(): BuiltinSceneLayerSet {
  const voxelMap = new VoxelMapLayer()
  const poseGraph = new PoseGraphLayer()
  const covariance = new CovarianceLayer()
  const truthHeatmap = new TruthHeatmapLayer()
  const vehicleTf = new VehicleTfLayer()
  const measure = new MeasureLayer()
  const vlaOverlay = new VlaOverlayLayer()

  return {
    voxelMap,
    poseGraph,
    covariance,
    truthHeatmap,
    vehicleTf,
    measure,
    vlaOverlay,
    all: [voxelMap, poseGraph, covariance, truthHeatmap, vehicleTf, measure, vlaOverlay]
  }
}
