import type { SceneLayerPlugin } from '@/sdk/types'
import { CovarianceLayer } from './CovarianceLayer'
import { GaussianSplatLayer } from './GaussianSplatLayer'
import { MeasureLayer, type MeasurementResult } from './MeasureLayer'
import { NavGoalLayer } from './NavGoalLayer'
import { PoseGraphLayer } from './PoseGraphLayer'
import { TruthHeatmapLayer } from './TruthHeatmapLayer'
import { UrdfModelLayer } from './UrdfModelLayer'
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
  VlaOverlayLayer,
  UrdfModelLayer,
  GaussianSplatLayer,
  NavGoalLayer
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
  urdfModel: UrdfModelLayer
  gaussianSplats: GaussianSplatLayer
  navGoal: NavGoalLayer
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
  const urdfModel = new UrdfModelLayer()
  const gaussianSplats = new GaussianSplatLayer()
  const navGoal = new NavGoalLayer()

  return {
    voxelMap,
    poseGraph,
    covariance,
    truthHeatmap,
    vehicleTf,
    measure,
    vlaOverlay,
    urdfModel,
    gaussianSplats,
    navGoal,
    all: [
      voxelMap,
      poseGraph,
      covariance,
      truthHeatmap,
      vehicleTf,
      measure,
      vlaOverlay,
      urdfModel,
      gaussianSplats,
      navGoal
    ]
  }
}
