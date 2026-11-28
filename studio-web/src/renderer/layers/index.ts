import type { SceneLayerPlugin } from '@/sdk/types'
import { CovarianceLayer } from './CovarianceLayer'
import { GaussianSplatLayer } from './GaussianSplatLayer'
import { MeasureLayer, type MeasurementResult } from './MeasureLayer'
import {
  ANNOTATION_CLASSES,
  MeasureAnnotateLayer,
  type AnnotatedBox3D,
  type AnnotationClass,
  type AnnotationClassMeta,
  type MeasureRulerResult
} from './MeasureAnnotateLayer'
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
  MeasureAnnotateLayer,
  ANNOTATION_CLASSES,
  VlaOverlayLayer,
  UrdfModelLayer,
  GaussianSplatLayer,
  NavGoalLayer
}
export type {
  MeasurementResult,
  MeasureRulerResult,
  AnnotatedBox3D,
  AnnotationClass,
  AnnotationClassMeta
}

export interface BuiltinSceneLayerSet {
  voxelMap: VoxelMapLayer
  poseGraph: PoseGraphLayer
  covariance: CovarianceLayer
  truthHeatmap: TruthHeatmapLayer
  vehicleTf: VehicleTfLayer
  measureAnnotate: MeasureAnnotateLayer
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
  const measureAnnotate = new MeasureAnnotateLayer()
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
    measureAnnotate,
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
      measureAnnotate,
      vlaOverlay,
      urdfModel,
      gaussianSplats,
      navGoal
    ]
  }
}
