//! Extensible data source adapter contracts and protocol plugin manifests.

use serde::{Deserialize, Serialize};

use rs_core::mcap_reader::McapRecording;
use rs_core::mcap_stream::McapStreamStats;
use rs_core::slam::PoseGraph;
use rs_core::wire::{
    GaussianSplat, JointStatesPayload, NavGoal, TelemetryTimelinePayload, TfBatchPayload,
    VlaVlmOverlayPayload,
};

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DataSourceManifest {
    pub id: String,
    pub name: String,
    pub protocol: String,
    pub description: String,
    pub capabilities: Vec<String>,
    /// `"active"` | `"available"` | `"stub"`
    pub status: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub default_url: Option<String>,
}

#[derive(Debug, Clone)]
pub enum AdapterEvent {
    VoxelChunkDelta {
        timestamp_ns: u64,
        reset_map: bool,
        voxel_size_mm: u16,
        points: Vec<[f32; 4]>,
    },
    LiveScanPoints {
        timestamp_ns: u64,
        /// `0 = world`, `1 = sensor`
        frame_mode: u8,
        points: Vec<[f32; 4]>,
    },
    TfBatch {
        timestamp_ns: u64,
        payload: TfBatchPayload,
    },
    PoseGraph {
        timestamp_ns: u64,
        payload: PoseGraph,
    },
    CameraRgb24 {
        timestamp_ns: u64,
        width: u32,
        height: u32,
        frame_seq: u32,
        rgb24: Vec<u8>,
    },
    TelemetryAndTimeline {
        timestamp_ns: u64,
        payload: TelemetryTimelinePayload,
    },
    VlaVlmOverlay {
        timestamp_ns: u64,
        payload: VlaVlmOverlayPayload,
    },
    CompressedVideoFrame {
        timestamp_ns: u64,
        cam_id: u8,
        codec: u8,
        raw_kb: u16,
        width: u32,
        height: u32,
        frame_seq: u32,
        data: Vec<u8>,
    },
    JointStates {
        timestamp_ns: u64,
        payload: JointStatesPayload,
    },
    GaussianSplatBatch {
        timestamp_ns: u64,
        reset: bool,
        splats: Vec<GaussianSplat>,
    },
    CustomCdrDecoded {
        timestamp_ns: u64,
        topic: String,
        schema_name: String,
        decoded: serde_json::Value,
        numeric_series: Vec<(String, f64)>,
    },
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum TimelineCommand {
    Play,
    Pause,
    Toggle,
    Seek { cursor_ns: u64 },
    StepForward,
    StepBackward,
    SetSpeed { speed: f64 },
    Reset,
}

/// Unified interface implemented by all live and replay RoboStudio data sources.
pub trait DataSourceAdapter: Send {
    fn id(&self) -> &str;
    fn mode(&self) -> &str;
    /// Advances the adapter by `dt_sec` and returns `AdapterEvent`s ready to stream.
    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent>;
    /// Applies timeline control (`play`, `pause`, `seek`, `step`, `set_speed`, `reset`)
    /// and returns any immediate state-sync events.
    fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent>;
    /// Returns the latest telemetry/timeline snapshot.
    fn telemetry(&self) -> TelemetryTimelinePayload;
    /// Updates the active VLA/VLM natural-language prompt and optionally emits an immediate overlay event.
    fn set_vla_prompt(&mut self, _prompt: &str) -> Option<AdapterEvent> {
        None
    }
    /// Optional structured metadata about the most recently parsed dataset/source.
    fn last_parse_info(&self) -> Option<serde_json::Value> {
        None
    }
    /// Sets live target joint positions (e.g. `POST /api/robot/joints`) and optionally emits an immediate event.
    fn set_joint_targets(
        &mut self,
        _positions: Vec<f32>,
        _names: Option<Vec<String>>,
    ) -> Option<AdapterEvent> {
        None
    }
    /// Sets a live 2D navigation goal (e.g. `POST /api/nav/goal`) and returns immediate sync events.
    fn set_nav_goal(&mut self, _goal: NavGoal) -> Vec<AdapterEvent> {
        Vec::new()
    }
    /// Returns the underlying `McapRecording` if this adapter is backed by an MCAP file (for slicing).
    fn current_mcap_recording(&self) -> Option<&McapRecording> {
        None
    }
    /// Returns live out-of-core MCAP disk-streaming & bounded LRU chunk cache stats, if backed by disk.
    fn stream_stats(&self) -> Option<McapStreamStats> {
        None
    }
    /// Switches the runtime compressed video codec (`0 = jpeg`, `1 = h264_annexb`).
    fn set_video_codec(&mut self, _codec: u8) -> Vec<AdapterEvent> {
        Vec::new()
    }
    /// Returns the active compressed video codec (`0 = jpeg`, `1 = h264_annexb`).
    fn video_codec(&self) -> u8 {
        rs_core::wire::VIDEO_CODEC_JPEG
    }
    /// Reconfigures 3DGS Gaussian Splat density (`2400..=200000`) and returns chunked batch events.
    fn set_splat_density(&mut self, _count: usize) -> Vec<AdapterEvent> {
        Vec::new()
    }
    /// Returns the configured target 3DGS splat count for this adapter (0 if unsupported).
    fn splat_target_count(&self) -> usize {
        0
    }
}

/// Extensible plugin stub illustrating how Zenoh / ROS2 DDS / SocketCAN adapters register cleanly.
pub struct ZenohRos2PluginStub {
    telemetry: TelemetryTimelinePayload,
}

impl ZenohRos2PluginStub {
    pub fn manifest() -> DataSourceManifest {
        DataSourceManifest {
            id: "zenoh_ros2_dds".to_string(),
            name: "Zenoh / ROS2 DDS Bridge".to_string(),
            protocol: "zenoh-dds-v1".to_string(),
            description: "Extensible plugin stub for native ROS2 CDR topics over Zenoh/DDS & SocketCAN telemetry.".to_string(),
            capabilities: vec![
                "pointcloud2".to_string(),
                "tf2".to_string(),
                "nav_odometry".to_string(),
                "socketcan".to_string(),
            ],
            status: "stub".to_string(),
            default_url: Some("tcp/127.0.0.1:7447".to_string()),
        }
    }

    pub fn new() -> Self {
        let mut telemetry = TelemetryTimelinePayload::default();
        telemetry.source_id = "zenoh_ros2_dds".to_string();
        telemetry.mode = "live".to_string();
        telemetry.playing = false;
        Self { telemetry }
    }
}

impl Default for ZenohRos2PluginStub {
    fn default() -> Self {
        Self::new()
    }
}

impl DataSourceAdapter for ZenohRos2PluginStub {
    fn id(&self) -> &str {
        "zenoh_ros2_dds"
    }

    fn mode(&self) -> &str {
        "live"
    }

    fn tick(&mut self, _dt_sec: f64) -> Vec<AdapterEvent> {
        Vec::new()
    }

    fn apply_timeline(&mut self, _cmd: TimelineCommand) -> Vec<AdapterEvent> {
        Vec::new()
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        self.telemetry.clone()
    }
}

/// Builds the catalog of available RoboStudio data sources with the active source highlighted.
pub fn build_source_catalog(
    active_source_id: &str,
    foxglove_url: &str,
) -> Vec<DataSourceManifest> {
    let status_for = |id: &str| {
        if id == active_source_id {
            "active".to_string()
        } else {
            "available".to_string()
        }
    };
    vec![
        DataSourceManifest {
            id: "slam_demo".to_string(),
            name: "Architectural Campus SLAM Benchmark".to_string(),
            protocol: "rsb1-internal".to_string(),
            description: "High-density 3D courtyard & multi-floor atrium (~180k voxels), 20Hz coupled LiDAR + pinhole camera, 6 loop closures & ATE/RPE diagnostics.".to_string(),
            capabilities: vec![
                "voxel_map".to_string(),
                "live_scan".to_string(),
                "camera_rgb".to_string(),
                "pose_graph".to_string(),
                "tf".to_string(),
                "vla_vlm".to_string(),
                "time_travel".to_string(),
            ],
            status: status_for("slam_demo"),
            default_url: None,
        },
        DataSourceManifest {
            id: "open_dataset".to_string(),
            name: "Open-Source Robotics Datasets (PCD/PLY/KITTI/TUM)".to_string(),
            protocol: "rsb1-dataset".to_string(),
            description: "Lossless PCD v0.7 (ascii/binary/LZF binary_compressed), PLY, KITTI Velodyne/Odometry & TUM RGB-D trajectories with real ATE/RPE & loop closures.".to_string(),
            capabilities: vec![
                "voxel_map".to_string(),
                "live_scan".to_string(),
                "pose_graph".to_string(),
                "tf".to_string(),
                "vla_vlm".to_string(),
                "time_travel".to_string(),
            ],
            status: status_for("open_dataset"),
            default_url: None,
        },
        DataSourceManifest {
            id: "foxglove_ws".to_string(),
            name: "SimpleCar-RS Live (Foxglove WS)".to_string(),
            protocol: "foxglove.websocket.v1".to_string(),
            description: "Live RFC 6455 Foxglove WebSocket v1 client streaming /tf, /lidar/points, /camera/image & /gps/fix with incremental VoxelHashMap.".to_string(),
            capabilities: vec![
                "voxel_map".to_string(),
                "live_scan".to_string(),
                "camera_rgb".to_string(),
                "tf".to_string(),
                "gps".to_string(),
            ],
            status: status_for("foxglove_ws"),
            default_url: Some(foxglove_url.to_string()),
        },
        DataSourceManifest {
            id: "mcap_replay".to_string(),
            name: "MCAP v0 Time-Travel Replay".to_string(),
            protocol: "mcap-v0".to_string(),
            description: "O(log N) indexed playback of SimpleCar-RS / Foxglove .mcap recordings with sibling KITTI .bin LiDAR & .ppm RGB24 frames.".to_string(),
            capabilities: vec![
                "voxel_map".to_string(),
                "live_scan".to_string(),
                "camera_rgb".to_string(),
                "tf".to_string(),
                "time_travel".to_string(),
            ],
            status: status_for("mcap_replay"),
            default_url: None,
        },
        crate::zenoh_bridge::ZenohRos2Adapter::manifest(
            active_source_id,
            "http://127.0.0.1:8000",
        ),
    ]
}
