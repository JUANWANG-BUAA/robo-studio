//! Universal `OpenDatasetAdapter` supporting real open-source robotics datasets:
//! - Dense 3D point clouds: `.pcd` (ascii / binary / LZF), `.ply` (+ 3DGS PLY), KITTI `.bin`
//! - Real SLAM benchmark trajectories: KITTI 3×4 (`KITTI_00`) & TUM RGB-D (`fr2_desk`)
//! - Standard `.mcap` recordings (delegating to `McapReplayAdapter` with `stream_stats`)
//! - Native ROS 1 `.bag` v2.0 recordings (uncompressed + LZ4)

mod pointcloud;
mod rosbag;
mod trajectory;

use std::fs;
use std::path::Path;

use serde_json::{json, Value};

use rs_core::dataset::{
    is_gaussian_ply_bytes, parse_gaussian_ply_bytes, parse_kitti_bin_bytes, parse_pcd_bytes,
    parse_ply_bytes, OpenDatasetSummary, ParsedPointCloud,
};
use rs_core::mcap_reader::McapRecording;
use rs_core::mcap_stream::McapStreamStats;
use rs_core::rosbag1::{Ros1Bag, ROSBAG_V2_MAGIC};
use rs_core::wire::{GaussianSplat, TelemetryTimelinePayload};

use crate::mcap_source::McapReplayAdapter;
use crate::traits::{AdapterEvent, DataSourceAdapter, TimelineCommand};

use pointcloud::PointCloudDataset;
use rosbag::Ros1BagDataset;
use trajectory::TrajectoryDataset;

pub(super) const POINT_CLOUD_CHUNK_SIZE: usize = 16_384;
pub(super) const POINT_CLOUD_CHUNKS_PER_TICK: usize = 4;
pub(super) const POINT_CLOUD_DURATION_NS: u64 = 30_000_000_000;
pub(super) const MAX_DISPLAY_POSE_NODES: usize = 420;

enum InnerMode {
    PointCloud(PointCloudDataset),
    Trajectory(TrajectoryDataset),
    Mcap(McapReplayAdapter),
    Ros1Bag(Ros1BagDataset),
}

pub struct OpenDatasetAdapter {
    dataset_id: String,
    inner: InnerMode,
    parse_info: Value,
}

impl OpenDatasetAdapter {
    pub fn from_summary(summary: &OpenDatasetSummary) -> Result<Self, String> {
        let path = Path::new(&summary.path);
        let gt_path = summary.gt_path.as_deref().map(Path::new);
        let mut adapter = Self::from_path(path, gt_path)?;
        adapter.dataset_id = summary.id.clone();
        Ok(adapter)
    }

    pub fn from_path(path: &Path, gt_path: Option<&Path>) -> Result<Self, String> {
        if !path.is_file() {
            return Err(format!("dataset file not found: {}", path.display()));
        }
        let filename = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("dataset")
            .to_string();
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        match ext.as_str() {
            "pcd" | "ply" | "bin" => {
                let bytes = fs::read(path)
                    .map_err(|e| format!("failed to read {}: {e}", path.display()))?;
                let (parsed, splats) = match ext.as_str() {
                    "pcd" => (parse_pcd_bytes(&bytes)?, None),
                    "ply" => {
                        let parsed = parse_ply_bytes(&bytes)?;
                        let sp = if is_gaussian_ply_bytes(&bytes) {
                            parse_gaussian_ply_bytes(&bytes).ok()
                        } else {
                            None
                        };
                        (parsed, sp)
                    }
                    _ => (parse_kitti_bin_bytes(&bytes)?, None),
                };
                Ok(Self::from_parsed_pointcloud_with_splats(filename, parsed, splats))
            }
            "txt" => {
                let est_text = fs::read_to_string(path)
                    .map_err(|e| format!("failed to read trajectory {}: {e}", path.display()))?;
                let gt_text = match gt_path {
                    Some(gp) if gp.is_file() => Some(
                        fs::read_to_string(gp)
                            .map_err(|e| format!("failed to read GT {}: {e}", gp.display()))?,
                    ),
                    _ => None,
                };
                Self::from_trajectory_texts(filename, &est_text, gt_text.as_deref())
            }
            "mcap" => {
                let mcap = McapReplayAdapter::from_file(path)?;
                Ok(Self::from_mcap_adapter(filename, mcap))
            }
            "bag" => {
                let bag = Ros1Bag::from_file(path)?;
                Ok(Self::from_ros1_bag(filename, bag))
            }
            other => Err(format!(
                "unsupported dataset extension '.{other}' (expected .pcd, .ply, .bin, .txt, .mcap, or .bag)"
            )),
        }
    }

    /// Parses and instantiates an `OpenDatasetAdapter` directly from uploaded bytes.
    pub fn from_uploaded_bytes(
        filename: &str,
        bytes: &[u8],
    ) -> Result<(Self, OpenDatasetSummary), String> {
        if bytes.is_empty() {
            return Err("uploaded file is empty".to_string());
        }
        let clean_name = Path::new(filename)
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("upload")
            .to_string();
        let ext = Path::new(&clean_name)
            .extension()
            .and_then(|e| e.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        let adapter = match ext.as_str() {
            "pcd" => Self::from_parsed_pointcloud(clean_name.clone(), parse_pcd_bytes(bytes)?),
            "ply" => {
                let parsed = parse_ply_bytes(bytes)?;
                let splats = if is_gaussian_ply_bytes(bytes) {
                    parse_gaussian_ply_bytes(bytes).ok()
                } else {
                    None
                };
                Self::from_parsed_pointcloud_with_splats(clean_name.clone(), parsed, splats)
            }
            "bin" => {
                Self::from_parsed_pointcloud(clean_name.clone(), parse_kitti_bin_bytes(bytes)?)
            }
            "mcap" => {
                let rec = McapRecording::from_bytes(bytes)?;
                Self::from_mcap_adapter(clean_name.clone(), McapReplayAdapter::from_recording(rec))
            }
            "bag" => Self::from_ros1_bag(clean_name.clone(), Ros1Bag::from_bytes(bytes)?),
            "txt" => {
                let text = std::str::from_utf8(bytes)
                    .map_err(|e| format!("uploaded trajectory is not valid UTF-8: {e}"))?;
                Self::from_trajectory_texts(clean_name.clone(), text, None)?
            }
            _ => {
                if bytes.starts_with(ROSBAG_V2_MAGIC) {
                    Self::from_ros1_bag(clean_name.clone(), Ros1Bag::from_bytes(bytes)?)
                } else if bytes.starts_with(b"ply") {
                    Self::from_parsed_pointcloud(clean_name.clone(), parse_ply_bytes(bytes)?)
                } else if bytes.starts_with(&[0x89, b'M', b'C', b'A', b'P', 0x30, b'\r', b'\n']) {
                    let rec = McapRecording::from_bytes(bytes)?;
                    Self::from_mcap_adapter(
                        clean_name.clone(),
                        McapReplayAdapter::from_recording(rec),
                    )
                } else if bytes
                    .windows(6)
                    .take(256)
                    .any(|w| w == b"FIELDS" || w == b"POINTS")
                {
                    Self::from_parsed_pointcloud(clean_name.clone(), parse_pcd_bytes(bytes)?)
                } else {
                    return Err(format!(
                        "unsupported or unrecognized upload format for '{clean_name}'"
                    ));
                }
            }
        };

        let summary = adapter.build_summary(bytes.len() as u64);
        Ok((adapter, summary))
    }

    pub fn summary_stats(&self) -> Value {
        self.parse_info.clone()
    }

    fn from_mcap_adapter(name: String, mcap: McapReplayAdapter) -> Self {
        let msg_count = mcap.recording().messages.len();
        let topics = mcap.recording().topics();
        let parse_info = json!({
            "name": name,
            "category": "mcap",
            "format": "mcap_v0",
            "messages": msg_count,
            "topics": topics,
        });
        Self {
            dataset_id: name,
            inner: InnerMode::Mcap(mcap),
            parse_info,
        }
    }

    fn from_ros1_bag(name: String, bag: Ros1Bag) -> Self {
        let (rb, parse_info) = Ros1BagDataset::from_ros1_bag(name.clone(), bag);
        Self {
            dataset_id: name,
            inner: InnerMode::Ros1Bag(rb),
            parse_info,
        }
    }

    fn from_parsed_pointcloud(name: String, parsed: ParsedPointCloud) -> Self {
        Self::from_parsed_pointcloud_with_splats(name, parsed, None)
    }

    fn from_parsed_pointcloud_with_splats(
        name: String,
        parsed: ParsedPointCloud,
        raw_splats: Option<Vec<GaussianSplat>>,
    ) -> Self {
        let (pc, parse_info) =
            PointCloudDataset::from_parsed_with_splats(name.clone(), parsed, raw_splats);
        Self {
            dataset_id: name,
            inner: InnerMode::PointCloud(pc),
            parse_info,
        }
    }

    fn from_trajectory_texts(
        name: String,
        est_text: &str,
        gt_text: Option<&str>,
    ) -> Result<Self, String> {
        let (tr, parse_info) = TrajectoryDataset::from_texts(name.clone(), est_text, gt_text)?;
        Ok(Self {
            dataset_id: name,
            inner: InnerMode::Trajectory(tr),
            parse_info,
        })
    }

    fn build_summary(&self, size_bytes: u64) -> OpenDatasetSummary {
        match &self.inner {
            InnerMode::PointCloud(pc) => pc.build_summary(size_bytes),
            InnerMode::Trajectory(tr) => tr.build_summary(size_bytes),
            InnerMode::Mcap(mc) => {
                let rec = mc.recording();
                OpenDatasetSummary {
                    id: format!(
                        "upload_{}",
                        self.dataset_id.to_ascii_lowercase().replace('.', "_")
                    ),
                    name: self.dataset_id.clone(),
                    format: "mcap_v0".to_string(),
                    category: "mcap".to_string(),
                    path: format!("uploaded://{}", self.dataset_id),
                    gt_path: None,
                    size_bytes,
                    summary_text: format!(
                        "{} msgs, {} topics (MCAP v0)",
                        rec.messages.len(),
                        rec.topics().len()
                    ),
                    points_or_frames: rec.messages.len(),
                }
            }
            InnerMode::Ros1Bag(rb) => rb.build_summary(size_bytes),
        }
    }
}

impl DataSourceAdapter for OpenDatasetAdapter {
    fn id(&self) -> &str {
        "open_dataset"
    }

    fn mode(&self) -> &str {
        "replay"
    }

    fn stream_stats(&self) -> Option<McapStreamStats> {
        match &self.inner {
            InnerMode::Mcap(mc) => mc.stream_stats(),
            _ => None,
        }
    }

    fn tick(&mut self, dt_sec: f64) -> Vec<AdapterEvent> {
        match &mut self.inner {
            InnerMode::PointCloud(pc) => pc.tick(dt_sec),
            InnerMode::Trajectory(tr) => tr.tick(dt_sec),
            InnerMode::Mcap(mc) => mc.tick(dt_sec),
            InnerMode::Ros1Bag(rb) => rb.tick(dt_sec),
        }
    }

    fn apply_timeline(&mut self, cmd: TimelineCommand) -> Vec<AdapterEvent> {
        match &mut self.inner {
            InnerMode::PointCloud(pc) => pc.apply_timeline(cmd),
            InnerMode::Trajectory(tr) => tr.apply_timeline(cmd),
            InnerMode::Mcap(mc) => mc.apply_timeline(cmd),
            InnerMode::Ros1Bag(rb) => rb.apply_timeline(cmd),
        }
    }

    fn telemetry(&self) -> TelemetryTimelinePayload {
        match &self.inner {
            InnerMode::PointCloud(pc) => pc.telemetry(),
            InnerMode::Trajectory(tr) => tr.telemetry(),
            InnerMode::Mcap(mc) => {
                let mut tel = mc.telemetry();
                tel.source_id = "open_dataset".to_string();
                tel
            }
            InnerMode::Ros1Bag(rb) => rb.telemetry(),
        }
    }

    fn set_vla_prompt(&mut self, prompt: &str) -> Option<AdapterEvent> {
        match &mut self.inner {
            InnerMode::PointCloud(pc) => {
                pc.vla_prompt = prompt.to_string();
                let (_, _, vla) = pc.build_tf_and_scan();
                Some(AdapterEvent::VlaVlmOverlay {
                    timestamp_ns: pc.cursor_ns,
                    payload: vla,
                })
            }
            InnerMode::Trajectory(tr) => {
                tr.vla_prompt = prompt.to_string();
                let idx = tr.frame_idx_for_cursor();
                Some(AdapterEvent::VlaVlmOverlay {
                    timestamp_ns: tr.cursor_ns,
                    payload: tr.build_vla_lookahead(idx),
                })
            }
            InnerMode::Mcap(_) | InnerMode::Ros1Bag(_) => None,
        }
    }

    fn last_parse_info(&self) -> Option<Value> {
        Some(self.parse_info.clone())
    }

    fn current_mcap_recording(&self) -> Option<&McapRecording> {
        match &self.inner {
            InnerMode::Mcap(mc) => Some(mc.recording()),
            _ => None,
        }
    }
}
