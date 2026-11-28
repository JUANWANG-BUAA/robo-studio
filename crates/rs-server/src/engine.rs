//! Runtime orchestration engine: `ServerConfig`, `StudioServer` (`ServerHandle`),
//! `AppState`, background 20 Hz adapter tick loop, event-to-store/RSB1 fanout,
//! and TCP accept loop.

use std::collections::HashMap;
use std::io;
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use serde_json::Value;

use rs_adapters::dds_rtps::DdsRtpsService;
use rs_adapters::foxglove_ws::FoxgloveWsAdapter;
use rs_adapters::mcap_source::McapReplayAdapter;
use rs_adapters::open_dataset::OpenDatasetAdapter;
use rs_adapters::ros1_bridge::{Ros1BridgeService, DEFAULT_ROS1_MASTER_URI};
use rs_adapters::slam_demo::{SlamDemoAdapter, SPLAT_STREAM_CHUNK_SIZE};
use rs_adapters::traits::{AdapterEvent, DataSourceAdapter};
use rs_adapters::zenoh_bridge::ZenohRos2Adapter;
use rs_core::dataset::discover_open_datasets;
use rs_core::h264_nal::VideoPassthroughState;
use rs_core::mcap_reader::discover_mcap_files;
use rs_core::store::{
    CachedCameraFrame, CachedCompressedCamera, CachedLiveScan, RecordedEpisodeMessage, StudioStore,
};
use rs_core::wire::{
    encode_camera_rgb24, encode_compressed_video_frame, encode_gaussian_splat_batch,
    encode_joint_states, encode_live_scan_points, encode_pose_graph, encode_telemetry_timeline,
    encode_tf_batch, encode_vla_vlm_overlay, encode_voxel_chunk_delta, VIDEO_CODEC_JPEG,
};

use crate::routes::handle_connection;
use crate::ws_hub::WsBinHub;

const TICK_INTERVAL_MS: u64 = 50; // 20 Hz

#[derive(Debug, Clone)]
pub struct ServerConfig {
    pub bind_addr: String,
    pub simplecar_http_url: String,
    pub simplecar_foxglove_url: String,
    pub mcap_dir: PathBuf,
    pub dataset_dir: PathBuf,
    pub exports_dir: PathBuf,
    pub plugins_dir: PathBuf,
    pub urdf_assets_dir: PathBuf,
    pub dds_domain_id: u16,
    pub dds_enabled: bool,
    pub ros1_master_uri: String,
    pub initial_source: String,
}

fn user_home_dir() -> Option<PathBuf> {
    if let Some(h) = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE")) {
        if !h.is_empty() {
            return Some(PathBuf::from(h));
        }
    }
    if let (Some(drive), Some(path)) = (std::env::var_os("HOMEDRIVE"), std::env::var_os("HOMEPATH"))
    {
        if !drive.is_empty() && !path.is_empty() {
            let mut combined = drive;
            combined.push(path);
            return Some(PathBuf::from(combined));
        }
    }
    None
}

fn default_workspace_root() -> PathBuf {
    let manifest_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .map(Path::to_path_buf);
    if let Some(root) = manifest_root {
        if root.is_dir() {
            return root;
        }
    }
    std::env::current_dir().unwrap_or_else(|_| std::env::temp_dir().join("robostudio"))
}

fn default_user_subdir(sub: &str, fallback: &str) -> PathBuf {
    if let Some(home) = user_home_dir() {
        return home.join(".robostudio").join(sub);
    }
    default_workspace_root().join(fallback)
}

impl Default for ServerConfig {
    fn default() -> Self {
        let ws_root = default_workspace_root();
        let sibling_mcap = ws_root
            .parent()
            .map(|p| p.join("simplecar-rs").join("recordings"))
            .unwrap_or_else(|| ws_root.join("recordings"));
        Self {
            bind_addr: "127.0.0.1:9000".to_string(),
            simplecar_http_url: "http://127.0.0.1:8000".to_string(),
            simplecar_foxglove_url: "ws://127.0.0.1:8765".to_string(),
            mcap_dir: sibling_mcap,
            dataset_dir: ws_root.join("datasets"),
            exports_dir: ws_root.join("exports"),
            plugins_dir: default_user_subdir("plugins", ".robostudio_plugins"),
            urdf_assets_dir: default_user_subdir("urdf_assets", ".robostudio_urdf_assets"),
            dds_domain_id: 0,
            dds_enabled: true,
            ros1_master_uri: DEFAULT_ROS1_MASTER_URI.to_string(),
            initial_source: "slam_demo".to_string(),
        }
    }
}

pub(crate) struct RuntimeState {
    pub adapter: Box<dyn DataSourceAdapter>,
    pub store: StudioStore,
    pub active_source_id: String,
    pub last_parse_info: Option<Value>,
}

pub(crate) struct AppState {
    pub config: ServerConfig,
    pub runtime: Mutex<RuntimeState>,
    pub dds_rtps: DdsRtpsService,
    pub ros1_bridge: Ros1BridgeService,
    pub video_codec: AtomicU8,
    pub video_passthrough: Mutex<HashMap<u8, VideoPassthroughState>>,
    pub ws_hub: WsBinHub,
    pub started_at: Instant,
    pub shutdown: AtomicBool,
}

pub struct StudioServer {
    addr: SocketAddr,
    shared: Arc<AppState>,
    accept_thread: Mutex<Option<JoinHandle<()>>>,
    tick_thread: Mutex<Option<JoinHandle<()>>>,
}

/// Alias for [`StudioServer`].
pub type ServerHandle = StudioServer;

/// Convenience constructor spawning a [`StudioServer`] from `config`.
pub fn start_server(config: ServerConfig) -> io::Result<StudioServer> {
    StudioServer::spawn(config)
}

impl StudioServer {
    pub fn spawn(config: ServerConfig) -> io::Result<Self> {
        let listener = TcpListener::bind(&config.bind_addr)?;
        listener.set_nonblocking(true)?;
        let addr = listener.local_addr()?;

        let (initial_id, mut adapter) =
            create_adapter(&config.initial_source, None, None, None, None, &config)
                .unwrap_or_else(|_| ("slam_demo".to_string(), Box::new(SlamDemoAdapter::new())));

        let mut store = StudioStore::default();
        store.reset_for_source(&initial_id, adapter.mode());
        let last_parse_info = adapter.last_parse_info();
        let prime_events = adapter.tick(0.05);
        let _ = apply_events_to_store(&mut store, prime_events);

        let dds_rtps = DdsRtpsService::new(config.dds_domain_id, config.dds_enabled);
        let ros1_bridge = Ros1BridgeService::new(config.ros1_master_uri.clone());
        let shared = Arc::new(AppState {
            config,
            runtime: Mutex::new(RuntimeState {
                adapter,
                store,
                active_source_id: initial_id,
                last_parse_info,
            }),
            dds_rtps,
            ros1_bridge,
            video_codec: AtomicU8::new(VIDEO_CODEC_JPEG),
            video_passthrough: Mutex::new(HashMap::new()),
            ws_hub: WsBinHub::new(),
            started_at: Instant::now(),
            shutdown: AtomicBool::new(false),
        });

        let st_tick = Arc::clone(&shared);
        let tick_jh = thread::Builder::new()
            .name("rs-engine-tick".to_string())
            .spawn(move || engine_tick_loop(st_tick))?;

        let st_accept = Arc::clone(&shared);
        let accept_jh = thread::Builder::new()
            .name("rs-http-accept".to_string())
            .spawn(move || accept_loop(listener, st_accept))?;

        Ok(Self {
            addr,
            shared,
            accept_thread: Mutex::new(Some(accept_jh)),
            tick_thread: Mutex::new(Some(tick_jh)),
        })
    }

    pub fn local_addr(&self) -> SocketAddr {
        self.addr
    }

    pub fn shutdown(&self) {
        self.shared.shutdown.store(true, Ordering::SeqCst);
        self.shared.dds_rtps.shutdown();
        self.shared.ws_hub.shutdown();
        let _ = TcpStream::connect(self.addr);
        if let Some(jh) = self.accept_thread.lock().unwrap().take() {
            let _ = jh.join();
        }
        if let Some(jh) = self.tick_thread.lock().unwrap().take() {
            let _ = jh.join();
        }
    }
}

impl Drop for StudioServer {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn accept_loop(listener: TcpListener, app: Arc<AppState>) {
    while !app.shutdown.load(Ordering::Acquire) {
        match listener.accept() {
            Ok((stream, _)) => {
                if app.shutdown.load(Ordering::Acquire) {
                    break;
                }
                let _ = stream.set_nonblocking(false);
                let _ = stream.set_nodelay(true);
                let _ = stream.set_read_timeout(Some(Duration::from_secs(3)));
                let _ = stream.set_write_timeout(Some(Duration::from_secs(3)));
                let st = Arc::clone(&app);
                let _ = thread::Builder::new()
                    .name("rs-http-conn".to_string())
                    .spawn(move || handle_connection(stream, st));
            }
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                thread::sleep(Duration::from_millis(5));
            }
            Err(_) => thread::sleep(Duration::from_millis(10)),
        }
    }
}

pub(crate) fn create_adapter(
    source_id: &str,
    custom_url: Option<&str>,
    mcap_path: Option<&str>,
    dataset_id: Option<&str>,
    gt_path: Option<&str>,
    config: &ServerConfig,
) -> Result<(String, Box<dyn DataSourceAdapter>), String> {
    match source_id {
        "slam_demo" => Ok(("slam_demo".to_string(), Box::new(SlamDemoAdapter::new()))),
        "open_dataset" => {
            let adapter = if let Some(ds_id) = dataset_id {
                let datasets = discover_open_datasets(&config.dataset_dir);
                if let Some(summary) = datasets.iter().find(|d| d.id == ds_id || d.name == ds_id) {
                    OpenDatasetAdapter::from_summary(summary)?
                } else if Path::new(ds_id).is_file() {
                    OpenDatasetAdapter::from_path(Path::new(ds_id), gt_path.map(Path::new))?
                } else {
                    return Err(format!(
                        "open dataset '{ds_id}' not found in {}",
                        config.dataset_dir.display()
                    ));
                }
            } else if let Some(p) = mcap_path {
                OpenDatasetAdapter::from_path(Path::new(p), gt_path.map(Path::new))?
            } else {
                let datasets = discover_open_datasets(&config.dataset_dir);
                let first = datasets.first().ok_or_else(|| {
                    format!("no open datasets found in {}", config.dataset_dir.display())
                })?;
                OpenDatasetAdapter::from_summary(first)?
            };
            Ok(("open_dataset".to_string(), Box::new(adapter)))
        }
        "foxglove_ws" | "foxglove_simplecar" => {
            let url = custom_url.unwrap_or(&config.simplecar_foxglove_url);
            Ok(("foxglove_simplecar".to_string(), Box::new(FoxgloveWsAdapter::new(url))))
        }
        "mcap_replay" => {
            let resolved_path = if let Some(p) = mcap_path {
                PathBuf::from(p)
            } else {
                let files = discover_mcap_files(&config.mcap_dir);
                let first = files.first().ok_or_else(|| {
                    format!("no .mcap files found in {}", config.mcap_dir.display())
                })?;
                PathBuf::from(&first.path)
            };
            Ok(("mcap_replay".to_string(), Box::new(McapReplayAdapter::from_file(&resolved_path)?)))
        }
        "zenoh_ros2_dds" | "zenoh_bridge" => {
            let url = custom_url.unwrap_or("http://127.0.0.1:8000");
            Ok(("zenoh_ros2_dds".to_string(), Box::new(ZenohRos2Adapter::new(url))))
        }
        other => Err(format!("unknown data source id: '{other}'")),
    }
}

fn engine_tick_loop(app: Arc<AppState>) {
    let mut last = Instant::now();
    while !app.shutdown.load(Ordering::Acquire) {
        thread::sleep(Duration::from_millis(TICK_INTERVAL_MS));
        if app.shutdown.load(Ordering::Acquire) {
            break;
        }
        let now = Instant::now();
        let dt = now.duration_since(last).as_secs_f64().clamp(0.005, 0.25);
        last = now;

        let (ros1_pts, ros1_scalars) = app.ros1_bridge.drain_live_events();
        let frames = {
            let mut rt = app.runtime.lock().unwrap();
            let events = rt.adapter.tick(dt);
            let mut out = apply_events_to_store(&mut rt.store, events);
            if !ros1_scalars.is_empty() {
                let t_s = rt.store.telemetry.cursor_ns as f64 / 1e9;
                for (name, val) in ros1_scalars {
                    rt.store.signals.push(&name, t_s, val);
                    rt.store.custom_numeric_series.insert(name, val);
                }
            }
            if !ros1_pts.is_empty() {
                let ts_ns = rt.store.telemetry.cursor_ns;
                let seq = rt.store.next_seq();
                out.push(rs_core::wire::encode_live_scan_points(ts_ns, seq, 0, &ros1_pts));
                rt.store.latest_scan = Some(CachedLiveScan {
                    timestamp_ns: ts_ns,
                    frame_mode: 0,
                    points: ros1_pts,
                });
            }
            out
        };
        for frame in &frames {
            app.ws_hub.broadcast_binary(frame);
        }
    }
}

fn push_json_episode<T: serde::Serialize>(
    store: &mut StudioStore,
    timestamp_ns: u64,
    topic: &str,
    schema_name: &str,
    val: &T,
) {
    if let Ok(data) = serde_json::to_vec(val) {
        store.push_episode_message(RecordedEpisodeMessage {
            timestamp_ns,
            topic: topic.to_string(),
            schema_name: schema_name.to_string(),
            encoding: "json".to_string(),
            data,
        });
    }
}

/// Applies `AdapterEvent`s to `StudioStore` + `SignalBus` and encodes the corresponding `RSB1` frames.
pub(crate) fn apply_events_to_store(
    store: &mut StudioStore,
    events: Vec<AdapterEvent>,
) -> Vec<Vec<u8>> {
    let mut frames = Vec::with_capacity(events.len());
    for ev in events {
        apply_adapter_event(store, ev, &mut frames);
    }
    frames
}

pub(crate) fn apply_adapter_event(
    store: &mut StudioStore,
    ev: AdapterEvent,
    frames: &mut Vec<Vec<u8>>,
) {
    match ev {
        AdapterEvent::VoxelChunkDelta { timestamp_ns, reset_map, voxel_size_mm, points } => {
            if reset_map {
                store.octree.clear();
            }
            if !points.is_empty() {
                store.octree.insert_batch(&points);
            }
            if voxel_size_mm <= 5 {
                if reset_map {
                    store.voxel_map.clear();
                    store.exact_points = Some((voxel_size_mm, Vec::new()));
                }
                if !points.is_empty() {
                    let (_, buf) = store
                        .exact_points
                        .get_or_insert_with(|| (voxel_size_mm, Vec::new()));
                    buf.extend_from_slice(&points);
                }
            } else {
                if reset_map {
                    store.exact_points = None;
                    store.voxel_map.clear();
                }
                if !points.is_empty() {
                    store.voxel_map.insert_points_bulk(&points);
                }
            }
            store.telemetry.metrics.map_voxels = store.total_map_points() as u64;
            let seq = store.next_seq();
            frames.push(encode_voxel_chunk_delta(timestamp_ns, seq, reset_map, voxel_size_mm, &points));
        }
        AdapterEvent::LiveScanPoints { timestamp_ns, frame_mode, points } => {
            let seq = store.next_seq();
            frames.push(encode_live_scan_points(timestamp_ns, seq, frame_mode, &points));
            store.latest_scan = Some(CachedLiveScan { timestamp_ns, frame_mode, points });
        }
        AdapterEvent::TfBatch { timestamp_ns, payload } => {
            let seq = store.next_seq();
            frames.push(encode_tf_batch(timestamp_ns, seq, &payload));
            push_json_episode(store, timestamp_ns, "/tf", "foxglove.FrameTransforms", &payload);
            store.latest_tf = Some((timestamp_ns, payload));
        }
        AdapterEvent::PoseGraph { timestamp_ns, payload } => {
            let t_s = timestamp_ns as f64 * 1e-9;
            store.signals.push_batch(t_s, [
                ("slam/loop_closures", payload.stats.loop_closures as f64),
                ("slam/ate_m", payload.stats.ate_rmse_m),
            ]);
            let seq = store.next_seq();
            frames.push(encode_pose_graph(timestamp_ns, seq, &payload));
            store.latest_pose_graph = Some((timestamp_ns, payload));
        }
        AdapterEvent::CameraRgb24 { timestamp_ns, width, height, frame_seq, rgb24 } => {
            let seq = store.next_seq();
            frames.push(encode_camera_rgb24(timestamp_ns, seq, width, height, frame_seq, &rgb24));
            store.latest_camera = Some(CachedCameraFrame { timestamp_ns, width, height, frame_seq, rgb24 });
        }
        AdapterEvent::CompressedVideoFrame { timestamp_ns, cam_id, codec, raw_kb, width, height, frame_seq, data } => {
            let seq = store.next_seq();
            frames.push(encode_compressed_video_frame(
                timestamp_ns, seq, cam_id, codec, raw_kb, width, height, frame_seq, &data,
            ));
            store.latest_compressed_cameras.insert(cam_id, CachedCompressedCamera {
                timestamp_ns, cam_id, codec, raw_kb, width, height, frame_seq, data,
            });
        }
        AdapterEvent::TelemetryAndTimeline { timestamp_ns, mut payload } => {
            if payload.metrics.map_voxels == 0 {
                payload.metrics.map_voxels = store.total_map_points() as u64;
            }
            let t_s = if timestamp_ns > 0 { timestamp_ns } else { payload.cursor_ns } as f64 * 1e-9;
            store.signals.push_batch(t_s, [
                ("slam/vx", payload.metrics.speed_mps),
                ("slam/yaw_rate", payload.metrics.steering_deg.to_radians()),
                ("slam/ate_m", payload.metrics.ate_rmse_m),
                ("slam/rpe_m", payload.metrics.rpe_rmse_m),
                ("slam/degeneracy", payload.metrics.degeneracy),
                ("slam/battery_soc", payload.metrics.battery_soc),
            ]);
            let seq = store.next_seq();
            frames.push(encode_telemetry_timeline(timestamp_ns, seq, &payload));
            push_json_episode(store, timestamp_ns, "/robostudio/metrics", "robostudio.StudioMetrics", &payload.metrics);
            store.telemetry = payload;
        }
        AdapterEvent::VlaVlmOverlay { timestamp_ns, payload } => {
            if store
                .vla_external_override_until
                .is_some_and(|until| std::time::Instant::now() < until)
            {
                return;
            }
            let seq = store.next_seq();
            frames.push(encode_vla_vlm_overlay(timestamp_ns, seq, &payload));
            push_json_episode(store, timestamp_ns, "/vla/action_chunk", "robostudio.VlaVlmOverlay", &payload);
            store.latest_vla = Some((timestamp_ns, payload));
        }
        AdapterEvent::JointStates { timestamp_ns, payload } => {
            let t_s = timestamp_ns as f64 * 1e-9;
            for (name, &pos) in payload.names.iter().zip(payload.positions.iter()) {
                store.signals.push(&format!("arm/{name}"), t_s, pos as f64);
            }
            let seq = store.next_seq();
            frames.push(encode_joint_states(timestamp_ns, seq, &payload));
            push_json_episode(store, timestamp_ns, "/joint_states", "robostudio.JointStates", &payload);
            store.latest_joint_states = Some((timestamp_ns, payload));
        }
        AdapterEvent::GaussianSplatBatch { timestamp_ns, reset, splats } => {
            if reset {
                store.latest_splats = Some((timestamp_ns, splats.clone()));
            } else {
                let (_, buf) = store.latest_splats.get_or_insert_with(|| (timestamp_ns, Vec::new()));
                buf.extend_from_slice(&splats);
            }
            if splats.is_empty() {
                let seq = store.next_seq();
                frames.push(encode_gaussian_splat_batch(timestamp_ns, seq, reset, &[]));
            } else {
                for (idx, chunk) in splats.chunks(SPLAT_STREAM_CHUNK_SIZE).enumerate() {
                    let seq = store.next_seq();
                    frames.push(encode_gaussian_splat_batch(timestamp_ns, seq, reset && idx == 0, chunk));
                }
            }
        }
        AdapterEvent::CustomCdrDecoded { timestamp_ns, topic, schema_name, decoded, numeric_series } => {
            push_json_episode(store, timestamp_ns, &topic, &schema_name, &decoded);
            let t_s = timestamp_ns as f64 * 1e-9;
            store.custom_cdr_topics.insert(topic, decoded);
            for (k, v) in numeric_series {
                let sig_key = if k.contains('/') { k.clone() } else { format!("dds/{k}") };
                store.signals.push(&sig_key, t_s, v);
                store.custom_numeric_series.insert(k, v);
            }
        }
    }
}
