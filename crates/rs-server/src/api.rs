//! Pure-std HTTP/1.1 router, embedded SPA serving, runtime tick engine, and REST APIs.

use std::collections::{BTreeMap, HashMap};
use std::fs;
use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use rs_adapters::foxglove_ws::FoxgloveWsAdapter;
use rs_adapters::mcap_source::McapReplayAdapter;
use rs_adapters::open_dataset::OpenDatasetAdapter;
use rs_adapters::simplecar_http::proxy_request;
use rs_adapters::slam_demo::SlamDemoAdapter;
use rs_adapters::traits::{
    build_source_catalog, AdapterEvent, DataSourceAdapter, TimelineCommand,
};
use rs_adapters::zenoh_bridge::ZenohRos2Adapter;
use rs_core::dataset::discover_open_datasets;
use rs_core::mcap_reader::discover_mcap_files;
use rs_core::mcap_writer::{verify_mcap_crc, McapWriter};
use rs_core::octree::OctreeLodMap;
use rs_core::store::{
    CachedCameraFrame, CachedCompressedCamera, CachedLiveScan, ExtrinsicsConfig,
    RecordedEpisodeMessage, StudioStore,
};
use rs_core::wire::{
    encode_camera_rgb24, encode_compressed_video_frame, encode_gaussian_splat_batch,
    encode_joint_states, encode_live_scan_points, encode_pose_graph, encode_telemetry_timeline,
    encode_tf_batch, encode_vla_vlm_overlay, encode_voxel_chunk_delta, NavGoal,
};

use crate::ws_bin::WsBinHub;

mod embedded_static {
    include!(concat!(env!("OUT_DIR"), "/embedded_static.rs"));
}

const MAX_HTTP_REQ_BYTES: usize = 2 * 1024 * 1024;
const MAX_UPLOAD_REQ_BYTES: usize = 16 * 1024 * 1024;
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
    pub initial_source: String,
}

fn default_plugins_dir() -> PathBuf {
    if let Ok(home) = std::env::var("HOME") {
        if !home.trim().is_empty() {
            return PathBuf::from(home).join(".robostudio").join("plugins");
        }
    }
    PathBuf::from("/Users/juanwang/code/project_python/graduate/robo-studio/.robostudio_plugins")
}

impl Default for ServerConfig {
    fn default() -> Self {
        Self {
            bind_addr: "127.0.0.1:9000".to_string(),
            simplecar_http_url: "http://127.0.0.1:8000".to_string(),
            simplecar_foxglove_url: "ws://127.0.0.1:8765".to_string(),
            mcap_dir: PathBuf::from(
                "/Users/juanwang/code/project_python/graduate/simplecar-rs/recordings",
            ),
            dataset_dir: PathBuf::from(
                "/Users/juanwang/code/project_python/graduate/robo-studio/datasets",
            ),
            exports_dir: PathBuf::from(
                "/Users/juanwang/code/project_python/graduate/robo-studio/exports",
            ),
            plugins_dir: default_plugins_dir(),
            initial_source: "slam_demo".to_string(),
        }
    }
}

struct RuntimeState {
    adapter: Box<dyn DataSourceAdapter>,
    store: StudioStore,
    active_source_id: String,
    last_parse_info: Option<Value>,
}

struct SharedApp {
    config: ServerConfig,
    runtime: Mutex<RuntimeState>,
    ws_hub: WsBinHub,
    started_at: Instant,
    shutdown: AtomicBool,
}

pub struct StudioServer {
    addr: SocketAddr,
    shared: Arc<SharedApp>,
    accept_thread: Mutex<Option<JoinHandle<()>>>,
    tick_thread: Mutex<Option<JoinHandle<()>>>,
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
        // Prime initial frame immediately so first client sees populated state right away!
        let prime_events = adapter.tick(0.05);
        let _ = apply_events_to_store(&mut store, prime_events);

        let shared = Arc::new(SharedApp {
            config,
            runtime: Mutex::new(RuntimeState {
                adapter,
                store,
                active_source_id: initial_id,
                last_parse_info,
            }),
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
            .spawn(move || {
                while !st_accept.shutdown.load(Ordering::Acquire) {
                    match listener.accept() {
                        Ok((stream, _)) => {
                            if st_accept.shutdown.load(Ordering::Acquire) {
                                break;
                            }
                            let _ = stream.set_nonblocking(false);
                            let _ = stream.set_nodelay(true);
                            let _ = stream.set_read_timeout(Some(Duration::from_secs(3)));
                            let _ = stream.set_write_timeout(Some(Duration::from_secs(3)));
                            let app = Arc::clone(&st_accept);
                            let _ = thread::Builder::new()
                                .name("rs-http-conn".to_string())
                                .spawn(move || handle_connection(stream, app));
                        }
                        Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                            thread::sleep(Duration::from_millis(5));
                        }
                        Err(_) => {
                            thread::sleep(Duration::from_millis(10));
                        }
                    }
                }
            })?;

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

fn create_adapter(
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
                let found = datasets.iter().find(|d| d.id == ds_id || d.name == ds_id);
                if let Some(summary) = found {
                    OpenDatasetAdapter::from_summary(summary)?
                } else {
                    // Fallback: treat dataset_id as direct path if it points to a file
                    let p = PathBuf::from(ds_id);
                    if p.is_file() {
                        OpenDatasetAdapter::from_path(&p, gt_path.map(std::path::Path::new))?
                    } else {
                        return Err(format!(
                            "open dataset '{ds_id}' not found in {}",
                            config.dataset_dir.display()
                        ));
                    }
                }
            } else if let Some(p) = mcap_path {
                OpenDatasetAdapter::from_path(
                    std::path::Path::new(p),
                    gt_path.map(std::path::Path::new),
                )?
            } else {
                let datasets = discover_open_datasets(&config.dataset_dir);
                let first = datasets.first().ok_or_else(|| {
                    format!(
                        "no open datasets found in {}",
                        config.dataset_dir.display()
                    )
                })?;
                OpenDatasetAdapter::from_summary(first)?
            };
            Ok(("open_dataset".to_string(), Box::new(adapter)))
        }
        "foxglove_ws" | "foxglove_simplecar" => {
            let url = custom_url.unwrap_or(&config.simplecar_foxglove_url);
            Ok((
                "foxglove_simplecar".to_string(),
                Box::new(FoxgloveWsAdapter::new(url)),
            ))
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
            let adapter = McapReplayAdapter::from_file(&resolved_path)?;
            Ok(("mcap_replay".to_string(), Box::new(adapter)))
        }
        "zenoh_ros2_dds" | "zenoh_bridge" => {
            let url = custom_url.unwrap_or("http://127.0.0.1:8000");
            Ok((
                "zenoh_ros2_dds".to_string(),
                Box::new(ZenohRos2Adapter::new(url)),
            ))
        }
        other => Err(format!("unknown data source id: '{other}'")),
    }
}

fn engine_tick_loop(app: Arc<SharedApp>) {
    let mut last = Instant::now();
    while !app.shutdown.load(Ordering::Acquire) {
        thread::sleep(Duration::from_millis(TICK_INTERVAL_MS));
        if app.shutdown.load(Ordering::Acquire) {
            break;
        }
        let now = Instant::now();
        let dt = now.duration_since(last).as_secs_f64().clamp(0.005, 0.25);
        last = now;

        let frames = {
            let mut rt = app.runtime.lock().unwrap();
            let events = rt.adapter.tick(dt);
            apply_events_to_store(&mut rt.store, events)
        };

        for frame in &frames {
            app.ws_hub.broadcast_binary(frame);
        }
    }
}

/// Applies `AdapterEvent`s to `StudioStore` and encodes the corresponding `RSB1` binary frames.
fn apply_events_to_store(store: &mut StudioStore, events: Vec<AdapterEvent>) -> Vec<Vec<u8>> {
    let mut frames = Vec::with_capacity(events.len());
    for ev in events {
        match ev {
            AdapterEvent::VoxelChunkDelta {
                timestamp_ns,
                reset_map,
                voxel_size_mm,
                points,
            } => {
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
                frames.push(encode_voxel_chunk_delta(
                    timestamp_ns,
                    seq,
                    reset_map,
                    voxel_size_mm,
                    &points,
                ));
            }
            AdapterEvent::LiveScanPoints {
                timestamp_ns,
                frame_mode,
                points,
            } => {
                let seq = store.next_seq();
                let bin = encode_live_scan_points(timestamp_ns, seq, frame_mode, &points);
                store.latest_scan = Some(CachedLiveScan {
                    timestamp_ns,
                    frame_mode,
                    points,
                });
                frames.push(bin);
            }
            AdapterEvent::TfBatch {
                timestamp_ns,
                payload,
            } => {
                let seq = store.next_seq();
                let bin = encode_tf_batch(timestamp_ns, seq, &payload);
                if let Ok(json_bytes) = serde_json::to_vec(&payload) {
                    store.push_episode_message(RecordedEpisodeMessage {
                        timestamp_ns,
                        topic: "/tf".to_string(),
                        schema_name: "foxglove.FrameTransforms".to_string(),
                        encoding: "json".to_string(),
                        data: json_bytes,
                    });
                }
                store.latest_tf = Some((timestamp_ns, payload));
                frames.push(bin);
            }
            AdapterEvent::PoseGraph {
                timestamp_ns,
                payload,
            } => {
                let seq = store.next_seq();
                let bin = encode_pose_graph(timestamp_ns, seq, &payload);
                store.latest_pose_graph = Some((timestamp_ns, payload));
                frames.push(bin);
            }
            AdapterEvent::CameraRgb24 {
                timestamp_ns,
                width,
                height,
                frame_seq,
                rgb24,
            } => {
                let seq = store.next_seq();
                let bin = encode_camera_rgb24(timestamp_ns, seq, width, height, frame_seq, &rgb24);
                store.latest_camera = Some(CachedCameraFrame {
                    timestamp_ns,
                    width,
                    height,
                    frame_seq,
                    rgb24,
                });
                frames.push(bin);
            }
            AdapterEvent::CompressedVideoFrame {
                timestamp_ns,
                cam_id,
                codec,
                raw_kb,
                width,
                height,
                frame_seq,
                data,
            } => {
                let seq = store.next_seq();
                let bin = encode_compressed_video_frame(
                    timestamp_ns,
                    seq,
                    cam_id,
                    codec,
                    raw_kb,
                    width,
                    height,
                    frame_seq,
                    &data,
                );
                store.latest_compressed_cameras.insert(
                    cam_id,
                    CachedCompressedCamera {
                        timestamp_ns,
                        cam_id,
                        codec,
                        raw_kb,
                        width,
                        height,
                        frame_seq,
                        data,
                    },
                );
                frames.push(bin);
            }
            AdapterEvent::TelemetryAndTimeline {
                timestamp_ns,
                mut payload,
            } => {
                if payload.metrics.map_voxels == 0 {
                    payload.metrics.map_voxels = store.total_map_points() as u64;
                }
                let seq = store.next_seq();
                let bin = encode_telemetry_timeline(timestamp_ns, seq, &payload);
                if let Ok(json_bytes) = serde_json::to_vec(&payload.metrics) {
                    store.push_episode_message(RecordedEpisodeMessage {
                        timestamp_ns,
                        topic: "/robostudio/metrics".to_string(),
                        schema_name: "robostudio.StudioMetrics".to_string(),
                        encoding: "json".to_string(),
                        data: json_bytes,
                    });
                }
                store.telemetry = payload;
                frames.push(bin);
            }
            AdapterEvent::VlaVlmOverlay {
                timestamp_ns,
                payload,
            } => {
                let seq = store.next_seq();
                let bin = encode_vla_vlm_overlay(timestamp_ns, seq, &payload);
                if let Ok(json_bytes) = serde_json::to_vec(&payload) {
                    store.push_episode_message(RecordedEpisodeMessage {
                        timestamp_ns,
                        topic: "/vla/action_chunk".to_string(),
                        schema_name: "robostudio.VlaVlmOverlay".to_string(),
                        encoding: "json".to_string(),
                        data: json_bytes,
                    });
                }
                store.latest_vla = Some((timestamp_ns, payload));
                frames.push(bin);
            }
            AdapterEvent::JointStates {
                timestamp_ns,
                payload,
            } => {
                let seq = store.next_seq();
                let bin = encode_joint_states(timestamp_ns, seq, &payload);
                if let Ok(json_bytes) = serde_json::to_vec(&payload) {
                    store.push_episode_message(RecordedEpisodeMessage {
                        timestamp_ns,
                        topic: "/joint_states".to_string(),
                        schema_name: "robostudio.JointStates".to_string(),
                        encoding: "json".to_string(),
                        data: json_bytes,
                    });
                }
                store.latest_joint_states = Some((timestamp_ns, payload));
                frames.push(bin);
            }
            AdapterEvent::GaussianSplatBatch {
                timestamp_ns,
                reset,
                splats,
            } => {
                if reset {
                    store.latest_splats = Some((timestamp_ns, splats.clone()));
                } else {
                    let (_, buf) = store
                        .latest_splats
                        .get_or_insert_with(|| (timestamp_ns, Vec::new()));
                    buf.extend_from_slice(&splats);
                }
                if splats.is_empty() {
                    let seq = store.next_seq();
                    frames.push(encode_gaussian_splat_batch(timestamp_ns, seq, reset, &[]));
                } else {
                    for (idx, chunk) in splats.chunks(2048).enumerate() {
                        let seq = store.next_seq();
                        frames.push(encode_gaussian_splat_batch(
                            timestamp_ns,
                            seq,
                            reset && idx == 0,
                            chunk,
                        ));
                    }
                }
            }
        }
    }
    frames
}

// ---------------------------------------------------------------------------
// HTTP/1.1 Connection & Router
// ---------------------------------------------------------------------------

struct HttpRequest {
    method: String,
    path: String,
    query: String,
    headers: HashMap<String, String>,
    body: Vec<u8>,
}

enum ReadHttpError {
    Io,
    PayloadTooLarge(usize),
}

fn read_http_request(stream: &mut TcpStream) -> Result<HttpRequest, ReadHttpError> {
    let mut buf = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    let header_end;

    loop {
        let n = stream.read(&mut tmp).map_err(|_| ReadHttpError::Io)?;
        if n == 0 {
            return Err(ReadHttpError::Io);
        }
        buf.extend_from_slice(&tmp[..n]);
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            header_end = pos;
            break;
        }
        if buf.len() > 64 * 1024 {
            return Err(ReadHttpError::Io);
        }
    }

    let header_str = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = header_str.split("\r\n");
    let req_line = lines.next().unwrap_or("");
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET").to_ascii_uppercase();
    let raw_target = parts.next().unwrap_or("/");
    let (path, query) = match raw_target.split_once('?') {
        Some((p, q)) => (p.to_string(), q.to_string()),
        None => (raw_target.to_string(), String::new()),
    };

    let mut headers = HashMap::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }

    let max_body = if path == "/api/datasets/upload" {
        MAX_UPLOAD_REQ_BYTES
    } else {
        MAX_HTTP_REQ_BYTES
    };
    let content_len: usize = headers
        .get("content-length")
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(0);
    if content_len > max_body {
        return Err(ReadHttpError::PayloadTooLarge(max_body));
    }

    if content_len > 256 * 1024 {
        let _ = stream.set_read_timeout(Some(Duration::from_secs(15)));
    }

    let mut body = Vec::with_capacity(content_len);
    body.extend_from_slice(&buf[header_end + 4..]);
    let mut chunk_buf = [0u8; 16384];
    while body.len() < content_len {
        let n = stream.read(&mut chunk_buf).map_err(|_| ReadHttpError::Io)?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&chunk_buf[..n]);
    }
    body.truncate(content_len);

    Ok(HttpRequest {
        method,
        path,
        query,
        headers,
        body,
    })
}

fn handle_connection(mut stream: TcpStream, app: Arc<SharedApp>) {
    let req = match read_http_request(&mut stream) {
        Ok(r) => r,
        Err(ReadHttpError::PayloadTooLarge(limit)) => {
            send_json(
                &mut stream,
                413,
                &serde_json::json!({
                    "ok": false,
                    "error": format!("payload exceeds limit of {limit} bytes"),
                }),
            );
            return;
        }
        Err(ReadHttpError::Io) => return,
    };

    // WebSocket upgrade on GET /ws/bin
    if req.method == "GET" && req.path == "/ws/bin" {
        if let Some(ws_key) = req.headers.get("sec-websocket-key") {
            let initial_frames = {
                let mut rt = app.runtime.lock().unwrap();
                rt.store.build_initial_snapshot_frames(16_384)
            };
            app.ws_hub
                .accept_upgraded_client(stream, ws_key, initial_frames);
            return;
        }
        send_json(
            &mut stream,
            400,
            &serde_json::json!({ "ok": false, "error": "missing Sec-WebSocket-Key" }),
        );
        return;
    }

    // CORS preflight
    if req.method == "OPTIONS" {
        let resp = "HTTP/1.1 204 No Content\r\n\
             Access-Control-Allow-Origin: *\r\n\
             Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS\r\n\
             Access-Control-Allow-Headers: Content-Type, Authorization, X-Filename\r\n\
             Content-Length: 0\r\n\
             Connection: close\r\n\r\n";
        let _ = stream.write_all(resp.as_bytes());
        let _ = stream.flush();
        return;
    }

    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/api/health") => {
            let (active_source, mode, map_voxels) = {
                let rt = app.runtime.lock().unwrap();
                (
                    rt.active_source_id.clone(),
                    rt.adapter.mode().to_string(),
                    rt.store.total_map_points(),
                )
            };
            send_json(
                &mut stream,
                200,
                &serde_json::json!({
                    "ok": true,
                    "service": "robostudio",
                    "version": env!("CARGO_PKG_VERSION"),
                    "active_source": active_source,
                    "mode": mode,
                    "ws_clients": app.ws_hub.client_count(),
                    "map_voxels": map_voxels,
                    "uptime_s": app.started_at.elapsed().as_secs_f64(),
                }),
            );
        }
        ("GET", "/api/debug/stats") => {
            let (active_source, mode, map_voxels, last_parse_info) = {
                let rt = app.runtime.lock().unwrap();
                (
                    rt.active_source_id.clone(),
                    rt.adapter.mode().to_string(),
                    rt.store.total_map_points(),
                    rt.last_parse_info.clone(),
                )
            };
            send_json(
                &mut stream,
                200,
                &serde_json::json!({
                    "ok": true,
                    "active_source": active_source,
                    "mode": mode,
                    "ws_clients": app.ws_hub.client_count(),
                    "frames_broadcast": app.ws_hub.frames_broadcast(),
                    "map_voxels": map_voxels,
                    "uptime_s": app.started_at.elapsed().as_secs_f64(),
                    "last_parse_info": last_parse_info,
                    "ros2_topic_map": {
                        "/map/voxels": "/slam/global_map",
                        "/lidar/scan": "/livox/lidar",
                        "/camera/rgb": "/camera/color/image_raw",
                        "/slam/pose_graph": "/slam/pose_graph",
                        "/tf": "/tf",
                        "/vla/plan_and_semantics": "/vla/action_chunk"
                    }
                }),
            );
        }
        ("GET", "/api/datasets/list") => {
            let datasets = discover_open_datasets(&app.config.dataset_dir);
            send_json(
                &mut stream,
                200,
                &serde_json::json!({
                    "ok": true,
                    "dir": app.config.dataset_dir.display().to_string(),
                    "datasets": datasets,
                }),
            );
        }
        ("POST", "/api/datasets/upload") => {
            handle_dataset_upload(&mut stream, &req, &app);
        }
        ("POST", "/api/datasets/open_path") => {
            handle_dataset_open_path(&mut stream, &req.body, &app);
        }
        ("GET", "/api/octree/stats") => {
            let stats = app.runtime.lock().unwrap().store.octree.stats();
            send_json(&mut stream, 200, &json!({ "ok": true, "stats": stats }));
        }
        ("POST", "/api/octree/lod") => {
            handle_octree_lod(&mut stream, &req.body, &app);
        }
        ("GET", "/api/robot/joints") => {
            let js = app
                .runtime
                .lock()
                .unwrap()
                .store
                .latest_joint_states
                .as_ref()
                .map(|(_, p)| p.clone());
            send_json(
                &mut stream,
                200,
                &json!({ "ok": true, "joint_states": js }),
            );
        }
        ("POST", "/api/robot/joints") => {
            handle_robot_joints(&mut stream, &req.body, &app);
        }
        ("GET", "/api/nav/goal") => {
            let goal = app
                .runtime
                .lock()
                .unwrap()
                .store
                .latest_joint_states
                .as_ref()
                .and_then(|(_, p)| p.nav_goal);
            send_json(&mut stream, 200, &json!({ "ok": true, "nav_goal": goal }));
        }
        ("POST", "/api/nav/goal") => {
            handle_nav_goal(&mut stream, &req.body, &app);
        }
        ("POST", "/api/episodes/slice") => {
            handle_episode_slice(&mut stream, &req.body, &app);
        }
        ("GET", "/api/exports") => {
            handle_list_exports(&mut stream, &app);
        }
        ("GET", path) if path.starts_with("/api/exports/") => {
            let fname = &path["/api/exports/".len()..];
            handle_download_export(&mut stream, fname, &app);
        }
        ("GET", "/api/plugins/diy") => {
            handle_list_diy_plugins(&mut stream, &app);
        }
        ("POST", "/api/plugins/diy") => {
            handle_save_diy_plugin(&mut stream, &req.body, &app);
        }
        ("DELETE", "/api/plugins/diy") => {
            let id = extract_query_param(&req.query, "id").or_else(|| {
                serde_json::from_slice::<Value>(&req.body)
                    .ok()
                    .and_then(|v| v.get("id").and_then(Value::as_str).map(ToString::to_string))
            });
            handle_delete_diy_plugin(&mut stream, id.as_deref().unwrap_or(""), &app);
        }
        ("DELETE", path) if path.starts_with("/api/plugins/diy/") => {
            let id = percent_decode(&path["/api/plugins/diy/".len()..]);
            handle_delete_diy_plugin(&mut stream, &id, &app);
        }
        ("GET", "/api/vla/state") => {
            let (prompt, overlay) = {
                let rt = app.runtime.lock().unwrap();
                (
                    rt.store.vla_prompt.clone(),
                    rt.store.latest_vla.as_ref().map(|(_, p)| p.clone()),
                )
            };
            send_json(
                &mut stream,
                200,
                &serde_json::json!({
                    "ok": true,
                    "prompt": prompt,
                    "overlay": overlay,
                }),
            );
        }
        ("POST", "/api/vla/prompt") => {
            handle_vla_prompt(&mut stream, &req.body, &app);
        }
        ("GET", "/api/sources") => {
            let active = app.runtime.lock().unwrap().active_source_id.clone();
            let sources = build_source_catalog(&active, &app.config.simplecar_foxglove_url);
            send_json(
                &mut stream,
                200,
                &serde_json::json!({
                    "ok": true,
                    "active_source": active,
                    "sources": sources,
                }),
            );
        }
        ("POST", "/api/sources/select") => {
            handle_select_source(&mut stream, &req.body, &app);
        }
        ("POST", "/api/ws/rehydrate") => {
            let frames = {
                let mut rt = app.runtime.lock().unwrap();
                rt.store.build_initial_snapshot_frames(16_384)
            };
            let count = frames.len();
            for frame in &frames {
                app.ws_hub.broadcast_binary(frame);
            }
            send_json(
                &mut stream,
                200,
                &serde_json::json!({ "ok": true, "frames": count }),
            );
        }
        ("GET", "/api/timeline") => {
            let tel = app.runtime.lock().unwrap().adapter.telemetry();
            send_json(&mut stream, 200, &tel);
        }
        ("POST", "/api/timeline/control") => {
            handle_timeline_control(&mut stream, &req.body, &app);
        }
        ("GET", "/api/mcap/list") => {
            let files = discover_mcap_files(&app.config.mcap_dir);
            send_json(
                &mut stream,
                200,
                &serde_json::json!({
                    "ok": true,
                    "dir": app.config.mcap_dir.display().to_string(),
                    "files": files,
                }),
            );
        }
        ("GET", "/api/calibration/extrinsics") | ("GET", "/api/extrinsics") => {
            let ext = app.runtime.lock().unwrap().store.extrinsics;
            send_json(&mut stream, 200, &ext);
        }
        ("POST", "/api/calibration/extrinsics") | ("POST", "/api/extrinsics") => {
            match serde_json::from_slice::<ExtrinsicsConfig>(&req.body) {
                Ok(cfg) => {
                    let mut rt = app.runtime.lock().unwrap();
                    rt.store.extrinsics = cfg;
                    send_json(&mut stream, 200, &cfg);
                }
                Err(e) => {
                    send_json(
                        &mut stream,
                        400,
                        &serde_json::json!({ "ok": false, "error": format!("invalid extrinsics JSON: {e}") }),
                    );
                }
            }
        }
        ("GET", "/api/simplecar/state") => {
            match proxy_request(
                &app.config.simplecar_http_url,
                "GET",
                "/api/state",
                None,
                Duration::from_millis(800),
            ) {
                Ok(resp) => {
                    send_raw(&mut stream, resp.status_code, &resp.content_type, &resp.body);
                }
                Err(e) => {
                    send_json(
                        &mut stream,
                        503,
                        &serde_json::json!({
                            "ok": false,
                            "connected": false,
                            "target": app.config.simplecar_http_url,
                            "error": e,
                        }),
                    );
                }
            }
        }
        ("POST", "/api/simplecar/proxy") => {
            handle_simplecar_proxy(&mut stream, &req.body, &app);
        }
        ("GET", path) => {
            serve_static_or_spa(&mut stream, path);
        }
        _ => {
            send_json(
                &mut stream,
                404,
                &serde_json::json!({ "ok": false, "error": "not found" }),
            );
        }
    }
}

#[derive(Debug, Deserialize)]
struct SelectSourceBody {
    #[serde(alias = "id")]
    source_id: String,
    url: Option<String>,
    #[serde(alias = "path")]
    mcap_path: Option<String>,
    dataset_id: Option<String>,
    gt_path: Option<String>,
}

fn handle_select_source(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: SelectSourceBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &serde_json::json!({ "ok": false, "error": format!("invalid request JSON: {e}") }),
            );
            return;
        }
    };

    let (new_id, mut new_adapter) = match create_adapter(
        &parsed.source_id,
        parsed.url.as_deref(),
        parsed.mcap_path.as_deref(),
        parsed.dataset_id.as_deref(),
        parsed.gt_path.as_deref(),
        &app.config,
    ) {
        Ok(v) => v,
        Err(e) => {
            send_json(stream, 400, &serde_json::json!({ "ok": false, "error": e }));
            return;
        }
    };

    let (frames, tel, parse_info) = {
        let mut rt = app.runtime.lock().unwrap();
        let prompt = rt.store.vla_prompt.clone();
        let _ = new_adapter.set_vla_prompt(&prompt);
        rt.store.reset_for_source(&new_id, new_adapter.mode());
        let parse_info = new_adapter.last_parse_info();
        let mut frames = Vec::new();
        // Broadcast explicit map + pose-graph reset immediately to connected clients
        let seq = rt.store.next_seq();
        frames.push(encode_voxel_chunk_delta(
            0,
            seq,
            true,
            rt.store.voxel_map.voxel_size_mm(),
            &[],
        ));
        let seq_pg = rt.store.next_seq();
        frames.push(encode_pose_graph(
            0,
            seq_pg,
            &rs_core::slam::PoseGraph::default(),
        ));
        let prime = new_adapter.tick(0.05);
        frames.extend(apply_events_to_store(&mut rt.store, prime));
        let tel = new_adapter.telemetry();
        rt.adapter = new_adapter;
        rt.active_source_id = new_id.clone();
        rt.last_parse_info = parse_info.clone();
        (frames, tel, parse_info)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &serde_json::json!({
            "ok": true,
            "active_source": new_id,
            "timeline": tel,
            "parse_info": parse_info,
        }),
    );
}

fn percent_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(val) = u8::from_str_radix(hex, 16) {
                    out.push(val);
                    i += 3;
                    continue;
                }
            }
        } else if bytes[i] == b'+' {
            out.push(b' ');
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn extract_query_param(query: &str, key: &str) -> Option<String> {
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == key && !v.is_empty() {
                return Some(percent_decode(v));
            }
        }
    }
    None
}

fn handle_dataset_upload(stream: &mut TcpStream, req: &HttpRequest, app: &Arc<SharedApp>) {
    let filename = extract_query_param(&req.query, "filename")
        .or_else(|| req.headers.get("x-filename").cloned())
        .unwrap_or_else(|| "uploaded_dataset.pcd".to_string());

    let (mut adapter, summary) = match OpenDatasetAdapter::from_uploaded_bytes(&filename, &req.body)
    {
        Ok(v) => v,
        Err(e) => {
            send_json(stream, 400, &serde_json::json!({ "ok": false, "error": e }));
            return;
        }
    };

    let (frames, tel, parse_info) = {
        let mut rt = app.runtime.lock().unwrap();
        let prompt = rt.store.vla_prompt.clone();
        let _ = adapter.set_vla_prompt(&prompt);
        rt.store.reset_for_source("open_dataset", adapter.mode());
        let parse_info = adapter.last_parse_info();
        let mut frames = Vec::new();
        let seq = rt.store.next_seq();
        frames.push(encode_voxel_chunk_delta(0, seq, true, 1, &[]));
        let prime = adapter.tick(0.05);
        frames.extend(apply_events_to_store(&mut rt.store, prime));
        let tel = adapter.telemetry();
        rt.adapter = Box::new(adapter);
        rt.active_source_id = "open_dataset".to_string();
        rt.last_parse_info = parse_info.clone();
        (frames, tel, parse_info)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &serde_json::json!({
            "ok": true,
            "active_source": "open_dataset",
            "dataset": summary,
            "parse_info": parse_info,
            "timeline": tel,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct VlaPromptBody {
    prompt: String,
}

fn handle_vla_prompt(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: VlaPromptBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &serde_json::json!({ "ok": false, "error": format!("invalid VLA prompt JSON: {e}") }),
            );
            return;
        }
    };
    let clean_prompt = parsed.prompt.trim().to_string();
    if clean_prompt.is_empty() {
        send_json(
            stream,
            400,
            &serde_json::json!({ "ok": false, "error": "prompt must not be empty" }),
        );
        return;
    }

    let (frames, overlay) = {
        let mut rt = app.runtime.lock().unwrap();
        rt.store.vla_prompt = clean_prompt.clone();
        let ev = rt.adapter.set_vla_prompt(&clean_prompt);
        let frames = if let Some(e) = ev {
            apply_events_to_store(&mut rt.store, vec![e])
        } else {
            Vec::new()
        };
        let overlay = rt.store.latest_vla.as_ref().map(|(_, p)| p.clone());
        (frames, overlay)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &serde_json::json!({
            "ok": true,
            "prompt": clean_prompt,
            "overlay": overlay,
        }),
    );
}

fn handle_timeline_control(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let val: Value = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &serde_json::json!({ "ok": false, "error": format!("invalid JSON: {e}") }),
            );
            return;
        }
    };

    let action = val
        .get("action")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_ascii_lowercase();
    let cmd = match action.as_str() {
        "play" => TimelineCommand::Play,
        "pause" => TimelineCommand::Pause,
        "toggle" => TimelineCommand::Toggle,
        "seek" => {
            let cursor_ns = val
                .get("cursor_ns")
                .or_else(|| val.get("ts_ns"))
                .and_then(Value::as_u64)
                .unwrap_or(0);
            TimelineCommand::Seek { cursor_ns }
        }
        "step_forward" | "step" => TimelineCommand::StepForward,
        "step_backward" | "step_back" => TimelineCommand::StepBackward,
        "set_speed" | "speed" => {
            let speed = val.get("speed").and_then(Value::as_f64).unwrap_or(1.0);
            TimelineCommand::SetSpeed { speed }
        }
        "reset" => TimelineCommand::Reset,
        other => {
            send_json(
                stream,
                400,
                &serde_json::json!({ "ok": false, "error": format!("unsupported timeline action: '{other}'") }),
            );
            return;
        }
    };

    let (frames, tel) = {
        let mut rt = app.runtime.lock().unwrap();
        let events = rt.adapter.apply_timeline(cmd);
        let frames = apply_events_to_store(&mut rt.store, events);
        let tel = rt.adapter.telemetry();
        (frames, tel)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(stream, 200, &tel);
}

#[derive(Debug, Deserialize)]
struct ProxyBody {
    #[serde(default = "default_proxy_method")]
    method: String,
    path: String,
    body: Option<Value>,
}

fn default_proxy_method() -> String {
    "POST".to_string()
}

fn handle_simplecar_proxy(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: ProxyBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &serde_json::json!({ "ok": false, "error": format!("invalid proxy payload: {e}") }),
            );
            return;
        }
    };
    if !parsed.path.starts_with("/api/") {
        send_json(
            stream,
            400,
            &serde_json::json!({ "ok": false, "error": "proxy path must start with /api/" }),
        );
        return;
    }

    let req_bytes = parsed
        .body
        .as_ref()
        .and_then(|v| serde_json::to_vec(v).ok());
    match proxy_request(
        &app.config.simplecar_http_url,
        &parsed.method.to_ascii_uppercase(),
        &parsed.path,
        req_bytes.as_deref(),
        Duration::from_millis(1200),
    ) {
        Ok(resp) => send_raw(stream, resp.status_code, &resp.content_type, &resp.body),
        Err(e) => send_json(
            stream,
            503,
            &serde_json::json!({
                "ok": false,
                "connected": false,
                "target": app.config.simplecar_http_url,
                "error": e,
            }),
        ),
    }
}

fn serve_static_or_spa(stream: &mut TcpStream, path: &str) {
    if let Some((bytes, mime)) = embedded_static::lookup(path) {
        send_raw(stream, 200, mime, bytes);
        return;
    }
    // SPA fallback to index.html for client-side routes
    if !path.starts_with("/api/") && !path.starts_with("/ws/") {
        if let Some((bytes, mime)) = embedded_static::lookup("/index.html") {
            send_raw(stream, 200, mime, bytes);
            return;
        }
        let placeholder = r#"<!doctype html>
<html lang="en">
<head><meta charset="utf-8"><title>RoboStudio Backend</title>
<style>body{font-family:system-ui,sans-serif;background:#0f1419;color:#e6edf3;padding:2.5rem;line-height:1.6}code{background:#1b2430;padding:2px 6px;border-radius:4px}</style>
</head>
<body>
<h1>RoboStudio Rust Backend Online</h1>
<p>Static bundle <code>studio-web/dist/</code> is not yet built. Start Vite dev server on <code>http://127.0.0.1:5174</code> or run <code>cd studio-web &amp;&amp; npm run build</code> then rebuild <code>robostudio</code>.</p>
<ul>
<li>Binary WebSocket stream: <code>ws://127.0.0.1:9000/ws/bin</code> (protocol <code>RSB1</code>)</li>
<li>Health check: <a href="/api/health" style="color:#58a6ff">/api/health</a></li>
<li>Data sources: <a href="/api/sources" style="color:#58a6ff">/api/sources</a></li>
<li>MCAP recordings: <a href="/api/mcap/list" style="color:#58a6ff">/api/mcap/list</a></li>
</ul>
</body></html>"#;
        send_raw(
            stream,
            200,
            "text/html; charset=utf-8",
            placeholder.as_bytes(),
        );
        return;
    }
    send_json(
        stream,
        404,
        &serde_json::json!({ "ok": false, "error": "not found" }),
    );
}

fn status_reason(code: u16) -> &'static str {
    match code {
        200 => "OK",
        204 => "No Content",
        400 => "Bad Request",
        404 => "Not Found",
        413 => "Payload Too Large",
        500 => "Internal Server Error",
        502 => "Bad Gateway",
        503 => "Service Unavailable",
        _ => "OK",
    }
}

fn send_json<T: serde::Serialize>(stream: &mut TcpStream, status: u16, value: &T) {
    let body = serde_json::to_vec(value).unwrap_or_else(|_| b"{}".to_vec());
    send_raw(stream, status, "application/json; charset=utf-8", &body);
}

fn send_raw(stream: &mut TcpStream, status: u16, content_type: &str, body: &[u8]) {
    let hdr = format!(
        "HTTP/1.1 {status} {}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: GET, POST, DELETE, OPTIONS\r\n\
         Access-Control-Allow-Headers: Content-Type, Authorization, X-Filename\r\n\
         Connection: close\r\n\r\n",
        status_reason(status),
        body.len()
    );
    let _ = stream.write_all(hdr.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

// ---------------------------------------------------------------------------
// v0.3 Pillar Handlers: Open Path, Octree LOD, Robot Joints & Nav Goal,
// Episode Slicer & Exports, and Persistent DIY Plugin Store
// ---------------------------------------------------------------------------

#[derive(Debug, Deserialize)]
struct OpenPathBody {
    path: String,
    gt_path: Option<String>,
}

fn handle_dataset_open_path(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: OpenPathBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid open_path JSON: {e}") }),
            );
            return;
        }
    };
    let path = PathBuf::from(parsed.path.trim());
    if !path.is_file() {
        send_json(
            stream,
            404,
            &json!({ "ok": false, "error": format!("local file not found: {}", path.display()) }),
        );
        return;
    }

    let mut adapter = match OpenDatasetAdapter::from_path(
        &path,
        parsed.gt_path.as_deref().map(Path::new),
    ) {
        Ok(a) => a,
        Err(e) => {
            send_json(stream, 400, &json!({ "ok": false, "error": e }));
            return;
        }
    };

    let (frames, tel, parse_info) = {
        let mut rt = app.runtime.lock().unwrap();
        let prompt = rt.store.vla_prompt.clone();
        let _ = adapter.set_vla_prompt(&prompt);
        rt.store.reset_for_source("open_dataset", adapter.mode());
        let parse_info = adapter.last_parse_info();
        let mut frames = Vec::new();
        let seq = rt.store.next_seq();
        frames.push(encode_voxel_chunk_delta(0, seq, true, 1, &[]));
        let prime = adapter.tick(0.05);
        frames.extend(apply_events_to_store(&mut rt.store, prime));
        let tel = adapter.telemetry();
        rt.adapter = Box::new(adapter);
        rt.active_source_id = "open_dataset".to_string();
        rt.last_parse_info = parse_info.clone();
        (frames, tel, parse_info)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "active_source": "open_dataset",
            "path": path.display().to_string(),
            "parse_info": parse_info,
            "timeline": tel,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct OctreeLodBody {
    level: u8,
}

fn handle_octree_lod(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: OctreeLodBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid octree LOD JSON: {e}") }),
            );
            return;
        }
    };
    if parsed.level > 2 {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "level must be 0, 1, or 2" }),
        );
        return;
    }

    let (frames, pts_count, stats) = {
        let mut rt = app.runtime.lock().unwrap();
        rt.store.octree.set_active_level(parsed.level);
        let pts = rt.store.octree.query_level(parsed.level);
        let voxel_mm = OctreeLodMap::voxel_size_mm_for_level(parsed.level);
        let ts = rt.store.telemetry.cursor_ns;
        let mut frames = Vec::new();
        if pts.is_empty() {
            let seq = rt.store.next_seq();
            frames.push(encode_voxel_chunk_delta(ts, seq, true, voxel_mm, &[]));
        } else {
            for (idx, chunk) in pts.chunks(16_384).enumerate() {
                let seq = rt.store.next_seq();
                frames.push(encode_voxel_chunk_delta(
                    ts,
                    seq,
                    idx == 0,
                    voxel_mm,
                    chunk,
                ));
            }
        }
        let stats = rt.store.octree.stats();
        (frames, pts.len(), stats)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "level": parsed.level,
            "points_broadcast": pts_count,
            "stats": stats,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct RobotJointsBody {
    #[serde(default)]
    positions: Option<Value>,
    names: Option<Vec<String>>,
    #[serde(default)]
    reset: bool,
}

fn handle_robot_joints(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: RobotJointsBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid robot joints JSON: {e}") }),
            );
            return;
        }
    };

    let (targets, names) = if parsed.reset {
        (Vec::new(), None)
    } else {
        match parsed.positions {
            Some(Value::Array(arr)) => {
                let vals: Vec<f32> = arr
                    .iter()
                    .filter_map(|v| v.as_f64().map(|f| f as f32))
                    .collect();
                (vals, parsed.names)
            }
            Some(Value::Object(map)) => {
                let mut ns = Vec::with_capacity(map.len());
                let mut vals = Vec::with_capacity(map.len());
                for (k, v) in map {
                    if let Some(f) = v.as_f64() {
                        ns.push(k);
                        vals.push(f as f32);
                    }
                }
                (vals, if ns.is_empty() { parsed.names } else { Some(ns) })
            }
            _ => (Vec::new(), parsed.names),
        }
    };

    let (frames, js) = {
        let mut rt = app.runtime.lock().unwrap();
        let ev = rt.adapter.set_joint_targets(targets, names);
        let frames = if let Some(e) = ev {
            apply_events_to_store(&mut rt.store, vec![e])
        } else {
            Vec::new()
        };
        let js = rt
            .store
            .latest_joint_states
            .as_ref()
            .map(|(_, p)| p.clone());
        (frames, js)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "joint_states": js,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct NavGoalBody {
    x: f32,
    y: f32,
    #[serde(default)]
    yaw: f32,
}

fn handle_nav_goal(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: NavGoalBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid nav goal JSON: {e}") }),
            );
            return;
        }
    };
    if !(parsed.x.is_finite() && parsed.y.is_finite() && parsed.yaw.is_finite()) {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "nav goal coordinates must be finite" }),
        );
        return;
    }

    let goal = NavGoal {
        x: parsed.x,
        y: parsed.y,
        yaw: parsed.yaw,
    };

    let (frames, js, overlay) = {
        let mut rt = app.runtime.lock().unwrap();
        let events = rt.adapter.set_nav_goal(goal);
        let frames = apply_events_to_store(&mut rt.store, events);
        let js = rt
            .store
            .latest_joint_states
            .as_ref()
            .map(|(_, p)| p.clone());
        let overlay = rt.store.latest_vla.as_ref().map(|(_, p)| p.clone());
        (frames, js, overlay)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "nav_goal": goal,
            "joint_states": js,
            "overlay": overlay,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct EpisodeSliceBody {
    start_ns: u64,
    end_ns: u64,
    #[serde(default = "default_slice_tag")]
    tag: String,
    #[serde(default = "default_slice_format")]
    format: String,
    name: Option<String>,
}

fn default_slice_tag() -> String {
    "episode".to_string()
}

fn default_slice_format() -> String {
    "mcap".to_string()
}

fn sanitize_slug(raw: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' || ch == '-' {
            out.push(ch);
        } else if ch.is_whitespace() || ch == '.' {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches('_').trim_matches('-');
    if trimmed.is_empty() {
        fallback.to_string()
    } else {
        trimmed.chars().take(64).collect()
    }
}

fn now_epoch_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

fn handle_episode_slice(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let parsed: EpisodeSliceBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid episode slice JSON: {e}") }),
            );
            return;
        }
    };

    let fmt = parsed.format.trim().to_ascii_lowercase();
    if fmt != "mcap" && fmt != "lerobot_jsonl" {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "format must be 'mcap' or 'lerobot_jsonl'" }),
        );
        return;
    }

    let (t0, t1) = if parsed.end_ns >= parsed.start_ns {
        (parsed.start_ns, parsed.end_ns)
    } else {
        (parsed.end_ns, parsed.start_ns)
    };
    let tag = sanitize_slug(&parsed.tag, "episode");
    let stem = parsed
        .name
        .as_deref()
        .map(|n| sanitize_slug(n, &tag))
        .unwrap_or_else(|| format!("{}_{}", tag, now_epoch_ms()));
    let ext = if fmt == "mcap" { "mcap" } else { "jsonl" };
    let filename = format!("{stem}.{ext}");

    if let Err(e) = fs::create_dir_all(&app.config.exports_dir) {
        send_json(
            stream,
            500,
            &json!({ "ok": false, "error": format!("failed to create exports dir: {e}") }),
        );
        return;
    }

    // Collect sliced messages from either active McapRecording or live StudioStore ring buffer
    struct SlicedMsg {
        ts_ns: u64,
        topic: String,
        schema_name: String,
        encoding: String,
        data: Vec<u8>,
    }

    let (sliced, source_id, task_prompt): (Vec<SlicedMsg>, String, String) = {
        let rt = app.runtime.lock().unwrap();
        let source_id = rt.active_source_id.clone();
        let prompt = rt.store.vla_prompt.clone();

        if let Some(rec) = rt.adapter.current_mcap_recording() {
            let msgs = if t1 == 0 {
                rec.messages.iter().collect::<Vec<_>>()
            } else {
                rec.messages_in_range(t0, t1)
            };
            let out = msgs
                .into_iter()
                .map(|m| SlicedMsg {
                    ts_ns: m.log_time_ns,
                    topic: m.topic.clone(),
                    schema_name: rec
                        .schema_name_for_channel(m.channel_id)
                        .unwrap_or("application/octet-stream")
                        .to_string(),
                    encoding: rec
                        .channel_encoding(m.channel_id)
                        .unwrap_or("json")
                        .to_string(),
                    data: m.data.clone(),
                })
                .collect();
            (out, source_id, prompt)
        } else {
            let mut out: Vec<SlicedMsg> = rt
                .store
                .episode_ring
                .iter()
                .filter(|m| t1 == 0 || (m.timestamp_ns >= t0 && m.timestamp_ns <= t1))
                .map(|m| SlicedMsg {
                    ts_ns: m.timestamp_ns,
                    topic: m.topic.clone(),
                    schema_name: m.schema_name.clone(),
                    encoding: m.encoding.clone(),
                    data: m.data.clone(),
                })
                .collect();

            if out.is_empty() {
                // Fallback: include current snapshot so a narrow live clip always produces a valid episode
                let ts = t0.max(rt.store.telemetry.cursor_ns);
                if let Some((_, ref tf)) = rt.store.latest_tf {
                    if let Ok(d) = serde_json::to_vec(tf) {
                        out.push(SlicedMsg {
                            ts_ns: ts,
                            topic: "/tf".to_string(),
                            schema_name: "foxglove.FrameTransforms".to_string(),
                            encoding: "json".to_string(),
                            data: d,
                        });
                    }
                }
                if let Some((_, ref js)) = rt.store.latest_joint_states {
                    if let Ok(d) = serde_json::to_vec(js) {
                        out.push(SlicedMsg {
                            ts_ns: ts,
                            topic: "/joint_states".to_string(),
                            schema_name: "robostudio.JointStates".to_string(),
                            encoding: "json".to_string(),
                            data: d,
                        });
                    }
                }
                if let Ok(d) = serde_json::to_vec(&rt.store.telemetry.metrics) {
                    out.push(SlicedMsg {
                        ts_ns: ts,
                        topic: "/robostudio/metrics".to_string(),
                        schema_name: "robostudio.StudioMetrics".to_string(),
                        encoding: "json".to_string(),
                        data: d,
                    });
                }
            }
            (out, source_id, prompt)
        }
    };

    let frames_kept = sliced.len();
    let out_path = app.config.exports_dir.join(&filename);
    let (bytes_written, crc_verified) = if fmt == "mcap" {
        let mut writer = McapWriter::new("ros2", "robostudio-v0.3-slicer");
        let mut schema_ids: BTreeMap<String, u16> = BTreeMap::new();
        let mut channel_ids: BTreeMap<(String, String), u16> = BTreeMap::new();

        for (seq, m) in sliced.iter().enumerate() {
            let s_id = *schema_ids.entry(m.schema_name.clone()).or_insert_with(|| {
                let s_enc = if m.encoding == "cdr" {
                    "ros2msg"
                } else {
                    "jsonschema"
                };
                writer.add_schema(&m.schema_name, s_enc, b"")
            });
            let c_id = *channel_ids
                .entry((m.topic.clone(), m.encoding.clone()))
                .or_insert_with(|| {
                    let mut meta = BTreeMap::new();
                    meta.insert("tag".to_string(), tag.clone());
                    meta.insert("source_id".to_string(), source_id.clone());
                    writer.add_channel(s_id, &m.topic, &m.encoding, &meta)
                });
            writer.write_message(c_id, seq as u32, m.ts_ns, m.ts_ns, &m.data);
        }

        let mcap_bytes = writer.finish();
        let crc_ok = verify_mcap_crc(&mcap_bytes).unwrap_or(false);
        if let Err(e) = fs::write(&out_path, &mcap_bytes) {
            send_json(
                stream,
                500,
                &json!({ "ok": false, "error": format!("failed to write export: {e}") }),
            );
            return;
        }
        (mcap_bytes.len(), crc_ok)
    } else {
        let mut lines = String::new();
        let base_ts = sliced.first().map(|m| m.ts_ns).unwrap_or(t0);
        for (idx, m) in sliced.iter().enumerate() {
            let payload_val: Value = if m.encoding == "json" {
                serde_json::from_slice(&m.data).unwrap_or_else(|_| json!({}))
            } else {
                json!({ "encoding": m.encoding, "byte_len": m.data.len() })
            };
            let row = json!({
                "episode_index": 0,
                "frame_index": idx,
                "timestamp": (m.ts_ns.saturating_sub(base_ts)) as f64 * 1e-9,
                "timestamp_ns": m.ts_ns,
                "task": task_prompt,
                "tag": tag,
                "source_id": source_id,
                "topic": m.topic,
                "payload": payload_val,
            });
            if let Ok(line) = serde_json::to_string(&row) {
                lines.push_str(&line);
                lines.push('\n');
            }
        }
        let raw = lines.as_bytes();
        if let Err(e) = fs::write(&out_path, raw) {
            send_json(
                stream,
                500,
                &json!({ "ok": false, "error": format!("failed to write jsonl export: {e}") }),
            );
            return;
        }
        (raw.len(), true)
    };

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "filename": filename,
            "download_url": format!("/api/exports/{filename}"),
            "format": fmt,
            "tag": tag,
            "frames_kept": frames_kept,
            "bytes_written": bytes_written,
            "crc_verified": crc_verified,
        }),
    );
}

fn handle_list_exports(stream: &mut TcpStream, app: &Arc<SharedApp>) {
    let mut items = Vec::new();
    if let Ok(rd) = fs::read_dir(&app.config.exports_dir) {
        for entry in rd.flatten() {
            let p = entry.path();
            if !p.is_file() {
                continue;
            }
            let Some(name) = p.file_name().and_then(|s| s.to_str()) else {
                continue;
            };
            let size_bytes = fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
            let ext = p
                .extension()
                .and_then(|e| e.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let format = if ext == "mcap" {
                "mcap"
            } else if ext == "jsonl" {
                "lerobot_jsonl"
            } else {
                "unknown"
            };
            items.push(json!({
                "filename": name,
                "size_bytes": size_bytes,
                "format": format,
                "download_url": format!("/api/exports/{name}"),
            }));
        }
    }
    items.sort_by(|a, b| b["filename"].as_str().cmp(&a["filename"].as_str()));
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "dir": app.config.exports_dir.display().to_string(),
            "exports": items,
        }),
    );
}

fn is_safe_single_filename(name: &str) -> bool {
    !name.is_empty()
        && !name.contains('/')
        && !name.contains('\\')
        && !name.contains("..")
        && !name.starts_with('.')
        && name.len() <= 128
}

fn handle_download_export(stream: &mut TcpStream, raw_name: &str, app: &Arc<SharedApp>) {
    let decoded = percent_decode(raw_name);
    if !is_safe_single_filename(&decoded) {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "invalid export filename" }),
        );
        return;
    }
    let path = app.config.exports_dir.join(&decoded);
    match fs::read(&path) {
        Ok(bytes) => {
            let mime = if decoded.ends_with(".jsonl") {
                "application/x-ndjson; charset=utf-8"
            } else {
                "application/octet-stream"
            };
            send_raw(stream, 200, mime, &bytes);
        }
        Err(_) => {
            send_json(
                stream,
                404,
                &json!({ "ok": false, "error": format!("export '{decoded}' not found") }),
            );
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct DiyPluginManifest {
    #[serde(default)]
    id: String,
    name: String,
    #[serde(default = "default_plugin_kind")]
    kind: String,
    code: String,
    #[serde(default = "default_plugin_enabled")]
    enabled: bool,
    #[serde(default)]
    updated_at_ms: u64,
}

fn default_plugin_kind() -> String {
    "panel".to_string()
}

fn default_plugin_enabled() -> bool {
    true
}

fn validate_plugin_id(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() || trimmed.len() > 64 {
        return Err("plugin id must be 1..=64 characters".to_string());
    }
    if trimmed.contains("..") || trimmed.contains('/') || trimmed.contains('\\') {
        return Err("plugin id contains forbidden path characters".to_string());
    }
    if !trimmed
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return Err("plugin id may only contain ASCII letters, digits, '_', and '-'".to_string());
    }
    Ok(trimmed.to_string())
}

fn handle_list_diy_plugins(stream: &mut TcpStream, app: &Arc<SharedApp>) {
    let mut plugins: Vec<DiyPluginManifest> = Vec::new();
    if let Ok(rd) = fs::read_dir(&app.config.plugins_dir) {
        for entry in rd.flatten() {
            let p = entry.path();
            if p.is_file() && p.extension().and_then(|e| e.to_str()) == Some("json") {
                if let Ok(raw) = fs::read(&p) {
                    if let Ok(manifest) = serde_json::from_slice::<DiyPluginManifest>(&raw) {
                        plugins.push(manifest);
                    }
                }
            }
        }
    }
    plugins.sort_by(|a, b| b.updated_at_ms.cmp(&a.updated_at_ms).then(a.id.cmp(&b.id)));
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "dir": app.config.plugins_dir.display().to_string(),
            "plugins": plugins,
        }),
    );
}

fn handle_save_diy_plugin(stream: &mut TcpStream, body: &[u8], app: &Arc<SharedApp>) {
    let mut manifest: DiyPluginManifest = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid plugin manifest JSON: {e}") }),
            );
            return;
        }
    };
    if manifest.name.trim().is_empty() {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "plugin name must not be empty" }),
        );
        return;
    }
    let clean_id = if manifest.id.trim().is_empty() {
        sanitize_slug(&manifest.name, "plugin")
    } else {
        match validate_plugin_id(&manifest.id) {
            Ok(id) => id,
            Err(e) => {
                send_json(stream, 400, &json!({ "ok": false, "error": e }));
                return;
            }
        }
    };
    manifest.id = clean_id.clone();
    manifest.updated_at_ms = now_epoch_ms();

    if let Err(e) = fs::create_dir_all(&app.config.plugins_dir) {
        send_json(
            stream,
            500,
            &json!({ "ok": false, "error": format!("failed to create plugins dir: {e}") }),
        );
        return;
    }
    let target = app.config.plugins_dir.join(format!("{clean_id}.json"));
    let json_bytes = serde_json::to_vec_pretty(&manifest).unwrap_or_else(|_| b"{}".to_vec());
    if let Err(e) = fs::write(&target, &json_bytes) {
        send_json(
            stream,
            500,
            &json!({ "ok": false, "error": format!("failed to persist plugin: {e}") }),
        );
        return;
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "plugin": manifest,
        }),
    );
}

fn handle_delete_diy_plugin(stream: &mut TcpStream, raw_id: &str, app: &Arc<SharedApp>) {
    let clean_id = match validate_plugin_id(raw_id) {
        Ok(id) => id,
        Err(e) => {
            send_json(stream, 400, &json!({ "ok": false, "error": e }));
            return;
        }
    };
    let target = app.config.plugins_dir.join(format!("{clean_id}.json"));
    if !target.is_file() {
        send_json(
            stream,
            404,
            &json!({ "ok": false, "error": format!("plugin '{clean_id}' not found") }),
        );
        return;
    }
    if let Err(e) = fs::remove_file(&target) {
        send_json(
            stream,
            500,
            &json!({ "ok": false, "error": format!("failed to remove plugin: {e}") }),
        );
        return;
    }
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "deleted": clean_id,
        }),
    );
}

#[cfg(test)]
mod tests {
    use super::*;
    use rs_core::wire::{decode_rsb1, RsbMessage};
    use rs_core::ws_codec::{compute_websocket_accept, read_ws_frame, WS_OP_BINARY};

    fn http_get_json(addr: SocketAddr, path: &str) -> (u16, Value) {
        let mut s = TcpStream::connect(addr).expect("connect");
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let req = format!("GET {path} HTTP/1.1\r\nHost: localhost\r\nConnection: close\r\n\r\n");
        s.write_all(req.as_bytes()).unwrap();
        let mut raw = Vec::new();
        s.read_to_end(&mut raw).unwrap();
        let pos = raw.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        let hdr = String::from_utf8_lossy(&raw[..pos]);
        let code = hdr
            .lines()
            .next()
            .unwrap()
            .split_whitespace()
            .nth(1)
            .unwrap()
            .parse::<u16>()
            .unwrap();
        let val: Value = serde_json::from_slice(&raw[pos + 4..]).unwrap();
        (code, val)
    }

    fn http_post_json(addr: SocketAddr, path: &str, body: &Value) -> (u16, Value) {
        let mut s = TcpStream::connect(addr).expect("connect");
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let bytes = serde_json::to_vec(body).unwrap();
        let req = format!(
            "POST {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
            bytes.len()
        );
        s.write_all(req.as_bytes()).unwrap();
        s.write_all(&bytes).unwrap();
        let mut raw = Vec::new();
        s.read_to_end(&mut raw).unwrap();
        let pos = raw.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
        let hdr = String::from_utf8_lossy(&raw[..pos]);
        let code = hdr
            .lines()
            .next()
            .unwrap()
            .split_whitespace()
            .nth(1)
            .unwrap()
            .parse::<u16>()
            .unwrap();
        let val: Value = serde_json::from_slice(&raw[pos + 4..]).unwrap();
        (code, val)
    }

    #[test]
    fn live_http_and_binary_ws_streaming_integration() {
        let cfg = ServerConfig {
            bind_addr: "127.0.0.1:0".to_string(),
            ..ServerConfig::default()
        };
        let server = StudioServer::spawn(cfg).expect("spawn server");
        let addr = server.local_addr();

        // 1. Check REST endpoints
        let (code, health) = http_get_json(addr, "/api/health");
        assert_eq!(code, 200);
        assert_eq!(health["ok"], true);
        assert_eq!(health["active_source"], "slam_demo");

        let (code, sources) = http_get_json(addr, "/api/sources");
        assert_eq!(code, 200);
        assert!(sources["sources"].as_array().unwrap().len() >= 4);

        let (code, ext) = http_get_json(addr, "/api/calibration/extrinsics");
        assert_eq!(code, 200);
        assert!((ext["tx"].as_f64().unwrap() - 0.12).abs() < 1e-6);

        let (code, updated) = http_post_json(
            addr,
            "/api/calibration/extrinsics",
            &serde_json::json!({
                "tx": 0.15, "ty": 0.01, "tz": -0.09,
                "roll_deg": 0.0, "pitch_deg": 1.0, "yaw_deg": 5.0,
                "fx": 240.0, "fy": 240.0, "cx": 160.0, "cy": 120.0
            }),
        );
        assert_eq!(code, 200);
        assert!((updated["yaw_deg"].as_f64().unwrap() - 5.0).abs() < 1e-6);

        // 2. Connect RFC 6455 binary WebSocket client to /ws/bin
        let mut ws = TcpStream::connect(addr).expect("ws connect");
        ws.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        let ws_key = "dGhlIHNhbXBsZSBub25jZQ==";
        let expected_accept = compute_websocket_accept(ws_key);
        let upgrade = format!(
            "GET /ws/bin HTTP/1.1\r\n\
             Host: localhost\r\n\
             Upgrade: websocket\r\n\
             Connection: Upgrade\r\n\
             Sec-WebSocket-Key: {ws_key}\r\n\
             Sec-WebSocket-Version: 13\r\n\r\n"
        );
        ws.write_all(upgrade.as_bytes()).unwrap();
        ws.flush().unwrap();

        // Read HTTP 101 response header byte-by-byte until \r\n\r\n so we don't consume WS bytes
        let mut hdr_bytes = Vec::new();
        let mut one = [0u8; 1];
        loop {
            ws.read_exact(&mut one).unwrap();
            hdr_bytes.push(one[0]);
            if hdr_bytes.ends_with(b"\r\n\r\n") {
                break;
            }
        }
        let hdr_str = String::from_utf8_lossy(&hdr_bytes);
        assert!(hdr_str.contains("101 Switching Protocols"));
        assert!(hdr_str.contains(&expected_accept));

        // 3. Receive & decode initial RSB1 binary snapshot frames
        let mut saw_voxel = false;
        let mut saw_tf = false;
        let mut saw_scan = false;
        let mut saw_pg = false;
        let mut saw_cam = false;
        let mut saw_tel = false;
        let mut saw_vla = false;

        for _ in 0..32 {
            let frame = read_ws_frame(&mut ws, 4 * 1024 * 1024)
                .expect("read ws")
                .expect("expected frame");
            assert_eq!(frame.opcode, WS_OP_BINARY);
            match decode_rsb1(&frame.payload).expect("decode rsb1") {
                RsbMessage::VoxelChunkDelta { .. } => saw_voxel = true,
                RsbMessage::TfBatch { .. } => saw_tf = true,
                RsbMessage::LiveScanPoints { .. } => saw_scan = true,
                RsbMessage::PoseGraph { .. } => saw_pg = true,
                RsbMessage::CameraRgb24 { .. } => saw_cam = true,
                RsbMessage::TelemetryAndTimeline { .. } => saw_tel = true,
                RsbMessage::VlaVlmOverlay { .. } => saw_vla = true,
                RsbMessage::CompressedVideoFrame { .. }
                | RsbMessage::JointStates { .. }
                | RsbMessage::GaussianSplatBatch { .. } => {}
            }
            if saw_voxel && saw_tf && saw_scan && saw_pg && saw_cam && saw_tel && saw_vla {
                break;
            }
        }
        assert!(saw_voxel, "missing VoxelChunkDelta on /ws/bin");
        assert!(saw_tf, "missing TfBatch on /ws/bin");
        assert!(saw_scan, "missing LiveScanPoints on /ws/bin");
        assert!(saw_pg, "missing PoseGraph on /ws/bin");
        assert!(saw_cam, "missing CameraRgb24 on /ws/bin");
        assert!(saw_tel, "missing TelemetryAndTimeline on /ws/bin");
        assert!(saw_vla, "missing VlaVlmOverlay (0x07) on /ws/bin");

        // 4. Test timeline control API (pause, seek, speed, play)
        let (code, tel) = http_post_json(
            addr,
            "/api/timeline/control",
            &serde_json::json!({ "action": "pause" }),
        );
        assert_eq!(code, 200);
        assert_eq!(tel["playing"], false);

        let (code, tel) = http_post_json(
            addr,
            "/api/timeline/control",
            &serde_json::json!({ "action": "seek", "cursor_ns": 15_000_000_000u64 }),
        );
        assert_eq!(code, 200);
        assert_eq!(tel["cursor_ns"], 15_000_000_000u64);

        let (code, tel) = http_post_json(
            addr,
            "/api/timeline/control",
            &serde_json::json!({ "action": "set_speed", "speed": 2.0 }),
        );
        assert_eq!(code, 200);
        assert!((tel["speed"].as_f64().unwrap() - 2.0).abs() < 1e-6);

        // 5. Test MCAP listing and source switching (if recordings exist)
        let (code, mcap_list) = http_get_json(addr, "/api/mcap/list");
        assert_eq!(code, 200);
        if let Some(first) = mcap_list["files"].as_array().and_then(|a| a.first()) {
            let mcap_path = first["path"].as_str().unwrap();
            let (code, switched) = http_post_json(
                addr,
                "/api/sources/select",
                &serde_json::json!({ "source_id": "mcap_replay", "mcap_path": mcap_path }),
            );
            assert_eq!(code, 200);
            assert_eq!(switched["active_source"], "mcap_replay");

            // Switch back to slam_demo
            let (code, back) = http_post_json(
                addr,
                "/api/sources/select",
                &serde_json::json!({ "source_id": "slam_demo" }),
            );
            assert_eq!(code, 200);
            assert_eq!(back["active_source"], "slam_demo");
        }

        server.shutdown();
    }
}
