//! Robot & 3D scene routes: articulated joints, 2D nav goals, Octree LOD queries,
//! 3DGS splat density, compressed video codec toggling, and URDF/mesh asset serving.

use std::fs;
use std::net::TcpStream;
use std::path::Path;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::thread;

use serde::Deserialize;
use serde_json::{json, Value};

use rs_adapters::slam_demo::{MAX_SPLAT_COUNT, MIN_SPLAT_COUNT, SPLAT_STREAM_CHUNK_SIZE};
use rs_core::ik::solve_ik_so101;
use rs_core::octree::OctreeLodMap;
use rs_core::stl_mesh::{get_builtin_stl, list_builtin_stl_assets};
use rs_core::wire::{
    encode_voxel_chunk_delta, NavGoal, GAUSSIAN_SPLAT_STRIDE_BYTES, VIDEO_CODEC_H264_ANNEXB,
    VIDEO_CODEC_JPEG,
};

use crate::engine::{apply_events_to_store, AppState};
use crate::http::{
    extract_query_param, percent_decode, send_bytes, send_json, urdf_asset_mime, HttpRequest,
    MAX_URDF_ASSET_UPLOAD_BYTES,
};

fn send_err(stream: &mut TcpStream, status: u16, msg: impl Into<String>) {
    send_json(stream, status, &json!({ "ok": false, "error": msg.into() }));
}

pub(crate) fn handle_get_joints(stream: &mut TcpStream, app: &Arc<AppState>) {
    let js = app
        .runtime
        .lock()
        .unwrap()
        .store
        .latest_joint_states
        .as_ref()
        .map(|(_, p)| p.clone());
    send_json(stream, 200, &json!({ "ok": true, "joint_states": js }));
}

#[derive(Debug, Deserialize)]
struct RobotJointsBody {
    #[serde(default)]
    positions: Option<Value>,
    names: Option<Vec<String>>,
    #[serde(default)]
    reset: bool,
}

pub(crate) fn handle_set_joints(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: RobotJointsBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => return send_err(stream, 400, format!("invalid robot joints JSON: {e}")),
    };

    let (targets, names) = if parsed.reset {
        (Vec::new(), None)
    } else {
        match parsed.positions {
            Some(Value::Array(arr)) => (
                arr.iter().filter_map(|v| v.as_f64().map(|f| f as f32)).collect(),
                parsed.names,
            ),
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
        let frames = ev.map_or_else(Vec::new, |e| apply_events_to_store(&mut rt.store, vec![e]));
        let js = rt.store.latest_joint_states.as_ref().map(|(_, p)| p.clone());
        (frames, js)
    };
    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }
    send_json(stream, 200, &json!({ "ok": true, "joint_states": js }));
}

#[derive(Debug, Deserialize)]
struct RobotIkBody {
    target: [f32; 3],
    #[serde(default)]
    seed_joints: Option<Vec<f32>>,
    #[serde(default)]
    max_iters: Option<usize>,
}

pub(crate) fn handle_robot_ik(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: RobotIkBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => return send_err(stream, 400, format!("invalid robot IK JSON: {e}")),
    };
    if !parsed.target.iter().all(|v| v.is_finite()) {
        return send_err(stream, 400, "IK target coordinates must be finite");
    }

    let (sol, frames, js) = {
        let mut rt = app.runtime.lock().unwrap();
        let mut seed = [0.0f32; 6];
        if let Some(ref provided) = parsed.seed_joints {
            for (dst, src) in seed.iter_mut().zip(provided.iter()) {
                if src.is_finite() {
                    *dst = *src;
                }
            }
        } else if let Some((_, ref latest)) = rt.store.latest_joint_states {
            for (dst, src) in seed.iter_mut().zip(latest.positions.iter()) {
                if src.is_finite() {
                    *dst = *src;
                }
            }
        }

        let max_iters = parsed.max_iters.unwrap_or(60).clamp(5, 200);
        let sol = solve_ik_so101(parsed.target, &seed, max_iters);
        let ev = rt
            .adapter
            .set_joint_targets(sol.joints.to_vec(), Some(sol.names.clone()));
        let frames = ev.map_or_else(Vec::new, |e| apply_events_to_store(&mut rt.store, vec![e]));
        let js = rt.store.latest_joint_states.as_ref().map(|(_, p)| p.clone());
        (sol, frames, js)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "joints": sol.joints,
            "names": sol.names,
            "achieved_ee": sol.achieved_ee,
            "target_ee": sol.target_ee,
            "pos_error_mm": sol.pos_error_mm,
            "iterations": sol.iterations,
            "converged": sol.converged,
            "manipulability": sol.manipulability,
            "joint_states": js,
        }),
    );
}

pub(crate) fn handle_get_nav_goal(stream: &mut TcpStream, app: &Arc<AppState>) {
    let goal = app
        .runtime
        .lock()
        .unwrap()
        .store
        .latest_joint_states
        .as_ref()
        .and_then(|(_, p)| p.nav_goal);
    send_json(stream, 200, &json!({ "ok": true, "nav_goal": goal }));
}

#[derive(Debug, Deserialize)]
struct NavGoalBody {
    x: f32,
    y: f32,
    #[serde(default)]
    yaw: f32,
}

pub(crate) fn handle_set_nav_goal(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: NavGoalBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => return send_err(stream, 400, format!("invalid nav goal JSON: {e}")),
    };
    if !(parsed.x.is_finite() && parsed.y.is_finite() && parsed.yaw.is_finite()) {
        return send_err(stream, 400, "nav goal coordinates must be finite");
    }

    let goal = NavGoal { x: parsed.x, y: parsed.y, yaw: parsed.yaw };
    let (frames, js, overlay) = {
        let mut rt = app.runtime.lock().unwrap();
        let events = rt.adapter.set_nav_goal(goal);
        let frames = apply_events_to_store(&mut rt.store, events);
        let js = rt.store.latest_joint_states.as_ref().map(|(_, p)| p.clone());
        let overlay = rt.store.latest_vla.as_ref().map(|(_, p)| p.clone());
        (frames, js, overlay)
    };
    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }
    send_json(stream, 200, &json!({
        "ok": true,
        "nav_goal": goal,
        "joint_states": js,
        "overlay": overlay,
    }));
}

pub(crate) fn handle_octree_stats(stream: &mut TcpStream, app: &Arc<AppState>) {
    let stats = app.runtime.lock().unwrap().store.octree.stats();
    send_json(stream, 200, &json!({ "ok": true, "stats": stats }));
}

#[derive(Debug, Deserialize)]
struct OctreeLodBody {
    level: u8,
}

pub(crate) fn handle_octree_lod(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: OctreeLodBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => return send_err(stream, 400, format!("invalid octree LOD JSON: {e}")),
    };
    if parsed.level > 2 {
        return send_err(stream, 400, "level must be 0, 1, or 2");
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
                frames.push(encode_voxel_chunk_delta(ts, seq, idx == 0, voxel_mm, chunk));
            }
        }
        (frames, pts.len(), rt.store.octree.stats())
    };
    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }
    send_json(stream, 200, &json!({
        "ok": true,
        "level": parsed.level,
        "points_broadcast": pts_count,
        "stats": stats,
    }));
}

pub(crate) fn handle_3dgs_stats(stream: &mut TcpStream, app: &Arc<AppState>) {
    let (count, target_count, active_source) = {
        let rt = app.runtime.lock().unwrap();
        let current = rt.store.latest_splats.as_ref().map_or(0, |(_, s)| s.len());
        let target = rt.adapter.splat_target_count();
        (current, if target > 0 { target } else { current }, rt.active_source_id.clone())
    };
    let chunks = if count == 0 { 0 } else { count.div_ceil(SPLAT_STREAM_CHUNK_SIZE) };
    send_json(stream, 200, &json!({
        "ok": true,
        "count": count,
        "target_count": target_count,
        "chunk_size": SPLAT_STREAM_CHUNK_SIZE,
        "chunks": chunks,
        "bytes_per_splat": GAUSSIAN_SPLAT_STRIDE_BYTES,
        "total_bytes": count * GAUSSIAN_SPLAT_STRIDE_BYTES,
        "min_count": MIN_SPLAT_COUNT,
        "max_count": MAX_SPLAT_COUNT,
        "active_source": active_source,
    }));
}

#[derive(Debug, Deserialize)]
struct SplatDensityBody {
    count: usize,
}

pub(crate) fn handle_3dgs_density(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: SplatDensityBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => return send_err(stream, 400, format!("invalid 3DGS density JSON: {e}")),
    };
    if parsed.count < MIN_SPLAT_COUNT || parsed.count > MAX_SPLAT_COUNT {
        return send_err(stream, 400, format!("count must be in {MIN_SPLAT_COUNT}..={MAX_SPLAT_COUNT}"));
    }

    let (frames, actual_count) = {
        let mut rt = app.runtime.lock().unwrap();
        let evs = rt.adapter.set_splat_density(parsed.count);
        let frames = apply_events_to_store(&mut rt.store, evs);
        let actual = rt.store.latest_splats.as_ref().map_or(0, |(_, s)| s.len());
        (frames, actual)
    };
    let chunks_broadcast = frames.len();
    send_json(stream, 200, &json!({
        "ok": true,
        "count": actual_count,
        "chunk_size": SPLAT_STREAM_CHUNK_SIZE,
        "chunks_broadcast": chunks_broadcast,
        "bytes_per_splat": GAUSSIAN_SPLAT_STRIDE_BYTES,
        "total_bytes": actual_count * GAUSSIAN_SPLAT_STRIDE_BYTES,
    }));

    if !frames.is_empty() {
        let hub = app.ws_hub.clone();
        let _ = thread::Builder::new()
            .name("rs-3dgs-stream".to_string())
            .spawn(move || {
                for frame in &frames {
                    hub.broadcast_binary(frame);
                }
            });
    }
}

fn codec_name(codec_id: u8) -> &'static str {
    if codec_id == VIDEO_CODEC_H264_ANNEXB { "h264" } else { "jpeg" }
}

pub(crate) fn handle_get_video_codec(stream: &mut TcpStream, app: &Arc<AppState>) {
    let codec_id = app.video_codec.load(Ordering::Acquire);
    send_json(stream, 200, &json!({
        "ok": true,
        "codec": codec_name(codec_id),
        "codec_id": codec_id,
        "webcodecs_profile": if codec_id == VIDEO_CODEC_H264_ANNEXB { "avc1.42001e" } else { "image/jpeg" },
        "supported": ["jpeg", "h264"],
    }));
}

#[derive(Debug, Deserialize)]
struct VideoCodecBody {
    codec: Value,
}

pub(crate) fn handle_set_video_codec(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: VideoCodecBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => return send_err(stream, 400, format!("invalid video codec JSON: {e}")),
    };

    let codec_id = match &parsed.codec {
        Value::String(s) => match s.trim().to_ascii_lowercase().as_str() {
            "jpeg" | "jpg" | "mjpeg" => VIDEO_CODEC_JPEG,
            "h264" | "h.264" | "h264_annexb" | "avc" | "avc1.42001e" => VIDEO_CODEC_H264_ANNEXB,
            other => {
                return send_err(
                    stream,
                    400,
                    format!("unsupported video codec '{other}' (expected 'jpeg' or 'h264')"),
                );
            }
        },
        Value::Number(n) => match n.as_u64() {
            Some(0) => VIDEO_CODEC_JPEG,
            Some(1) => VIDEO_CODEC_H264_ANNEXB,
            _ => return send_err(stream, 400, "codec id must be 0 (jpeg) or 1 (h264)"),
        },
        _ => return send_err(stream, 400, "codec must be 'jpeg' or 'h264'"),
    };

    app.video_codec.store(codec_id, Ordering::Release);
    let frames = {
        let mut rt = app.runtime.lock().unwrap();
        let evs = rt.adapter.set_video_codec(codec_id);
        apply_events_to_store(&mut rt.store, evs)
    };
    send_json(stream, 200, &json!({
        "ok": true,
        "codec": codec_name(codec_id),
        "codec_id": codec_id,
        "webcodecs_profile": if codec_id == VIDEO_CODEC_H264_ANNEXB { "avc1.42001e" } else { "image/jpeg" },
        "frames_broadcast": frames.len(),
    }));
    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }
}

fn validate_urdf_asset_path(raw: &str) -> Result<String, String> {
    if raw.contains('\0') || raw.contains('\\') {
        return Err("asset path contains forbidden characters".to_string());
    }
    let decoded = percent_decode(raw);
    if decoded.is_empty()
        || decoded.starts_with('/')
        || decoded.contains('\0')
        || decoded.contains('\\')
        || decoded.len() > 256
    {
        return Err("invalid asset path".to_string());
    }
    let mut clean_parts = Vec::new();
    for seg in decoded.split('/') {
        if seg.is_empty() || seg == "." || seg == ".." {
            return Err("path traversal or empty segment rejected".to_string());
        }
        if seg.bytes().any(|b| b < 0x20 || b == 0x7F) {
            return Err("control character in asset path rejected".to_string());
        }
        clean_parts.push(seg);
    }
    if clean_parts.is_empty() {
        return Err("empty asset path".to_string());
    }
    Ok(clean_parts.join("/"))
}

fn collect_uploaded_urdf_assets(root: &Path, dir: &Path, out: &mut Vec<Value>) {
    let Ok(rd) = fs::read_dir(dir) else { return };
    for entry in rd.flatten() {
        let p = entry.path();
        if p.is_dir() {
            collect_uploaded_urdf_assets(root, &p, out);
        } else if p.is_file() {
            if let Ok(rel) = p.strip_prefix(root) {
                let rel_str = rel
                    .components()
                    .map(|c| c.as_os_str().to_string_lossy().into_owned())
                    .collect::<Vec<_>>()
                    .join("/");
                let bytes = fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                out.push(json!({
                    "path": rel_str,
                    "uri": format!("package://{rel_str}"),
                    "url": format!("/api/urdf/assets/{rel_str}"),
                    "bytes": bytes,
                    "source": "uploaded",
                }));
            }
        }
    }
}

pub(crate) fn handle_list_urdf_assets(stream: &mut TcpStream, app: &Arc<AppState>) {
    let mut assets: Vec<Value> = list_builtin_stl_assets()
        .into_iter()
        .map(|a| json!({
            "path": a.path, "uri": a.uri, "url": a.url,
            "bytes": a.bytes, "triangles": a.triangles, "source": "builtin",
        }))
        .collect();
    collect_uploaded_urdf_assets(&app.config.urdf_assets_dir, &app.config.urdf_assets_dir, &mut assets);
    send_json(stream, 200, &json!({
        "ok": true,
        "dir": app.config.urdf_assets_dir.display().to_string(),
        "assets": assets,
    }));
}

pub(crate) fn handle_serve_urdf_asset(stream: &mut TcpStream, raw_rel: &str, app: &Arc<AppState>) {
    let clean_rel = match validate_urdf_asset_path(raw_rel) {
        Ok(p) => p,
        Err(e) => return send_err(stream, 400, e),
    };
    let disk_path = app.config.urdf_assets_dir.join(&clean_rel);
    if disk_path.is_file() {
        if let Ok(bytes) = fs::read(&disk_path) {
            send_bytes(stream, 200, urdf_asset_mime(&clean_rel), &bytes);
            return;
        }
    }
    if let Some(stl) = get_builtin_stl(&clean_rel) {
        send_bytes(stream, 200, "model/stl", stl);
        return;
    }
    send_err(stream, 404, format!("URDF asset '{clean_rel}' not found"));
}

pub(crate) fn handle_upload_urdf_asset(
    stream: &mut TcpStream,
    req: &HttpRequest,
    app: &Arc<AppState>,
) {
    let raw_path = extract_query_param(&req.query, "path")
        .or_else(|| req.headers.get("x-asset-path").cloned())
        .or_else(|| req.headers.get("x-filename").cloned())
        .unwrap_or_default();
    let clean_rel = match validate_urdf_asset_path(&raw_path) {
        Ok(p) => p,
        Err(e) => return send_err(stream, 400, format!("invalid upload path: {e}")),
    };
    let lower = clean_rel.to_ascii_lowercase();
    if ![".stl", ".obj", ".dae", ".glb", ".gltf"].iter().any(|ext| lower.ends_with(ext)) {
        return send_err(stream, 400, "allowed URDF asset extensions: .stl, .obj, .dae, .glb, .gltf");
    }
    if req.body.is_empty() {
        return send_err(stream, 400, "empty upload body");
    }
    if req.body.len() > MAX_URDF_ASSET_UPLOAD_BYTES {
        return send_err(stream, 413, "asset exceeds 32 MB limit");
    }

    let dest = app.config.urdf_assets_dir.join(&clean_rel);
    if let Some(parent) = dest.parent() {
        if let Err(e) = fs::create_dir_all(parent) {
            return send_err(stream, 500, format!("failed to create asset dir: {e}"));
        }
    }
    if let Err(e) = fs::write(&dest, &req.body) {
        return send_err(stream, 500, format!("failed to save URDF asset: {e}"));
    }
    send_json(stream, 200, &json!({
        "ok": true,
        "path": clean_rel,
        "uri": format!("package://{clean_rel}"),
        "url": format!("/api/urdf/assets/{clean_rel}"),
        "bytes": req.body.len(),
    }));
}
