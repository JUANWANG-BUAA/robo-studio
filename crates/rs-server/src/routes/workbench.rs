//! Workbench & SDK push-ingest routes: persistent DIY plugins, live SignalBus queries,
//! scalar/pointcloud/VLA push ingest, and zero-transcode H.264/H.265 video passthrough
//! (`POST /api/ingest/video`).

use std::collections::BTreeMap;
use std::fs;
use std::net::TcpStream;
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use serde_json::json;

use rs_core::h264_nal::{avcc_to_annexb, inspect_h265_annexb, split_annexb_nals};
use rs_core::store::{CachedCompressedCamera, RecordedEpisodeMessage};
use rs_core::wire::{
    encode_compressed_video_frame, encode_vla_vlm_overlay, encode_voxel_chunk_delta,
    video_codec_byte, VlaVlmOverlayPayload, VIDEO_CODEC_H264_ANNEXB, VIDEO_CODEC_H265_ANNEXB,
};

use crate::engine::AppState;
use crate::http::{
    extract_query_param, now_epoch_ms, sanitize_slug, send_json, HttpRequest,
    MAX_VIDEO_INGEST_BYTES,
};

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

pub(crate) fn handle_list_diy_plugins(stream: &mut TcpStream, app: &Arc<AppState>) {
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

pub(crate) fn handle_save_diy_plugin(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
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

    send_json(stream, 200, &json!({ "ok": true, "plugin": manifest }));
}

pub(crate) fn handle_delete_diy_plugin(stream: &mut TcpStream, raw_id: &str, app: &Arc<AppState>) {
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
    send_json(stream, 200, &json!({ "ok": true, "deleted": clean_id }));
}

pub(crate) fn handle_get_signals(stream: &mut TcpStream, query: &str, app: &Arc<AppState>) {
    let limit = extract_query_param(query, "limit")
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(400);
    let snap = {
        let rt = app.runtime.lock().unwrap();
        rt.store.signals.snapshot(limit)
    };
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "signals": snap.signals,
            "signal_names": snap.signal_names,
            "sample_count": snap.sample_count,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct IngestScalarsBody {
    ts_ns: Option<u64>,
    scalars: BTreeMap<String, f64>,
}

pub(crate) fn handle_ingest_scalars(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: IngestScalarsBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid ingest/scalars JSON: {e}") }),
            );
            return;
        }
    };

    let t_s = match parsed.ts_ns {
        Some(ns) => ns as f64 * 1e-9,
        None => app.started_at.elapsed().as_secs_f64(),
    };
    let (ingested, signal_count) = {
        let rt = app.runtime.lock().unwrap();
        let n = rt.store.signals.push_batch(t_s, parsed.scalars.into_iter());
        (n, rt.store.signals.signal_count())
    };
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "ingested": ingested,
            "signal_count": signal_count,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct IngestPointsBody {
    #[serde(default = "default_points_frame_id")]
    frame_id: String,
    #[serde(default)]
    reset: bool,
    voxel_size_mm: Option<u16>,
    points: Vec<Vec<f32>>,
}

fn default_points_frame_id() -> String {
    "map".to_string()
}

pub(crate) fn handle_ingest_points(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: IngestPointsBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid ingest/points JSON: {e}") }),
            );
            return;
        }
    };

    let mut clean_pts: Vec<[f32; 4]> = Vec::with_capacity(parsed.points.len());
    for row in &parsed.points {
        if row.len() >= 3 {
            let x = row[0];
            let y = row[1];
            let z = row[2];
            let inten = row.get(3).copied().unwrap_or(0.75);
            if x.is_finite() && y.is_finite() && z.is_finite() && inten.is_finite() {
                clean_pts.push([x, y, z, inten]);
            }
        }
    }

    let ingested = clean_pts.len();
    let (frames, total_points) = {
        let mut rt = app.runtime.lock().unwrap();
        if parsed.reset {
            rt.store.exact_points = None;
            rt.store.voxel_map.clear();
            rt.store.octree.clear();
        }
        if !clean_pts.is_empty() {
            rt.store.voxel_map.insert_points_bulk(&clean_pts);
            rt.store.octree.insert_batch(&clean_pts);
        }
        let total = rt.store.total_map_points();
        rt.store.telemetry.metrics.map_voxels = total as u64;
        let ts_ns = now_epoch_ms().saturating_mul(1_000_000);
        let voxel_mm = parsed
            .voxel_size_mm
            .unwrap_or_else(|| rt.store.voxel_map.voxel_size_mm());

        let mut frames = Vec::new();
        if clean_pts.is_empty() {
            let seq = rt.store.next_seq();
            frames.push(encode_voxel_chunk_delta(
                ts_ns,
                seq,
                parsed.reset,
                voxel_mm,
                &[],
            ));
        } else {
            for (idx, chunk) in clean_pts.chunks(16_384).enumerate() {
                let seq = rt.store.next_seq();
                frames.push(encode_voxel_chunk_delta(
                    ts_ns,
                    seq,
                    parsed.reset && idx == 0,
                    voxel_mm,
                    chunk,
                ));
            }
        }
        (frames, total)
    };

    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "frame_id": parsed.frame_id,
            "ingested": ingested,
            "total_points": total_points,
        }),
    );
}

pub(crate) fn handle_ingest_vla(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let payload: VlaVlmOverlayPayload = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid ingest/vla JSON: {e}") }),
            );
            return;
        }
    };

    let frame = {
        let mut rt = app.runtime.lock().unwrap();
        let ts_ns = now_epoch_ms().saturating_mul(1_000_000);
        if !payload.prompt.trim().is_empty() {
            rt.store.vla_prompt = payload.prompt.clone();
        }
        if let Ok(json_bytes) = serde_json::to_vec(&payload) {
            rt.store.push_episode_message(RecordedEpisodeMessage {
                timestamp_ns: ts_ns,
                topic: "/vla/action_chunk".to_string(),
                schema_name: "robostudio.VlaVlmOverlay".to_string(),
                encoding: "json".to_string(),
                data: json_bytes,
            });
        }
        let seq = rt.store.next_seq();
        let bin = encode_vla_vlm_overlay(ts_ns, seq, &payload);
        rt.store.latest_vla = Some((ts_ns, payload));
        rt.store.vla_external_override_until =
            Some(std::time::Instant::now() + std::time::Duration::from_secs(5));
        bin
    };

    app.ws_hub.broadcast_binary(&frame);
    send_json(stream, 200, &json!({ "ok": true }));
}

/// `POST /api/ingest/video?cam_id=0&width=1920&height=1080&codec=h264`
///
/// Accepts raw binary Annex-B (or AVCC) H.264 / H.265 NAL unit bytes (up to 8 MB), tracks
/// per-camera SPS/PPS state via `VideoPassthroughState`, encodes `RSB1 0x08` with
/// `video_codec_byte(base_codec, is_keyframe)` (`0x01` key / `0x81` delta), and broadcasts
/// immediately over `/ws/bin` with zero transcoding.
pub(crate) fn handle_ingest_video(
    stream: &mut TcpStream,
    req: &HttpRequest,
    app: &Arc<AppState>,
) {
    if req.body.is_empty() {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "empty video payload" }),
        );
        return;
    }
    if req.body.len() > MAX_VIDEO_INGEST_BYTES {
        send_json(
            stream,
            413,
            &json!({ "ok": false, "error": "video payload exceeds 8 MB limit" }),
        );
        return;
    }

    let cam_id: u8 = extract_query_param(&req.query, "cam_id")
        .and_then(|v| v.parse::<u8>().ok())
        .unwrap_or(0);
    let width: u32 = extract_query_param(&req.query, "width")
        .and_then(|v| v.parse::<u32>().ok())
        .filter(|&w| w > 0)
        .unwrap_or(1920);
    let height: u32 = extract_query_param(&req.query, "height")
        .and_then(|v| v.parse::<u32>().ok())
        .filter(|&h| h > 0)
        .unwrap_or(1080);
    let codec_raw = extract_query_param(&req.query, "codec")
        .unwrap_or_else(|| "h264".to_string())
        .to_ascii_lowercase();
    let (codec_label, base_codec) = match codec_raw.as_str() {
        "h264" | "h.264" | "avc" | "h264_annexb" => ("h264", VIDEO_CODEC_H264_ANNEXB),
        "h265" | "h.265" | "hevc" | "h265_annexb" => ("h265", VIDEO_CODEC_H265_ANNEXB),
        other => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("unsupported codec '{other}' (expected 'h264' or 'h265')") }),
            );
            return;
        }
    };

    let explicit_avcc = extract_query_param(&req.query, "format")
        .map(|f| matches!(f.to_ascii_lowercase().as_str(), "avcc" | "hvcc"))
        .unwrap_or(false);

    let annexb_buf: Vec<u8> = if explicit_avcc || split_annexb_nals(&req.body).is_empty() {
        match avcc_to_annexb(&req.body) {
            Ok(converted) if !converted.is_empty() => converted,
            Ok(_) => {
                send_json(
                    stream,
                    400,
                    &json!({ "ok": false, "error": "no NAL units found in video payload" }),
                );
                return;
            }
            Err(e) => {
                send_json(
                    stream,
                    400,
                    &json!({ "ok": false, "error": format!("invalid Annex-B/AVCC bitstream: {e}") }),
                );
                return;
            }
        }
    } else {
        req.body.clone()
    };

    let (out_bytes, is_keyframe, codec_byte, avc_profile, idr_frames, delta_frames) = {
        let mut map = app.video_passthrough.lock().unwrap();
        let state = map.entry(cam_id).or_default();
        if base_codec == VIDEO_CODEC_H264_ANNEXB {
            match state.ingest_annexb(&annexb_buf) {
                Ok(unit) => {
                    let cb = video_codec_byte(base_codec, unit.is_keyframe);
                    (
                        unit.data,
                        unit.is_keyframe,
                        cb,
                        unit.avc_profile,
                        state.idr_frames,
                        state.delta_frames,
                    )
                }
                Err(e) => {
                    send_json(stream, 400, &json!({ "ok": false, "error": e }));
                    return;
                }
            }
        } else {
            let info = inspect_h265_annexb(&annexb_buf);
            if info.nal_types.is_empty() {
                send_json(
                    stream,
                    400,
                    &json!({ "ok": false, "error": "no H.265 NAL units found in video payload" }),
                );
                return;
            }
            state.bytes_in = state.bytes_in.saturating_add(annexb_buf.len() as u64);
            if info.is_keyframe {
                state.idr_frames += 1;
            } else {
                state.delta_frames += 1;
            }
            let cb = video_codec_byte(VIDEO_CODEC_H265_ANNEXB, info.is_keyframe);
            (
                annexb_buf,
                info.is_keyframe,
                cb,
                None,
                state.idr_frames,
                state.delta_frames,
            )
        }
    };

    let bytes_out = out_bytes.len();
    let frame_seq = idr_frames.saturating_add(delta_frames) as u32;
    let raw_kb = ((width as u64 * height as u64 * 3) / 1024).min(u16::MAX as u64) as u16;
    let ts_ns = extract_query_param(&req.query, "ts_ns")
        .and_then(|v| v.parse::<u64>().ok())
        .unwrap_or_else(|| now_epoch_ms().saturating_mul(1_000_000));

    let rsb_frame = {
        let mut rt = app.runtime.lock().unwrap();
        let seq = rt.store.next_seq();
        let bin = encode_compressed_video_frame(
            ts_ns, seq, cam_id, codec_byte, raw_kb, width, height, frame_seq, &out_bytes,
        );
        if is_keyframe || !rt.store.latest_compressed_cameras.contains_key(&cam_id) {
            rt.store.latest_compressed_cameras.insert(
                cam_id,
                CachedCompressedCamera {
                    timestamp_ns: ts_ns,
                    cam_id,
                    codec: codec_byte,
                    raw_kb,
                    width,
                    height,
                    frame_seq,
                    data: out_bytes,
                },
            );
        }
        bin
    };

    app.ws_hub.broadcast_binary(&rsb_frame);

    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "cam_id": cam_id,
            "codec": codec_label,
            "is_keyframe": is_keyframe,
            "avc_profile": avc_profile,
            "bytes_out": bytes_out,
            "idr_frames": idr_frames,
            "delta_frames": delta_frames,
        }),
    );
}
