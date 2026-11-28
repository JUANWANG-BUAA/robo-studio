//! Core runtime routes: health, debug stats, sources, timeline, extrinsics,
//! WS rehydration, VLA state/prompt, and SimpleCar HTTP proxy.

use std::net::TcpStream;
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::Duration;

use serde::Deserialize;
use serde_json::{json, Value};

use rs_adapters::simplecar_http::proxy_request;
use rs_adapters::traits::{build_source_catalog, TimelineCommand};
use rs_core::slam::PoseGraph;
use rs_core::store::ExtrinsicsConfig;
use rs_core::wire::{encode_pose_graph, encode_voxel_chunk_delta, VIDEO_CODEC_JPEG};

use crate::engine::{apply_events_to_store, create_adapter, AppState};
use crate::http::{send_bytes, send_json};
use crate::ws_hub::build_snapshot_frames;

pub(crate) fn handle_health(stream: &mut TcpStream, app: &Arc<AppState>) {
    let (active_source, mode, map_voxels) = {
        let rt = app.runtime.lock().unwrap();
        (
            rt.active_source_id.clone(),
            rt.adapter.mode().to_string(),
            rt.store.total_map_points(),
        )
    };
    send_json(
        stream,
        200,
        &json!({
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

pub(crate) fn handle_debug_stats(stream: &mut TcpStream, app: &Arc<AppState>) {
    let (
        active_source,
        mode,
        map_voxels,
        last_parse_info,
        custom_cdr_topics,
        custom_numeric_series,
    ) = {
        let rt = app.runtime.lock().unwrap();
        (
            rt.active_source_id.clone(),
            rt.adapter.mode().to_string(),
            rt.store.total_map_points(),
            rt.last_parse_info.clone(),
            rt.store.custom_cdr_topics.clone(),
            rt.store.custom_numeric_series.clone(),
        )
    };
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "active_source": active_source,
            "mode": mode,
            "ws_clients": app.ws_hub.client_count(),
            "frames_broadcast": app.ws_hub.frames_broadcast(),
            "map_voxels": map_voxels,
            "uptime_s": app.started_at.elapsed().as_secs_f64(),
            "last_parse_info": last_parse_info,
            "custom_cdr_topics": custom_cdr_topics,
            "custom_numeric_series": custom_numeric_series,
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

pub(crate) fn handle_get_sources(stream: &mut TcpStream, app: &Arc<AppState>) {
    let active = app.runtime.lock().unwrap().active_source_id.clone();
    let sources = build_source_catalog(&active, &app.config.simplecar_foxglove_url);
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "active_source": active,
            "sources": sources,
        }),
    );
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

pub(crate) fn handle_select_source(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: SelectSourceBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid request JSON: {e}") }),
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
            send_json(stream, 400, &json!({ "ok": false, "error": e }));
            return;
        }
    };

    let (frames, tel, parse_info) = {
        let mut rt = app.runtime.lock().unwrap();
        let prompt = rt.store.vla_prompt.clone();
        let _ = new_adapter.set_vla_prompt(&prompt);
        let active_codec = app.video_codec.load(Ordering::Acquire);
        if active_codec != VIDEO_CODEC_JPEG {
            let _ = new_adapter.set_video_codec(active_codec);
        }
        rt.store.reset_for_source(&new_id, new_adapter.mode());
        let parse_info = new_adapter.last_parse_info();
        let mut frames = Vec::new();
        let seq = rt.store.next_seq();
        frames.push(encode_voxel_chunk_delta(
            0,
            seq,
            true,
            rt.store.voxel_map.voxel_size_mm(),
            &[],
        ));
        let seq_pg = rt.store.next_seq();
        frames.push(encode_pose_graph(0, seq_pg, &PoseGraph::default()));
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
        &json!({
            "ok": true,
            "active_source": new_id,
            "timeline": tel,
            "parse_info": parse_info,
        }),
    );
}

pub(crate) fn handle_ws_rehydrate(stream: &mut TcpStream, app: &Arc<AppState>) {
    let frames = {
        let mut rt = app.runtime.lock().unwrap();
        build_snapshot_frames(&mut rt.store)
    };
    let count = frames.len();
    for frame in &frames {
        app.ws_hub.broadcast_binary(frame);
    }
    send_json(stream, 200, &json!({ "ok": true, "frames": count }));
}

pub(crate) fn handle_get_timeline(stream: &mut TcpStream, app: &Arc<AppState>) {
    let tel = app.runtime.lock().unwrap().adapter.telemetry();
    send_json(stream, 200, &tel);
}

pub(crate) fn handle_timeline_control(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let val: Value = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid JSON: {e}") }),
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
                &json!({ "ok": false, "error": format!("unsupported timeline action: '{other}'") }),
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

pub(crate) fn handle_get_extrinsics(stream: &mut TcpStream, app: &Arc<AppState>) {
    let ext = app.runtime.lock().unwrap().store.extrinsics;
    send_json(stream, 200, &ext);
}

pub(crate) fn handle_set_extrinsics(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    match serde_json::from_slice::<ExtrinsicsConfig>(body) {
        Ok(cfg) => {
            let mut rt = app.runtime.lock().unwrap();
            rt.store.extrinsics = cfg;
            send_json(stream, 200, &cfg);
        }
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid extrinsics JSON: {e}") }),
            );
        }
    }
}

pub(crate) fn handle_get_vla_state(stream: &mut TcpStream, app: &Arc<AppState>) {
    let (prompt, overlay) = {
        let rt = app.runtime.lock().unwrap();
        (
            rt.store.vla_prompt.clone(),
            rt.store.latest_vla.as_ref().map(|(_, p)| p.clone()),
        )
    };
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "prompt": prompt,
            "overlay": overlay,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct VlaPromptBody {
    prompt: String,
}

pub(crate) fn handle_vla_prompt(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: VlaPromptBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid VLA prompt JSON: {e}") }),
            );
            return;
        }
    };
    let clean_prompt = parsed.prompt.trim().to_string();
    if clean_prompt.is_empty() {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "prompt must not be empty" }),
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
        &json!({
            "ok": true,
            "prompt": clean_prompt,
            "overlay": overlay,
        }),
    );
}

pub(crate) fn handle_simplecar_state(stream: &mut TcpStream, app: &Arc<AppState>) {
    match proxy_request(
        &app.config.simplecar_http_url,
        "GET",
        "/api/state",
        None,
        Duration::from_millis(800),
    ) {
        Ok(resp) => send_bytes(stream, resp.status_code, &resp.content_type, &resp.body),
        Err(e) => send_json(
            stream,
            503,
            &json!({
                "ok": false,
                "connected": false,
                "target": app.config.simplecar_http_url,
                "error": e,
            }),
        ),
    }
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

pub(crate) fn handle_simplecar_proxy(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
    let parsed: ProxyBody = match serde_json::from_slice(body) {
        Ok(v) => v,
        Err(e) => {
            send_json(
                stream,
                400,
                &json!({ "ok": false, "error": format!("invalid proxy payload: {e}") }),
            );
            return;
        }
    };
    if !parsed.path.starts_with("/api/") {
        send_json(
            stream,
            400,
            &json!({ "ok": false, "error": "proxy path must start with /api/" }),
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
        Ok(resp) => send_bytes(stream, resp.status_code, &resp.content_type, &resp.body),
        Err(e) => send_json(
            stream,
            503,
            &json!({
                "ok": false,
                "connected": false,
                "target": app.config.simplecar_http_url,
                "error": e,
            }),
        ),
    }
}
