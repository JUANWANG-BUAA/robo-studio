//! Dataset & recording routes: dataset listing, local open_path, drag-and-drop upload,
//! out-of-core MCAP streaming stats (`GET /api/datasets/stream_stats`), MCAP discovery,
//! episode slicing, and export downloads.

use std::collections::BTreeMap;
use std::fs;
use std::net::TcpStream;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::Deserialize;
use serde_json::{json, Value};

use rs_adapters::open_dataset::OpenDatasetAdapter;
use rs_adapters::traits::DataSourceAdapter;
use rs_core::dataset::discover_open_datasets;
use rs_core::mcap_reader::discover_mcap_files;
use rs_core::mcap_writer::{verify_mcap_crc, McapWriter};
use rs_core::wire::encode_voxel_chunk_delta;

use crate::engine::{apply_events_to_store, AppState};
use crate::http::{
    extract_query_param, is_safe_single_filename, now_epoch_ms, percent_decode, sanitize_slug,
    send_bytes, send_json, HttpRequest,
};

pub(crate) fn handle_list_datasets(stream: &mut TcpStream, app: &Arc<AppState>) {
    let datasets = discover_open_datasets(&app.config.dataset_dir);
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "dir": app.config.dataset_dir.display().to_string(),
            "datasets": datasets,
        }),
    );
}

pub(crate) fn handle_list_mcap(stream: &mut TcpStream, app: &Arc<AppState>) {
    let files = discover_mcap_files(&app.config.mcap_dir);
    send_json(
        stream,
        200,
        &json!({
            "ok": true,
            "dir": app.config.mcap_dir.display().to_string(),
            "files": files,
        }),
    );
}

/// `GET /api/datasets/stream_stats`: returns out-of-core MCAP disk-streaming & bounded LRU
/// chunk cache telemetry from the active adapter when backed by `McapStreamReader`.
pub(crate) fn handle_dataset_stream_stats(stream: &mut TcpStream, app: &Arc<AppState>) {
    let stats = {
        let rt = app.runtime.lock().unwrap();
        rt.adapter.stream_stats()
    };
    match stats {
        Some(s) => send_json(
            stream,
            200,
            &json!({
                "ok": true,
                "active": true,
                "stats": s,
            }),
        ),
        None => send_json(
            stream,
            200,
            &json!({
                "ok": true,
                "active": false,
                "stats": Value::Null,
            }),
        ),
    }
}

pub(crate) fn handle_dataset_upload(
    stream: &mut TcpStream,
    req: &HttpRequest,
    app: &Arc<AppState>,
) {
    let filename = extract_query_param(&req.query, "filename")
        .or_else(|| req.headers.get("x-filename").cloned())
        .unwrap_or_else(|| "uploaded_dataset.pcd".to_string());

    let (mut adapter, summary) = match OpenDatasetAdapter::from_uploaded_bytes(&filename, &req.body)
    {
        Ok(v) => v,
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
            "dataset": summary,
            "parse_info": parse_info,
            "timeline": tel,
        }),
    );
}

#[derive(Debug, Deserialize)]
struct OpenPathBody {
    path: String,
    gt_path: Option<String>,
}

pub(crate) fn handle_dataset_open_path(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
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

    let mut adapter =
        match OpenDatasetAdapter::from_path(&path, parsed.gt_path.as_deref().map(Path::new)) {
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

pub(crate) fn handle_episode_slice(stream: &mut TcpStream, body: &[u8], app: &Arc<AppState>) {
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

pub(crate) fn handle_list_exports(stream: &mut TcpStream, app: &Arc<AppState>) {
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

pub(crate) fn handle_download_export(stream: &mut TcpStream, raw_name: &str, app: &Arc<AppState>) {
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
            send_bytes(stream, 200, mime, &bytes);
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
