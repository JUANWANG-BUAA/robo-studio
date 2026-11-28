//! Thin declarative HTTP router dispatching `(method, path)` to cohesive domain route modules.

pub mod core;
pub mod datasets;
pub mod robot;
pub mod ros;
pub mod workbench;

use std::net::TcpStream;
use std::sync::Arc;

use serde_json::{json, Value};

use crate::engine::AppState;
use crate::http::{
    extract_query_param, percent_decode, read_http_request, send_cors_preflight, send_json,
    serve_static_or_spa, ReadHttpError,
};
use crate::ws_hub::build_snapshot_frames;

pub(crate) fn handle_connection(mut stream: TcpStream, app: Arc<AppState>) {
    let req = match read_http_request(&mut stream) {
        Ok(r) => r,
        Err(ReadHttpError::PayloadTooLarge(limit)) => {
            send_json(
                &mut stream,
                413,
                &json!({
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
                build_snapshot_frames(&mut rt.store)
            };
            app.ws_hub
                .accept_upgraded_client(stream, ws_key, initial_frames);
            return;
        }
        send_json(
            &mut stream,
            400,
            &json!({ "ok": false, "error": "missing Sec-WebSocket-Key" }),
        );
        return;
    }

    // CORS preflight
    if req.method == "OPTIONS" {
        send_cors_preflight(&mut stream);
        return;
    }

    match (req.method.as_str(), req.path.as_str()) {
        // Core runtime, timeline, sources, extrinsics, VLA, SimpleCar proxy
        ("GET", "/api/health") => core::handle_health(&mut stream, &app),
        ("GET", "/api/debug/stats") => core::handle_debug_stats(&mut stream, &app),
        ("GET", "/api/sources") => core::handle_get_sources(&mut stream, &app),
        ("POST", "/api/sources/select") | ("POST", "/api/source/select") => {
            core::handle_select_source(&mut stream, &req.body, &app);
        }
        ("POST", "/api/ws/rehydrate") => core::handle_ws_rehydrate(&mut stream, &app),
        ("GET", "/api/timeline") => core::handle_get_timeline(&mut stream, &app),
        ("POST", "/api/timeline/control") => {
            core::handle_timeline_control(&mut stream, &req.body, &app);
        }
        ("GET", "/api/calibration/extrinsics") | ("GET", "/api/extrinsics") => {
            core::handle_get_extrinsics(&mut stream, &app);
        }
        ("POST", "/api/calibration/extrinsics") | ("POST", "/api/extrinsics") => {
            core::handle_set_extrinsics(&mut stream, &req.body, &app);
        }
        ("GET", "/api/vla/state") => core::handle_get_vla_state(&mut stream, &app),
        ("POST", "/api/vla/prompt") => core::handle_vla_prompt(&mut stream, &req.body, &app),
        ("GET", "/api/simplecar/state") => core::handle_simplecar_state(&mut stream, &app),
        ("POST", "/api/simplecar/proxy") => {
            core::handle_simplecar_proxy(&mut stream, &req.body, &app);
        }

        // Datasets, out-of-core MCAP streaming, episodes & exports
        ("GET", "/api/datasets/list") => datasets::handle_list_datasets(&mut stream, &app),
        ("POST", "/api/datasets/upload") => datasets::handle_dataset_upload(&mut stream, &req, &app),
        ("POST", "/api/datasets/open_path") => {
            datasets::handle_dataset_open_path(&mut stream, &req.body, &app);
        }
        ("GET", "/api/datasets/stream_stats") => {
            datasets::handle_dataset_stream_stats(&mut stream, &app);
        }
        ("GET", "/api/mcap/list") => datasets::handle_list_mcap(&mut stream, &app),
        ("POST", "/api/episodes/slice") => {
            datasets::handle_episode_slice(&mut stream, &req.body, &app);
        }
        ("GET", "/api/exports") => datasets::handle_list_exports(&mut stream, &app),
        ("GET", path) if path.starts_with("/api/exports/") => {
            let fname = &path["/api/exports/".len()..];
            datasets::handle_download_export(&mut stream, fname, &app);
        }

        // ROS 2 RTPS/DDS + CDR reflection + ROS 1 dual-stack
        ("GET", "/api/ros2/dds/status") => ros::handle_dds_status(&mut stream, &app),
        ("POST", "/api/ros2/dds/configure") => {
            ros::handle_dds_configure(&mut stream, &req.body, &app);
        }
        ("POST", "/api/ros2/dds/inject_demo") => ros::handle_dds_inject_demo(&mut stream, &app),
        ("POST", "/api/ros2/dds/inject_frag_demo") => {
            ros::handle_dds_inject_frag_demo(&mut stream, &app);
        }
        ("POST", "/api/ros2/cdr/decode") => ros::handle_ros2_cdr_decode(&mut stream, &req.body),
        ("GET", "/api/ros1/status") => ros::handle_ros1_status(&mut stream, &app),
        ("POST", "/api/ros1/connect") => ros::handle_ros1_connect(&mut stream, &req.body, &app),
        ("POST", "/api/ros1/subscribe") => ros::handle_ros1_subscribe(&mut stream, &req.body, &app),
        ("POST", "/api/ros1/demo_bag") => ros::handle_ros1_demo_bag(&mut stream, &app),

        // Robot joints, 6-DoF DLS IK, nav goal, Octree LOD, 3DGS density, video codec, URDF assets
        ("GET", "/api/robot/joints") => robot::handle_get_joints(&mut stream, &app),
        ("POST", "/api/robot/joints") => robot::handle_set_joints(&mut stream, &req.body, &app),
        ("POST", "/api/robot/ik") => robot::handle_robot_ik(&mut stream, &req.body, &app),
        ("GET", "/api/nav/goal") => robot::handle_get_nav_goal(&mut stream, &app),
        ("POST", "/api/nav/goal") => robot::handle_set_nav_goal(&mut stream, &req.body, &app),
        ("GET", "/api/octree/stats") => robot::handle_octree_stats(&mut stream, &app),
        ("POST", "/api/octree/lod") => robot::handle_octree_lod(&mut stream, &req.body, &app),
        ("GET", "/api/3dgs/stats") => robot::handle_3dgs_stats(&mut stream, &app),
        ("POST", "/api/3dgs/density") => robot::handle_3dgs_density(&mut stream, &req.body, &app),
        ("GET", "/api/video/codec") => robot::handle_get_video_codec(&mut stream, &app),
        ("POST", "/api/video/codec") => {
            robot::handle_set_video_codec(&mut stream, &req.body, &app);
        }
        ("GET", "/api/urdf/assets") => robot::handle_list_urdf_assets(&mut stream, &app),
        ("POST", "/api/urdf/assets/upload") => {
            robot::handle_upload_urdf_asset(&mut stream, &req, &app);
        }
        ("GET", path) if path.starts_with("/api/urdf/assets/") => {
            let rel = &path["/api/urdf/assets/".len()..];
            robot::handle_serve_urdf_asset(&mut stream, rel, &app);
        }

        // DIY plugins, SignalBus, and live SDK push ingest (scalars/points/vla/video)
        ("GET", "/api/plugins/diy") => workbench::handle_list_diy_plugins(&mut stream, &app),
        ("POST", "/api/plugins/diy") => {
            workbench::handle_save_diy_plugin(&mut stream, &req.body, &app);
        }
        ("DELETE", "/api/plugins/diy") => {
            let id = extract_query_param(&req.query, "id").or_else(|| {
                serde_json::from_slice::<Value>(&req.body)
                    .ok()
                    .and_then(|v| v.get("id").and_then(Value::as_str).map(ToString::to_string))
            });
            workbench::handle_delete_diy_plugin(&mut stream, id.as_deref().unwrap_or(""), &app);
        }
        ("DELETE", path) if path.starts_with("/api/plugins/diy/") => {
            let id = percent_decode(&path["/api/plugins/diy/".len()..]);
            workbench::handle_delete_diy_plugin(&mut stream, &id, &app);
        }
        ("GET", "/api/signals") => workbench::handle_get_signals(&mut stream, &req.query, &app),
        ("POST", "/api/ingest/scalars") => {
            workbench::handle_ingest_scalars(&mut stream, &req.body, &app);
        }
        ("POST", "/api/ingest/points") => {
            workbench::handle_ingest_points(&mut stream, &req.body, &app);
        }
        ("POST", "/api/ingest/vla") => workbench::handle_ingest_vla(&mut stream, &req.body, &app),
        ("POST", "/api/ingest/video") => workbench::handle_ingest_video(&mut stream, &req, &app),

        // Embedded SPA static bundle fallback
        ("GET", path) => serve_static_or_spa(&mut stream, path),
        _ => send_json(&mut stream, 404, &json!({ "ok": false, "error": "not found" })),
    }
}
