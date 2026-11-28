//! RoboStudio Tauri 2.0 Native Desktop Entry Point.
//!
//! Launches the embedded zero-bloat `rs_server::api::StudioServer` on a local loopback port,
//! opens any `.mcap` / `.pcd` / `.ply` / `.urdf` file passed via CLI or OS file association,
//! and mounts the RoboStudio WebView pointing directly to the embedded server.

#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

use std::env;
use std::path::PathBuf;

use rs_server::api::{ServerConfig, StudioServer};
use tauri::Manager;

fn main() {
    let mut cfg = ServerConfig {
        bind_addr: "127.0.0.1:9000".to_string(),
        ..ServerConfig::default()
    };

    // Detect if launched via OS file association (`.mcap`, `.pcd`, `.ply`, `.urdf`)
    let opened_file: Option<PathBuf> = env::args().skip(1).find_map(|arg| {
        let p = PathBuf::from(&arg);
        if p.is_file() {
            Some(p)
        } else {
            None
        }
    });

    if let Some(ref p) = opened_file {
        if p.extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("mcap"))
        {
            cfg.initial_source = "mcap_replay".to_string();
        }
    }

    let server = StudioServer::spawn(cfg).unwrap_or_else(|_| {
        // Fallback to ephemeral port if 9000 is already bound
        StudioServer::spawn(ServerConfig {
            bind_addr: "127.0.0.1:0".to_string(),
            ..ServerConfig::default()
        })
        .expect("failed to start embedded RoboStudio server")
    });
    let server_url = format!("http://{}", server.local_addr());

    tauri::Builder::default()
        .setup(move |app| {
            if let Some(win) = app.get_webview_window("main") {
                if let Ok(url) = server_url.parse() {
                    let _ = win.navigate(url);
                }
            }
            // Keep the embedded StudioServer alive for the lifetime of the Tauri app
            app.manage(server);
            Ok(())
        })
        .run(tauri::generate_context!())
        .expect("error running RoboStudio native shell");
}
