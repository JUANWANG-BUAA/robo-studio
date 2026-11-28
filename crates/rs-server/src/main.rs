//! `robostudio` CLI entry point.
//!
//! Usage:
//!   robostudio serve [--bind 127.0.0.1:9000]
//!                    [--simplecar-http http://127.0.0.1:8000]
//!                    [--simplecar-foxglove ws://127.0.0.1:8765]
//!                    [--mcap-dir /path/to/recordings]
//!                    [--dataset-dir /path/to/datasets]
//!                    [--source slam_demo]

use std::env;
use std::path::PathBuf;
use std::process;
use std::thread;
use std::time::Duration;

use rs_server::api::{ServerConfig, StudioServer};

fn print_usage() {
    eprintln!(
        "RoboStudio Server v{}\n\
         \n\
         USAGE:\n\
           robostudio serve [OPTIONS]\n\
         \n\
         OPTIONS:\n\
           --bind <ADDR>                 Bind address (default: 127.0.0.1:9000)\n\
           --simplecar-http <URL>        SimpleCar HTTP base URL (default: http://127.0.0.1:8000)\n\
           --simplecar-foxglove <URL>    SimpleCar Foxglove WS URL (default: ws://127.0.0.1:8765)\n\
           --mcap-dir <DIR>              Directory containing MCAP recordings\n\
           --dataset-dir <DIR>           Directory containing open-source robotics datasets\n\
           --exports-dir <DIR>           Directory for exported episode slices (.mcap / .jsonl)\n\
           --plugins-dir <DIR>           Directory for persistent DIY plugin manifests (.json)\n\
           --urdf-assets-dir <DIR>       Directory for uploaded URDF/mesh package:// assets\n\
           --dds-domain <ID>             ROS 2 DDS domain ID for RTPS 2.3 discovery (default: 0)\n\
           --ros1-master <URI>           ROS 1 Master XML-RPC URI (default: http://127.0.0.1:11311)\n\
           --source <ID>                 Initial source: slam_demo | open_dataset | foxglove_ws | mcap_replay | zenoh_ros2_dds\n\
           -h, --help                    Show this help message",
        env!("CARGO_PKG_VERSION")
    );
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    let mut cfg = ServerConfig::default();

    if let Ok(v) = env::var("SIMPLECAR_HTTP_URL") {
        if !v.trim().is_empty() {
            cfg.simplecar_http_url = v;
        }
    }
    if let Ok(v) = env::var("SIMPLECAR_FOXGLOVE_URL") {
        if !v.trim().is_empty() {
            cfg.simplecar_foxglove_url = v;
        }
    }
    if let Ok(v) = env::var("ROBOSTUDIO_MCAP_DIR") {
        if !v.trim().is_empty() {
            cfg.mcap_dir = PathBuf::from(v);
        }
    }
    if let Ok(v) = env::var("ROBOSTUDIO_DATASET_DIR") {
        if !v.trim().is_empty() {
            cfg.dataset_dir = PathBuf::from(v);
        }
    }
    if let Ok(v) = env::var("ROS_MASTER_URI") {
        if !v.trim().is_empty() {
            cfg.ros1_master_uri = v;
        }
    }

    let mut i = 0usize;
    if args.first().map(String::as_str) == Some("serve") {
        i = 1;
    } else if matches!(args.first().map(String::as_str), Some("-h" | "--help")) {
        print_usage();
        return;
    }

    while i < args.len() {
        match args[i].as_str() {
            "--bind" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.bind_addr = v.clone();
                } else {
                    eprintln!("error: --bind requires a value");
                    process::exit(2);
                }
            }
            "--simplecar-http" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.simplecar_http_url = v.clone();
                } else {
                    eprintln!("error: --simplecar-http requires a value");
                    process::exit(2);
                }
            }
            "--simplecar-foxglove" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.simplecar_foxglove_url = v.clone();
                } else {
                    eprintln!("error: --simplecar-foxglove requires a value");
                    process::exit(2);
                }
            }
            "--mcap-dir" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.mcap_dir = PathBuf::from(v);
                } else {
                    eprintln!("error: --mcap-dir requires a value");
                    process::exit(2);
                }
            }
            "--dataset-dir" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.dataset_dir = PathBuf::from(v);
                } else {
                    eprintln!("error: --dataset-dir requires a value");
                    process::exit(2);
                }
            }
            "--exports-dir" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.exports_dir = PathBuf::from(v);
                } else {
                    eprintln!("error: --exports-dir requires a value");
                    process::exit(2);
                }
            }
            "--plugins-dir" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.plugins_dir = PathBuf::from(v);
                } else {
                    eprintln!("error: --plugins-dir requires a value");
                    process::exit(2);
                }
            }
            "--urdf-assets-dir" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.urdf_assets_dir = PathBuf::from(v);
                } else {
                    eprintln!("error: --urdf-assets-dir requires a value");
                    process::exit(2);
                }
            }
            "--dds-domain" => {
                i += 1;
                if let Some(v) = args.get(i).and_then(|s| s.parse::<u16>().ok()) {
                    cfg.dds_domain_id = v;
                } else {
                    eprintln!("error: --dds-domain requires an integer domain ID");
                    process::exit(2);
                }
            }
            "--ros1-master" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.ros1_master_uri = v.clone();
                } else {
                    eprintln!("error: --ros1-master requires a value");
                    process::exit(2);
                }
            }
            "--source" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    cfg.initial_source = v.clone();
                } else {
                    eprintln!("error: --source requires a value");
                    process::exit(2);
                }
            }
            "-h" | "--help" => {
                print_usage();
                return;
            }
            other => {
                eprintln!("error: unknown argument '{other}'");
                print_usage();
                process::exit(2);
            }
        }
        i += 1;
    }

    let server = match StudioServer::spawn(cfg.clone()) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("failed to start RoboStudio on {}: {e}", cfg.bind_addr);
            process::exit(1);
        }
    };

    println!(
        "[robostudio] listening on http://{} (binary WS: ws://{}/ws/bin, source={}, mcap_dir={}, dataset_dir={})",
        server.local_addr(),
        server.local_addr(),
        cfg.initial_source,
        cfg.mcap_dir.display(),
        cfg.dataset_dir.display()
    );

    loop {
        thread::sleep(Duration::from_secs(3600));
    }
}
