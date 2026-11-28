//! Closed-loop stability, real open-source dataset parsing, corrupt-input resilience,
//! and rapid source-switch / timeline-seek / VLA stress verification for RoboStudio.

use std::fs;
use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use serde_json::{json, Value};

use rs_adapters::open_dataset::OpenDatasetAdapter;
use rs_core::dataset::{
    align_trajectories_se3, associate_tum_trajectories, discover_open_datasets, parse_kitti_poses_str,
    parse_pcd_bytes, parse_tum_poses_str,
};
use rs_core::mcap_reader::McapRecording;
use rs_core::slam::compute_ate_rpe;
use rs_core::wire::{decode_rsb1, RsbMessage};
use rs_core::ws_codec::{compute_websocket_accept, read_ws_frame, WS_OP_BINARY};
use rs_server::api::{ServerConfig, StudioServer};

fn dataset_dir() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("datasets")
}

fn http_request(
    addr: SocketAddr,
    method: &str,
    path: &str,
    content_type: &str,
    extra_headers: &[(&str, &str)],
    body: &[u8],
) -> (u16, Value) {
    let mut s = TcpStream::connect(addr).expect("tcp connect");
    s.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
    s.set_write_timeout(Some(Duration::from_secs(10))).unwrap();
    let mut hdr = format!(
        "{method} {path} HTTP/1.1\r\nHost: localhost\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nConnection: close\r\n",
        body.len()
    );
    for (k, v) in extra_headers {
        hdr.push_str(&format!("{k}: {v}\r\n"));
    }
    hdr.push_str("\r\n");
    s.write_all(hdr.as_bytes()).unwrap();
    if !body.is_empty() {
        s.write_all(body).unwrap();
    }
    s.flush().unwrap();

    let mut raw = Vec::new();
    s.read_to_end(&mut raw).unwrap();
    let pos = raw
        .windows(4)
        .position(|w| w == b"\r\n\r\n")
        .expect("http response delimiter");
    let hdr_str = String::from_utf8_lossy(&raw[..pos]);
    let code = hdr_str
        .lines()
        .next()
        .unwrap()
        .split_whitespace()
        .nth(1)
        .unwrap()
        .parse::<u16>()
        .unwrap();
    let val: Value = serde_json::from_slice(&raw[pos + 4..]).unwrap_or_else(|_| json!({}));
    (code, val)
}

fn http_get_json(addr: SocketAddr, path: &str) -> (u16, Value) {
    http_request(addr, "GET", path, "application/json", &[], &[])
}

fn http_post_json(addr: SocketAddr, path: &str, body: &Value) -> (u16, Value) {
    let bytes = serde_json::to_vec(body).unwrap();
    http_request(addr, "POST", path, "application/json", &[], &bytes)
}

fn connect_binary_ws(addr: SocketAddr) -> TcpStream {
    let mut ws = TcpStream::connect(addr).expect("ws connect");
    ws.set_read_timeout(Some(Duration::from_millis(500)))
        .unwrap();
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
    ws
}

#[test]
fn parses_all_six_real_open_source_datasets_accurately() {
    let root = dataset_dir();
    if !root.join("pcl_lidar/room_scan1.pcd").is_file() {
        eprintln!(
            "[closed_loop_stability] external open-source datasets not present at {}; skipping local fixture check",
            root.display()
        );
        return;
    }

    // 1. room_scan1.pcd (LZF binary_compressed, 112,586 pts)
    let room1_bytes = fs::read(root.join("pcl_lidar/room_scan1.pcd")).expect("read room_scan1.pcd");
    let room1 = parse_pcd_bytes(&room1_bytes).expect("parse room_scan1.pcd");
    assert_eq!(room1.valid_points, 112_586);
    assert_eq!(room1.nan_filtered, 0);
    assert_eq!(room1.format, "pcd_binary_compressed");

    // 2. room_scan2.pcd (LZF binary_compressed, 112,624 pts)
    let room2_bytes = fs::read(root.join("pcl_lidar/room_scan2.pcd")).expect("read room_scan2.pcd");
    let room2 = parse_pcd_bytes(&room2_bytes).expect("parse room_scan2.pcd");
    assert_eq!(room2.valid_points, 112_624);
    assert_eq!(room2.nan_filtered, 0);
    assert_eq!(room2.format, "pcd_binary_compressed");

    // 3. table_scene_lms400.pcd (LZF binary_compressed, 460,400 pts, 6 fields incl. intensity)
    let table_bytes =
        fs::read(root.join("pcl_lidar/table_scene_lms400.pcd")).expect("read table_scene_lms400");
    let table = parse_pcd_bytes(&table_bytes).expect("parse table_scene_lms400.pcd");
    assert_eq!(table.valid_points, 460_400);
    assert_eq!(table.nan_filtered, 0);
    assert_eq!(table.format, "pcd_binary_compressed");
    // Intensity should be normalized to [0, 1]
    assert!(table.points.iter().all(|p| p[3] >= 0.0 && p[3] <= 1.0));
    assert!(table.points.iter().any(|p| p[3] > 0.9));

    // 4. KITTI 00 (4,541 poses, real ATE/RPE & real loop closures)
    let kitti_est =
        parse_kitti_poses_str(&fs::read_to_string(root.join("kitti_00/KITTI_00_ORB.txt")).unwrap())
            .expect("parse KITTI ORB");
    let kitti_gt =
        parse_kitti_poses_str(&fs::read_to_string(root.join("kitti_00/KITTI_00_gt.txt")).unwrap())
            .expect("parse KITTI GT");
    assert_eq!(kitti_est.len(), 4_541);
    assert_eq!(kitti_gt.len(), 4_541);
    let k_est_xyz: Vec<[f64; 3]> = kitti_est.iter().map(|p| p.pos).collect();
    let k_gt_xyz: Vec<[f64; 3]> = kitti_gt.iter().map(|p| p.pos).collect();
    let (k_ate, k_max, k_rpe) = compute_ate_rpe(&k_est_xyz, &k_gt_xyz);
    assert!(k_ate.is_finite() && k_ate > 0.0);
    assert!(k_rpe.is_finite() && k_rpe > 0.0);
    let kitti_adapter = OpenDatasetAdapter::from_path(
        &root.join("kitti_00/KITTI_00_ORB.txt"),
        Some(&root.join("kitti_00/KITTI_00_gt.txt")),
    )
    .expect("load KITTI adapter");
    let kitti_info = kitti_adapter.summary_stats();
    let k_loops = kitti_info["loop_closures"].as_u64().unwrap();
    assert!(k_loops >= 1, "expected real loop closures detected on KITTI 00");

    // 5. TUM fr2_desk (2,893 ORB poses associated with 20,957 GT poses, SE(3)-aligned real ATE)
    let tum_est = parse_tum_poses_str(
        &fs::read_to_string(root.join("tum_fr2_desk/fr2_desk_ORB.txt")).unwrap(),
    )
    .expect("parse TUM ORB");
    let tum_gt = parse_tum_poses_str(
        &fs::read_to_string(root.join("tum_fr2_desk/fr2_desk_groundtruth.txt")).unwrap(),
    )
    .expect("parse TUM GT");
    assert_eq!(tum_est.len(), 2_893);
    let pairs = associate_tum_trajectories(&tum_est, &tum_gt, 50_000_000);
    assert!(
        pairs.len() > 2_000,
        "expected >2000 associated TUM poses (<= 0.05s), got {}",
        pairs.len()
    );
    let t_est_xyz: Vec<[f64; 3]> = pairs.iter().map(|&(ei, _)| tum_est[ei].pos).collect();
    let t_gt_xyz: Vec<[f64; 3]> = pairs.iter().map(|&(_, gi)| tum_gt[gi].pos).collect();
    let (_q, _t, t_aligned) = align_trajectories_se3(&t_est_xyz, &t_gt_xyz);
    let (t_ate, t_max, t_rpe) = compute_ate_rpe(&t_aligned, &t_gt_xyz);
    assert!(t_ate.is_finite() && t_ate > 0.0 && t_ate < 0.5);
    assert!(t_rpe.is_finite() && t_rpe > 0.0);

    let tum_adapter = OpenDatasetAdapter::from_path(
        &root.join("tum_fr2_desk/fr2_desk_ORB.txt"),
        Some(&root.join("tum_fr2_desk/fr2_desk_groundtruth.txt")),
    )
    .expect("load TUM adapter");
    let tum_info = tum_adapter.summary_stats();

    // 6. Official Foxglove MCAP conformance file (OneMessage.mcap)
    let mcap = McapRecording::from_file(root.join("mcap_conformance/OneMessage.mcap"))
        .expect("parse OneMessage.mcap");
    assert_eq!(mcap.messages.len(), 1);

    // 7. Discovery check
    let discovered = discover_open_datasets(&root);
    let ids: Vec<&str> = discovered.iter().map(|d| d.id.as_str()).collect();
    assert!(ids.contains(&"room_scan1"), "missing room_scan1 in {ids:?}");
    assert!(ids.contains(&"room_scan2"), "missing room_scan2 in {ids:?}");
    assert!(
        ids.contains(&"table_scene_lms400"),
        "missing table_scene_lms400 in {ids:?}"
    );
    assert!(ids.contains(&"kitti_00"), "missing kitti_00 in {ids:?}");
    assert!(
        ids.contains(&"tum_fr2_desk"),
        "missing tum_fr2_desk in {ids:?}"
    );
    assert!(
        ids.contains(&"onemessage"),
        "missing OneMessage.mcap in {ids:?}"
    );

    eprintln!(
        "[REAL DATASETS VERIFIED]\n  \
         room_scan1.pcd: valid={} (raw_min={:?}, raw_max={:?})\n  \
         room_scan2.pcd: valid={} (raw_min={:?}, raw_max={:?})\n  \
         table_scene_lms400.pcd: valid={} (raw_min={:?}, raw_max={:?})\n  \
         KITTI_00: frames={}, ATE_RMSE={:.4}m, ATE_MAX={:.4}m, RPE_RMSE={:.4}m, loop_closures={}\n  \
         TUM_fr2_desk: est={}, associated={}, SE3_ATE_RMSE={:.4}m, ATE_MAX={:.4}m, RPE_RMSE={:.4}m, loop_closures={}\n  \
         OneMessage.mcap: messages={}, topics={:?}",
        room1.valid_points,
        room1.min_xyz,
        room1.max_xyz,
        room2.valid_points,
        room2.min_xyz,
        room2.max_xyz,
        table.valid_points,
        table.min_xyz,
        table.max_xyz,
        kitti_est.len(),
        k_ate,
        k_max,
        k_rpe,
        k_loops,
        tum_est.len(),
        pairs.len(),
        t_ate,
        t_max,
        t_rpe,
        tum_info["loop_closures"],
        mcap.messages.len(),
        mcap.topics(),
    );
}

#[test]
fn corrupt_and_malformed_uploads_return_400_without_panics() {
    let cfg = ServerConfig {
        bind_addr: "127.0.0.1:0".to_string(),
        dataset_dir: dataset_dir(),
        ..ServerConfig::default()
    };
    let server = StudioServer::spawn(cfg).expect("spawn server");
    let addr = server.local_addr();

    // 1. Empty upload
    let (code, body) = http_request(
        addr,
        "POST",
        "/api/datasets/upload?filename=empty.pcd",
        "application/octet-stream",
        &[],
        &[],
    );
    assert_eq!(code, 400, "empty upload must return 400, got {body}");

    // 2. Random garbage bytes as .pcd
    let garbage: Vec<u8> = (0..512u32).map(|i| ((i * 37 + 13) & 0xFF) as u8).collect();
    let (code, body) = http_request(
        addr,
        "POST",
        "/api/datasets/upload?filename=garbage.pcd",
        "application/octet-stream",
        &[],
        &garbage,
    );
    assert_eq!(code, 400, "garbage pcd must return 400, got {body}");

    // 3. Truncated LZF binary_compressed PCD
    let mut trunc_lzf = b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 100\nHEIGHT 1\nPOINTS 100\nDATA binary_compressed\n".to_vec();
    trunc_lzf.extend_from_slice(&50u32.to_le_bytes()); // claims 50 compressed bytes
    trunc_lzf.extend_from_slice(&1200u32.to_le_bytes()); // 100*12 uncompressed
    trunc_lzf.extend_from_slice(&[0xFF, 0x00, 0x1F, 0xAA]); // truncated & invalid LZF
    let (code, body) = http_request(
        addr,
        "POST",
        "/api/datasets/upload?filename=trunc_lzf.pcd",
        "application/octet-stream",
        &[],
        &trunc_lzf,
    );
    assert_eq!(code, 400, "truncated LZF pcd must return 400, got {body}");

    // 4. Bad UTF-8 KITTI trajectory file
    let bad_utf8 = vec![0xFF, 0xFE, 0xFD, 0x80, 0x81, b'\n', 0xC0, 0xAF];
    let (code, body) = http_request(
        addr,
        "POST",
        "/api/datasets/upload",
        "application/octet-stream",
        &[("X-Filename", "bad_kitti.txt")],
        &bad_utf8,
    );
    assert_eq!(code, 400, "bad UTF-8 kitti must return 400, got {body}");

    // 5. Valid upload succeeds cleanly with 200 OK!
    let real_pcd = dataset_dir().join("pcl_lidar/room_scan1.pcd");
    let (upload_bytes, expected_pts) = if real_pcd.is_file() {
        (fs::read(&real_pcd).unwrap(), 112_586usize)
    } else {
        (
            b"# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n0 0 0\n1 1 1\n2 2 2\n"
                .to_vec(),
            3usize,
        )
    };
    let (code, body) = http_request(
        addr,
        "POST",
        "/api/datasets/upload?filename=room_scan1.pcd",
        "application/octet-stream",
        &[],
        &upload_bytes,
    );
    assert_eq!(code, 200, "valid room_scan1 upload failed: {body}");
    assert_eq!(body["ok"], true);
    assert_eq!(body["dataset"]["points_or_frames"], expected_pts);

    // 6. Health & debug stats remain 200 OK after all malformed + valid uploads
    let (code, health) = http_get_json(addr, "/api/health");
    assert_eq!(code, 200);
    assert_eq!(health["ok"], true);
    assert_eq!(health["active_source"], "open_dataset");

    let (code, stats) = http_get_json(addr, "/api/debug/stats");
    assert_eq!(code, 200);
    assert_eq!(stats["ok"], true);
    assert_eq!(stats["ros2_topic_map"]["/map/voxels"], "/slam/global_map");
    assert_eq!(
        stats["ros2_topic_map"]["/vla/plan_and_semantics"],
        "/vla/action_chunk"
    );

    server.shutdown();
}

#[test]
fn rapid_source_switch_timeline_seek_and_vla_prompt_stress_test() {
    let cfg = ServerConfig {
        bind_addr: "127.0.0.1:0".to_string(),
        dataset_dir: dataset_dir(),
        ..ServerConfig::default()
    };
    let server = StudioServer::spawn(cfg).expect("spawn server");
    let addr = server.local_addr();

    let ds_root = dataset_dir();
    let has_real_ds = ds_root.join("pcl_lidar/room_scan1.pcd").is_file()
        && ds_root.join("mcap_conformance/OneMessage.mcap").is_file();

    // Verify /api/datasets/list returns 200 OK (and all 6 real datasets when local fixtures exist)
    let (code, ds_list) = http_get_json(addr, "/api/datasets/list");
    assert_eq!(code, 200);
    assert_eq!(ds_list["ok"], true);
    if has_real_ds {
        assert!(ds_list["datasets"].as_array().unwrap().len() >= 6);
    }

    // Connect a live binary WS client and continuously drain + verify every RSB1 frame on a reader thread
    let mut ws = connect_binary_ws(addr);
    let stop_reader = Arc::new(AtomicBool::new(false));
    let valid_frames = Arc::new(AtomicUsize::new(0));
    let vla_frames = Arc::new(AtomicUsize::new(0));
    let decode_errors = Arc::new(AtomicUsize::new(0));

    let stop_c = Arc::clone(&stop_reader);
    let valid_c = Arc::clone(&valid_frames);
    let vla_c = Arc::clone(&vla_frames);
    let err_c = Arc::clone(&decode_errors);
    let reader = thread::spawn(move || {
        while !stop_c.load(Ordering::Acquire) {
            match read_ws_frame(&mut ws, 16 * 1024 * 1024) {
                Ok(None) => continue,
                Ok(Some(frame)) if frame.opcode == WS_OP_BINARY => match decode_rsb1(&frame.payload)
                {
                    Ok(msg) => {
                        valid_c.fetch_add(1, Ordering::Relaxed);
                        if matches!(msg, RsbMessage::VlaVlmOverlay { .. }) {
                            vla_c.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    Err(_) => {
                        err_c.fetch_add(1, Ordering::Relaxed);
                    }
                },
                Ok(Some(_)) => {}
                Err(_) => break,
            }
        }
    });

    let one_mcap = ds_root
        .join("mcap_conformance/OneMessage.mcap")
        .display()
        .to_string();

    // 15 rapid source switches across available datasets & slam_demo
    let switch_plan: Vec<Value> = if has_real_ds {
        vec![
            json!({ "source_id": "open_dataset", "dataset_id": "room_scan1" }),
            json!({ "source_id": "open_dataset", "dataset_id": "kitti_00" }),
            json!({ "source_id": "open_dataset", "dataset_id": "tum_fr2_desk" }),
            json!({ "source_id": "mcap_replay", "mcap_path": one_mcap }),
            json!({ "source_id": "slam_demo" }),
            json!({ "source_id": "open_dataset", "dataset_id": "room_scan2" }),
            json!({ "source_id": "open_dataset", "dataset_id": "kitti_00" }),
            json!({ "source_id": "slam_demo" }),
            json!({ "source_id": "open_dataset", "dataset_id": "tum_fr2_desk" }),
            json!({ "source_id": "open_dataset", "dataset_id": "room_scan1" }),
            json!({ "source_id": "mcap_replay", "mcap_path": one_mcap }),
            json!({ "source_id": "open_dataset", "dataset_id": "kitti_00" }),
            json!({ "source_id": "open_dataset", "dataset_id": "tum_fr2_desk" }),
            json!({ "source_id": "open_dataset", "dataset_id": "room_scan1" }),
            json!({ "source_id": "slam_demo" }),
        ]
    } else {
        (0..15).map(|_| json!({ "source_id": "slam_demo" })).collect()
    };
    assert_eq!(switch_plan.len(), 15);

    for (idx, payload) in switch_plan.iter().enumerate() {
        let (code, resp) = http_post_json(addr, "/api/sources/select", payload);
        assert_eq!(code, 200, "switch #{idx} failed: {resp}");
        assert_eq!(resp["ok"], true);

        // Perform 2 rapid timeline seeks on each source (15 * 2 = 30 seeks!)
        for k in 0..2u64 {
            let seek_ns = (idx as u64 * 2 + k + 1) * 1_500_000_000;
            let (scode, _) = http_post_json(
                addr,
                "/api/timeline/control",
                &json!({ "action": "seek", "cursor_ns": seek_ns }),
            );
            assert_eq!(scode, 200);
        }

        // Issue a live VLA prompt update every 3rd switch
        if idx % 3 == 0 {
            let prompt = format!("Stress prompt #{idx}: inspect landmarks and track safe path");
            let (pcode, presp) =
                http_post_json(addr, "/api/vla/prompt", &json!({ "prompt": prompt }));
            assert_eq!(pcode, 200, "vla prompt update failed: {presp}");
            assert_eq!(presp["ok"], true);
        }
    }

    // Verify GET /api/vla/state reflects the latest prompt & live overlay
    let (code, vla_state) = http_get_json(addr, "/api/vla/state");
    assert_eq!(code, 200);
    assert_eq!(vla_state["ok"], true);
    assert!(vla_state["prompt"].as_str().unwrap().contains("Stress prompt"));
    assert_eq!(
        vla_state["overlay"]["action_chunk"]
            .as_array()
            .unwrap()
            .len(),
        16
    );

    // Let WS client receive a few more live frames on final slam_demo
    thread::sleep(Duration::from_millis(250));

    let (code, debug_stats) = http_get_json(addr, "/api/debug/stats");
    assert_eq!(code, 200);
    assert_eq!(debug_stats["ws_clients"], 1, "WS client must stay alive!");
    assert!(debug_stats["frames_broadcast"].as_u64().unwrap() > 20);

    stop_reader.store(true, Ordering::SeqCst);
    server.shutdown();
    let _ = reader.join();

    let total_valid = valid_frames.load(Ordering::Relaxed);
    let total_vla = vla_frames.load(Ordering::Relaxed);
    let total_errs = decode_errors.load(Ordering::Relaxed);
    assert_eq!(total_errs, 0, "expected 0 RSB1 decode errors");
    assert!(
        total_valid > 30,
        "expected >30 valid RSB1 frames across stress test, got {total_valid}"
    );
    assert!(
        total_vla >= 5,
        "expected >=5 VlaVlmOverlay frames across stress test, got {total_vla}"
    );

    eprintln!(
        "[STRESS TEST PASSED] switches=15, seeks=30, ws_valid_rsb1_frames={total_valid}, vla_frames={total_vla}, decode_errors={total_errs}"
    );
}
